#include "plane_fit.h"
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>

using Cloud = std::vector<cv::Vec3d>;

BoardPose findEyeBoard(const cv::Mat &off,const CameraCalibration &cam,cv::Size corners,double pitch)
{
    if(off.empty() || off.type()!=CV_8UC1 || off.size()!=cv::Size(cam.width,cam.height))
        throw std::runtime_error("关光图尺寸与内参不符。");
    if(corners.width<3 || corners.height<3 || corners.width>40 || corners.height>40 ||
       !std::isfinite(pitch) || pitch<=0 || pitch>500)
        throw std::runtime_error("请检查内角点数量与实际方格边长。");
    std::vector<cv::Point2f> pts;
    cv::Mat small=off;
    const double scale=std::min(1.,1400./std::max(off.cols,off.rows));
    if(scale<1.)cv::resize(off,small,{},scale,scale,cv::INTER_AREA);
    if(!cv::findChessboardCorners(small,corners,pts))
        throw std::runtime_error("未识别完整棋盘。检查照明、白边、内角点数量，或换更小的棋盘。");
    for(auto &v:pts)v*=float(1./scale);
    cv::cornerSubPix(off,pts,{5,5},{-1,-1},{cv::TermCriteria::COUNT|cv::TermCriteria::EPS,40,.01});
    auto result=boardFromCorners(pts,cam,corners,pitch);
    const double step=std::min(cv::norm(pts[1]-pts[0]),cv::norm(pts[corners.width]-pts[0]));
    int r=std::clamp(cvRound(step*.36),5,15);
    cv::cornerSubPix(off,pts,{r,r},{-1,-1},{3,60,.0001});
    auto improved=boardFromCorners(pts,cam,corners,pitch);
    if(improved.rms<result.rms)return improved;
    return result;
}

BoardPose boardFromCorners(const std::vector<cv::Point2f>& pts,const CameraCalibration &cam,cv::Size corners,double pitch)
{
    if(int(pts.size())!=corners.area()||pts.size()<9||!std::isfinite(pitch)||pitch<=0)
        throw std::runtime_error("棋盘参数或内角点数量错误。");
    std::vector<cv::Point3d> board;
    for(int y=0;y<corners.height;y++) for(int x=0;x<corners.width;x++)
        board.emplace_back(x*pitch,y*pitch,0);
    cv::Vec3d rv,t;
    if(!cv::solvePnP(board,pts,cam.intrinsic,cam.distortion,rv,t) || t[2]<=0)
        throw std::runtime_error("棋盘位姿无效。");
    std::vector<cv::Point2d> projected;
    cv::projectPoints(board,rv,t,cam.intrinsic,cam.distortion,projected);
    double ss=0;
    for(size_t i=0;i<pts.size();i++) {
        const auto e=projected[i]-cv::Point2d(pts[i]);
        ss+=e.dot(e);
    }
    const double err=std::sqrt(ss/pts.size());
    if(!std::isfinite(err))throw std::runtime_error("棋盘位姿不稳定。");
    cv::Matx33d R;cv::Rodrigues(rv,R);
    cv::Vec3d normal(R(0,2),R(1,2),R(2,2));
    // Use the board center as origin. This leaves the hand-eye transform unchanged.
    const auto center=t+R*cv::Vec3d(.5*pitch*(corners.width-1),.5*pitch*(corners.height-1),0);
    BoardPose result{pts,normal,normal.dot(t),err,center[2]};
    for(int i=0;i<3;i++){
        result.cameraFromBoard(i,3)=center[i];
        for(int j=0;j<3;j++)result.cameraFromBoard(i,j)=R(i,j);
    }
    return result;
}

namespace {
cv::Vec4d fit(const std::vector<Cloud> &clouds,int omit,bool *weak=nullptr)
{
    cv::Vec3d mean{};
    int n=0;
    for(int i=0;i<int(clouds.size());i++) if(i!=omit)
        for(const auto &p:clouds[i]){mean+=p;++n;}
    mean*=1./n;
    cv::Matx33d cov=cv::Matx33d::zeros();
    for(int i=0;i<int(clouds.size());i++) if(i!=omit)
        for(const auto &p:clouds[i]){
            const auto d=p-mean;
            for(int a=0;a<3;++a)for(int b=0;b<3;++b)cov(a,b)+=d[a]*d[b]/n;
        }
    cv::Mat eig,axes;
    if(!cv::eigen(cov,eig,axes)||!cv::checkRange(eig))throw std::runtime_error("无法求出光平面。");
    if(weak)*weak=eig.at<double>(1)<4;
    if(weak ? (eig.at<double>(1)<1.e-6||eig.at<double>(1)<=1.01*eig.at<double>(2)) : eig.at<double>(1)<4)
        throw std::runtime_error("采样近似共线，请改变棋盘距离和倾角。");
    cv::Vec3d normal(axes.at<double>(2,0),axes.at<double>(2,1),axes.at<double>(2,2));
    const double d=-normal.dot(mean);
    if(!std::isfinite(d)||std::abs(d)<1) throw std::runtime_error("光平面过近相机光心或数据异常。");
    return cv::Vec4d(normal[0],normal[1],normal[2],d)*(d>0?-1.:1.);
}

double errorSum(const Cloud &points,const cv::Vec4d &plane)
{
    double sum=0;
    for(const auto &p:points){
        const auto error=plane.dot(cv::Vec4d(p[0],p[1],p[2],1));
        sum+=error*error;
    }
    return sum;
}
}

static PlaneResult solveClouds(const std::vector<Cloud> &clouds,double reproj)
{
    PlaneResult out;
    out.reprojectionMax=reproj;
    for(const auto &c:clouds)out.points+=int(c.size());
    out.poses=int(clouds.size());
    out.plane=fit(clouds,-1);
    double total=0;
    for(int i=0;i<out.poses;i++) {
        total+=errorSum(clouds[i],out.plane);
        const auto withheld=fit(clouds,i);
        const double e=std::sqrt(errorSum(clouds[i],withheld)/clouds[i].size());
        out.omittedRms.push_back(e);
        double depth=0;
        for(const auto &p:clouds[i]){
            const double den=withheld[0]*p[0]+withheld[1]*p[1]+withheld[2]*p[2];
            const double scale=-withheld[3]/den;
            if(!std::isfinite(scale)||scale<=0)throw std::runtime_error("留出验证时光线无正深度交点。");
            depth+=std::pow(p[2]*(scale-1.),2);
        }
        if(!std::isfinite(depth))throw std::runtime_error("留出验证深度无效。");
        out.depthRms.push_back(std::sqrt(depth/clouds[i].size()));
        if(!std::isfinite(e))throw std::runtime_error("验证结果无效。");
        out.heldOutMax=std::max(out.heldOutMax,e);
    }
    out.rms=std::sqrt(total/out.points);
    if(!std::isfinite(out.rms)||out.heldOutMax>1.){
        const auto worst=std::max_element(out.omittedRms.begin(),out.omittedRms.end());
        throw std::runtime_error(QString("已选第 %1 组留出平面偏差 %2 mm，超出试验上限 1 mm。请复核配对、角色和条纹。")
            .arg(1+int(worst-out.omittedRms.begin())).arg(out.heldOutMax,0,'f',3).toStdString());
    }
    return out;
}

PlaneResult trialPlane(const std::vector<Cloud>& clouds,double reprojection,QStringList &warnings)
{
    if(clouds.size()<2)throw std::runtime_error("需要至少 2 组不同位置的有效光条，请补拍一组不同距离的棋盘。");
    PlaneResult out;
    out.reprojectionMax=reprojection;out.poses=int(clouds.size());
    for(const auto &c:clouds){
        if(c.empty())throw std::runtime_error("缺少有效光条。");
        out.points+=int(c.size());
    }
    bool weak=false;
    out.plane=fit(clouds,-1,&weak);
    if(weak)warnings<<"采样分布窄，建议拉开棋盘前后距离。";
    if(out.poses<4)warnings<<"少于 4 组，仅供流程试算。";
    double sum=0;
    int unavailable=0;
    bool narrow=false;
    for(int i=0;i<out.poses;++i){
        const auto &c=clouds[i];
        sum+=errorSum(c,out.plane);
        for(auto p:c){
            const double scale=-out.plane[3]/(out.plane[0]*p[0]+out.plane[1]*p[1]+out.plane[2]*p[2]);
            if(!std::isfinite(scale)||scale<=0)throw std::runtime_error("光平面无法与采样光线正向相交，请核对激光和配对。");
        }
        // Two stripes can define a plane, but one remaining stripe cannot validate it.
        double residual=-1,depth=-1;
        if(out.poses>=3){
            try{
                auto test=fit(clouds,i,&weak);narrow|=weak;
                double error=0;
                for(auto p:c){
                    double scale=-test[3]/(test[0]*p[0]+test[1]*p[1]+test[2]*p[2]);
                    if(!std::isfinite(scale)||scale<=0){error=-1;break;}
                    error+=std::pow(p[2]*(scale-1),2);
                }
                if(std::isfinite(error)&&error>=0){
                    depth=std::sqrt(error/c.size());
                    residual=std::sqrt(errorSum(c,test)/c.size());
                    out.heldOutMax=std::max(residual,out.heldOutMax);
                }
            }catch(const std::runtime_error&){ /* remaining poses cannot define a plane */ }
        }
        if(depth<0)++unavailable;
        out.omittedRms.push_back(residual);out.depthRms.push_back(depth);
    }
    out.rms=std::sqrt(sum/out.points);
    if(!std::isfinite(out.rms))throw std::runtime_error("无有效平面残差。");
    if(unavailable)warnings<<QString("%1 组无法独立复核深度，表中显示为未复核。").arg(unavailable);
    if(narrow)warnings<<"留出部分照片后采样接近共线，结果对拍摄位置敏感。";
    if(out.heldOutMax>1.||out.rms>1.)warnings<<"平面偏差超过 1 mm，请检查配对和反光。";
    if(*std::max_element(out.depthRms.begin(),out.depthRms.end())>1.)warnings<<"留出深度偏差超过 1 mm，建议补拍。";
    return out;
}

PlaneResult solveSinglePlane(const std::vector<std::vector<cv::Vec3d>>& clouds,double reprojection)
{
    if(clouds.size()<4)throw std::runtime_error("至少需要 4 组不同位置的有效照片。");
    for(const auto& points:clouds)if(points.size()<40)throw std::runtime_error("有效光条点不足。");
    return solveClouds(clouds,reprojection);
}
