#include "plane_fit.h"
#include <QDir>
#include <QFile>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace {
using Cloud = std::vector<cv::Vec3d>;

cv::Mat readImage(const QString &path, const CameraCalibration &cam)
{
    QFile f(path);
    if (!f.open(QIODevice::ReadOnly)) throw std::runtime_error("缺少同编号的关光或开光图。");
    const auto bytes=f.readAll();
    auto img=cv::imdecode(cv::Mat(1,int(bytes.size()),CV_8U,const_cast<char*>(bytes.constData())),0);
    if (img.empty() || img.cols!=cam.width || img.rows!=cam.height)
        throw std::runtime_error("无法解码或尺寸与内参不一致。");
    return img;
}

Cloud intersectBoard(const cv::Mat &off,const cv::Mat &on,const CameraCalibration &cam,
                     cv::Size corners,double pitch,double &maxErr)
{
    std::vector<cv::Point2f> pts;
    if(!cv::findChessboardCorners(off,corners,pts))
        throw std::runtime_error("关光图未检出完整棋盘，请核实内角点行列。");
    cv::cornerSubPix(off,pts,{5,5},{-1,-1},{cv::TermCriteria::COUNT|cv::TermCriteria::EPS,40,.01});
    std::vector<cv::Point3d> board;
    for(int y=0;y<corners.height;y++) for(int x=0;x<corners.width;x++)
        board.emplace_back(x*pitch,y*pitch,0);
    cv::Vec3d rv,t;
    if(!cv::solvePnP(board,pts,cam.intrinsic,cam.distortion,rv,t) || t[2]<=0)
        throw std::runtime_error("棋盘位姿无效。");
    std::vector<cv::Point2d> projected;
    cv::projectPoints(board,rv,t,cam.intrinsic,cam.distortion,projected);
    double ss=0;
    std::vector<cv::Point> pixels,hull;
    for(size_t i=0;i<pts.size();i++) {
        const auto e=projected[i]-cv::Point2d(pts[i]);
        ss+=e.dot(e);
        pixels.emplace_back(cvRound(pts[i].x),cvRound(pts[i].y));
    }
    const double err=std::sqrt(ss/pts.size());
    if(!std::isfinite(err)||err>1.) throw std::runtime_error("棋盘重投影误差超过 1 px。");
    maxErr=std::max(maxErr,err);
    cv::convexHull(pixels,hull);
    cv::Mat mask=cv::Mat::zeros(off.size(),CV_8U);
    cv::fillConvexPoly(mask,hull,255);
    cv::Mat diff, motion;
    cv::subtract(on,off,diff);
    diff.setTo(0,mask==0);
    cv::subtract(off,on,motion);
    if(cv::countNonZero((motion>25)&mask)>.02*cv::countNonZero(mask))
        throw std::runtime_error("两张图可能发生移动或曝光变化。");
    // One predominantly vertical laser stripe, sampled only inside the board.
    std::vector<cv::Point2d> centers;
    for(int y=0;y<off.rows;y+=2) {
        const auto row=diff.ptr<uchar>(y);
        const int x=int(std::max_element(row,row+off.cols)-row);
        if(row[x]<25)continue;
        int lo=x,hi=x;
        const int limit=std::max(16,int(.35*row[x]));
        while(lo>0 && row[lo-1]>=limit)--lo;
        while(hi+1<off.cols && row[hi+1]>=limit)++hi;
        if(hi-lo>50 || hi==lo)continue;
        double sum=0,moment=0;
        bool multi=false;
        for(int i=0;i<off.cols;i++){
            if(i>=lo && i<=hi){sum+=row[i];moment+=row[i]*i;}
            else if((i<lo-8||i>hi+8)&&row[i]>=limit)multi=true;
        }
        if(!multi)centers.emplace_back(moment/sum,y);
    }
    if(centers.size()<40)throw std::runtime_error("棋盘内有效条纹不足，需单独点亮一条近竖直激光线。");
    std::vector<cv::Point2d> rays;
    cv::undistortPoints(centers,rays,cam.intrinsic,cam.distortion);
    cv::Matx33d R;cv::Rodrigues(rv,R);
    cv::Vec3d normal(R(0,2),R(1,2),R(2,2));
    Cloud points;
    for(auto v:rays){
        const cv::Vec3d ray(v.x,v.y,1);
        const double cosine=normal.dot(ray);
        if(std::abs(cosine)<1e-6)continue;
        const double depth=normal.dot(t)/cosine;
        if(depth>0 && std::isfinite(depth))points.push_back(ray*depth);
    }
    if(points.size()<40) throw std::runtime_error("光线与棋盘交点不足。");
    return points;
}

cv::Vec4d fit(const std::vector<Cloud> &clouds,int omit)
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
    if(!cv::eigen(cov,eig,axes) || eig.at<double>(1)<4)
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

PlaneResult fitLightPlane(const QString &directory,const CameraCalibration &camera,cv::Size corners,double pitch)
{
    if(corners.width<3 || corners.height<3 || !std::isfinite(pitch) || pitch<=0)
        throw std::runtime_error("棋盘尺寸无效。");
    QDir dir(directory);
    const auto files=dir.entryList({"*_off.bmp","*_off.png"},QDir::Files,QDir::Name);
    if(files.size()<4)throw std::runtime_error("至少需要 4 组不同距离或倾角的关光和开光配对图。");
    std::vector<Cloud> clouds;
    PlaneResult out;
    for(const auto &name:files) {
        QString on=name;
        on.replace(on.size()-8,4,"_on");
        try {
            clouds.push_back(intersectBoard(readImage(dir.filePath(name),camera),readImage(dir.filePath(on),camera),
                                            camera,corners,pitch,out.reprojectionMax));
        } catch(const std::exception &e) {
            throw std::runtime_error((name+"  "+QString::fromUtf8(e.what())).toStdString());
        }
        out.points+=int(clouds.back().size());
    }
    out.poses=int(clouds.size());
    out.plane=fit(clouds,-1);
    double total=0;
    for(int i=0;i<out.poses;i++) {
        total+=errorSum(clouds[i],out.plane);
        const double e=std::sqrt(errorSum(clouds[i],fit(clouds,i))/clouds[i].size());
        if(!std::isfinite(e))throw std::runtime_error("验证结果无效。");
        out.heldOutMax=std::max(out.heldOutMax,e);
    }
    out.rms=std::sqrt(total/out.points);
    if(!std::isfinite(out.rms)||out.heldOutMax>1.)
        throw std::runtime_error("留一姿态验证偏差超过试验上限 1 mm，请检查图像配对和条纹。");
    return out;
}
