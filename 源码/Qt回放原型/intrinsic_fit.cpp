#include "intrinsic_fit.h"
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace intrinsics {
namespace {
void checkBoard(cv::Size b){
    if(b.width<3 || b.height<3 || b.width>40 || b.height>40)
        throw std::runtime_error("内角点行列数应为 3–40。");
}
}
Corners detect(const cv::Mat& gray,cv::Size board){
    checkBoard(board);
    if(gray.empty() || gray.type()!=CV_8UC1)
        throw std::runtime_error("无法读取原始灰度图。");
    cv::Mat norm;
    cv::normalize(gray,norm,0,255,cv::NORM_MINMAX);
    const double scale=std::min(1.,1400./std::max(gray.cols,gray.rows));
    cv::Mat small;
    cv::resize(norm,small,{},scale,scale,cv::INTER_AREA);
    Corners points;
    if(!cv::findChessboardCornersSB(small,board,points,cv::CALIB_CB_ACCURACY|cv::CALIB_CB_NORMALIZE_IMAGE))
        throw std::runtime_error("未找到完整棋盘。请关两灯、保留白边、补光并核对内角点数。");
    double step=1e9;
    for(int i=0;i<board.area();++i){
        auto &p=points[i];
        p.x=float((p.x+.5)*gray.cols/small.cols-.5);
        p.y=float((p.y+.5)*gray.rows/small.rows-.5);
        if(i%board.width)step=std::min(step,cv::norm(p-points[i-1]));
        if(i>=board.width)step=std::min(step,cv::norm(p-points[i-board.width]));
    }
    if(step<10)throw std::runtime_error("棋盘格太小，请让棋盘靠近一些。");
    // Use a fraction of the observed cell size on the full-resolution image.
    const int radius=std::clamp(cvRound(step*.28),3,28);
    cv::cornerSubPix(norm,points,{radius,radius},{-1,-1},
                     {cv::TermCriteria::EPS|cv::TermCriteria::COUNT,50,.001});
    return points;
}

bool similar(const Corners &a,const Corners &b){
    if(a.size()!=b.size() || a.empty())return false;
    double same=0,flip=0;
    for(size_t i=0;i<a.size();++i){
        same+=cv::norm(a[i]-b[i]);
        flip+=cv::norm(a[i]-b[b.size()-1-i]);
    }
    return std::min(same,flip)/a.size()<3.;
}

Result solve(const std::vector<Corners>& views,cv::Size board,double pitch,
             cv::Size size,const QString& serial){
    checkBoard(board);
    if(!std::isfinite(pitch)||pitch<.01||pitch>500||size.width<=0||size.height<=0||serial.trimmed().isEmpty())
        throw std::runtime_error("请核对格长、分辨率和相机序列号。");
    std::vector<cv::Point3f> grid;
    for(int y=0;y<board.height;++y)for(int x=0;x<board.width;++x)
        grid.emplace_back(float(x*pitch),float(y*pitch),0);
    Corners all;
    std::vector<size_t> unique;
    for(size_t i=0;i<views.size();++i){
        const auto &v=views[i];
        if(v.size()!=grid.size())throw std::runtime_error("角点数量与棋盘不一致。");
        for(auto p:v)if(!(p.x>=0 && p.y>=0 && p.x<size.width && p.y<size.height))
            throw std::runtime_error("角点超出图像范围。");
        if(std::none_of(unique.begin(),unique.end(),[&](size_t j){return similar(v,views[j]);}))
            unique.push_back(i);
        all.insert(all.end(),v.begin(),v.end());
    }
    if(unique.size()<minViews)throw std::runtime_error("需要至少 10 张不同视角的棋盘图，请改变位置和倾角。");
    if(unique.size()!=views.size())throw std::runtime_error("存在几乎相同的画面，请取消重复图片的勾选。");
    Result out;
    cv::Mat k,dist;
    std::vector<cv::Mat> rotation,translation;
    const std::vector<std::vector<cv::Point3f>> object(views.size(),grid);
    out.rms=cv::calibrateCamera(object,views,size,k,dist,rotation,translation,0,
                    {cv::TermCriteria::EPS|cv::TermCriteria::COUNT,60,1e-10});
    auto &cam=out.camera;
    cam.width=size.width;cam.height=size.height;cam.serial=serial.trimmed();
    cam.intrinsic=k;cam.distortion.assign(dist.ptr<double>(),dist.ptr<double>()+dist.total());
    if(!std::isfinite(out.rms)||!cv::checkRange(k)||!cv::checkRange(dist)||
       k.at<double>(0,2)<0||k.at<double>(0,2)>=size.width||
       k.at<double>(1,2)<0||k.at<double>(1,2)>=size.height)
        throw std::runtime_error("解算不稳定。请增加向不同方向倾斜的清晰照片。");
    Corners hull;
    cv::convexHull(all,hull);
    out.coverage=cv::contourArea(hull)/size.area();
    std::vector<cv::Vec3d> normals;
    double spread=0;
    for(size_t i=0;i<views.size();++i){
        Corners proj;
        cv::projectPoints(grid,rotation[i],translation[i],k,dist,proj);
        out.errors.push_back(cv::norm(proj,views[i])/std::sqrt(double(grid.size())));
        cv::Matx33d R;
        cv::Rodrigues(rotation[i],R);
        const cv::Vec3d n(R(0,2),R(1,2),R(2,2));
        for(auto q:normals)spread=std::max(spread,cv::norm(n.cross(q)));
        normals.push_back(n);
    }
    if(spread<std::sin(5*CV_PI/180))
        throw std::runtime_error("棋盘倾角变化太小。请向左、右、上、下倾斜，避免仅在桌面上平移或旋转。");
    QStringList warnings;
    if(out.rms>.30)warnings<<"整体误差超过 0.30 px，检查误差较大的照片。";
    if(out.coverage<.45)warnings<<"角点覆盖偏小，请补拍靠近画面边缘的照片。";
    if(std::abs(k.at<double>(0,0)/k.at<double>(1,1)-1)>.02)
        warnings<<"两方向焦距差异较大，请核对格形及拍摄角度。";
    out.warning=warnings.join("\n");
    return out;
}
}
