#include "split_plane.h"
#include "intrinsic_fit.h"
#include <QDateTime>
#include <QDir>
#include <QDirIterator>
#include <QJsonDocument>
#include <QSet>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace splitplane {
namespace {
void demand(bool ok,const char* text){if(!ok)throw std::runtime_error(text);}
cv::Mat load(const QString& path,const CameraCalibration &cam){
    QFile f(path);
    demand(f.open(QIODevice::ReadOnly),"图片无法读取，请检查原图路径。");
    auto data=f.readAll();
    demand(!data.isEmpty(),"原图为空。");
    auto im=cv::imdecode(cv::Mat(1,int(data.size()),CV_8U,data.data()),cv::IMREAD_GRAYSCALE);
    demand(!im.empty() && im.cols==cam.width && im.rows==cam.height,"原图损坏或分辨率与内参不符。");
    return im;
}
QJsonObject metadata(const QString& path){
    QFile f(path);
    demand(f.open(QIODevice::ReadOnly),"不能读取原图目录的配置文件。");
    auto o=QJsonDocument::fromJson(f.readAll()).object();
    demand(!o.isEmpty(),"采集目录的配置文件无效。");
    return o;
}
int percentile(const cv::Mat& im,const cv::Mat& mask,double q){
    int hist[256]={},total=0;
    for(int y=0;y<im.rows;y++){
        auto row=im.ptr<uchar>(y);auto m=mask.empty()?nullptr:mask.ptr<uchar>(y);
        for(int x=0;x<im.cols;x++)if(!m||m[x]){++hist[row[x]];++total;}
    }
    int count=0;
    for(int i=0;i<256;++i)if((count+=hist[i])>=total*q)return i;
    return 255;
}
struct Capture {QString path;QDateTime time;double exposure;bool lit;};

// The dim exposure may have no detectable checkerboard. Use only corners
// outside the stripe with local contrast. Unknown motion is reported separately.
void checkMotion(const cv::Mat& low,Sample& out){
    std::vector<cv::Point2f> p;
    cv::Mat normalized;
    const auto& c=out.board.corners;
    int k=std::clamp(cvRound(.23*cv::norm(c[1]-c[0])),4,24);
    for(auto pt:c){
        int r=k+5;
        cv::Rect box(cvRound(pt.x)-r,cvRound(pt.y)-r,2*r+1,2*r+1);
        if((box&cv::Rect(0,0,low.cols,low.rows))!=box)continue;
        double minV,maxV;cv::minMaxLoc(low(box),&minV,&maxV);
        if(maxV<100 && maxV-minV>=2)p.push_back(pt);
    }
    if(p.size()>=10){
        low.convertTo(normalized,CV_32F);
        cv::GaussianBlur(normalized,normalized,{7,7},1.6);
        auto v=p;
        cv::cornerSubPix(normalized,v,{k,k},{-1,-1},{3,40,.005});
        std::vector<double> shifts;
        for(size_t i=0;i<v.size();++i){
            auto pt=v[i];
            cv::Rect roi(cvRound(pt.x)-k,cvRound(pt.y)-k,2*k+1,2*k+1);
            if((roi&cv::Rect(0,0,low.cols,low.rows))!=roi)continue;
            cv::Scalar mean,dev;cv::meanStdDev(normalized(roi),mean,dev);
            if(dev[0]>.6)shifts.push_back(cv::norm(pt-p[i]));
        }
        if(shifts.size()>=10){
            std::sort(shifts.begin(),shifts.end());
            double shift=shifts[shifts.size()/2];
            demand(shift<3.,"两图疑似错位，检查配对、棋盘是否移动。");
            if(shift>1.)out.warnings<<"角点复核偏移较大，请检查是否移动";
            return;
        }
    }
    out.warnings<<"暗图角点不足，请人工确认组内未动";
}

void extract(const cv::Mat& im,const CameraCalibration& cam,Sample& s){
    std::vector<cv::Point> pts,hull;
    for(auto p:s.board.corners)pts.emplace_back(cvRound(p.x),cvRound(p.y));
    cv::convexHull(pts,hull);
    cv::Mat mask=cv::Mat::zeros(im.size(),CV_8U);
    cv::fillConvexPoly(mask,hull,255);
    const int border=std::clamp(cvRound(.14*cv::norm(pts[1]-pts[0])),3,16);
    cv::erode(mask,mask,cv::getStructuringElement(cv::MORPH_RECT,{2*border+1,2*border+1}));
    // Extract directly in the laser image, never subtract a different exposure.
    int bg=percentile(im,mask,.85);
    int threshold=std::max(35,bg+24);
    cv::Mat roi=cv::Mat::zeros(im.size(),CV_8U);im.copyTo(roi,mask);
    auto box=cv::boundingRect(roi>=threshold);
    demand(!box.empty(),"未找到激光。请只开本路线，让它穿过棋盘内部。");
    bool horizontal=box.width>box.height;
    if(horizontal)cv::transpose(roi,roi);
    std::vector<cv::Point2d> centers;
    std::vector<bool> clipped;
    int multiple=0;
    for(int y=0;y<roi.rows;++y){
        auto row=roi.ptr<uchar>(y);
        const int x=int(std::max_element(row,row+roi.cols)-row);
        if(row[x]<threshold)continue;
        const double half=(row[x]+bg)*.5;
        int l=x,h=x;
        while(l>0&&row[l-1]>=half)--l;
        while(h+1<roi.cols&&row[h+1]>=half)++h;
        if(!l||h==roi.cols-1||h-l<1||h-l>75)continue;
        bool second=false;
        for(int u=0;u<roi.cols;++u)if((u<l-10||u>h+10)&&row[u]>=std::max(half,double(threshold))){second=true;break;}
        if(second){++multiple;continue;}
        double a=l-(row[l]-half)/(row[l]-row[l-1]);
        double b=h+(row[h]-half)/(row[h]-row[h+1]);
        centers.push_back(horizontal?cv::Point2d(y,(a+b)*.5):cv::Point2d((a+b)*.5,y));
        clipped.push_back(row[x]==255);
    }
    demand(multiple<25||multiple<int(centers.size())/3,"棋盘内多条亮纹或反光，请只开所选激光。");
    demand(centers.size()>=40,"光条太短或太暗，请调整曝光、避开反光并让光条穿过棋盘。");
    std::vector<cv::Point2d> rays;cv::undistortPoints(centers,rays,cam.intrinsic,cam.distortion);
    cv::Vec4f line;
    cv::fitLine(rays,line,cv::DIST_WELSCH,0,1e-5,1e-5);
    const double focal=std::min(cam.intrinsic(0,0),cam.intrinsic(1,1));
    int sat=0;
    for(size_t i=0;i<rays.size();++i){
        auto p=rays[i];
        if(std::abs((p.x-line[2])*line[1]-(p.y-line[3])*line[0])*focal>2.)continue;
        cv::Vec3d ray(p.x,p.y,1);
        double z=s.board.offset/s.board.normal.dot(ray);
        if(!(z>0&&std::isfinite(z)))continue;
        s.stripe.points.push_back(ray*z);s.stripe.pixels.push_back(centers[i]);
        sat+=clipped[i];
    }
    const auto count=s.stripe.points.size();
    demand(count>=40&&count>=centers.size()*.55,"连续直线点太少，请检查杂光、过曝或遮挡。");
    s.angle=std::atan2(line[1],line[0])*180/CV_PI;
    s.span=cv::norm(s.stripe.points.back()-s.stripe.points.front());
    s.clipped=double(sat)/count;
    demand(cv::norm(s.stripe.pixels.back()-s.stripe.pixels.front())>=80,"光条跨度过小，请让光条尽量贯穿棋盘。");
    if(s.clipped>.15)s.warnings<<QString("约 %1% 截面饱和，可降低激光曝光并检查黑格").arg(qRound(100*s.clipped));
    if(count<centers.size()*.75)s.warnings<<"有效直线占比偏低，检查反光";
}
}
Sample analyze(Photos files,const CameraCalibration &cam,cv::Size grid,double pitch){
    Sample s;s.files=files;
    try{
        for(auto& file:{files.off,files.on}){
            auto folder=QFileInfo(file).dir();
            if(folder.exists("experiment.json")){
                auto serial=metadata(folder.filePath("experiment.json"))["camera_serial"].toString();
                demand(serial.isEmpty()||serial==cam.serial,"照片来自另一台相机，请核对序列号。");
            }
        }
        auto high=load(files.off,cam);
        auto pts=intrinsics::detect(high,grid);
        s.board=boardFromCorners(pts,cam,grid,pitch);
        if(s.board.rms>.5)s.warnings<<"棋盘角点误差较大，建议复查";
        demand(s.board.rms<=1.5,"棋盘误差超过 1.5 px，检查清晰度、格长和内参。");
        auto low=load(files.on,cam);
        demand(files.off!=files.on,"请选择两张不同的原图。");
        extract(low,cam,s);
        cv::Mat highSmall;
        cv::resize(high,highSmall,{},.25,.25,cv::INTER_AREA);
        if(percentile(highSmall,{},.95)<140){
            int bright=0;
            for(auto p:s.stripe.pixels)
                if(high.at<uchar>(cvRound(p.y),cvRound(p.x))>=240)++bright;
            demand(bright<.35*s.stripe.pixels.size(),"棋盘图同一位置仍有强亮纹，请确认第一张关掉两只激光。");
        }
        checkMotion(low,s);
    }catch(const std::exception& e){s.error=QString::fromUtf8(e.what());}
    return s;
}

Import discover(const QString &dir,const CameraCalibration &cam,int role,cv::Size grid,double mm){
    Import out;
    QDir root(dir);
    QStringList named=root.entryList({"*_off.png","*_off.bmp"},QDir::Files,QDir::Name);
    if(!named.empty()){
        const bool known=root.exists("session.json");
        if(known){
            auto o=metadata(root.filePath("session.json"));
            demand(o["format"]=="WeldVision/split-1","此目录不属于独立双曝光标定。旧三张图请用旧版入口。");
            demand(o["camera_serial"]==cam.serial,"拍摄相机与内参不符。");
            demand(o["role"].toInt(-1)==role,"该目录是另一路激光，请切换标定对象。");
            demand(o["columns"].toInt()==grid.width&&o["rows"].toInt()==grid.height&&
                   o["square_mm"].toDouble()==mm,"请按原图目录的列数、行数及格长重新选择。");
        }
        for(auto f:named){
            QString a=f;a.replace(a.size()-8,4,"_on");
            if(root.exists(a))out.pairs.push_back({root.filePath(f),root.filePath(a),!known});
        }
        out.summary=QString("找到 %1 对，跳过 %2 个未完成组。").arg(out.pairs.size()).arg(named.size()-out.pairs.size());
        return out;
    }
    // A raw experiment folder has no laser role. Suggest adjacent captures only.
    std::vector<Capture> frames;
    QDirIterator iter(dir,{"experiment.json"},QDir::Files,QDirIterator::Subdirectories);
    int scanned=0;
    while(iter.hasNext()){
        auto info=iter.next();
        auto sub=QFileInfo(info).dir();
        auto files=sub.entryList({"frame_*.bmp","frame_*.png"},QDir::Files);
        ++scanned;
        if(files.size()!=1)continue;
        auto o=metadata(info);
        auto time=QDateTime::fromString(sub.dirName().left(19),"yyyyMMdd_HHmmss_zzz");
        if(!time.isValid()||o["camera_serial"]!=cam.serial||!o["manual_exposure_and_gain"].toBool())continue;
        auto file=sub.filePath(files.front());
        auto image=load(file,cam);
        bool lit=percentile(image,{},.95)<100 && cv::countNonZero(image>=240)>.003*image.total();
        frames.push_back({file,time,o["requested_exposure_us"].toDouble(),lit});
    }
    std::sort(frames.begin(),frames.end(),[](auto& a,auto& b){return a.time<b.time;});
    struct Match{int first,second; qint64 dt;};
    std::vector<Match> possible;
    for(int i=1;i<int(frames.size());++i){
        int a=i-1,b=i;
        if(frames[a].exposure<frames[b].exposure)std::swap(a,b);
        auto dt=std::abs(frames[a].time.msecsTo(frames[b].time));
        if(!frames[a].lit && dt<=180000 && frames[b].exposure>0 && frames[a].exposure>frames[b].exposure)
            possible.push_back({a,b,dt});
    }
    std::stable_sort(possible.begin(),possible.end(),[](auto a,auto b){return a.dt<b.dt;});
    QSet<int> used;
    for(auto m:possible){
        if(used.contains(m.first)||used.contains(m.second))continue;
        used.insert(m.first);used.insert(m.second);
        out.pairs.push_back({frames[m.first].path,frames[m.second].path,true});
    }
    std::sort(out.pairs.begin(),out.pairs.end(),[](auto& a,auto& b){return a.off<b.off;});
    out.summary=QString("检查 %1 个采集目录，建议配对 %2 组。仅按相邻时间和曝光推测，请复核两图及角色。").arg(scanned).arg(out.pairs.size());
    return out;
}

PlaneResult solve(const std::vector<const Sample*>& chosen,const std::optional<cv::Vec4d>& other){
    std::vector<std::vector<cv::Vec3d>> clouds;
    double rms=0;
    std::vector<const Sample*> distinct;
    for(auto s:chosen){
        demand(s&&s->usable(),"请取消勾选无效组。");
        for(auto prev:distinct){
            double diff=std::remainder(s->angle-prev->angle,180.);
            demand(std::abs(diff)<35,"光条方向差异过大，请检查是否混入另一只激光。");
            demand(s->files.off!=prev->files.off&&s->files.on!=prev->files.on&&
                   !intrinsics::similar(s->board.corners,prev->board.corners),"重复采集，请取消勾选重复组。");
        }
        distinct.push_back(s);
        clouds.push_back(s->stripe.points);
        rms=std::max(rms,s->board.rms);
    }
    auto res=solveSinglePlane(clouds,rms);
    if(other){
        double squares=0;
        for(auto &c:clouds)for(auto p:c){
            double d=other->dot(cv::Vec4d(p[0],p[1],p[2],1));
            squares+=d*d;
        }
        demand(std::sqrt(squares/res.points)>.2,"与另一路已存光平面几乎重合，请核对激光开关或旧标定。");
    }
    return res;
}
}
