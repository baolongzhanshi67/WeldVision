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

// Estimate the board pose at the laser exposure using local checker texture.
// Mask the bright stripe and reject inconsistent shifts rather than subtracting
// images taken with different exposure/gain.
void registerBoard(const cv::Mat &high,const cv::Mat &low,const CameraCalibration &cam,
                   cv::Size grid,double pitch,Sample &s){
    auto &board=s.board;
    const auto &B=board.cameraFromBoard;
    cv::Vec3d rv,t(B(0,3),B(1,3),B(2,3));
    cv::Rodrigues(B.get_minor<3,3>(0,0),rv);
    std::vector<cv::Point3d> model;
    for(int y=0;y<grid.height;++y)for(int x=0;x<grid.width;++x)
        model.emplace_back((x-.5*(grid.width-1))*pitch,(y-.5*(grid.height-1))*pitch,0);
    std::vector<cv::Point2d> uv;
    cv::projectPoints(model,rv,t,cam.intrinsic,cam.distortion,uv);
    const double step=cv::norm(uv[1]-uv[0]);
    const int radius=std::clamp(cvRound(.37*step),6,21);
    const int margin=std::clamp(cvRound(.22*step),3,12),box=radius+margin;
    auto smooth=[](cv::Mat patch){
        cv::Mat v;patch.convertTo(v,CV_32F);cv::GaussianBlur(v,v,{5,5},1.1);return v;
    };
    std::vector<double> dx,dy;
    std::vector<int> found;
    auto sub=[](double a,double b,double c){
        const double den=a-2*b+c;
        return den< -1.e-8?(a-c)/(2*den):0.;
    };
    for(int i=0;i<int(uv.size());++i){
        const int x=cvRound(uv[i].x),y=cvRound(uv[i].y);
        if(x<box||y<box||x+box>=high.cols||y+box>=high.rows)continue;
        const auto patch=low(cv::Rect(x-box,y-box,2*box+1,2*box+1));
        double peak;cv::minMaxLoc(patch,nullptr,&peak);
        if(peak>55)continue;
        cv::Mat corr;cv::Point loc;
        cv::matchTemplate(smooth(patch),smooth(high(cv::Rect(x-radius,y-radius,2*radius+1,2*radius+1))),
                          corr,cv::TM_CCOEFF_NORMED);
        cv::minMaxLoc(corr,nullptr,&peak,nullptr,&loc);
        int u=loc.x,v=loc.y;
        if(peak<.75||u<=0||v<=0||u>=2*margin||v>=2*margin)continue;
        dx.push_back(u-margin+sub(corr.at<float>(v,u-1),peak,corr.at<float>(v,u+1)));
        dy.push_back(v-margin+sub(corr.at<float>(v-1,u),peak,corr.at<float>(v+1,u)));
        found.push_back(i);
    }
    if(found.size()<10){checkMotion(low,s);return;}
    const double mx=CalibrationReview::median(dx),my=CalibrationReview::median(dy);
    std::vector<cv::Point2d> image;
    std::vector<cv::Point3d> object;
    for(int j=0;j<int(found.size());++j){
        if(std::hypot(dx[j]-mx,dy[j]-my)>1.6)continue;
        image.push_back(uv[found[j]]+cv::Point2d(dx[j],dy[j]));
        object.push_back(model[found[j]]);
    }
    s.shiftPx=std::hypot(mx,my);
    demand(image.size()>=10&&image.size()*3>=found.size()*2,"明暗图错位不一致，无法可靠配对。");
    if(image.size()*3<uv.size()){
        checkMotion(low,s);return;
    }
    demand(cv::solvePnP(object,image,cam.intrinsic,cam.distortion,rv,t)&&t[2]>0,"开光图棋盘姿态无效。");
    std::vector<cv::Point2d> predicted;
    cv::projectPoints(object,rv,t,cam.intrinsic,cam.distortion,predicted);
    demand(cv::norm(predicted,image)/std::sqrt(double(image.size()))<1.5,"开光图匹配不一致。");
    cv::Matx33d R;cv::Rodrigues(rv,R);
    const cv::Vec3d n(R(0,2),R(1,2),R(2,2));
    demand(n.dot(board.normal)>.99&&std::abs(t[2]-board.centerZ)<std::max(5.,.01*board.centerZ),
           "两图棋盘姿态差异过大，不能确认同一组。");
    s.registeredCorners=int(image.size());
    if(s.shiftPx>=1.)s.warnings<<QString("已用 %1 个角点校正错位 %2 px").arg(image.size()).arg(s.shiftPx,0,'f',2);
    const double offset=n.dot(t);
    for(auto &p:s.stripe.points){
        const double scale=offset/n.dot(p);
        demand(std::isfinite(scale)&&scale>0,"校正后光条深度无效。");
        p*=scale;
    }
    s.span=cv::norm(s.stripe.points.back()-s.stripe.points.front());
    // Keep original corners for duplicate detection and preview of the unlit image.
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
        if(s.board.rms>1.5)s.warnings<<"棋盘误差超过 1.5 px，仅供试算";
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
        registerBoard(high,low,cam,grid,pitch,s);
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
            demand(o["format"]=="WeldVision/split-1","请选择对应激光的独立光平面采集目录，包含同组关光图和开光图。");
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

PlaneResult solveReviewed(const std::vector<const Sample*>& samples,
                          const std::optional<cv::Vec4d>& other,CalibrationReview &review){
    review={};
    std::vector<std::vector<cv::Vec3d>> clouds;
    for(int i=0;i<int(samples.size());++i){
        auto s=samples[i];
        if(!s||!s->usable()){review.skipped[i]="无有效配对光条";continue;}
        bool duplicate=false;
        for(int j:review.kept){
            auto q=samples[j];
            if(q->files.off==s->files.off||q->files.on==s->files.on||
               intrinsics::similar(q->board.corners,s->board.corners)){duplicate=true;break;}
        }
        if(duplicate){review.skipped[i]="重复图片或棋盘姿态";continue;}
        review.kept.push_back(i);clouds.push_back(s->stripe.points);
    }
    // A clearly isolated stripe direction should not invalidate a coherent
    // majority. If two plausible groups remain, do not guess their identities.
    const auto agrees=[&](int i,int j){
        return std::abs(std::remainder(samples[i]->angle-samples[j]->angle,180.))<35.;
    };
    std::vector<int> isolated;
    for(int i=0;i<int(review.kept.size());++i){
        int matches=0;
        for(int j:review.kept)if(agrees(review.kept[i],j))++matches;
        if(matches==1)isolated.push_back(i);
    }
    if(isolated.size()*2<review.kept.size()){
        for(auto it=isolated.rbegin();it!=isolated.rend();++it){
            review.drop(*it,"光条方向与其余组明显不同");
            clouds.erase(clouds.begin()+*it);
        }
    }
    for(int i:review.kept)for(int j:review.kept)if(j<i&&!agrees(i,j))
        throw std::runtime_error("勾选组中存在不同方向的光条，无法区分激光，请核对开关身份。");
    // Prefer a coherent set of at least four views. Keep recovered exposures
    // when they agree with the other poses or provide indispensable coverage.
    while(clouds.size()>4){
        QStringList ignored;
        const auto fit=trialPlane(clouds,0,ignored);
        std::vector<double> residual;
        for(const auto &cloud:clouds){
            double sum=0;
            for(auto p:cloud)sum+=std::pow(fit.plane.dot(cv::Vec4d(p[0],p[1],p[2],1)),2);
            residual.push_back(std::sqrt(sum/cloud.size()));
        }
        const auto median=CalibrationReview::median(residual);
        int worst=-1;
        QString reason;
        const auto quality=[](const PlaneResult &r){
            const double maxDepth=*std::max_element(r.depthRms.begin(),r.depthRms.end());
            return r.rms+r.heldOutMax+.1*std::max(0.,maxDepth);
        };
        double best=quality(fit);
        const auto missing=std::count(fit.depthRms.begin(),fit.depthRms.end(),-1.);
        for(int i=0;i<int(clouds.size());++i){
            const auto &s=*samples[review.kept[i]];
            const bool offset=residual[i]>std::max(.15,1.9*median);
            if(!offset&&s.shiftPx<=4.&&s.board.rms<=1.5)continue;
            auto subset=clouds;subset.erase(subset.begin()+i);
            try{
                QStringList check;
                const auto candidate=trialPlane(subset,0,check);
                if(candidate.rms>fit.rms*1.05||candidate.heldOutMax>std::max(1.,fit.heldOutMax))continue;
                if(std::count(candidate.depthRms.begin(),candidate.depthRms.end(),-1.)>missing)continue;
                // Large motion alone is not a failure after registration.
                // Compare both point-to-plane and independent depth errors.
                const double score=quality(candidate);
                if(score<best){
                    best=score;worst=i;
                    reason=offset?"光条偏离其余组":s.shiftPx>4.?"明暗图位移较大，剔除后复核改善":"棋盘误差偏大";
                }
            }catch(const std::exception&){continue;}
        }
        if(worst<0)break;
        review.drop(worst,reason);clouds.erase(clouds.begin()+worst);
    }
    double reproj=0;
    for(int i:review.kept){
        auto s=samples[i];reproj=std::max(reproj,s->board.rms);
    }
    auto r=trialPlane(clouds,reproj,review.warnings);
    if(other){
        double sum=0;
        for(const auto &cloud:clouds)for(auto p:cloud)
            sum+=std::pow(other->dot(cv::Vec4d(p[0],p[1],p[2],1)),2);
        if(std::sqrt(sum/r.points)<=.2)review.warnings<<"与另一路已存平面近乎重合。请先核对开关和旧参数。";
    }
    return r;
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
