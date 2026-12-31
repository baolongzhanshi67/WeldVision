#include "groove.h"
#include "vertical_cloud.h"
#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QJsonDocument>
#include <QTemporaryDir>
#include <QTextStream>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <random>
#include <stdexcept>

namespace {
using namespace groove;
void check(bool test,const char *why){
    if(!test)throw std::runtime_error(why);
}
template<class F> void mustReject(F test,const char *why){
    try{test();}catch(const std::exception &){return;}
    throw std::runtime_error(why);
}
void put(const QString &path,const QByteArray &bytes){
    QFile file(path);
    check(file.open(QIODevice::WriteOnly)&&file.write(bytes)==bytes.size(),"groove fixture");
}
// An independent construction in a rotated workpiece frame, without using
// either the demonstration generator or the measuring basis to define truth.
Data fixture(bool vertical,double angle,double gap,double depth,bool lands,int seed){
    Data data;data.demo=true;data.frame="test";data.identity={{"frame",data.frame}};
    auto place=[&](double s,double u,double h){
        return vertical?Point(.6*h+.8*u,.8*h-.6*u,s):Point(.6*s-.8*u,.8*s+.6*u,h);
    };
    std::mt19937 g(seed);
    std::normal_distribution<double> jitter(0,.008);
    double reach=depth*std::tan(angle*CV_PI/360.);
    for(int i=0;i<12;++i){
        double s=800.+2*i;
        auto add=[&](double x,double y){
            data.points.push_back(place(s+jitter(g),-1200+x+jitter(g),2500.+y+jitter(g)));
        };
        for(int sign:{-1,1}){
            for(int k=0;k<=60;++k)add(sign*(gap*.5+reach+4.5*k/60),0.);
            for(int k=0;k<55;++k)add(sign*(gap*.5+reach*k/55.),-depth*(1.-k/55.));
            if(lands)for(int k=1;k<=15;++k)add(sign*gap*.5,-depth-.07*k);
        }
    }
    std::shuffle(data.points.begin(),data.points.end(),g);
    return data;
}
void imageRun(const QString &root,bool vertical){
    // An ideal camera projects a transverse light sheet onto raw BMPs.
    // Synthetic calibration, transforms and timestamps are test fixtures.
    CameraCalibration cam{"synthetic",640,320,cv::Matx33d(10000,0,320,0,10000,220,0,0,1),{},
        cv::Vec4d(0,0,1,-400),HandEye{eye::Pose::eye(),1,"synthetic"}};
    QJsonObject setup{{"frame_clock","timestamp_latch"},{"calibration",calibrationOutputFields(cam)}};
    Settings cfg;cfg.vertical=vertical;cfg.designDepth=std::sqrt(3.)*3;cfg.direction=2;
    auto a=axes(cfg);
    Job job;
    for(int stage=0;stage<2;++stage){
        QDir d(root+"/"+QString("scan%1_%2").arg(int(vertical)).arg(stage));check(d.mkpath("."),"scan directory");
        QJsonObject header{{"mode","vertical_tracking_roi"},{"base_output",setup},{"camera_serial","synthetic"},
            {"roi_image_width",640},{"roi_image_height",320},{"roi_first_column",10},{"roi_end_column",630},
            {"roi_first_row",12},{"roi_end_row",310}};
        put(d.filePath("experiment.json"),QJsonDocument(header).toJson());
        cv::Mat image(320,640,CV_8UC1,cv::Scalar(5));
        for(int sign:{-1,1}){
            std::optional<cv::Point> last;
            for(int j=stage?0:30;j<240;++j){
                double h=std::min(0.,std::sqrt(3.)*(j*.04-4.2));
                if(stage)h=std::max(h,-4.);
                cv::Point p(320+sign*j,cvRound(220+h/.04));
                if(last)cv::line(image,*last,p,cv::Scalar(230),2);
                last=p;
            }
        }
        std::vector<uchar> bmp;cv::imencode(".bmp",image,bmp);
        QByteArray frames="index,file,frame_id,camera_ticks,camera_tick_hz\n",poses;
        for(int i=1;i<=12;++i){
            auto file=QString("frame_%1.bmp").arg(i,6,10,QChar('0'));
            put(d.filePath(file),QByteArray(reinterpret_cast<const char*>(bmp.data()),int(bmp.size())));
            auto id=QByteArray::number(i);frames+=id+","+file.toUtf8()+","+id+","+id+",1000\n";
            auto m=eye::Pose::eye();
            for(int j=0;j<3;++j){
                m(j,0)=a.across[j];m(j,1)=a.normal[j];m(j,2)=a.along[j];
                m(j,3)=a.along[j]*(2*i-400);
            }
            QJsonObject row{{"index",i},{"frame_id",QString::number(i)},{"ticks",QString::number(i)},
                            {"status",i==6?"gap":"ok"},{"base_from_tool",eye::rows(m)}};
            poses+=QJsonDocument(row).toJson(QJsonDocument::Compact)+'\n';
        }
        put(d.filePath("frames.csv"),frames);put(d.filePath("profile_poses.jsonl"),poses);
        if(!stage){
            auto both=cfg;both.direction=vertical::JointScan;
            auto combined=measure(load(d.path(),both),both);
            check(combined->count==11,"combined scan with recorded ROI");
            auto unboxed=header;unboxed["mode"]="vertical_tracking_laser";
            put(d.filePath("experiment.json"),QJsonDocument(unboxed).toJson());
            mustReject([&]{load(d.path(),both);},"combined scan requires recorded ROI");
            put(d.filePath("experiment.json"),QJsonDocument(header).toJson());
        }
        auto s=measure(load(d.path(),cfg),cfg,job,stage,stage);
        if(s->count!=11)throw std::runtime_error(("image V profile: "+s->rows.front().issue).toStdString());
        check(s->segments==2&&!s->position(s->rows[5]),"never bridge a missing pose in a groove");
        auto &r=s->rows.front();
        if(!stage)check(r.nominal&&r.gap&&r.angle&&std::abs(*r.gap-2.4)<.1&&
                         std::abs(*r.angle-60.)<1.,"image groove dimensions");
        else check(r.rise&&std::abs(*r.rise-(cfg.designDepth-4.))<.1,"image surface");
        job.push_back(s);
        poses.replace("\"ticks\":\"8\"","\"ticks\":\"80\"");
        put(d.filePath("profile_poses.jsonl"),poses);
        mustReject([&]{load(d.path(),cfg);},"inconsistent frame timestamps");
    }
}
}
void checkGroove(){
    using namespace groove;
    QTextStream log(stdout);
    int cases=0;
    for(bool vertical:{false,true})for(double gap:{1.,2.4,4.})for(double angle:{45.,60.,80.}){
        Settings cfg;cfg.vertical=vertical;cfg.yaw=std::atan2(.8,.6)*180./CV_PI;
        auto d=fixture(vertical,angle,gap,5.,true,++cases);
        auto s=measure(d,cfg);std::reverse(d.points.begin(),d.points.end());
        auto back=measure(d,cfg);
        check(s->count==12&&s->segments==1&&s->fingerprint==back->fingerprint,"independent V profile coverage");
        for(int i=0;i<12;++i){
            auto &r=s->rows[i];
            double t=800+2*i;
            Point truth=vertical?Point(.6*2495-.8*1200,.8*2495+.6*1200,t):Point(.6*t+.8*1200,.8*t-.6*1200,2495);
            auto x=s->position(r),y=back->position(back->rows[i]);
            check(x&&y&&cv::norm(*x-*y)<1e-8&&cv::norm(*x-truth)<.06&&r.gap&&r.angle&&
                  std::abs(*r.gap-gap)<.05&&std::abs(*r.angle-angle)<.7,"rotated XYZ measurement");
        }
    }
    log<<"Groove: 18 rotated reference scans, 216 sections and permutations passed"<<Qt::endl;
    Settings cfg;cfg.yaw=std::atan2(.8,.6)*180./CV_PI;
    auto cropped=fixture(false,60,2.4,5,false,2);
    auto no=measure(cropped,cfg);
    check(!no->count&&no->rows.front().visible&&!no->rows.front().gap,"unseen lands are not a gap");
    cfg.designDepth=5;
    auto nominal=measure(cropped,cfg);
    check(nominal->count==12&&nominal->rows.front().nominal,"separate nominal estimate");
    cfg.designDepth=7;
    check(!measure(cropped,cfg)->count,"wrong depth");
    check(!measure(fixture(false,60.,2.4,5.,true,8),cfg)->count,"wrong nominal versus observed lands");
    cfg=Settings{};
    auto flat=example(cfg,0);
    for(auto &p:flat.points)p[2]=40.;
    check(!measure(flat,cfg)->count,"flat surface with dark stripe");
    auto corrupt=flat;corrupt.points[0][2]=std::numeric_limits<double>::quiet_NaN();
    mustReject([&]{measure(corrupt,cfg);},"non-finite coordinate");
    auto demo=demonstration(cfg);
    check(demo.size()==4&&demo[0]->count==30&&demo[1]->count==30&&demo[2]->count==29&&demo[3]->count==30,
          "two layers three passes");
    check(!demo[0]->position(demo[0]->rows[11])&&demo[2]->segments==3&&!demo[2]->rows[21].rise&&
          !demo[3]->rows[21].areaChange,"do not cross a skipped observation");
    for(int k:{1,15,28}){
        auto &first=demo[1]->rows[k],&left=demo[2]->rows[k],&right=demo[3]->rows[k];
        check(first.area&&left.area&&right.area&&*first.area>*left.area&&*left.area>*right.area&&
            !first.addedOffset&&left.addedOffset&&right.addedOffset&&*left.addedOffset<-.5&&
            *right.addedOffset>.5,"measured left and right buildup");
    }
    Job base{demo[0]};
    auto stepped=example(cfg,0);
    for(auto &p:stepped.points)if(p[0]>=160)p[1]+=1.4;
    auto split=measure(stepped,cfg);
    check(split->count==30&&split->segments==3&&!split->rows[20].breakBefore.isEmpty()&&
          split->rows[19].segment!=split->rows[20].segment,"mark sustained shift between valid segments");
    mustReject([&]{measure(example(cfg,0),cfg,base,1,1);},"same data twice");
    mustReject([&]{measure(example(cfg,1),cfg,base,1,2);},"skipped pass");
    auto mismatch=example(cfg,1);mismatch.identity["frame"]="other";
    mustReject([&]{measure(mismatch,cfg,base,1,1);},"different coordinate systems");
    auto changed=cfg;changed.vertical=true;
    mustReject([&]{measure(example(cfg,1),changed,base,1,1);},"changed axes");
    auto moved=example(cfg,1);for(auto &p:moved.points)p[1]+=.9;
    check(!measure(moved,cfg,base,1,1)->count,"laterally shifted scan");
    auto hidden=example(cfg,1);for(auto &p:hidden.points)p[2]=40.;
    check(!measure(hidden,cfg,base,1,1)->count,"covered bevel reference");
    QTemporaryDir dir;check(dir.isValid(),"groove test dir");
    QString out=save(demo,dir.path());QFile f(out+"/groove_sections.csv");
    check(f.open(QIODevice::ReadOnly),"groove table");
    auto lines=f.readAll().trimmed().split('\n');
    check(lines.size()==125,"all groove rows exported");
    for(int i=1;i<lines.size();++i){
        auto row=lines[i].split(',');
        check(row.size()==21&&row[0]=="1"&&row[1]=="1"&&((row[7]=="0")==row[14].isEmpty()),"review only CSV fields");
    }
    QFile meta(out+"/groove_review.json");check(meta.open(QIODevice::ReadOnly),"groove metadata");
    auto json=QJsonDocument::fromJson(meta.readAll()).object();
    check(json["review_only"].toBool()&&json["simulated"].toBool()&&!json["motion_control"].toBool()&&
        !json.contains("calibration")&&!json.contains("path"),"review metadata");
    imageRun(dir.path(),false);imageRun(dir.path(),true);
    log<<"Groove checks passed: 48 synthetic BMPs, missing pose, wrong clock, fill changes, rejection and review export"<<Qt::endl;
}
