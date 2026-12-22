#include "vertical_cloud.h"
#include <QTemporaryDir>
#include <QFile>
#include <QJsonDocument>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <stdexcept>
void testVertical(){
    using namespace vertical;
    auto check=[](bool ok,const char *why){if(!ok)throw std::runtime_error(why);};
    auto a=process({},80,0);
    if(a.count<=30||a.segments!=2)throw std::runtime_error(QString("%1 %2 segments %3").arg(a.error).arg(a.count).arg(a.segments).toStdString());
    check(a.count>30&&a.segments==2,"two vertical segments");
    for(auto &s:a.rows)if(s.segment){
        if(std::hypot(s.point[0],s.point[1])>=.25)
            throw std::runtime_error(QString("intersection distance: x %1 y %2 z %3").arg(s.point[0]).arg(s.point[1]).arg(s.point[2]).toStdString());
        check(s.point[2]<56||s.point[2]>73,"gap bridging");
    }
    QTemporaryDir dir;
    QString out;save(a,dir.path(),80,0,out);
    auto b=process(out+"/cloud.xyz",80,0);
    check(b.segments==2&&b.count==a.count,"xyz roundtrip");
    Result flat;
    for(auto p:a.points)if(p[2]<.25||p[1]<.3)flat.points.push_back(p);
    bool rejected=false;
    try{extract(flat);}catch(const std::exception&){rejected=true;}
    check(rejected,"one wall plus floor");
    Result tilted;
    for(int z=0;z<100;++z)for(int i=1;i<100;++i){
        auto rotate=[](Point p){return cv::Matx33d(.96,0,.28,0,1,0,-.28,0,.96)*p+Point(140,-235,550);};
        tilted.points.push_back(rotate(Point(i*.35,0,z)));
        tilted.points.push_back(rotate(Point(0,i*.35,z)));
        tilted.points.emplace_back(140+i*.4,-235+z*.35,535);
    }
    extract(tilted);
    check(tilted.segments==1&&tilted.count>=28&&std::abs(tilted.tilt-16.26)<.5,"tilted continuous seam");
    cv::Mat test(220,300,CV_8UC1,cv::Scalar(9));
    cv::line(test,{150,5},{150,210},cv::Scalar(240),3);
    auto pts=stripe(test,80,0);
    check(pts.size()>195&&std::abs(pts[0].x-150)<.1,"stripe center");
    check(stripe(test.t(),80,0).size()==pts.size(),"horizontal stripe");
    cv::line(test,{50,5},{50,210},cv::Scalar(240),3);
    check(stripe(test,80,1).empty(),"ambiguous stripe");
    CameraCalibration c{"mock",300,220,cv::Matx33d(700,0,150,0,700,100,0,0,1),{},cv::Vec4d(0,0,1,-400),HandEye{}};
    c.eye->toolFromCamera(0,3)=9;
    auto pose=eye::Pose::eye();pose(2,3)=20;
    auto p=project({{150,100}},c,pose);
    check(p.size()==1&&cv::norm(p[0]-Point(9,0,420))<1e-6,"profile transform");

    // Synthetic V profile in a known plane. One failed pose interval must
    // split the observations even though all original bitmaps are present.
    c.eye=HandEye{eye::Pose::eye(),1,"synthetic"};
    c.intrinsic(0,0)=c.intrinsic(1,1)=1600;
    auto put=[&](QString name,const QByteArray &bytes){
        QFile f(dir.filePath(name));
        check(f.open(QIODevice::WriteOnly)&&f.write(bytes)==bytes.size(),"test data");
    };
    QJsonObject setup{{"frame_clock","timestamp_latch"},{"calibration",calibrationOutputFields(c)}};
    put("experiment.json",QJsonDocument(QJsonObject{{"camera_serial","mock"},
        {"mode","vertical_tracking_laser"},{"base_output",setup}}).toJson());
    cv::Mat section(220,300,CV_8UC1,cv::Scalar(8));
    for(int sign:{-1,1})cv::line(section,{150,100},{150+sign*100,200},cv::Scalar(230),2);
    std::vector<uchar> bmp;
    cv::imencode(".bmp",section,bmp);
    QByteArray frames="index,file,frame_id,camera_ticks,camera_tick_hz\n",matches;
    for(int i=1;i<=85;++i){
        const QString name=QString("frame_%1.bmp").arg(i,6,10,QChar('0'));
        put(name,QByteArray(reinterpret_cast<const char*>(bmp.data()),int(bmp.size())));
        auto id=QByteArray::number(i);
        frames+=id+","+name.toUtf8()+","+id+","+id+",1000\n";
        pose(2,3)=i-400;
        QJsonObject row{{"index",i},{"frame_id",QString::number(i)},{"ticks",QString::number(i)},
            {"status",i>=34&&i<47?"gap":"ok"},{"base_from_tool",eye::rows(pose)}};
        matches+=QJsonDocument(row).toJson(QJsonDocument::Compact)+'\n';
    }
    put("frames.csv",frames);put("profile_poses.jsonl",matches);
    auto scan=process(dir.path(),80,0);
    if(!scan.error.isEmpty())throw std::runtime_error(scan.error.toStdString());
    check(scan.used==72&&scan.skipped==13&&scan.segments==2,"frame reconstruction");
    for(auto &s:scan.rows)if(s.segment)
        check(std::hypot(s.point[0],s.point[1])<.25&&(s.point[2]<36||s.point[2]>45),"simulated known V");
    put("profile_poses.jsonl",matches.mid(matches.indexOf('\n')+1));
    check(process(dir.path(),80,0).points.empty(),"reject shifted poses");
}
