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
    auto demo=process({},80,0);
    if(!demo.error.isEmpty())throw std::runtime_error(demo.error.toStdString());
    check(demo.passes==3&&demo.segments==1&&demo.floorFound&&demo.notch.has_value(),"bottom scallop");
    check(!demo.joinBlocked&&demo.raisedStart&&!demo.lowerTop,"common crop must not produce a top");
    check(std::abs(demo.height-5)<.65&&std::abs(demo.width-10)<1.3,"rim dimensions");
    auto down=tracks(demo,true);
    check(down.size()==1&&down.front().front()[2]>100&&cv::norm(down.front().back()-*demo.notch)<.01,"preview ends at rim");
    Result solid;solid.points=sweep(0,45,false);extract(solid);
    check(solid.floorFound&&!solid.notch,"solid base");
    Result partial;partial.points=sweep(35,75);extract(partial);
    check(!partial.notch&&!partial.floorFound,"crop is not a notch");
    Result swapped;swapped.points=sweep(0,45);
    for(auto &p:swapped.points)p=Point(-p[1]+320,p[0]-220,p[2]+87);
    extract(swapped);
    check(swapped.notch&&std::abs((*swapped.notch)[2]-92)<.8,"alternate face and origin");
    Result a;a.points=example();extract(a);check(!a.notch,"middle dropout is not a notch");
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
    QString l,h,m;
    Result layer;
    layer.points=sweep(0,42);save(layer,dir.path(),80,1,l);
    layer.points=sweep(64,106);save(layer,dir.path(),80,1,h);
    layer.points=sweep(32,74);save(layer,dir.path(),80,1,m);
    auto two=combine({l+"/cloud.xyz",h+"/cloud.xyz"},80,1);
    check(two.notch&&two.segments==2&&tracks(two,false).size()==2,"unscanned gap");
    auto three=combine({h+"/cloud.xyz",l+"/cloud.xyz",m+"/cloud.xyz"},80,1);
    check(three.notch&&three.segments==1&&three.count>=32,"overlap out of order");
    check(!three.joinBlocked&&three.raisedStart&&tracks(three,false).size()==1,"three verified layers");
    Result cap;cap.points=sweep(0,60);
    cap.points.erase(std::remove_if(cap.points.begin(),cap.points.end(),[](Point p){
        return p[0]>std::abs(p[1])&&p[2]>45.1;
    }),cap.points.end());
    extract(cap);
    check(cap.raisedStart&&cap.lowerTop&&std::abs((*cap.lowerTop)[2]-45)<.3,"lower top and hole");
    check(tracks(cap,false).back().back()[2]<(*cap.lowerTop)[2],"top must not extend measured path");
    save(cap,dir.path(),80,1,out);
    QFile tips(out+"/vertical_candidates.csv");
    check(tips.open(QIODevice::ReadOnly),"endpoint review export");
    const auto csv=tips.readAll();
    check(csv.contains("hole_top")&&csv.contains("lower_plate_top")&&csv.count("true,")==2,"two review bounds");
    Result interrupted;
    for(auto p:cap.points)if(p[2]<45.2||p[2]>52)interrupted.points.push_back(p);
    extract(interrupted);
    check(!interrupted.lowerTop,"detached upper patch cannot support a top");
    for(auto &p:cap.points)p=Point(-p[1]+100,p[0]+27,p[2]+80);
    extract(cap);
    check(cap.lowerTop&&std::abs((*cap.lowerTop)[2]-125)<.3,"rotated lower top");
    QString touching,shifted;
    layer.points=sweep(42,84,false);save(layer,dir.path(),80,1,touching);
    auto butt=combine({l+"/cloud.xyz",touching+"/cloud.xyz"},80,1);
    check(butt.count>0&&butt.joinBlocked&&tracks(butt,false).empty()&&!butt.raisedStart&&!butt.lowerTop,
          "touching layers lack overlap");
    layer.points=sweep(24,66,false);
    for(auto &p:layer.points)p[0]+=.9;
    save(layer,dir.path(),80,1,shifted);
    auto mismatch=combine({l+"/cloud.xyz",shifted+"/cloud.xyz"},80,1);
    check(mismatch.joinBlocked&&tracks(mismatch,false).empty(),"misaligned layers");
    save(three,dir.path(),80,1,out);
    check(QFile::exists(out+"/bottom_edge.csv")&&QFile::exists(out+"/vertical_preview.csv"),"preview files");
    check(combine({l+"/cloud.xyz",l+"/cloud.xyz"},80,1).points.empty(),"duplicate");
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
    const QRect box(125,20,60,160);
    for(int direction:{0,1}){
        const auto only=stripe(test,80,direction,box);
        check(only.size()==158&&only.front()==cv::Point2d(150,21)&&only.back()==cv::Point2d(150,178),
              "tracking ROI in original sensor coordinates");
    }
    auto transposed=stripe(test.t(),80,2,QRect(20,125,160,60));
    check(transposed.size()==158&&transposed.front()==cv::Point2d(21,150),"horizontal ROI offsets");
    check(stripe(test,80,1,QRect(150,20,60,160)).empty(),"clipped stripe rejected");
    check(stripe(test,80,1,QRect(70,20,60,160)).empty(),"never search outside ROI");
    check(stripe(test,80,JointScan,box)==stripe(test,80,1,box),"joint scan single stripe ROI");
    check(stripe(test,80,JointScan).empty(),"joint scan competing parallel stripes");
    cv::Mat elbow(220,300,CV_8UC1,cv::Scalar(9));
    cv::line(elbow,{70,30},{70,150},cv::Scalar(230),3);
    cv::line(elbow,{70,150},{245,150},cv::Scalar(230),3);
    const QRect elbowBox(40,10,240,180);
    auto both=stripe(elbow,80,JointScan,elbowBox);
    auto rows=stripe(elbow,80,1,elbowBox);
    check(rows.size()>100&&both.size()>270&&std::equal(rows.begin(),rows.end(),both.begin()),
          "joint scan lost a leg or changed row centers");
    for(size_t i=rows.size();i<both.size();++i)
        for(auto p:rows)check(cv::norm(both[i]-p)>=2,"joint scan duplicate");
    cv::Mat diagonal(220,300,CV_8UC1,cv::Scalar(9));
    cv::line(diagonal,{50,20},{200,170},cv::Scalar(230),3);
    check(stripe(diagonal,80,JointScan).size()<=stripe(diagonal,80,1).size()+2,
          "joint scan double-counted diagonal");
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
    auto failed=matches;
    failed.replace("\"ok\"","\"timeout\"");
    put("profile_poses.jsonl",failed);
    auto noPose=process(dir.path(),80,0);
    check(noPose.points.empty()&&noPose.poses.matched==0&&noPose.poses.total==85&&
        noPose.error.contains("timeout")&&noPose.error.contains("72 帧")&&noPose.error.contains("gap")
        &&!noPose.error.contains("阈值"),"failed pose diagnostic");
    put("profile_poses.jsonl",matches);
    auto noLight=process(dir.path(),250,0);
    check(noLight.points.empty()&&noLight.shortProfiles==72&&noLight.error.contains("阈值")&&
        noLight.poses.matched==72&&noLight.poses.total==85,"pose ok, stripe absent");
    auto scan=process(dir.path(),80,0);
    check(process(dir.path(),80,JointScan).points.empty(),"joint scan requires explicit tracking ROI");
    if(!scan.error.isEmpty())throw std::runtime_error(scan.error.toStdString());
    check(scan.used==72&&scan.skipped==13&&scan.segments==2,"frame reconstruction");
    for(auto &s:scan.rows)if(s.segment)
        check(std::hypot(s.point[0],s.point[1])<.25&&(s.point[2]<36||s.point[2]>45),"simulated known V");
    // Rebuild two overlapping user-frame scans from vertical stripes and
    // per-exposure poses. No coordinates from the expected output are imported.
    auto layerImages=[&](QString prefix,int user,int low,bool dual=false){
        QString path=dir.filePath(prefix);
        check(QDir().mkpath(path),"test folder");
        auto config=setup;config["user_index"]=user;
        put(prefix+"/experiment.json",QJsonDocument(QJsonObject{{"camera_serial","mock"},
            {"mode","vertical_tracking_laser"},{"user_output",config}}).toJson());
        QByteArray rows="index,file,frame_id,camera_ticks,camera_tick_hz\n",poses;
        cv::Mat stripeImage(220,300,CV_8UC1,cv::Scalar(8));
        cv::line(stripeImage,{150,10},{150,190},cv::Scalar(225),3);
        if(dual)cv::line(stripeImage,{45,10},{45,190},cv::Scalar(255),3);
        cv::imencode(".bmp",stripeImage,bmp);
        for(int i=1;i<=96;++i){
            const QString name=QString("frame_%1.bmp").arg(i,6,10,QChar('0'));
            put(prefix+"/"+name,QByteArray(reinterpret_cast<const char*>(bmp.data()),int(bmp.size())));
            auto id=QByteArray::number(i);
            rows+=id+","+name.toUtf8()+","+id+","+id+",1000\n";
            eye::Pose m(1,0,0,i<=48?(49-i)*.5:0, 0,0,1,-400+(i>48?(i-48)*.5:0),
                        0,-1,0,low+22, 0,0,0,1);
            poses+=QJsonDocument(QJsonObject{{"index",i},{"frame_id",QString::number(i)},
                {"ticks",QString::number(i)},{"status","ok"},{"user_index",user},
                {"user_from_tool",eye::rows(m)}}).toJson(QJsonDocument::Compact)+'\n';
        }
        put(prefix+"/frames.csv",rows);put(prefix+"/profile_poses.jsonl",poses);
        return path;
    };
    auto first=layerImages("low",1,0),second=layerImages("high",1,35);
    auto joined=combine({second,first},80,1);
    check(joined.frame=="user_1"&&joined.used==192&&joined.segments==1&&joined.count>=24&&!joined.notch,
          "vertical BMPs to overlapped user cloud");
    auto dual=layerImages("dual",1,0,true);
    const TrackingRegion manual{{300,220},{105,5,95,200},"mock"};
    auto cropped=combine({second,dual},80,1,manual);
    check(cropped.points==joined.points && cropped.count==joined.count,"dual laser manual ROI matches single laser XYZ");
    check(joined.regionNotes.first().contains("核对")&&joined.orderReview.isEmpty(),"unverified full image");
    auto joint=combine({second,dual},80,JointScan,manual);
    check(joint.points==cropped.points&&tracks(joint,false)==tracks(cropped,false)
          &&joint.sectionReview.contains("最长连续")&&joint.orderReview.contains("X/Y/Z"),"review changed original cloud");
    joint.points.assign(500,Point(1,2,3));
    bool cloudRejected=false;
    try{extract(joint);}catch(const std::runtime_error &){cloudRejected=true;}
    check(cloudRejected&&joint.sectionReview.contains("不足两个")&&joint.orderReview.isEmpty()
          &&joint.rows.empty()&&!joint.count&&tracks(joint,false).empty(),"failed review leaked coordinates");
    auto wrong=manual;wrong.image.setWidth(301);
    check(combine({dual},80,1,wrong).points.empty(),"reject ROI from resized image");
    wrong=manual;wrong.camera="other";
    check(combine({dual},80,1,wrong).points.empty(),"reject mismatched ROI camera");
    auto metadata=readCameraCalibrationFile(dual+"/experiment.json");
    metadata["mode"]="vertical_tracking_roi";
    put("dual/experiment.json",QJsonDocument(metadata).toJson());
    check(process(dual,80,1).points.empty(),"missing saved ROI cannot default to full frame");
    metadata["roi_image_width"]=300;metadata["roi_image_height"]=220;
    metadata["roi_first_column"]=105;metadata["roi_end_column"]=200;
    metadata["roi_first_row"]=5;metadata["roi_end_row"]=205;
    put("dual/experiment.json",QJsonDocument(metadata).toJson());
    auto replayed=combine({second,dual},80,1);
    check(replayed.points==joined.points&&replayed.used==192&&replayed.regionNotes.size()==2,
          "per-layer saved ROI preserves XYZ and single-laser compatibility");
    metadata["roi_end_column"]=305;
    put("dual/experiment.json",QJsonDocument(metadata).toJson());
    check(process(dual,80,1).points.empty(),"reject saved ROI outside calibrated image");
    check(combine({first,dir.path()},80,1).points.empty(),"base vs user");
    setup["user_index"]=2;
    put("high/experiment.json",QJsonDocument(QJsonObject{{"camera_serial","mock"},
        {"mode","vertical_tracking_laser"},{"user_output",setup}}).toJson());
    check(combine({first,second},80,1).points.empty(),"different user ids");
    check(process(second,80,1).points.empty(),"pose user mismatch");
    put("profile_poses.jsonl",matches.mid(matches.indexOf('\n')+1));
    check(process(dir.path(),80,0).points.empty(),"reject shifted poses");
}
