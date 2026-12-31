#include "replay_data.h"
#include "replay_trace.h"
#include "plane_fit.h"
#include "split_plane.h"
#include "intrinsic_fit.h"
#include "hand_eye.h"
#include "calibration_parts.h"
#include "base_sync.h"
#include "seam_end.h"
#include "welding_path.h"
#include "trajectory_link.h"
#include <QNetworkProxy>
#include <QJsonDocument>
#include <QTcpServer>
#include <QElapsedTimer>
#include <QThread>
#include <opencv2/calib3d.hpp>
#include "laser_regions.h"
#include "tracking_report.h"
#include <QTemporaryDir>
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>
#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QTextStream>
#include <QTemporaryFile>
#include <array>
#include <cmath>
#include <cstdlib>
#include <stdexcept>

static void require(bool ok, const char *what)
{
    if (!ok) {
        QTextStream(stderr) << what << Qt::endl;
        std::exit(1);
    }
}

static void testCalibrationParts()
{
    using P=CalibrationParts;
    CameraCalibration cam{};
    cam.serial="sample";cam.width=640;cam.height=480;
    cam.intrinsic={700,0,320,0,700,240,0,0,1};
    cam.eye=HandEye{cv::Matx44d::eye(),2,"simulation"};
    auto all=calibrationOutputFields(cam);
    all["start_laser_plane"]=QJsonArray{1,0,0,-50};
    all["tracking_laser_plane"]=QJsonArray{0,1,0,60};
    auto original=P{}.merged(all,P::All);
    auto saved=original.fields();
    for(auto p:{P::Intrinsics,P::Start,P::Tracking,P::Eye}){
        auto one=original.fields(p);
        auto only=P{}.merged(one,p);
        require(only.has(p) && only.fields()==one,"individual export round trip");
        for(auto other:{P::Intrinsics,P::Start,P::Tracking,P::Eye})
            require((other==p)==only.has(other),"single part leaked another item");
        auto same=original.merged(one,P::All);
        require(same.fields()==saved && !same.review(p),"partial full import erased data");
    }
    P pending;
    for(auto p:{P::Eye,P::Tracking,P::Start})
        pending=P{}.merged(pending.merged(original.fields(p),p).fields(),P::All);
    require(!pending.camera && pending.merged(original.fields(P::Intrinsics),P::Intrinsics).fields()==saved,
            "importing in reverse order");
    cam.intrinsic(0,0)=725;
    cam.eye->tool=4;
    auto changed=calibrationOutputFields(cam);
    changed["start_laser_plane"]=QJsonArray{0,0,1,-40};
    changed["tracking_laser_plane"]=QJsonArray{0,0,1,55};
    for(auto p:{P::Intrinsics,P::Start,P::Tracking,P::Eye}){
        auto next=original.merged(changed,p);
        for(auto other:{P::Intrinsics,P::Start,P::Tracking,P::Eye})
            require((next.fields(other)!=original.fields(other))==(other==p),"single import touched other parts");
        require(next.review(p==P::Intrinsics?P::Eye:p),"different intrinsics not flagged");
        require(P{}.merged(next.fields(),P::All).fields()==next.fields(),"restore lost source information");
    }
    QJsonObject legacy{{"laser_plane",QJsonArray{0,0,1,-60}}};
    auto single=original.merged(legacy,P::Tracking);
    require(single.review(P::Tracking) && (*single.planes[1])[3]==-60 && single.camera->eye->tool==2,
            "legacy role assignment");
    single.solved(P::Tracking);
    require(!single.review(P::Tracking),"recomputed part still flagged");
    auto reject=[&](QJsonObject data,P::Part p){
        try{original.merged(data,p);}catch(const std::exception&){return;}
        require(false,"mismatched or invalid part accepted");
    };
    reject(original.fields(P::Start),P::Tracking);
    reject(legacy,P::All);
    auto invalid=all;invalid["camera_serial"]="other";reject(invalid,P::Start);
    invalid=all;invalid["image_width"]=800;reject(invalid,P::Eye);
    invalid=all;invalid["tracking_laser_plane"]=QJsonArray{0,0,0,0};reject(invalid,P::All);
    invalid=all;invalid["hand_eye"]=QJsonObject{};reject(invalid,P::All);
    require(original.fields()==saved,"failed import changed data");
}

static void testTrajectoryLink()
{
    using wire::Link;
    auto wait=[](auto fn){
        QElapsedTimer t;t.start();
        while(!fn()&&t.elapsed()<3500){QCoreApplication::processEvents();QThread::msleep(1);}
        require(fn(),"wire wait");
    };
    QTemporaryDir files;
    QTcpServer server;
    server.setProxy(QNetworkProxy::NoProxy);
    require(files.isValid()&&server.listen(QHostAddress::LocalHost,0),"wire test port");
    Link link;
    QString old;
    for(QString fault:{"good","seq","reject","session","disconnect","timeout","overload","badPoint","badEnd","manual","start","oversize","duplicate"}){
        const auto path=files.filePath(fault);
        require(QDir().mkpath(path),"wire dir");
        link.open(QHostAddress::LocalHost,server.serverPort(),"A",false);
        require(!link.session().isEmpty()&&link.session()!=old,"new session ID");
        old=link.session();
        wait([&]{return server.hasPendingConnections();});
        std::unique_ptr<QTcpSocket> peer(server.nextPendingConnection());
        int seq=0;
        auto read=[&](QString kind){
            wait([&]{return peer->canReadLine();});
            auto item=QJsonDocument::fromJson(peer->readLine()).object();
            require(item["seq"].toInt(-1)==seq&&item["type"]==kind&&item["session"]==old,"type, session and seq");
            return item;
        };
        auto ack=[&](QString how={}){
            QByteArray data=QJsonDocument(QJsonObject{{"type","ack"},{"protocol","WV1"},{"session",how=="session"?QString("old"):old},
                {"seq",how=="seq"?seq+1:seq},{"ok",how!="reject"}}).toJson(QJsonDocument::Compact)+'\n';
            ++seq;
            if(how=="duplicate")data+=data;
            if(how=="oversize")data=QByteArray(4097,'a');
            if(how=="split"){
                peer->write(data.left(9));peer->flush();
                QCoreApplication::processEvents();
                require(link.confirmed()==0,"fragment not ack");
                data.remove(0,9);
            }
            peer->write(data);peer->flush();
        };
        read("hello");ack();wait([&]{return link.state()==Link::Ready;});
        link.begin(path,fault=="start",2,"test");
        read("begin");
        if(fault=="overload"){
            for(int k=1;k<=38;++k)link.point(k,k,100*k,1,2,3);
            require(link.state()==Link::Failed&&!link.queued(),"bounded backlog");
            continue;
        }
        ack();wait([&]{return link.queued()==0;});
        link.point(5,500,5000,1.25,-2.,3.);
        if(fault=="badPoint"){
            link.point(4,501,6000,3,4,5);require(link.state()==Link::Failed,"out of order point");continue;
        }
        if(fault=="manual"||fault=="start")link.finish(fault);
        else{
            link.point(7,502,7000,4.,5.,6.);
            link.finish({},{{"event","auto_end"},{"confirmed",true},{"index",fault=="badEnd"?6:7},
                            {"target_ns",7000},{"confirmation_index",12}});
        }
        if(fault=="badEnd"){require(link.state()==Link::Failed,"mismatched endpoint");continue;}
        auto m=read(fault=="start"?"start":"point");
        require(m["order"]==1&&m["x_mm"]==1.25&&m["target_ns"]=="5000"&&!peer->bytesAvailable(),"no point before ACK");
        if(fault=="good"){
            ack("split");
            auto b=read("point");
            require(b["gap"].toBool()&&b["order"]==2&&!peer->bytesAvailable(),"loss marked and no early end");
            ack();
            auto e=read("end");
            require(e["index"]==7&&e["order"]==2&&e["confirmation_index"]==12&&link.confirmed()==2,"end reference");
            ack();
        }else if(fault=="manual"||fault=="start"){
            ack();require(read("finish")["reason"]==fault,"no false end");ack();
        }else if(fault=="disconnect")peer->abort();
        else if(fault!="timeout")ack(fault);
        wait([&]{return !link.busy();});
        const bool ok=fault=="good"||fault=="manual"||fault=="start";
        require(link.state()==(ok?Link::Complete:Link::Failed)&&!link.queued(),"wire completion");
        QFile log(path+"/transmission.jsonl");require(log.open(QIODevice::ReadOnly),"wire log");
        auto bytes=log.readAll();
        if(!ok)require(link.confirmed()==0&&bytes.contains("failed")&&!bytes.contains("\"type\":\"end\""),"no stale output");
    }
    QTextStream(stdout)<<"TCP: ordered XYZ, fragmented ACK, auto end, manual, start, stale ACK, refusal, disconnect, timeouts and limits OK"<<Qt::endl;
}


static void testWeldingPath()
{
    QJsonObject a{{"seam_id",8},{"start_point",QJsonArray{1.123456789,2,3}},{"end_point",QJsonArray{100,2,3}},
                  {"direction",QJsonArray{1,0,0}},{"weld_position",QJsonArray{0}},{"angle_deg",QJsonArray{-354.6}},
                  {"start_angle",QJsonArray{0}},{"end_angle",QJsonArray{1}}};
    auto b=a;b["seam_id"]=3;b["weld_position"]=QJsonArray{2};
    auto bytes=[](QJsonArray paths){return QJsonDocument(QJsonObject{{"path",paths}}).toJson();};
    QJsonArray rows;
    const QJsonArray expected{a,b};
    require(welding::parsePath("\xef\xbb\xbf"+bytes(expected),rows).isEmpty()&&rows==expected,"path order and precision");
    for(const auto &data:{QByteArray("{"),bytes({}),bytes({a,a}),bytes({a,0})})
        require(!welding::parsePath(data,rows).isEmpty()&&rows==expected,"bad path must not replace list");
    const QJsonObject bad{{"seam_id",2.5},{"start_point",QJsonArray{1,2}},{"end_point",QJsonArray{1,2,-100001}},
        {"direction",QJsonArray{0,0,0}},{"weld_position",QJsonArray{3}},{"angle_deg",QJsonArray{"0"}},
        {"start_angle",QJsonArray{0,1}},{"end_angle",QJsonArray{.3}}};
    for(auto it=bad.begin();it!=bad.end();++it){
        auto invalid=b;invalid[it.key()]=it.value();
        require(welding::parsePath(bytes({a,invalid}),rows).contains(it.key())&&rows==expected,"path field validation");
    }
}

static void testSeamEnd()
{
    using namespace alignment;
    const seam::EndConfig config{{0,3,4},{10,3,4},2};
    require(config.valid()&&!seam::EndConfig{}.valid()&&
            !seam::EndConfig{{0,0,0},{1,0,0},2}.valid(),"end configuration");
    auto frame=[](int i,bool probe,double x,double y=3.) {
        Output s;
        s.input.index=i;s.input.deviceId=i+500;
        s.input.time.target=i*100*ms;s.input.time.host=i*100*ms+20*ms;
        s.input.probe=probe;s.input.event=probe?"end_probe":"track_stable";
        s.pose=eye::Pose::eye();(*s.pose)(0,3)=x;
        if(!probe)s.base=cv::Vec3d(x,y,4);
        s.status="ok";return s;
    };
    auto run=[&](QString fault){
        seam::EndDetector d(config);
        for(int i=1;i<=10;++i){
            const bool probe=i>5;
            double x=4+i;
            if(fault=="backward")x=14-i;
            if(fault=="stationary")x=9;
            if(fault=="stopped"&&probe)x=9;
            if(fault=="far")x-=5;
            auto s=frame(i,probe,x,fault=="lateral"?12.:3.);
            if(i==7){
                if(fault=="gap")s.input.deviceId+=3;
                if(fault=="clock")s.input.time.target+=400*ms;
                if(fault=="loss"){s.pose.reset();s.status="disconnected";}
                if(fault=="delay"){s.pose.reset();s.status="late_pose";}
                if(fault=="hold"||fault=="return"){
                    require(!d.observe(i,false,false),"reject uncertain stripe or new candidate");
                    continue;
                }
            }
            if(i==5&&fault=="unmatched"){s.base.reset();s.status="timeout";}
            const bool submit=d.observe(i,!probe,probe);
            if((submit||!probe)&&d.matched(s))require(i==10&&fault.isEmpty(),"false or early end");
        }
        return d;
    };
    for(const auto reason:{"backward","stationary","stopped","far","lateral","gap","clock","loss","delay","hold","unmatched"})
        require(!run(reason).confirmed(),reason);
    auto d=run("");
    require(d.confirmed()&&d.record()["index"]==5&&d.record()["confirmation_index"]==10&&
        d.record()["x_mm"]==9&&d.record()["distance_mm"]==1,"use last measured point");
    require(!d.matched(frame(11,true,15)),"end only once");
    QTemporaryDir temp;
    require(d.save(temp.path())&&seam::recordedEnd(temp.path()).contains("第 5 帧末点"),"saved seam end");
    auto global=config;global.userIndex=17;
    for(int mismatch:{0,4,9}){
        seam::EndDetector user(global);
        for(int i=1;i<=10;++i){
            auto o=frame(i,i>5,i+4);
            if(i!=mismatch){o.userIndex=17;o.user=o.base;o.base.reset();}
            user.observe(i,i<=5,i>5);
            user.matched(o);
        }
        require(user.confirmed()==(mismatch==0)&&user.record()["user_index"]==17&&
                user.record()["coordinate_frame"]=="user","end requires matching reference even for probes");
    }
    seam::EndDetector late(config);
    for(int i=1;i<=10;++i)late.observe(i,i<=5,i>5);
    late.observe(11,false,false);
    for(int i=1;i<=10;++i)require(!late.matched(frame(i,i>5,i+4)),"recovered before pose");
    for(int i=12;i<=21;++i){
        const bool probe=i>=17;
        late.observe(i,!probe,probe);
        require(late.matched(frame(i,probe,i-7))==(i==21),"recover after short loss");
    }
    QTextStream(stdout)<<"End: range, direction, movement, pose, image gaps, recovery, single event OK"<<Qt::endl;
}

static void testBaseSync()
{
    using namespace alignment;
    Clock clock;
    constexpr auto hz=125000000ULL;
    constexpr qint64 t=100000*ms;
    require(clock.sample({1000000,t-ms,t+ms},hz),"timestamp latch");
    auto stamp=clock.frame(13500000,hz,t+141*ms,Source::CameraClock,5*ms);
    require(stamp.error.isEmpty()&&stamp.target==t+95*ms,"camera time ignores transport jitter");
    require(!clock.frame(1000,hz,t+145*ms,Source::CameraClock,0).error.isEmpty(),"clock reset");
    Clock unknown;
    require(unknown.frame(10,0,t,Source::CameraClock,0).error=="no_clock","missing clock fallback");
    require(unknown.frame(10,0,t,Source::Arrival,42*ms).target==t-42*ms,"explicit host advance");
    auto pose=[](double degrees,double x){
        eye::Pose p=eye::Pose::eye();
        const double a=degrees*CV_PI/180.;
        p(0,0)=p(1,1)=std::cos(a);p(0,1)=-std::sin(a);p(1,0)=std::sin(a);p(0,3)=x;
        return p;
    };
    HandEye hand{pose(0,2),7,"sim"};
    auto sample=[&](int seq,int time,double angle,int bits=16){
        const auto at=t+time*ms;
        return QJsonObject{{"tool",7},{"controller","sim"},{"matrix_begin_ns",at-ms},{"matrix_end_ns",at+ms},
            {"seq",seq},{"bits",bits},{"base_from_tool",eye::rows(pose(angle,time*.1))}};
    };
    auto observation=[&](int i,int time){
        Observation o;
        o.index=i;o.deviceId=100+i;o.event="track_stable";
        o.time.host=t+(time+42)*ms;o.time.target=t+time*ms;o.camera={3,0,400};return o;
    };
    std::vector<Output> events;
    auto receiver=[&](const Output &r){events.push_back(r);};
    auto first=sample(1,0,179),second=sample(2,200,-179);
    {
        // A whole scan missed by the image detector must still support offline refitting.
        QTemporaryDir tmp;
        require(tmp.isValid(),"pose-only directory");
        Clock frameClock;
        require(frameClock.sample({1000000,t-ms,t+ms},hz),"pose-only camera anchor");
        QJsonArray rows;
        {
            Session pair(hand,1);
            pair.enableComparison(1);
            pair.open(tmp.path());
            auto ingest=[&](int seq,int at){
                auto raw=sample(seq,at,0);
                raw["base_sample"]=sample(seq,at,0);
                raw.remove("base_from_tool");
                raw["active_tool"]=7;raw["matrix_user"]=1;
                raw["user_from_tool"]=eye::rows(pose(0,1000+at*.1));
                pair.ingest(raw,t+(at+2)*ms);
            };
            ingest(1,0);
            int seen=0;
            for(int i=1;i<=50;++i){
                const int at=i*100-50;
                const auto ts=frameClock.frame(1000000+at*(hz/1000),hz,t+(at+42)*ms,Source::CameraClock,0);
                pair.submitFramePose(ts,i,100+i);
                rows.append(QJsonObject{{"pair",i},{"device_id",100+i}});
                if(i%2==0){
                    ingest(i/2+1,i*100);
                    pair.poll(t+(i*100+2)*ms,[&](const Output &o){
                        require(o.input.probe&&o.pose&&!o.point()&&o.status=="ok","pose without a seam point");
                        ++seen;
                    });
                }
            }
            require(seen==50&&!pair.pending()&&pair.ioError.isEmpty(),"all missing frames paired");
            for(const Session *s:{static_cast<const Session*>(&pair),pair.companion()})
                require(!s->accepted&&!s->skipped&&!s->previews,"pose-only rows not counted as points");
        }
        for(auto name:{"time_match.csv","time_match_base.csv","coordinates.csv","base_points.csv","user_points.csv"}){
            QFile file(tmp.filePath(name));
            require(file.open(QIODevice::ReadOnly),"pose-only log");
            const auto lines=file.readAll().trimmed().split('\n');
            if(QString(name).startsWith("time_match")){
                require(lines.size()==51,"one match per frame");
                for(int i=1;i<lines.size();++i){
                    const auto cells=lines[i].split(',');
                    require(cells.size()==27&&cells[0].toInt()==i&&cells[1].toInt()==100+i&&
                            cells[2]=="frame_pose"&&cells[3]=="ok"&&cells[7]=="1000000"&&
                            cells[10].toLongLong()==t+(i*100-50)*ms,"frame identity and target time");
                    for(int k=21;k<27;++k)require(cells[k].isEmpty(),"no fabricated XYZ");
                }
            }else require(lines.size()==1,"no pose-only rows in point exports");
        }
        CameraCalibration cam{};
        cam.serial="sample";cam.width=640;cam.height=480;cam.eye=hand;
        cam.intrinsic={700,0,320,0,700,240,0,0,1};cam.plane=cv::Vec4d{0,0,1,-400};
        QJsonObject output{{"calibration",calibrationOutputFields(cam)},{"frame_clock","timestamp_latch"}};
        QJsonObject cfg{{"camera_serial",cam.serial},{"mode","find_start"},{"comparison_user",1},
                        {"base_output",output},{"user_output",output}};
        ReplayCoordinates replay;
        replay.load(tmp.path(),cfg,rows,{});
        for(int i=0;i<rows.size();++i){
            auto row=rows[i].toObject();
            require(!replay.at(row,0).camera,"original remains empty");
            row["u"]=320.;row["v"]=240.;
            auto p=replay.at(row,1);
            const double x=2+(i*100+50)*.1;
            require(p.camera&&p.base&&p.user&&std::abs(p.base->x-x)<1e-5&&
                    std::abs(p.user->x-x-1000)<1e-5,"refit uses exposure time, not host arrival");
        }
        Session mixed(hand);
        mixed.ingest(first,t+ms);mixed.ingest(second,t+202*ms);
        auto start=observation(1,50);start.event="start";
        mixed.submitFramePose(observation(2,100).time,2,102);
        mixed.submit(start);
        FrameStamp bad;bad.error="no_clock";
        mixed.submitFramePose(bad,3,103);
        mixed.submitFramePose(observation(4,250).time,4,104);
        std::vector<Output> log;
        auto capture=[&](const Output &o){log.push_back(o);};
        mixed.poll(t+300*ms,capture);
        require(log.size()==3&&log[1].base&&log[2].status=="no_clock"&&mixed.pending(),"start back-reference and no clock");
        mixed.poll(t+1100*ms,capture);
        require(log.size()==4&&log.back().status=="timeout"&&!log.back().pose&&mixed.accepted==1&&!mixed.skipped,
                "missing final pose must not be extrapolated");
        QTextStream(stdout)<<"Pose-only: 50/50 dual-frame matches, zero seam exports, 50/50 refits, start/clock/timeout OK"<<Qt::endl;
    }
    {
        QTemporaryDir tmp;
        require(tmp.isValid(),"pose replay temp");
        CameraCalibration cam{};
        cam.serial="sample";cam.width=640;cam.height=480;cam.eye=hand;
        cam.intrinsic={700,0,320,0,700,240,0,0,1};
        QJsonObject cfg{{"camera_serial",cam.serial},{"comparison_user",1},
            {"base_output",QJsonObject{{"calibration",calibrationOutputFields(cam)}}}};
        QJsonArray rows;
        QFile frames(tmp.filePath("frames.csv"));
        require(frames.open(QIODevice::WriteOnly),"pose replay frames");
        frames.write("index,frame_id,host_tick_hz,host_receive_ticks\n");
        int i=0;
        for(int offset:{-5,0,100,200,210}){
            ++i;
            rows.append(QJsonObject{{"pair",i},{"device_id",i},{"x_mm",3},{"y_mm",0},{"z_mm",400}});
            frames.write(QString("%1,%1,1000000000,%2\n").arg(i).arg(t+offset*ms).toUtf8());
        }
        frames.close();
        QFile poses(tmp.filePath("robot_sync.jsonl"));
        require(poses.open(QIODevice::WriteOnly),"pose replay samples");
        for(auto raw:{first,second}){
            raw["midpoint_ns"]=raw["matrix_begin_ns"].toInteger()+ms;
            raw["match_status"]="ok";
            poses.write(QJsonDocument(raw).toJson(QJsonDocument::Compact)+"\n");
        }
        poses.close();
        ReplayCoordinates replay;replay.load(tmp.path(),cfg,rows,{});
        auto at=[&](int index){return replay.at(rows[index].toObject(),0);};
        require(!at(0).base&&at(0).info.contains("缺前一条位姿")&&at(0).info.contains("5.00 ms"),"before first pose");
        for(int j:{1,2,3})require(at(j).base&&!at(j).user&&at(j).info.contains("用户系 1 无位姿记录"),"inclusive endpoints and absent user poses");
        require(!at(4).base&&at(4).info.contains("缺后一条位姿")&&at(4).info.contains("10.00 ms"),"after last pose");
        // The viewer and the corner replay must not use different poses for
        // a recovered laser point with no original time_match entry.
        auto base=cfg["base_output"].toObject();
        base["frame_clock"]="timestamp_latch";
        cfg["base_output"]=base;
        replay.load(tmp.path(),cfg,rows,{});
        require(at(2).camera&&!at(2).base&&at(2).info.contains("未配对"),"no latch cannot use arrival");
        require(frames.open(QIODevice::WriteOnly),"rewrite manifest");
        frames.write("index,frame_id,host_tick_hz,host_receive_ticks,camera_ticks,camera_tick_hz,file,host_elapsed_ms\n");
        for(int j=0;j<5;++j){
            int id=j==0?65535:j<=1?1:j+1;
            auto row=rows[j].toObject();row["device_id"]=id;rows[j]=row;
            frames.write(QString("%1,%2,1000000000,%3,%4,1000000,image.bmp,%5\n")
                .arg(j+1).arg(id).arg(t+(42+50*j)*ms).arg(1000000+j*50000).arg(42+50*j).toUtf8());
        }
        frames.close();
        QFile match(tmp.filePath("time_match.csv"));
        require(match.open(QIODevice::WriteOnly),"latch log");
        match.write("index,frame_id,status,target_ns,anchor_tick,anchor_begin_ns,anchor_end_ns\n");
        match.write(QString("1,65535,ok,%1,1000000,%2,%3\n4,4,ok,%4,1000000,%2,%3\n")
            .arg(t).arg(t-ms).arg(t+ms).arg(t+150*ms).toUtf8());
        match.close();
        replay.load(tmp.path(),cfg,rows,{});
        require(at(1).base&&at(1).info.contains("相机时钟补算")&&std::abs(at(1).base->x)<.01,
            "viewer exposure time after frame wrap");
        require(!at(2).base&&at(2).camera&&at(2).info.contains("未配对"),"no crossing id gap");
        require(at(4).base&&std::abs(at(4).base->x-15)<.01,"new verified latch resumes viewer");
        QFile conflict(tmp.filePath("time_match_base.csv"));
        require(conflict.open(QIODevice::WriteOnly),"conflict log");
        conflict.write(QString("index,frame_id,status,target_ns\n1,65535,ok,%1\n4,4,clock_order,\n").arg(t+ms).toUtf8());
        conflict.close();
        replay.load(tmp.path(),cfg,rows,{});
        require(!at(0).base&&!at(1).base&&!at(3).base&&!at(4).base&&
            at(0).info.contains("冲突")&&at(3).info.contains("异常"),"invalid target never seeds viewer");
    }
    Session s(hand);
    QTemporaryDir dir;
    require(dir.isValid(),"sync temp");s.open(dir.path());
    s.ingest(first,t+ms);s.submit(observation(1,100));s.submit(observation(2,150));
    s.poll(t+195*ms,receiver);require(events.empty()&&s.pending(),"never extrapolate");
    s.ingest(second,t+202*ms);s.poll(t+202*ms,receiver);
    require(events.size()==2&&events[0].base&&events[1].base&&events[0].ratio==.5&&events[1].ratio==.75&&
            cv::norm(*events[0].base-cv::Vec3d(5,0,400))<.00001,"ordered interpolation across +/-180 and TCP offset");
    {
        QTemporaryDir dest;
        Session u(hand,17);
        u.open(dest.path());
        auto inUser=[](QJsonObject o){
            o["matrix_user"]=17;o["active_tool"]=7;
            o["user_from_tool"]=o.take("base_from_tool");
            return o;
        };
        u.ingest(inUser(first),t+ms);u.ingest(inUser(second),t+202*ms);
        u.submit(observation(1,100));
        Output value;
        u.poll(t+202*ms,[&](auto &o){value=o;});
        require(value.userIndex==17&&!value.base&&value.user&&cv::norm(*value.user-cv::Vec3d(5,0,400))<.00001,"user interpolation");
        QFile file(dest.filePath("user_points.csv"));
        require(!QFile::exists(dest.filePath("base_points.csv"))&&file.open(QIODevice::ReadOnly)&&file.readAll().contains(",user_17,"),"separate user output");
        for(QString key:{"active_tool","matrix_user"}){
            Session bad(hand,17);
            auto m=inUser(first);m[key]=18;bad.ingest(m,t+ms);
            require(bad.lastFault=="frame_identity","reject different user or active tool");
        }
        Session base(hand);base.ingest(inUser(first),t+ms);
        require(base.lastFault=="frame_identity","no user matrix for base");
    }
    for(int mainFrame:{-1,1}){
        QTemporaryDir pairedDir;
        Session paired(hand,mainFrame);paired.enableComparison(1);paired.open(pairedDir.path());
        auto both=[&](int seq,int msBase){
            auto base=sample(seq,msBase,0);
            auto user=sample(seq,msBase+10,0);
            user["active_tool"]=7;user["matrix_user"]=1;
            user["user_from_tool"]=eye::rows(pose(0,1000+(msBase+10)*.1));
            user.remove("base_from_tool");user["base_sample"]=base;
            return user;
        };
        paired.ingest(both(1,0),t+12*ms);paired.ingest(both(2,200),t+212*ms);
        paired.submit(observation(1,100));paired.submit(observation(2,205));
        std::vector<Output> current;
        auto collect=[&](const Output &o){current.push_back(o);};
        paired.poll(t+250*ms,collect);
        require(paired.pending()&&current.size()==(mainFrame<0?1:2),"separate read timestamps");
        paired.ingest(both(3,400),t+412*ms);
        paired.poll(t+412*ms,collect);
        require(!paired.pending()&&current.size()==2&&paired.accepted==2&&paired.companion()->accepted==2,"paired flush");
        require(bool(current[0].base)==(mainFrame<0)&&bool(current[0].user)==(mainFrame>=0),"no secondary output to sender");
        auto wrong=both(4,600);wrong["active_tool"]=8;
        paired.ingest(wrong,t+612*ms);
        paired.submit(observation(3,500));paired.poll(t+615*ms,collect);
        QFile csv(pairedDir.filePath("coordinates.csv"));
        require(csv.open(QIODevice::ReadOnly),"comparison file");
        auto lines=csv.readAll().trimmed().split('\n');
        require(lines.size()==4&&lines[1].contains(",3.000000,0.000000,400.000000,15.000000,0.000000,400.000000,1,1015.000000,0.000000,400.000000,ok,ok")
            &&lines[2].contains(",25.500000,0.000000,400.000000,1,1025.500000,")
            &&lines[3].endsWith(",1,,,,ok,frame_identity"),"comparison timestamps, offsets and blank invalid user");
        ReplayCoordinates replay;
        QJsonObject row{{"pair",1},{"device_id",101}};
        replay.load(pairedDir.path(),{},QJsonArray{row},{});
        auto result=replay.at(row,0);
        require(result.camera&&result.camera->x==3&&result.base&&result.base->x==15&&result.user&&
                result.user->x==1015&&result.userIndex==1,"replay three frames");
        row["device_id"]=102;
        require(!replay.at(row,0).camera,"replay rejects a different frame id");
        for(auto name:{"base_points.csv","user_points.csv"}){
            QFile f(pairedDir.filePath(name));
            require(f.open(QIODevice::ReadOnly)&&f.readAll().count('\n')==(name[0]=='b'?4:3),"separate valid points");
        }
    }
    auto probe=observation(3,180);probe.probe=true;probe.event="end_probe";
    s.submit(probe);s.poll(t+203*ms,receiver);
    require(events.back().pose&&!events.back().base&&s.accepted==2&&s.skipped==0,"probe has pose only");
    s.submit(observation(3,230));s.disconnect();s.poll(t+300*ms,receiver);
    require(!events.back().base&&events.back().status=="disconnected"&&s.accepted==2&&s.skipped==1,"drop on disconnect");
    QFile csv(dir.filePath("base_points.csv"));require(csv.open(QIODevice::ReadOnly),"base csv");
    const auto lines=csv.readAll().trimmed().split('\n');
    require(lines.size()==3&&lines[1].split(',')[5]=="5.000000"&&lines[2].startsWith("2,2,102,"),"ordered base CSV");
    auto rejection=[&](QJsonObject b,int now,int target,QString reason){
        Session q(hand);q.ingest(first,t+ms);
        if(!b.isEmpty())q.ingest(b,t+now*ms);
        auto v=observation(4,target);
        if(reason=="deadline")v.deadline=t+200*ms;
        q.submit(v);q.poll(t+now*ms,receiver);
        require(!q.pending()&&!events.back().base&&events.back().status==reason,reason.toUtf8().constData());
    };
    rejection({},999,100,"timeout");rejection(second,203,-10,"before");
    rejection(second,204,100,"deadline");rejection(sample(2,500,-179),502,100,"gap");
    rejection(sample(3,200,-179),202,100,"gap");rejection(sample(2,200,10),202,100,"jump");
    for(int bits:{34,35,51,4,-1,16}){
        Session q(hand);q.ingest(first,t+ms);q.ingest(sample(2,200,-179,bits),t+202*ms);
        auto preview=observation(2,150);preview.event="preview";q.submit(preview);
        auto start=observation(1,100);start.event="start";q.submit(start);
        q.poll(t+202*ms,receiver);
        auto &out=events.back();
        require(events[events.size()-2].base&&out.base&&cv::norm(*out.base-cv::Vec3d(5,0,400))<1e-5
            &&out.stateNote().isEmpty()==(bits==16)&&q.accepted==1&&!q.skipped,"read-only preview and start with status flags");
    }
    auto wrong=second;wrong["tool"]=5;rejection(wrong,202,100,"identity");
    auto broken=second;broken.remove("base_from_tool");rejection(broken,202,100,"no_matrix");
    auto late=second;late["matrix_begin_ns"]=t+110*ms;rejection(late,202,100,"late_pose");
    QTextStream(stdout)<<"Motion sync: paired camera/base/user, clock, compensation, 180 wrap, queue, CSV, disconnect and rejections OK"<<Qt::endl;
}

static void testHandEye()
{
    using namespace eye;
    const auto transform=[](cv::Vec3d rotation,cv::Vec3d pos){
        cv::Matx33d R;
        cv::Rodrigues(rotation,R);
        Pose p=Pose::eye();
        for(int i=0;i<3;i++){
            p(i,3)=pos[i];
            for(int j=0;j<3;j++)p(i,j)=R(i,j);
        }
        return p;
    };
    const auto x=transform({.3,-.04,.2},{98,-41,65});
    const auto b=transform({-.2,.01,.35},{390,100,710});
    std::vector<Pair> data,flat,axis;
    for(int i=0;i<12;++i){
        auto v=cv::Vec3d(3.*i,-double(i),400.+i);
        for(auto *set:{&data,&axis,&flat}){
            cv::Vec3d w{};
            if(set==&data)w={.24*std::cos(i),.3*std::sin(i),.05*i};
            if(set==&axis)w={0,0,.04*i};
            auto c=transform(w,v);
            set->push_back({b*c.inv()*x.inv(),c});
        }
    }
    auto r=solve(data);
    require(distance(r.toolFromCamera,x)<1.e-6 && angle(r.toolFromCamera,x)<1.e-6 && r.rms<1.e-6,
            "eye-in-hand transform direction");
    const auto userFromBase=transform({-.5,.22,1.1},{620,-890,50});
    auto user=data;
    for(auto &pair:user)pair.referenceFromTool=userFromBase*pair.referenceFromTool;
    const auto inUser=solve(user);
    require(cv::norm(inUser.toolFromCamera-r.toolFromCamera)<1.e-6 && inUser.rms<1.e-6,
            "hand-eye must be invariant to a fixed reference change");
    auto calib=decode(encode({r.toolFromCamera,3,"test"}));
    auto q=toBase(calib,data[0].referenceFromTool,3,"test",{0,0,400});
    require(cv::norm(q-cv::Vec3d(390,100,710))<1.e-6,"base from camera");
    auto fails=[](auto f){try{f();}catch(const std::exception &){return true;}return false;};
    require(fails([&]{solve(flat);})&&fails([&]{solve(axis);}),"hand eye excitation");
    require(fails([&]{toBase(calib,data[0].referenceFromTool,4,"test",{});})&&
            fails([&]{toBase(calib,data[0].referenceFromTool,3,"other",{});}),"wrong tool/controller");
    auto reflection=Pose::eye();reflection(0,0)=-1.;
    require(fails([&]{check(reflection);})&&fails([&]{checkStill(data[0].referenceFromTool,data[1].referenceFromTool);}),"bad pose guard");
    auto bad=data;bad[3]=bad[2];
    require(fails([&]{solve(bad);}),"duplicate hand-eye pose");
    bad=data;bad[4].cameraFromBoard(0,3)+=15;
    auto shifted=solve(bad);
    require(shifted.heldMm[shifted.worst]>10,"mismatched image");
    CalibrationReview screen;
    auto refined=solveReviewed(bad,screen);
    require(screen.skipped.contains(4)&&distance(refined.toolFromCamera,x)<1.e-5,"reject displaced board before refinement");
    auto repeated=data;repeated.push_back(data.front());
    refined=solveReviewed(repeated,screen);
    require(screen.skipped.contains(12)&&refined.rms<1.e-5,"automatic hand-eye duplicate filtering");
    require(fails([&]{solveReviewed(axis,screen);})&&fails([&]{solveReviewed(flat,screen);}),"degenerate trial motion");
    auto three=data;three.resize(3);
    auto trial=solveReviewed(three,screen);
    require(trial.rms<0&&!screen.warnings.empty()&&distance(trial.toolFromCamera,x)<.001,"three pose unverified trial");
    data.resize(6);require(fails([&]{solve(data);}),"insufficient samples");
    QTextStream(stdout)<<"Eye in hand: transform, fixed point, holdout, bad matrix, motion, controller/tool, coverage checks OK"<<Qt::endl;
}

static void testIntrinsics()
{
    const cv::Matx33d k(1200,0,640,0,1200,480,0,0,1);
    std::vector<cv::Point3f> grid;
    for(int y=0;y<8;++y)for(int x=0;x<11;++x)
        grid.emplace_back(5.f*x-25,5.f*y-17.5f,0);
    std::vector<intrinsics::Corners> views(16);
    for(int i=0;i<16;++i){
        cv::projectPoints(grid,cv::Vec3d(.17*(i%5-2),.14*((i*3)%7-3),.1*(i%3-1)),
                          cv::Vec3d(60*(i%4-1.5),43*(i/4-1.5),310+25*(i%4)),
                          k,cv::Vec<double,5>(-.1,.04,.001,-.002,0),views[i]);
    }
    auto fit=[&]{return intrinsics::solve(views,{11,8},5.,{1280,960},"test");};
    const auto r=fit();
    require(r.rms<.001 && r.errors.size()==views.size() && cv::norm(r.camera.intrinsic-k)<1.,
            "intrinsic recovery on 5 mm board");
    require(!r.camera.eye && !r.camera.plane && r.camera.distortion.size()==5,"fresh intrinsics");
    auto rejected=[&]{try{fit();}catch(const std::runtime_error&){return true;}return false;};
    views.push_back(views.front());
    std::reverse(views.back().begin(),views.back().end());
    require(rejected(),"duplicate board pose");
    CalibrationReview screen;
    auto reviewed=intrinsics::solve(views,{11,8},5.,{1280,960},"test",&screen);
    require(screen.skipped.contains(16)&&screen.kept.size()==16,"automatic intrinsic duplicate screening");
    views.resize(9);
    require(rejected(),"insufficient board poses");
    views[3][10].x+=40.f;
    reviewed=intrinsics::solve(views,{11,8},5.,{1280,960},"test",&screen);
    require(screen.skipped.contains(3)&&!screen.warnings.empty()&&reviewed.errors.size()==8,"intrinsic trial outlier and warning");
}

static void testSplitPlane()
{
    CameraCalibration cam{};
    cam.width=960;cam.height=720;cam.serial="test";
    cam.intrinsic={4800,0,480,0,4800,360,0,0,1};
    cam.distortion={0,0,0,0,0};
    QTemporaryDir temp;
    auto save=[&](QString name,cv::Mat im){
        QFile f(temp.filePath(name+".png"));
        std::vector<uchar> bytes;
        cv::imencode(".png",im,bytes);
        require(f.open(QIODevice::WriteOnly)&&f.write((const char*)bytes.data(),bytes.size())==qint64(bytes.size()),"split png");
        return f.fileName();
    };
    std::vector<splitplane::Sample> samples;
    for(int cell:{64,60,56,50}){
        cv::Mat board(720,960,CV_8U,cv::Scalar(120));
        for(int j=0;j<9;j++)for(int i=0;i<12;i++)if((i+j)%2)
            cv::rectangle(board,{480+(i-6)*cell,360+j*cell-9*cell/2,cell,cell},cv::Scalar(15),cv::FILLED);
        cv::GaussianBlur(board,board,{9,9},2);
        cv::Mat laser=board/30;
        int x=480+cell*9-480;
        cv::line(laser,{x,0},{x,718},cv::Scalar(255),5);
        auto base=QString::number(cell);
        auto off=save(base+"_off",board);
        auto on=save(base+"_on",laser);
        auto s=splitplane::analyze({off,on},cam,{11,8},5);
        require(s.usable() && s.clipped>.8,"two exposures and clipped stripe");
        samples.push_back(s);
        if(cell==60){
            require(!splitplane::analyze({off,save("blank",board/30)},cam,{11,8},5).usable(),"no laser");
            cv::line(laser,{x+90,0},{x+90,718},cv::Scalar(240),5);
            require(!splitplane::analyze({off,save("two",laser)},cam,{11,8},5).usable(),"two lasers");
        }
    }
    require(splitplane::discover(temp.path(),cam,0,{11,8},5).pairs.size()==4,"pair import");
    std::vector<const splitplane::Sample*> list;
    for(auto& s:samples)list.push_back(&s);
    auto rotated=samples.back();
    rotated.angle+=85;
    CalibrationReview directionCheck;
    auto screen=splitplane::solveReviewed({list[0],list[1],list[2],&rotated},{},directionCheck);
    require(screen.poses==3&&directionCheck.skipped.contains(3),"screen isolated stripe direction");
    auto r=splitplane::solve(list,{});
    require(r.heldOutMax<.15 && std::abs(r.plane[3]+44.78)<1,"split plane known");
    auto rejects=[&](std::optional<cv::Vec4d> other){try{splitplane::solve(list,other);}catch(const std::exception&){return true;}return false;};
    require(rejects(r.plane),"same laser as other");
    list.back()=list.front();
    require(rejects({}),"duplicate group");
    CalibrationReview review;
    auto trial=splitplane::solveReviewed(list,{},review);
    require(review.skipped.contains(3)&&trial.poses==3&&!review.warnings.empty(),"three plane pairs, duplicate excluded");
    auto two=splitplane::solveReviewed({list[0],list[1]}, {},review);
    require(two.depthRms[0]<0&&two.depthRms[1]<0&&!review.warnings.empty(),"two plane pairs cannot self-validate");
    bool refused=false;
    try{splitplane::solveReviewed({list[0],list[0]}, {},review);}catch(const std::exception&){refused=true;}
    require(refused,"single stripe cannot define a plane");
    list.pop_back();
    require(rejects({}),"few groups");
    QTextStream(stdout)<<"Split plane: dual exposure, blur, saturation, duplicate, insufficient, absent and two stripes OK"<<Qt::endl;
}

// Reposition real pixels inside a same-size test frame. No depth model and
// no interpolation: this test only establishes recovery from image displacement.
static void testMovingRegions(const cv::Mat &image,const std::vector<weld::LaserCandidate> &p)
{
    using namespace weld;
    const auto shifted=[&](const cv::Mat &src,int dx,int dy) {
        cv::Mat out=cv::Mat::zeros(src.size(),src.type());
        const auto target=cv::Rect(dx,dy,image.cols,image.rows)&cv::Rect(0,0,image.cols,image.rows);
        src(target-cv::Point(dx,dy)).copyTo(out(target));
        return out;
    };
    const int split=cvRound((p[0].joint.u+p[1].joint.u)/2);
    for(bool start:{false,true})for(int side:{0,1}){
        const auto box=p[side].box;
        const auto origin=p[side].joint;
        cv::Mat only=image.clone(),wrong=image.clone();
        only.colRange(side?0:split,side?split:image.cols).setTo(0);
        wrong.colRange(side?split:0,side?image.cols:split).setTo(0);
        require(laserCandidates(only).size()==1,"automatic setup from one line");
        LaserTracker solo,toggled,jump;
        // A similarly bright neighbor inside the old crop must not displace
        // a clearly centered target. Equal competing branches must pause.
        cv::Mat confused=cv::Mat::zeros(image.size(),image.type());
        for(int dx:{-70,70}){
            int x=cvRound(origin.u)+dx;
            cv::line(confused,{x,0},{x,image.rows-1},cv::Scalar(255),8);
        }
        LaserTracker ambiguity;
        const auto uncertain=ambiguity.push(confused,box,true,.1,start);
        require(!uncertain.primary.fit.point && std::string(uncertain.regions)=="hold","two competing branches");
        LaserTracker approach;
        for(int n=0;n<=70;++n){
            cv::Mat blank=cv::Mat::zeros(image.size(),image.type());
            const int x=cvRound(origin.u)+(side?-5:5)*n;
            cv::line(blank,{x,0},{x,image.rows-1},cv::Scalar(180),5);
            const auto r=approach.push(blank,box,true,n*.1,start);
            require(!r.primary.fit.point && std::abs((r.primary.searched.firstColumn+r.primary.searched.endColumn)*.5-x)<10,
                    "follow line before first joint");
        }
        const auto check=[&](const FrameSearch &r,int x,int y){
            const auto &pt=r.primary.fit.point;
            require(pt && std::abs(pt->u-origin.u-x)<1 && std::abs(pt->v-origin.v-y)<1,"line identity and pixel coordinates");
            const auto &b=r.primary.searched;
            require(pt->u>=b.firstColumn && pt->u<b.endColumn && pt->v>=b.firstRow && pt->v<b.endRow,"point inside moving region");
        };
        const auto entered=approach.push(shifted(only,side?-350:350,0),box,true,7.1,start);
        check(entered,side?-350:350,0);
        for(int n=0;n<=80;++n){
            const int x=5*n*(side?-1:1),y=5*n;
            auto a=solo.push(shifted(only,x,y),box,true,n*.1,start);
            auto b=toggled.push(shifted(n%7<4?image:only,x,y),box,true,n*.1,start);
            check(a,x,y);check(b,x,y);
            require(a.primary.stable==(n>=2) && b.primary.stable==a.primary.stable &&
                    std::string(a.primary.event)==b.primary.event && a.primary.searched.firstColumn==b.primary.searched.firstColumn &&
                    a.primary.searched.firstRow==b.primary.searched.firstRow,"auxiliary changed result");
            if(n==80)require(std::string(a.regions)=="outside","follow outside seed");
        }
        for(int n=1;n<=25;++n){
            auto r=jump.push(n<=3?image:n<=15?only:n<=22?wrong:only,box,true,n*.1,start);
            require(r.primary.stable==((n>=3 && n<=15)||n==25),"solo stability and recovery");
            require(std::string(r.primary.event)!="end_review","wrong line cannot trigger end review");
            if(n>=16 && n<=22)require(!r.primary.fit.point,"wrong line accepted");
        }
        const auto moved=shifted(only,-550,410);
        for(int n=26;n<=28;++n){
            const auto r=jump.push(moved,box,true,n*.1,start);
            check(r,-550,410);
            require(r.primary.stable==(n==28),"jump needs new stability");
        }
        for(int n=29;n<=35;++n){
            const auto lost=jump.push(cv::Mat::zeros(image.size(),image.type()),box,true,n*.1,start);
            require(!lost.primary.fit.point && std::string(lost.primary.event)!="end_review","dark gap");
        }
        if(start){
            LaserTracker run;
            AutoEntryDetector entry;
            cv::Mat background=cv::Mat::zeros(image.size(),image.type());
            const int x=cvRound(origin.u);
            cv::line(background,{x,0},{x,image.rows-1},cv::Scalar(150),5);
            for(int n=1;n<=8;++n){
                auto sample=run.push(n<=5?background:only,box,true,n*.1,true);
                const auto &fit=sample.primary.fit;
                entry.push({n,n*.1,fit.point},std::string(fit.reason)=="no_supported_two_branch_joint");
            }
            const auto r=entry.result();
            require(r.candidate && r.candidate->sequence==6 && r.confirmationSequence==8,"solo start");
        }
        QTextStream(stdout)<<"Independent "<<(start?"start":"track")<<" side "<<side<<" 81 matched, 400px XY, wrong side rejected, jump -550/+410 OK"<<Qt::endl;
    }
    LaserTracker distance[2];
    for(int n=0;n<=40;n++){
        const int d=n*5;
        cv::Mat pair=cv::Mat::zeros(image.size(),image.type());
        image.colRange(0,split-d).copyTo(pair.colRange(d,split));
        image.colRange(split+d,image.cols).copyTo(pair.colRange(split,image.cols-d));
        for(int i:{0,1}){
            const auto s=distance[i].push(pair,p[i].box,true,.1*n,i==0);
            require(s.primary.fit.point && std::abs(s.primary.fit.point->u-p[i].joint.u+(i?d:-d))<1 &&
                    s.primary.stable==(n>=2),"variable separation continuity");
        }
    }
    QTextStream(stdout)<<"Variable spacing: 41 frames, 400 px change OK"<<Qt::endl;
}

void testVertical();
// A plate-edge bend precedes a smaller fillet bend. The latter must be
// recovered in a manual ROI and by independent automatic proposals.
static void testDoubleBend()
{
    using namespace weld;
    for(int scale:{1,2,3}){
        cv::Mat im(660*scale,800*scale,CV_8UC1,cv::Scalar(8));
        auto line=[&](cv::Point a,cv::Point b){
            cv::line(im,a*scale,b*scale,cv::Scalar(230),3*scale,cv::LINE_AA);
        };
        line({318,4},{275,96}); line({275,96},{178,216}); line({178,216},{4,584});
        line({413,4},{457,80}); line({457,80},{503,193}); line({503,193},{659,459});
        const auto candidates=laserCandidates(im);
        require(candidates.size()==2,"double bend auto count");
        for(int i:{0,1}){
            const int x=scale*(i?503:178),y=scale*(i?193:216);
            const auto correct=[&](PixelPoint p){return std::hypot(p.u-x,p.v-y)<4;};
            require(correct(candidates[i].joint),"automatic selection chose the plate edge");
            FitOptions box{0,450*scale,0,24,(i?395:0)*scale,(i?750:380)*scale};
            for(auto roi:{box,candidates[i].box}){
                LaserTracker tracker;
                for(int j=0;j<5;++j){
                    const auto r=tracker.push(im,roi,j>0,j*.1,i==0);
                    require(r.primary.fit.point && correct(*r.primary.fit.point) &&
                            r.primary.stable==(j>=2),"double bend unstable or wrong branch");
                }
            }
        }
        if(scale>1){
            const FitOptions edge{0,165*scale,0,24,158*scale,355*scale};
            require(!detectJoint(im,edge).point,"upper edge accepted despite visible second turn");
        }
    }
}


static void testTiltedStripe()
{
    using namespace weld;
    const FitOptions box{0,640,0,24,0,900};
    for (int sign : {-1,1}) {
        const auto stripe=[&](int lower,int gap=0,int dx=0) {
            cv::Mat im(640,900,CV_8UC1,cv::Scalar(9));
            const int x=450+dx;
            cv::line(im,{x-sign*288,0},{x-sign*cvRound(.9*gap),320-gap},cv::Scalar(240),9);
            cv::line(im,{x+sign*cvRound(lower*gap/320.),320+gap},{x+sign*lower,639},cv::Scalar(240),9);
            return im;
        };
        const auto image=stripe(144);
        const auto choices=laserCandidates(image);
        require(choices.size()==1 && std::abs(choices.front().joint.u-450)<2 &&
                std::abs(choices.front().joint.v-320)<2,"inclined automatic selection");
        auto wrong=box;
        wrong.lowerSlopeSign=-sign;
        require(!detectJoint(image,wrong).point,"inclined wrong direction");
        for (bool start : {false,true}) {
            LaserTracker tracker;
            for (int i=0;i<8;++i) {
                const auto sample=tracker.push(stripe(144,0,4*i),choices.front().box,i>0,i*.1,start);
                const auto &p=sample.primary.fit.point;
                require(p && std::abs(p->u-450-4*i)<2 && std::abs(p->v-320)<2 &&
                        sample.primary.stable==(i>=2),"inclined tracking");
            }
        }
        for (auto bad : {stripe(288),stripe(250),stripe(144,35)}) {
            require(!detectJoint(bad,box).point && laserCandidates(bad).empty(),
                    "inclined straight, shallow or interrupted stripe");
        }
        auto fork=image.clone();
        cv::line(fork,{450,320},{450-sign*144,639},cv::Scalar(240),9);
        require(!detectJoint(fork,box).point && laserCandidates(fork).empty(),"inclined fork");
    }
}

static void testGranularStripe()
{
    using namespace weld;
    const FitOptions box{0,640,0,24,0,900};
    for(int sign:{-1,1})for(int width:{15,29}){
        cv::Mat im(640,900,CV_8UC1,cv::Scalar(7));
        cv::RNG rng(437);
        for(int y=0;y<im.rows;++y){
            int x=450+sign*cvRound((y-320)*(y<320?-.60:.14));
            auto row=im.ptr<uchar>(y);
            // Multiple bright islands separated by grain within one strip.
            for(int k=-width/2;k<=width/2;++k)
                row[x+k]=uchar((std::abs(k)%6<4?210:99)+rng.uniform(-20,21));
        }
        const auto fit=detectJoint(im,box);
        require(fit.point&&std::hypot(fit.point->u-450,fit.point->v-320)<2,"granular stripe corner");
        auto choices=laserCandidates(im);
        require(choices.size()==1&&std::hypot(choices[0].joint.u-450,choices[0].joint.v-320)<2,
                "automatic granular stripe");
        // A second, dimmer stripe with a real gap must still veto this fit.
        auto split=im.clone();
        for(int y=0;y<320;++y){
            int x=450+sign*(cvRound((y-320)*-.60)+width/2+14);
            split.row(y).colRange(x-2,x+3).setTo(180);
        }
        require(!detectJoint(split,box).point,"separate ridge beside granular stripe");
    }
}

static void testBroadStripe()
{
    using namespace weld;
    const FitOptions box{0,640,0,24,0,900};
    for(int sign:{-1,1})for(int width:{60,76,104}){
        const auto stripe=[&](int shift,bool straight=false){
            cv::Mat im(640,900,CV_8UC1,cv::Scalar(6));
            for(int y=0;y<im.rows;++y){
                const int d=y-320;
                const int x=450+shift+sign*cvRound(d*(d<0&&!straight?1.16:.22));
                const int half=d<0?width/2:(width==76?20:width/2);
                // Asymmetric flare shifts the measured center only near the vertex.
                const int flare=d<0&&d>=-28?20:0;
                im.row(y).colRange(x-half-(sign<0?flare:0),x+half+1+(sign>0?flare:0)).setTo(255);
            }
            return im;
        };
        auto image=stripe(0);
        auto choices=laserCandidates(image);
        require(choices.size()==1 && std::hypot(choices[0].joint.u-450,choices[0].joint.v-320)<2,
                "automatic broad stripe");
        for(bool start:{false,true}){
            LaserTracker tracker;
            for(int i=0;i<5;++i){
                const auto r=tracker.push(stripe(i*2),choices.front().box,i>0,i*.1,start);
                auto p=r.primary.fit.point;
                require(p && std::hypot(p->u-450-2*i,p->v-320)<2 && r.primary.stable==(i>=2),
                        "broad stripe moving start and track");
            }
        }
        auto wrong=box;
        wrong.lowerSlopeSign=-sign;
        require(!detectJoint(image,wrong).point,"broad stripe wrong direction");
        auto gap=image.clone(),fork=image.clone();
        gap.rowRange(306,335).setTo(6);
        cv::line(fork,{450,320},{450-sign*190,639},cv::Scalar(221),7);
        require(!detectJoint(stripe(0,true),box).point,"broad straight stripe");
        require(!detectJoint(gap,box).point && laserCandidates(gap).empty(),"broad interrupted stripe");
        require(!detectJoint(fork,box).point && laserCandidates(fork).empty(),"broad fork");
    }
}

static void testUprightArm()
{
    using namespace weld;
    // Brightness changes independently on the two surfaces. The unrelated
    // bright patch makes a single threshold based on the frame maximum fail.
    for(int sign:{-1,1})for(int run:{-36,0,36})for(bool dimTop:{false,true}){
        const auto stripe=[&](int shift,int jitter,bool gap=false){
            cv::Mat img(600,820,CV_8UC1,cv::Scalar(9));
            const int x=390+shift,y=270;
            cv::rectangle(img,{4,6,32,19},cv::Scalar(255),cv::FILLED);
            cv::line(img,{x-130*sign,10},{x,y},cv::Scalar(dimTop?72:242),3,cv::LINE_AA);
            cv::line(img,{x,y},{x+run+jitter,y+245},cv::Scalar(dimTop?242:72),3,cv::LINE_AA);
            if(gap)img.rowRange(y-24,y+24).setTo(9);
            return img;
        };
        const auto a=stripe(0,0);
        const auto choices=laserCandidates(a);
        require(choices.size()==1,"thin upright automatic candidate");
        for(bool start:{false,true}){
            LaserTracker t;
            for(int i=0;i<7;++i){
                auto r=t.push(stripe(i*3,i%2?1:-1),choices[0].box,i!=0,.1*i,start);
                auto p=r.primary.fit.point;
                require(p && std::hypot(p->u-390-3*i,p->v-270)<3 && r.primary.stable==(i>=2),
                        "upright mirrored motion or near-zero sign jitter");
            }
        }
        require(!detectJoint(stripe(0,0,true),choices.front().box).point,"upright gap");
        require(laserCandidates(a,250).empty(),"manual minimum peak ignored");
        if(run==0){
            auto fork=a.clone();
            cv::line(fork,{390,270},{390-sign*124,515},cv::Scalar(242),5);
            require(!detectJoint(fork,choices.front().box).point,"upright fork");
            AdaptiveTracker tracker;
            for(int i=0;i<4;++i)
                require(tracker.push(stripe(0,0),choices.front().box,i!=0,i*.1).stable==(i>=2),
                        "vertical arm lock");
            cv::Mat mirrored;
            cv::flip(a,mirrored,1);
            require(!tracker.push(mirrored,choices.front().box,true,.4).fit.point,"vertical arm swap");
        }
    }
}

// Local BMPs are intentionally kept outside the source and release trees.
// These coordinates detect regressions, they are not metrology references.
static void checkFieldStripes(const QDir &folder)
{
    using namespace weld;
    for(int i=1;i<=3;++i){
        QFile file(folder.filePath(QString("stripe%1.bmp").arg(i)));
        require(file.open(QIODevice::ReadOnly),"field stripe BMP missing");
        auto bytes=file.readAll();
        auto image=cv::imdecode(cv::Mat(1,int(bytes.size()),CV_8UC1,bytes.data()),cv::IMREAD_GRAYSCALE);
        require(!image.empty(),"field stripe BMP unreadable");
        for(double peak:{24.,45.,80.}){
            const auto choices=laserCandidates(image,peak);
            require(choices.size()==(i==3?2:1),"field stripe count");
            for(size_t j=0;j<choices.size();++j){
                const bool start=i==3 && j==0;
                const PixelPoint ref=i<3?PixelPoint{2276,547}:
                                     start?PixelPoint{178,701}:PixelPoint{2186,367};
                const auto close=[&](PixelPoint p){return std::hypot(p.u-ref.u,p.v-ref.v)<2;};
                require(close(choices[j].joint),"field automatic joint");
                LaserTracker tracker;
                const auto r=tracker.push(image,choices[j].box,false,0,start);
                require(r.primary.fit.point && close(*r.primary.fit.point),"field selection refit");
                QTextStream(stdout)<<"BMP "<<i<<" minPeak "<<peak<<(start?" start ":" track ")
                                   <<choices[j].joint.u<<", "<<choices[j].joint.v<<Qt::endl;
            }
        }
    }
}

static void checkSmallEntry()
{
    using namespace weld;
    for(int sign:{-1,1}){
        for(int mode=0;mode<6;++mode){
            AutoEntryDetector detector;
            for(int i=1;i<=9;++i){
                double d=i<=5?0:i==6?2.5:5.5;
                if(mode==1 && i>6)d=0;       // isolated spike
                if(mode==2)d=.8*i;           // slow continuous drift
                if(mode==3 && i==8)d=-5.5;   // alternating reflections
                std::optional<PixelPoint> p=PixelPoint{80+(mode==4?0:.24*d),150+sign*d};
                if(mode==5 && i==7)p.reset();
                detector.push({i,i*.1,p},false);
                if(i<9)require(!detector.result().candidate,"early small shift");
            }
            const auto r=detector.result();
            if(!mode)require(r.candidate && r.candidate->sequence==6 &&
                r.confirmationSequence==9 && r.candidate->point->v==150+sign*2.5,
                "small shift must return the original onset");
            else require(!r.candidate,"false small shift");
        }
    }
}

static void checkStartRecordings(const QDir &root)
{
    using namespace weld;
    for(auto stamp:{"155807","160800","161001"}){
        const auto folders=root.entryList({QString("20261229_%1_*").arg(stamp)},QDir::Dirs);
        require(folders.size()==1,"missing or ambiguous start recording");
        const auto dir=root.filePath(folders.front());
        const auto frames=loadRecordedFrames(dir);
        const auto box=recordedAnalysisRegion(dir);
        require(frames.size()==50 && !box.isEmpty(),"start replay inputs");
        const FitOptions seed{box.top(),box.bottom()+1,0,24,box.left(),box.right()+1};
        const auto rows=analyzeTracks(frames,seed,true);
        int interruption = -1;
        const auto entry=replayStart(rows, &interruption);
        const bool flat=QString(stamp)=="155807",slow=QString(stamp)=="160800";
        require(interruption == (flat ? 35 : -1), "wrong loss row");
        if (flat) require(entryMessage(entry).contains("已有参照"), "lost reference mislabeled");
        const int onset=flat?0:slow?16:15;
        int visible=0;
        double maxJump=0;
        std::optional<PixelPoint> prev;
        for(int i=0;i<rows.size();++i){
            const auto row=rows[i].toObject();
            if(!row["u"].isDouble()){prev.reset();continue;}
            ++visible;
            const PixelPoint p{row["u"].toDouble(),row["v"].toDouble()};
            require(flat ? (std::abs(p.u-253)<8 && std::abs(p.v-1324)<12) :
                           (std::abs(p.u-191)<8 && std::abs(p.v-876)<12),"wrong stripe or jump");
            if(prev)maxJump=std::max(maxJump,std::hypot(p.u-prev->u,p.v-prev->v));
            prev=p;
        }
        QTextStream(stdout)<<stamp<<" joints "<<visible<<" max jump "<<maxJump
            <<" candidate "<<(entry.candidate?entry.candidate->sequence:0)
            <<" confirmed "<<entry.confirmationSequence<<Qt::endl;
        require(visible==(flat?35:slow?50:33) && maxJump<11,"start detection regression");
        if(!onset)require(!entry.candidate,"loss alone must not confirm");
        else require(entry.candidate && entry.candidate->sequence==onset &&
                     entry.confirmationSequence==onset+3,"start candidate and confirmation");
        QFile in(frames.front().imagePath);
        require(in.open(QIODevice::ReadOnly),"first frame missing");
        auto bytes=in.readAll();
        const auto im=cv::imdecode(cv::Mat(1,int(bytes.size()),CV_8UC1,bytes.data()),cv::IMREAD_GRAYSCALE);
        auto choices=laserCandidates(im,24,true);
        require(!choices.empty() && std::hypot(choices[0].joint.u-rows.first().toObject()["u"].toDouble(),
                choices[0].joint.v-rows.first().toObject()["v"].toDouble())<5,"automatic start setup");
        if(slow){
            QFile single(frames[17].imagePath);
            require(single.open(QIODevice::ReadOnly),"isolated jump input");
            bytes=single.readAll();
            auto frame=cv::imdecode(cv::Mat(1,int(bytes.size()),CV_8UC1,bytes.data()),cv::IMREAD_GRAYSCALE);
            auto isolated=laserCandidates(frame,24,true);
            require(!isolated.empty() && std::hypot(isolated.front().joint.u-191,
                    isolated.front().joint.v-877)<4,"isolated clipped stripe selected");
        }
    }
}

static void checkTrace()
{
    using namespace trace;
    std::vector<Sample> rows(24);
    for(int i=0;i<int(rows.size());++i){
        auto &r=rows[i];
        r.frame=i+1;r.id=(65530+i)%65535+1;
        r.measure.userIndex=2;
        r.measure.user=ScanPosition{.2*i+.01*i*i,2,3};
        r.measure.camera=ScanPosition{double(i),0,0};
    }
    const auto good=analyze(rows,2,false,0);
    require(good.valid==24&&good.jumps.empty()&&good.breaks.empty(),"trace acceleration / counter wrap");
    {
        auto series=rows;
        for(int i=0;i<24;++i)series[i].arrival=i*.1;
        for(int i=4;i<24;++i) {
            *series[i].arrival+=.6;
            series[i].measure.user->z+=40;
        }
        series[7].arrival=series[6].arrival;
        series[9].arrival=*series[8].arrival-.05;
        for(int i=10;i<13;++i)series[i].measure.user.reset();
        series[12].hasPixel=true;
        series[14].preview=true;
        series[15].measure.user.reset();
        for(int i=19;i<24;++i)++series[i].id;
        series[19].arrival=series[18].arrival;
        auto summary=analyze(series,2,true,0);
        require(summary.jumps.empty()&&summary.breaks==std::vector<int>{4,7,9,10,12,15,19}&&
            summary.timeBreaks==3&&summary.frameBreaks==1&&summary.pixelBreaks==2&&
            summary.coordinateBreaks==1&&summary.marks[10].runEnd==11&&summary.marks[4].step<0&&
            summary.marks[5].step>=0,"trace receipt gaps and missing causes");
        series.resize(4);
        series[0].arrival=0;
        series[1].arrival=.35;
        series[2].arrival.reset();
        series[3].arrival=4;
        require(analyze(series,2,false,0).breaks.empty(),"trace inclusive time limit and missing time");
        series[0].measure.user.reset();
        series[1].preview=true;
        require(analyze(series,2,true,0).breaks.empty(),"trace initial dark and filtered prefix");
    }
    rows[10].measure.user->z+=24;
    auto suspect=analyze(rows,2,false,0);
    require(suspect.jumps==std::vector<int>{10}&&suspect.marks[10].spike,"trace single frame jump");
    require(analyze(rows,2,false,25).jumps.empty()&&analyze(rows,Camera,false,0).jumps.empty(),"trace threshold / frame of reference");
    rows[10].preview=true;
    auto filtered=analyze(rows,2,true,0);
    require(filtered.valid==23&&filtered.jumps.empty()&&filtered.marks[11].step<0,"trace preview exclusion");
    rows[10].measure.userIndex=3;
    rows[14].measure.user.reset();
    for(int i=18;i<int(rows.size());++i)++rows[i].id;
    auto gaps=analyze(rows,2,false,0);
    require(gaps.valid==22&&gaps.breaks==std::vector<int>{10,14,18}&&gaps.jumps.empty()&&
        gaps.marks[11].step<0&&gaps.marks[15].step<0&&gaps.marks[18].step<0,"trace gaps / user separation");
}

static void checkRecordedTiming()
{
    QTemporaryDir dir;
    const auto file=dir.filePath("points.csv");
    QJsonArray rows;
    for(int i=0;i<4;++i)rows.append(QJsonObject{{"pair",i+1},{"device_id",i?i:65535},
        {"u",1.0},{"v",2.0},{"track_stable",i!=2}});
    const QByteArray data=
        "order,index,frame_id,event,target_ns,x_mm,y_mm,z_mm,coordinate_frame,output_ns,span_ms,latency_ms\n"
        "1,1,65535,track_stable,1000000000,1,2,3,user_1,1200000000,240,200\n"
        "2,2,1,track_stable,1100000000,1,2,3,user_1,1200000000,240,100\n"
        "3,4,3,track_stable,1300000000,1,2,3,user_1,1400000000,240,100\n";
    auto read=[&](QByteArray bytes){
        QFile f(file);
        require(f.open(QIODevice::WriteOnly)&&f.write(bytes)==bytes.size(),"write recorded timing");
        f.close();return readRecordedTiming(file,rows,true);
    };
    const auto r=read(data);
    QTextStream(stdout)<<"Output timing fixture: "<<r.summary()<<Qt::endl;
    require(r.error.isEmpty()&&r.points.size()==3&&r.breaks==1&&r.maxGapMs==200&&r.maxBatch==2&&
        r.p95Ms==200&&r.medianMs==100&&r.worstFrame==1,"timing separate frame gaps and batches");
    TimingOptions o{3,10,999,999,50,50};
    const auto sim=simulateRecorded(r,o);
    require(sim.packets.size()==3&&sim.packets[0].readyMs==200&&sim.packets[1].ackMs==300&&
        sim.packets[2].frame==4&&sim.minSlackMs==0&&sim.late==1,"no double count, serialized acknowledgement");
    const auto csv=dir.filePath("sim.csv");
    require(saveSimulation(csv,sim,o),"export original timing");
    QFile saved(csv);
    require(saved.open(QIODevice::ReadOnly)&&saved.readAll().contains("原软件出点相对时刻"),"recorded export label");
    const auto html=dir.filePath("report.html");
    require(writeTrackReport(html,"test",rows,{},{r}),"report timing");
    QFile report(html);
    require(report.open(QIODevice::ReadOnly)&&report.readAll().contains("同一输出时刻最多 2 点"),"report batch");
    auto invalid=[&](QByteArray bad){
        const auto badTiming=read(bad);
        require(!badTiming.error.isEmpty()&&badTiming.points.empty(),"invalid output timing was accepted");
    };
    invalid(data.left(data.indexOf("3,4,3,")));
    invalid(data+"1,2,3\n");
    invalid(QByteArray(data).replace("2,2,1,","2,2,7,"));
    invalid(QByteArray(data).replace("user_1,140","user_2,140"));
    invalid(QByteArray(data).replace("240,200","240,100"));
    invalid(QByteArray(data).replace("1100000000","1000000000"));
    invalid(QByteArray(data).replace("1200000000,240,100","1150000000,240,50"));
    invalid(QByteArray(data).replace("1,2,3,user","nan,2,3,user"));
}
void checkPlanning();
void checkGroove();
int main(int argc, char **argv)
{
    QCoreApplication app(argc, argv);
    QTextStream log(stdout);
    if(argc==2&&app.arguments()[1]=="--groove"){
        checkGroove();
        return 0;
    }
    if(argc==3 && app.arguments()[1]=="--field-start"){
        checkStartRecordings(QDir(app.arguments()[2]));
        return 0;
    }
    if(argc==3 && app.arguments()[1]=="--field-stripes"){
        checkFieldStripes(QDir(app.arguments()[2]));
        return 0;
    }
    if (argc == 2 || argc > 4) {
        log << "Usage: EntryChecks [recordings_dir legacy_scan_dir [output_dir]]" << Qt::endl;
        log << "       EntryChecks --field-stripes bmp_dir" << Qt::endl;
        log << "       EntryChecks --field-start recordings_dir" << Qt::endl;
        return 2;
    }
    if (argc >= 3) {
        const QDir recordings(app.arguments().at(1)), legacy(app.arguments().at(2));
        if (!recordings.exists() || !legacy.exists("frames.csv")) {
            log << "Check recordings directory and legacy scan frames.csv: "
                << recordings.absolutePath() << " | " << legacy.absolutePath() << Qt::endl;
            return 2;
        }
    }
    using namespace weld;
    checkSmallEntry();
    checkTrace();
    checkRecordedTiming();
    log << "Recorded timing: output batches, gaps, bad logs, CSV, backlog OK" << Qt::endl;
    log << "Replay trace: spike, gaps, frame wrap and coordinate isolation OK" << Qt::endl;
    testDoubleBend();
    log << "Double bend: plate edge, two directions, three scales, manual and auto OK" << Qt::endl;
    testTiltedStripe();
    testGranularStripe();
    testBroadStripe();
    log << "Broad stripe: variable widths, flare, mirrored motion, auto, straight, gap and fork OK" << Qt::endl;
    log << "Granular stripe: independent bright islands, mirrored bends and separated ridge rejection OK" << Qt::endl;
    testUprightArm();
    log << "Upright arms: thin, mirrored, independent brightness, motion, gaps and minimum peak OK" << Qt::endl;
    log << "Tilted stripes: mirrored selection, moving start/track, direction, straight, shallow, gap, fork OK" << Qt::endl;
    testCalibrationParts();
    log << "Calibration parts: selective updates, reverse order, identity checks and round trips OK" << Qt::endl;
    testIntrinsics();
    testSplitPlane();
    log<<"Calibration screening and trial checks passed"<<Qt::endl;
    try{testVertical();}catch(const std::exception &e){
        log << "Vertical test failed " << e.what() << Qt::endl;return 1;
    }
    log << "Vertical cloud checks passed: bottom scallop, solid, crop, gap, XYZ, 192 vertical BMPs, user frame guards, pose vs stripe errors" << Qt::endl;
    testHandEye();
    testBaseSync();
    extern void checkCorners();checkCorners();
    testWeldingPath();
    testSeamEnd();
    log << "Welding path, user frame and end checks passed" << Qt::endl;
    checkPlanning();
    checkGroove();
    log << "Trajectory preview checks passed" << Qt::endl;
    testTrajectoryLink();
    require(laserCandidates(cv::Mat::zeros(720,1024,CV_8U)).empty(),"blank region search");
    cv::Mat bars(720,1280,CV_8U,cv::Scalar(0));
    for(int x:{300,850})cv::line(bars,{x,0},{x,400},cv::Scalar(210),9);
    require(laserCandidates(bars).empty(),"two straight reflections");
    cv::line(bars,{650,0},{650,400},cv::Scalar(210),9);
    require(laserCandidates(bars).empty(),"three bright lines");
    const FitOptions box{0,440,0,24,0,520};
    cv::Mat left(440,520,CV_8U,cv::Scalar(0));
    cv::line(left,{260,0},{260,200},cv::Scalar(220),5);
    auto right=left.clone();
    cv::line(left,{260,200},{55,439},cv::Scalar(220),5);
    cv::line(right,{260,200},{465,439},cv::Scalar(220),5);
    cv::Mat fork;
    cv::max(left,right,fork);
    const auto conflict=detectJoint(fork,box);
    require(!conflict.point && std::string(conflict.reason)=="ambiguous_direction","fork must be ambiguous");
    AdaptiveTracker line;
    require(!line.push(left,box,true,.1).stable && !line.push(right,box,true,.2).stable
             && !line.push(left,box,true,.3).stable,"mixed directions cannot confirm");
    for(int n=4;n<=6;n++){
        const auto r=line.push(left,box,true,n*.1);
        require(r.stable==(n==6) && r.fit.lockedDirection==(n==6?-1:0),"left lock after three");
    }
    require(!line.push(right,box,true,.7).fit.point,"do not switch to reflection");
    require(!line.push(cv::Mat::zeros(left.size(),CV_8U),box,true,.8).fit.point,"blank");
    AdaptiveTracker nextScan;
    for(int n=1;n<=3;n++) {
        const auto r=nextScan.push(right,box,true,n*.1,false);
        require(r.fit.lockedDirection==(n==3?1:0),"start scan independent lock");
    }
    const auto test = [](std::string pattern, int gap = -1, double duration = 0) {
        AutoEntryDetector d;
        int n = 0;
        for (char c : pattern) {
            ++n;
            std::optional<PixelPoint> point;
            if (c == '+' || c == 'x')
                point = PixelPoint{c == '+' ? 10.0 : 40.0, 10};
            if (c == '^' || c == 'v') point = PixelPoint{10, c == '^' ? 22.0 : -2.0};
            d.push({n == gap ? n+1 : n, 0.1*n, point, duration}, c == '.');
        }
        return d.result();
    };
    const auto entered = test(".....+++");
    require(entryMessage(test("+++...")).contains("已有参照") &&
            entryMessage(test("++...")).contains("初始参照不足"), "initial vs lost reference");
    {
        QJsonArray rows;
        int interruption = -1;
        for (int i=0; i<10; ++i) {
            QJsonObject row{{"pair",30+i},{"device_id",i==0?65535:i},{"arrival_s",.1*i}};
            if (i<3 || i>=7) {row["u"]=10; row["v"]=20;}
            if (i) require(startContinuityIssue(rows.last().toObject(),row).isEmpty(),"device wrap");
            rows.append(row);
            const auto current = replayStart(rows, &interruption);
            require(!current.candidate && interruption == (i>=5 && i<9 ? 3 : -1),"reference reset and rearm");
        }
        const auto prior = rows.last().toObject();
        for (const auto &key : {"pair","device_id","arrival_s"}) {
            auto bad = prior;
            bad["pair"]=40; bad["device_id"]=10; bad["arrival_s"]=1.;
            bad[key]=prior[key];
            auto interrupted = rows;
            interrupted.append(bad);
            require(!startContinuityIssue(prior,bad).isEmpty() &&
                    replayStart(interrupted,&interruption).status==EntryStatus::Discontinuous &&
                    interruption==10,"stream interruption overrides loss");
        }
        QJsonObject late{{"pair",40},{"device_id",10},{"arrival_s",1.3}};
        require(startContinuityIssue(prior,late).contains("350 ms"),"long interval");
    }
    require(entered.mode==EntryMode::Appearance && entered.confirmationSequence==8,"appearance");
    for(auto pattern:{"+++^^^","+++vvv","+++..^^^"}){
        const auto moved=test(pattern);
        require(moved.mode==EntryMode::Shift && moved.candidate &&
                moved.candidate->sequence+2==moved.confirmationSequence,"position change");
    }
    require(test("+++.....^^^").mode==EntryMode::Shift && !test("+++.....^^^").candidate,"no re-entry after loss");
    require(test("+++^^^",5).status==EntryStatus::Discontinuous,"shift frame gap");
    require(!test("+++^^").candidate && !test("-----+++").candidate,"insufficient evidence");
    require(!test("+++^^^",-1,1.0).candidate, "late shift");
    for (auto pattern : {"............","+++++++++","+.....++++",".....+....++++","....+++","-----+++",".....x+x++++"})
        require(!test(pattern).candidate, pattern);
    require(!test(".....++++",7).candidate, "frame gap");
    require(!test(".....++++",-1,0.8).candidate, "processing timeout");
    require(!test(std::string(48,'.')+"+++").candidate, "late confirmation");
    require(test(std::string(47,'.')+"+++").candidate.has_value(), "deadline inclusive");
    TrackGate gate;
    const PixelPoint p{10,10};
    require(!gate.push(p,true,.1) && !gate.push(p,true,.2) && gate.push(p,true,.3), "three frames");
    require(!gate.push({},true,.4) && !gate.push(p,true,.5) && !gate.push(p,true,.6), "lost track");
    require(!gate.push(p,false,.7) && !gate.push(p,true,.8) && !gate.push(p,true,1.2), "missing id or time gap");
    require(!gate.push(p,true,1.3) && !gate.push(PixelPoint{10,19},true,1.4), "jump");
    QTemporaryFile motion;
    require(motion.open(),"temporary motion csv");
    motion.write("index,frame_id,elapsed_s,event,u_px,v_px,region_mode,left,top,right,bottom,aux_left,aux_top,aux_right,aux_bottom\n"
                 "1,7,0.1,track_stable,200,151,outside,50,80,300,500,301,100,700,510\n");
    motion.close();
    const auto dynamicBox=loadRecordedAnalysis(motion.fileName()).first().toObject();
    require(dynamicBox["region_mode"]=="outside" && dynamicBox["left"].toInt()==50 &&
            dynamicBox["aux_bottom"].toInt()==510,"recorded dynamic box");
    QTemporaryFile locked;
    require(locked.open(),"temporary direction csv");
    locked.write("index,frame_id,elapsed_s,event,u_px,v_px,locked_direction,aux_locked_direction\n"
                 "1,7,0.1,track_stable,200,151,-1,1\n");
    locked.close();
    auto parsed=loadRecordedAnalysis(locked.fileName()).first().toObject();
    require(parsed["locked_direction"].toInt()==-1 && parsed["aux_locked_direction"].toInt()==1,"saved directions");
    QTemporaryFile file;
    require(file.open(), "temporary csv");
    file.write("index,frame_id,elapsed_s,event,u_px,v_px,track_stable\n"
               "1,17,0.1,track_pending,1,2,0\n2,18,0.2,track_pending,1,2,0\n3,19,0.3,manual_end,1,2,1\n");
    file.close();
    const auto csv = loadRecordedAnalysis(file.fileName());
    require(csv.size()==3 && csv[2].toObject()["track_stable"].toBool() &&
            !csv[1].toObject()["track_stable"].toBool(true), "independent tracking marker");
    TrackContinuity loss;
    const auto push = [&loss](int i,bool hit,bool steady,bool adjacent=true) {
        return QString::fromLatin1(loss.push(hit,steady,adjacent,i*.1));
    };
    for(int i=1;i<9;++i) require(push(i,false,false).isEmpty(),"no false end before entry");
    push(9,true,true);
    require(push(10,false,false)=="lost","loss starts");
    for(int i=11;i<14;++i)require(push(i,false,false).isEmpty(),"short loss");
    require(push(14,false,false,false)=="frame_gap","drop cancels loss count");
    for(int i=15;i<22;++i)require(push(i,false,false).isEmpty(),"no candidate across frame gap");
    push(22,true,false);push(23,true,false);
    require(push(24,true,true)=="reacquired","confirmed recovery");
    for(int i=25;i<29;++i)push(i,false,false);
    require(push(29,false,false)=="end_review" && push(30,false,false).isEmpty(),"single end review");
    log << "Synthetic checks passed" << Qt::endl;
    if (argc == 1) {
        log << "Recorded and legacy replay checks skipped (no data paths supplied)." << Qt::endl;
        return 0;
    }
    QDir root(app.arguments().at(1));
    int cases = 0;
    int dualFrames=0, singleFrames=0;
    for (const auto &name : root.entryList({"20261211_*"}, QDir::Dirs | QDir::NoDotAndDotDot)) {
        const auto folder = root.filePath(name);
        const bool dualRecording=name.contains("_171544_") || name.contains("_184356_");
        const auto images=QDir(folder).exists("frames.csv")?loadRecordedFrames(folder):std::vector<RecordedFrame>{};
        std::vector<LaserCandidate> initial;
        for(const auto &frame:images){
            QFile file(frame.imagePath);
            require(file.open(QIODevice::ReadOnly),"region input");
            const auto bytes=file.readAll();
            const auto image=cv::imdecode(cv::Mat(1,int(bytes.size()),CV_8UC1,const_cast<char*>(bytes.constData())),cv::IMREAD_GRAYSCALE);
            require(!image.empty(),"region decode");
            const auto proposal=laserCandidates(image);
            if(dualRecording){
                if(proposal.size()!=2)
                    log<<name<<" frame "<<frame.number<<" region status "<<proposal.size()<<Qt::endl;
                require(proposal.size()==2,
                        "two distinct automatic regions");
                require(proposal[0].joint.u<1300 && proposal[1].joint.u>1300,"physical left/right order");
                if(frame.number==images.front().number) {
                    initial=proposal;
                    if(name.contains("_171544_"))testMovingRegions(image,initial);
                }
                ++dualFrames;
            }else{
                require(proposal.size()<2,"false pair on single stripe");
                ++singleFrames;
            }
        }
        if(dualRecording){
            for(int side:{0,1}){
                const auto rows=analyzeTracks(images,initial[side].box);
                const auto reference=analyzeTracks(images,side?FitOptions{720,1440,0,24,1300,2230}:FitOptions{720,1440,0,24,540,1300});
                int stable=0;
                double time=0;
                for(int i=0;i<rows.size();++i){
                    const auto r=rows[i].toObject();
                    require(r["u"].isDouble()&&!r.contains("aux_u"),"single detection");
                    for(auto key:{"u","v"})require(r[key]==reference[i].toObject()[key],"manual and auto ROI");
                    if(r["track_stable"].toBool()){
                        ++stable;
                        require(r["locked_direction"].toInt()==(side?-1:1),"direction");
                    }
                    time+=r["fit_ms"].toDouble();
                }
                require(stable==rows.size()-2,"independent stability");
                log<<"Side "<<side<<" frames "<<rows.size()<<" stable "<<stable<<" mean ms "<<time/rows.size()<<Qt::endl;
            }
        }
        const auto path = recordedAnalysisPath(folder);
        if (path.isEmpty())
            continue;
        ++cases;
        const auto original = loadRecordedAnalysis(path);
        const auto entry = replayStart(original);
        const int expected = name.contains("_181734_") ? 20 : name.contains("_181638_") ? 22 : 0;
        log << name << " candidate=" << (entry.candidate ? entry.candidate->sequence : 0)
            << " stable=" << entry.confirmationSequence << " time=" << entry.recordedConfirmationSeconds;
        require((entry.candidate ? entry.candidate->sequence : 0) == expected, "unexpected onset");
        if (expected)
            require(entry.mode==EntryMode::Appearance && entry.confirmationSequence == expected+2, "confirmation frame");
        if (QDir(folder).exists("frames.csv")) {
            const auto frames = loadRecordedFrames(folder);
            if (expected) {
                const auto start=replayFrames(frames,1,50,{200,1687,0,24,598,1984});
                require(start["entry_method"]=="从缝外进入" && start["candidate_frame"].toInt()==expected &&
                        start["confirmation_frame"].toInt()==expected+2,"start ROI vs hand-push recording");
                LaserTracker scan;
                AutoEntryDetector detector;
                const FitOptions startBox{660,1396,0,24,490,1433};
                if(name.contains("_181734_")){
                    const auto isolated=analyzeTracks(frames,startBox);
                    int count=0;
                    for(int n=0;n<isolated.size();++n){
                        const auto row=isolated[n].toObject();
                        require((row["review"]=="end_review")== (n==104),"unexpected end review during solo tracking");
                        if(row["track_stable"].toBool()){
                            require(row["region_mode"]=="track_only" && n>=21 && n<100,"unexpected solo output");
                            ++count;
                        }
                    }
                    log<<" hand-push solo stable="<<count<<Qt::endl;
                    require(count==79,"hand-push tracking continuity");
                }
                for (int i=0;i<50;++i) {
                    QFile raw(frames[i].imagePath);
                    require(raw.open(QIODevice::ReadOnly),"raw hand scan");
                    auto bytes=raw.readAll();
                    const auto im=cv::imdecode(cv::Mat(1,int(bytes.size()),CV_8UC1,bytes.data()),cv::IMREAD_GRAYSCALE);
                    const auto elapsed=frames[i].elapsedSeconds;
                    const auto r=scan.push(im,startBox,true,elapsed,true);
                    const auto &fit=r.primary.fit;
                    if(detector.push({i+1,elapsed,fit.point},std::string(fit.reason)=="no_supported_two_branch_joint"))break;
                }
                const auto result=detector.result();
                log<<" independent start confirmation="<<result.confirmationSequence<<Qt::endl;
                require(result.candidate && result.candidate->sequence==expected &&
                        result.confirmationSequence==expected+2,"paired solo real scan");
            }
            const auto rows = refitRecording(folder, frames, 0);
            double ms=0;
            for(const auto &item:rows) ms+=item.toObject()["fit_ms"].toDouble();
            log << " avg_ms=" << ms/rows.size() << Qt::flush;
            require(rows.size() == original.size(), "frame count");
            weld::TrackGate gate;
            int stableCount=0;
            for (int i=0;i<rows.size();++i) {
                const auto a = rows[i].toObject(), b = original[i].toObject();
                std::optional<weld::PixelPoint> p;
                if(a["u"].isDouble()) p=weld::PixelPoint{a["u"].toDouble(),a["v"].toDouble()};
                stableCount+=gate.push(p,true,a["arrival_s"].toDouble());
                require(a["track_stable"].toBool()==(a["reason"]=="track_stable"),"gate label");
                if(name.contains("_181734_")) {
                    if(i==22) require(a["search"]=="local","local search");
                    if(i==100) require(a["search"]=="retry","full retry");
                    if(i==104) require(a["review"]=="end_review","end review frame");
                    if(i==101) require(a["search"]=="full","full on loss");
                }
                if (name.contains("_181734_") && i==102) {
                    const auto fit=fitRecordedFrame(frames[i],{200,1687,1,24,598,1984});
                    log<<" 103 support="<<fit.upperSupport<<"/"<<fit.lowerSupport<<" near="<<fit.nearSupport<<" angle="<<fit.angleDeg<<" "<<fit.reason<<Qt::endl;
                    require(!p && fit.rejected && fit.rejected->u==b["u"].toDouble() && fit.rejected->v==b["v"].toDouble(),"gap not rejected");
                    continue;
                }
                if (name.contains("_181210_")) {
                    require(p.has_value() && !b["u"].isDouble(),"wrong historical direction auto recovery");
                    if(i>=2) require(a["locked_direction"].toInt()==1,"right lock");
                    continue;
                }
                for (auto key : {"u","v","pair","device_id"})
                    if(a[key]!=b[key]){
                        log<<"mismatch "<<i+1<<" "<<key<<" "<<a[key].toDouble()<<" vs "<<b[key].toDouble()<<" "<<a["reason"].toString()<<Qt::endl;
                        require(false,"pixel/ID regression");
                    }
            }
            require(replayStart(rows).confirmationSequence == entry.confirmationSequence, "raw vs CSV");
            if(name.contains("_181734_")) require(stableCount==79 && rows.last().toObject()["locked_direction"].toInt()==1,"hand right lock");
            log << " checked=" << rows.size()<<" stable="<<stableCount;
            if(name.contains("_181734_")) {
                TimingOptions opts;
                auto sim=simulateDelivery(rows,opts);
                require(sim.packets.size()==79 && sim.late==0 && sim.packets.front().frame==22 && sim.packets.back().frame==100,"on time simulation");
                opts.sendAckMs=200;
                auto delayed=simulateDelivery(rows,opts);
                require(delayed.late>0 && delayed.packets[1].ackMs>=delayed.packets[0].ackMs+200,"link backlog");
                QTemporaryDir scratch;
                const auto report=scratch.filePath("report.html");
                require(writeTrackReport(report,"<sample>",rows),"report");
                QFile file(report);
                require(file.open(QIODevice::ReadOnly),"open report");
                const auto html=QString::fromUtf8(file.readAll());
                require(html.contains("&lt;sample&gt;")&&html.contains("第 105 帧")&&html.contains("稳定跟踪 79 帧"),"report contents");
                require(saveSimulation(scratch.filePath("test.csv"),sim,TimingOptions{}),"save timing");
                if(argc>3){
                    const auto target=QDir(app.arguments().at(3));
                    require(target.exists() && writeTrackReport(target.filePath("手推150帧_跟踪报告.html"),"20261211_181734 · 离线回放 · 方向右 · 阈值 24",rows),"sample report");
                    require(saveSimulation(target.filePath("手推150帧_传送时序模拟.csv"),sim,TimingOptions{}),"sample timing");
                    log<<" packets="<<sim.packets.size()<<" min_slack="<<sim.minSlackMs<<" backlog_late="<<delayed.late;
                }
                // Replace two visible images with actual no-joint images, preserving timestamps.
                auto interrupted=std::vector<RecordedFrame>(frames.begin()+45,frames.begin()+57);
                interrupted[4].imagePath=frames.at(110).imagePath;
                interrupted[5].imagePath=frames.at(111).imagePath;
                const auto test=analyzeTracks(interrupted,{200,1687,1,24,598,1984});
                require(test[4].toObject()["review"]=="lost" && test[4].toObject()["search"]=="retry","occlusion");
                require(test[6].toObject()["reason"]=="track_pending" && test[7].toObject()["reason"]=="track_pending"
                       && test[8].toObject()["review"]=="reacquired" && test[9].toObject()["search"]=="local","recovery");
                for(const auto &item:test)require(item.toObject()["review"]!="end_review","short dropout");
                log<<" two-frame loss + recovery OK";
            }
            if (name.contains("_181210_")) {
                const auto fixed = refitRecording(folder, frames, 1);
                for (int i=0;i<fixed.size();++i)
                    for(auto key:{"u","v"}) require(fixed[i].toObject()[key]==rows[i].toObject()[key],"auto vs explicit");
                int valid = 0;
                for (const auto &r : fixed)
                    valid += r.toObject()["u"].isDouble();
                require(valid == 30 && !replayStart(fixed).candidate, "direction change");
                require(stableCount==28,"auto recovery stable count");
                log << " auto direction hits=" << valid;
            }
        }
        log << Qt::endl;
    }
    log<<"Automatic candidate checks: dual "<<dualFrames<<" single "<<singleFrames<<Qt::endl;
    require(dualFrames>=121 && singleFrames>=340,"missing region tests");
    require(cases >= 7, "missing recordings");
    const auto scans = loadRecordedFrames(app.arguments().at(2));
    const auto legacy = replayFrames(scans,26,50,{});
    log << "Legacy " << legacy["candidate_frame"].toInt() << "/" << legacy["confirmation_frame"].toInt() << Qt::endl;
    require(legacy["entry_method"]=="折点位置变化" && legacy["candidate_frame"].toInt()==38 &&
            legacy["confirmation_frame"].toInt()==40, "legacy regression");
    if (scans.front().number<=6 && scans.back().number>=65) {
        for(const auto &[first,last,expected] : std::vector<std::array<int,3>>{
                {6,30,0},{13,38,0},{16,40,38},{21,45,38},{26,50,38},{31,55,38},{33,58,38},{36,60,0},{41,65,0}}) {
            const auto result=replayFrames(scans,first,last,{});
            log<<"window "<<first<<"-"<<last<<" "<<result["status"].toString()<<Qt::endl;
            require(result["candidate_frame"].toInt()==expected &&
                    result["confirmation_frame"].toInt()==(expected?40:0),"window mismatch");
        }
    }
}
