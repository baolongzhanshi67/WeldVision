#include "base_sync.h"
#include <QDir>
#include <QFileInfo>
#include <QJsonDocument>
#include <opencv2/calib3d.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace alignment {
namespace {
qint64 midpoint(qint64 lo,qint64 hi){return lo+(hi-lo)/2;}
qint64 delta(quint64 ticks,quint64 ref,quint64 hz){
    const double dt=double(ticks>=ref?ticks-ref:ref-ticks)/double(hz);
    if(!std::isfinite(dt)||dt>3600.)return 3601LL*1000000000;
    return qRound64(dt*1.e9)*(ticks>=ref?1:-1);
}
QString n(double v){return QString::number(v,'f',6);}
QString id(qint64 v){return v?QString::number(v):QString();}
bool append(QFile &f,const QByteArray &b){return f.write(b)==b.size()&&f.flush();}
}
bool Clock::sample(Anchor a,quint64 hz){
    if(!hz||!a.tick||a.begin<=0||a.end<a.begin||a.end-a.begin>20*ms)return false;
    if(anchor.tick){
        const auto shift=midpoint(a.begin,a.end)-midpoint(anchor.begin,anchor.end);
        if(shift<0||a.tick<=anchor.tick||std::abs(delta(a.tick,anchor.tick,hz)-shift)>12*ms){
            broken=true;return false;
        }
    }
    anchor=a;return true;
}
FrameStamp Clock::frame(quint64 ticks,quint64 hz,qint64 host,Source source,qint64 advance){
    FrameStamp f{ticks,hz,host,host,anchor,{}};
    if(source==Source::CameraClock){
        if(!hz||!anchor.tick)f.error="no_clock";
        else if(broken||!ticks||(previous&&ticks<=previous)){broken=true;f.error="clock_jump";}
        else if(host-anchor.end>15000*ms)f.error="clock_expired";
        else{
            f.target=midpoint(anchor.begin,anchor.end)+delta(ticks,anchor.tick,hz);
            if(f.target>host+3*ms||host-f.target>350*ms)f.error="clock_range";
        }
        previous=ticks;
    }
    f.target-=advance;
    if(f.error.isEmpty()&&f.target<=last)f.error="clock_order";
    if(f.error.isEmpty())last=f.target;
    return f;
}
eye::Pose interpolate(const eye::Pose &a,const eye::Pose &b,double alpha){
    if(!std::isfinite(alpha)||alpha<0.||alpha>1.)throw std::invalid_argument("no extrapolation");
    eye::check(a);eye::check(b);
    const auto ra=a.get_minor<3,3>(0,0),rb=b.get_minor<3,3>(0,0);
    cv::Vec3d w;
    cv::Rodrigues(ra.t()*rb,w);
    cv::Matx33d inc;
    cv::Rodrigues(w*alpha,inc);
    const auto R=ra*inc;
    eye::Pose p=eye::Pose::eye();
    for(int i=0;i<3;i++){
        for(int j=0;j<3;j++)p(i,j)=R(i,j);
        p(i,3)=a(i,3)+alpha*(b(i,3)-a(i,3));
    }
    eye::check(p);return p;
}
QString explanation(const QString &s){
    if(s=="ok")return "基座";
    if(s=="no_clock")return "未能锁存相机时钟";
    if(s=="clock_expired")return "相机时钟校准过期";
    if(s.startsWith("clock_"))return "相机时间异常";
    if(s=="disconnected")return "机器人断线，需重启本次任务";
    if(s=="frame_identity")return "用户系号或示教器当前工具不符";
    if(s=="identity")return "控制器或工具号不符";
    if(s=="state")return "暂停或急停";
    if(s=="no_matrix")return "位姿读取失败";
    if(s=="late_pose")return "位姿延迟过大";
    if(s=="gap")return "位姿间隔过大或不连续";
    if(s=="before")return "缺前一条位姿";
    if(s=="timeout")return "等待后一条位姿超时";
    if(s=="jump")return "位姿突变";
    if(s=="deadline")return "起点坐标超出 5 秒";
    if(s=="write")return "输出文件写入失败";
    if(s=="cancelled")return "任务中断";
    return s;
}

void Session::enableComparison(int user){
    if(opened||secondary||user<0||user>128||(userIndex>=0&&userIndex!=user))
        throw std::invalid_argument("invalid comparison frame");
    other=std::make_unique<Session>(hand,userIndex<0?user:-1);
    other->secondary=true;
}
void Session::open(const QString &dir){
    if(opened||!ioError.isEmpty())return;
    QDir d(dir);
    auto init=[&](QFile &f,const QString &name,const QByteArray &header){
        f.setFileName(d.filePath(name));
        if(!f.open(QIODevice::WriteOnly|QIODevice::NewOnly)||(!header.isEmpty()&&!append(f,header)))
            ioError="无法写入 "+name;
    };
    QByteArray header="index,frame_id,event,status,camera_ticks,camera_hz,host_receive_ns,anchor_tick,anchor_begin_ns,anchor_end_ns,target_ns,left_seq,left_ns,left_rtt_ns,right_seq,right_ns,right_rtt_ns,span_ms,alpha,output_ns,latency_ms,camera_x_mm,camera_y_mm,camera_z_mm,base_x_mm,base_y_mm,base_z_mm\n";
    if(userIndex>=0)header.replace("base_","user_");
    if(other){
        other->open(dir);
        init(comparison,"coordinates.csv","index,frame_id,event,target_ns,camera_x_mm,camera_y_mm,camera_z_mm,base_x_mm,base_y_mm,base_z_mm,user_index,user_x_mm,user_y_mm,user_z_mm,base_status,user_status\n");
        if(!other->ioError.isEmpty())ioError=other->ioError;
    }
    const QString suffix=secondary?(userIndex<0?"_base":"_user"):"";
    init(matches,"time_match"+suffix+".csv",header);
    init(points,userIndex<0?"base_points.csv":"user_points.csv","order,index,frame_id,event,target_ns,x_mm,y_mm,z_mm,coordinate_frame,output_ns,span_ms,latency_ms\n");
    init(poses,"robot_sync"+suffix+".jsonl",{});
    opened=true;
    for(const auto &bytes:preRoll)if(!append(poses,bytes))ioError="无法写入 robot_sync.jsonl";
    preRoll.clear();
}
void Session::record(QJsonObject o){
    const auto bytes=QJsonDocument(o).toJson(QJsonDocument::Compact)+'\n';
    if(!opened){
        preRoll.push_back(bytes);
        if(preRoll.size()>64)preRoll.pop_front();
    }else if(ioError.isEmpty()&&!append(poses,bytes))ioError="无法写入 robot_sync.jsonl";
}
void Session::disconnect(QString why){
    if(other)other->disconnect(why);
    if(ended.isEmpty())ended=why;
    history.clear();lastFault=ended;
}
void Session::ingest(const QJsonObject &raw,qint64 now){
    if(!other){ingestOne(raw,now);return;}
    auto user=raw;
    auto base=user.take("base_sample").toObject();
    for(auto key:{"tool","controller","seq"})base[key]=raw[key];
    // Each SDK query retains its own begin/end times, tool checks and interpolation.
    (userIndex<0?this:other.get())->ingestOne(base,now);
    (userIndex<0?other.get():this)->ingestOne(user,now);
}
void Session::ingestOne(const QJsonObject &o,qint64 now){
    if(!ended.isEmpty())return;
    Pose p;
    p.seq=o["seq"].toInteger();
    const qint64 begin=o["matrix_begin_ns"].toInteger(),end=o["matrix_end_ns"].toInteger();
    const auto bits=o["bits"].toInteger(-1);
    if(o["tool"].toInt()!=hand.tool||o["controller"].toString()!=hand.controller){
        disconnect("identity");return;
    }
    if(o["matrix_user"].toInt(-1)!=userIndex||
       (userIndex>=0&&(o["active_tool"].toInt(-1)!=hand.tool||o.contains("matrixError")))){
        history.clear();lastFault=ended="frame_identity";return;
    }
    if(begin<=0||end<begin||end>now+ms||(!history.empty()&&begin<=history.back().at)){
        history.clear();p.at=now;p.error="late_pose";
    }else{
        p.at=midpoint(begin,end);p.rtt=end-begin;
        p.bits=bits;
        if(p.rtt>maxRoundTrip||now-end>150*ms||o["totalUs"].toInteger()>150000)p.error="late_pose";
        else{
            try{p.matrix=eye::matrix(o[userIndex<0?"base_from_tool":"user_from_tool"]);}
            catch(const std::exception&){p.error="no_matrix";}
        }
    }
    lastFault=p.error;
    auto log=o;log["match_status"]=p.error.isEmpty()?QString("ok"):p.error;log["midpoint_ns"]=p.at;
    record(log);
    history.push_back(p);
    while(history.size()>64)history.pop_front();
}
void Session::submitFramePose(const FrameStamp &time,int index,quint64 deviceId){
    submit({time,index,deviceId,"frame_pose",{},0,true});
}
void Session::submit(Observation v){
    if(other)other->submit(v);
    if(v.time.target<=lastTarget&&v.time.error.isEmpty())v.time.error="clock_order";
    // A confirmed start can refer back across previews and pose-only frames.
    if(v.time.error.isEmpty()&&v.event!="preview"&&v.event!="frame_pose")lastTarget=v.time.target;
    queue.push_back(std::move(v));
}
void Session::write(const Output &o){
    if(!opened||!ioError.isEmpty())return;
    const auto &v=o.input;
    const auto &t=v.time;
    const auto &a=o.left,&b=o.right;
    const auto span=a.seq&&b.seq?n(double(b.at-a.at)/ms):QString();
    const auto lag=t.error.isEmpty()?n(double(o.emitted-t.target)/ms):QString();
    QStringList row{QString::number(v.index),QString::number(v.deviceId),v.event,o.status,
        QString::number(t.ticks),QString::number(t.hz),id(t.host),QString::number(t.anchor.tick),
        id(t.anchor.begin),id(t.anchor.end),t.error.isEmpty()?id(t.target):QString(),
        id(a.seq),id(a.at),id(a.rtt),id(b.seq),id(b.at),id(b.rtt),span,o.pose?n(o.ratio):QString(),
        id(o.emitted),lag};
    for(double c:{v.camera.x,v.camera.y,v.camera.z})row<<(v.probe?QString():n(c));
    for(int i=0;i<3;++i)row<< (o.point()?n((*o.point())[i]):QString());
    if(!append(matches,(row.join(',')+'\n').toUtf8())){ioError="无法写入 time_match.csv";return;}
    if(o.point()&&!o.preview()){
        QStringList xyz{QString::number(accepted+1),row[0],row[1],v.event,id(t.target),row[24],row[25],row[26],
            userIndex<0?QString("base"):QString("user_%1").arg(userIndex),id(o.emitted),span,lag};
        if(!append(points,(xyz.join(',')+'\n').toUtf8()))ioError="无法写入 "+QFileInfo(points).fileName();
    }
}
void Session::writePair(const Output &base,const Output &user){
    const auto &v=base.input;
    if(!opened||v.probe||!ioError.isEmpty())return;
    if(v.index!=user.input.index||v.deviceId!=user.input.deviceId||v.time.target!=user.input.time.target){
        ioError="双坐标帧号或时刻不一致";return;
    }
    QStringList fields{QString::number(v.index),QString::number(v.deviceId),v.event,
        v.time.error.isEmpty()?id(v.time.target):QString(),n(v.camera.x),n(v.camera.y),n(v.camera.z)};
    for(int i=0;i<3;++i)fields<<(base.base?n((*base.base)[i]):QString());
    fields<<QString::number(user.userIndex);
    for(int i=0;i<3;++i)fields<<(user.user?n((*user.user)[i]):QString());
    fields<<base.status<<user.status;
    if(!append(comparison,(fields.join(',')+'\n').toUtf8()))ioError="无法写入 coordinates.csv";
}
void Session::poll(qint64 now,const std::function<void(const Output&)> &receive){
    if(!other){pollOne(now,receive);return;}
    other->pollOne(now,[&](const Output &o){secondaryRows.push_back(o);});
    if(!other->ioError.isEmpty())ioError=other->ioError;
    pollOne(now,[&](const Output &o){primaryRows.push_back(o);receive(o);});
    while(!primaryRows.empty()&&!secondaryRows.empty()){
        auto &a=primaryRows.front(),&b=secondaryRows.front();
        if(userIndex<0)writePair(a,b);else writePair(b,a);
        primaryRows.pop_front();secondaryRows.pop_front();
    }
}
void Session::pollOne(qint64 now,const std::function<void(const Output&)> &receive){
    while(!queue.empty()){
        Output r;r.userIndex=userIndex;r.input=queue.front();r.emitted=now;
        const auto &t=r.input.time;
        if(!ioError.isEmpty())r.status="write";
        else if(!ended.isEmpty())r.status=ended;
        else if(!t.error.isEmpty())r.status=t.error;
        else if(r.input.deadline&&now>r.input.deadline)r.status="deadline";
        else if(now-t.host>maxAge)r.status="timeout";
        else{
            auto next=std::lower_bound(history.begin(),history.end(),t.target,[](const Pose &a,qint64 target){return a.at<target;});
            if(next==history.end())return;
            if(next==history.begin()&&next->at!=t.target)r.status="before";
            else{
                const auto &b=*next;
                const auto &a=b.at==t.target?b:*std::prev(next);
                r.left=a;r.right=b;
                if(!a.error.isEmpty()||!b.error.isEmpty())r.status=a.error.isEmpty()?b.error:a.error;
                else if(a.at!=b.at&&(b.seq!=a.seq+1||b.at-a.at>maxSpan))r.status="gap";
                else if(eye::angle(a.matrix,b.matrix)>90||eye::distance(a.matrix,b.matrix)>500)r.status="jump";
                else{
                    r.ratio=b.at==a.at?0.:double(t.target-a.at)/double(b.at-a.at);
                    const auto &v=r.input.camera;
                    try{
                        auto p=interpolate(a.matrix,b.matrix,r.ratio);
                        if(!r.input.probe){
                            auto &xyz=userIndex<0?r.base:r.user;
                            xyz=eye::toReference(hand,p,hand.tool,hand.controller,{v.x,v.y,v.z});
                        }
                        r.pose=p;r.status="ok";
                    }catch(const std::exception &){r.status="no_matrix";}
                }
            }
        }
        write(r);
        if(!ioError.isEmpty()){r.status="write";r.base.reset();r.user.reset();}
        if(r.preview()&&r.point())++previews;
        if(!r.input.probe&&!r.preview()){if(r.point())++accepted;else ++skipped;}
        queue.pop_front();
        receive(r);
    }
}
}
