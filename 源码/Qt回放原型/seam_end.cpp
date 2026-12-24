#include "seam_end.h"
#include <QDir>
#include <QJsonDocument>
#include <QSaveFile>
#include <algorithm>
#include <cmath>

namespace seam {
namespace {
cv::Vec3d vec(ScanPosition p){return {p.x,p.y,p.z};}
bool adjacent(const alignment::Observation &a,const alignment::Observation &b){
    const auto dt=b.time.target-a.time.target;
    return b.index==a.index+1 && ((b.deviceId>a.deviceId&&b.deviceId-a.deviceId==1)||
        (a.deviceId==65535&&b.deviceId==1)) && dt>0 && dt<=350*alignment::ms &&
        b.time.host>a.time.host && b.time.host-a.time.host<=350*alignment::ms;
}
}
bool EndConfig::valid() const {
    const double length=cv::norm(vec(end)-vec(start));
    return std::isfinite(length)&&radius>=1&&radius<=100&&length>radius;
}
QJsonObject EndConfig::json() const {
    QJsonObject obj{{"coordinate_frame",userIndex<0?"base":"user"},{"radius_mm",radius},{"missing_frames",lossFrames},
            {"min_approach_mm",minApproach},{"min_scan_advance_mm",minAdvance},
            {"rough_start_mm",QJsonArray{start.x,start.y,start.z}},
            {"rough_end_mm",QJsonArray{end.x,end.y,end.z}}};
    if(userIndex>=0)obj["user_index"]=userIndex;
    return obj;
}
EndDetector::EndDetector(EndConfig settings):config(settings),goal(vec(settings.end)){
    direction=goal-vec(settings.start);
    if(settings.valid())direction*=1./cv::norm(direction);
}

void EndDetector::cancel(int through,const QString &why){
    if(confirmed())return;
    ignoreThrough=std::max(ignoreThrough,through);
    point.reset();path.clear();missing=0;
    if(lastStable<=through)lastStable=0;
    note=why;
}
bool EndDetector::observe(int index,bool stablePoint,bool clearLoss){
    if(confirmed()||!config.valid())return false;
    if(stablePoint){
        if(lastStable&&index!=lastStable+1)cancel(index-1,"折点恢复，重新跟踪");
        lastStable=index;
    }else if(!clearLoss){
        if(lastStable)cancel(index,"折点未判稳或条纹不明确");
    }else if(lastStable&&index>lastStable&&index-lastStable<=lossFrames)return true;
    return false;
}

bool EndDetector::matched(const alignment::Output &s){
    const auto &v=s.input;
    if(confirmed()||!config.valid()||v.index<=ignoreThrough)return false;
    auto reject=[&](const QString &why){cancel(v.index,why);return false;};
    if(s.status!="ok"||!s.pose)return reject("位姿无效 · "+alignment::explanation(s.status));
    if(s.userIndex!=config.userIndex)return reject("粗终点与测量点坐标系不一致");
    const bool continuous=previous.index&&adjacent(previous,v);
    previous=v;
    if(!v.probe){
        if(!s.point()||v.event!="track_stable")return reject("缺少稳定点");
        const auto p=*s.point();
        if(!continuous||missing||(!path.empty()&&(p-path.back()).dot(direction)<-.5))path.clear();
        missing=0;
        path.push_back(p);
        if(path.size()>12)path.pop_front();
        distance=cv::norm(p-goal);
        travel=(p-path.front()).dot(direction);
        point=s;
        note=QString("距粗终点 %1 mm").arg(distance,0,'f',1);
        if(distance<=config.radius)note+=path.size()>=3&&travel>=minApproach?" · 已进入终点范围":" · 等待向前运动";
        return false;
    }
    if(!point)return false;
    if(!continuous)return reject("帧号或时间不连续");
    if(distance>config.radius)return reject(QString("失点距粗终点 %1 mm，超出范围").arg(distance,0,'f',1));
    if(path.size()<3||travel<minApproach)return reject("向粗终点前进的证据不足");
    // Test continued scan motion using the same tool-relative reference.
    // It is never recorded as a measured weld point.
    const auto &p=*point->point();
    const auto reference=point->pose->inv(cv::DECOMP_SVD)*cv::Vec4d(p[0],p[1],p[2],1.);
    const auto moved=(*s.pose)*reference;
    const double advance=(cv::Vec3d(moved[0],moved[1],moved[2])-p).dot(direction);
    if(!std::isfinite(advance)||advance<-.5)return reject("扫描反向或位姿异常");
    ++missing;
    note=QString("终点复核 %1 / %2").arg(missing).arg(lossFrames);
    if(missing<lossFrames)return false;
    if(advance<minAdvance)return reject("折点消失后未继续向前扫描");
    const auto &last=point->input;
    note=QString("自动确认终点 · 第 %1 帧末点，第 %2 帧确认 · %7 XYZ (%3, %4, %5) mm · 距粗终点 %6 mm")
        .arg(last.index).arg(v.index).arg(p[0],0,'f',3).arg(p[1],0,'f',3).arg(p[2],0,'f',3).arg(distance,0,'f',2)
        .arg(config.userIndex<0?QString("基座"):QString("用户系 %1").arg(config.userIndex));
    result={{"event","auto_end"},{"index",last.index},{"frame_id",qint64(last.deviceId)},
            {"target_ns",last.time.target},{"confirmation_index",v.index},{"confirmation_frame_id",qint64(v.deviceId)},
            {"confirmation_target_ns",v.time.target},{"output_ns",s.emitted},{"distance_mm",distance},
            {"approach_mm",travel},{"scan_advance_mm",advance},{"x_mm",p[0]},{"y_mm",p[1]},{"z_mm",p[2]}};
    return true;
}

QJsonObject EndDetector::record() const {
    auto obj=result;
    obj["confirmed"]=confirmed();obj["summary"]=note;
    obj["settings"]=config.json();obj["coordinate_frame"]=config.userIndex<0?"base":"user";
    if(config.userIndex>=0)obj["user_index"]=config.userIndex;
    obj["motion_control"]=false;
    if(!confirmed())obj["event"]="unconfirmed";
    return obj;
}
bool EndDetector::save(const QString &folder) const {
    if(folder.isEmpty())return false;
    QSaveFile f(QDir(folder).filePath("seam_end.json"));
    const auto bytes=QJsonDocument(record()).toJson();
    return f.open(QIODevice::WriteOnly)&&f.write(bytes)==bytes.size()&&f.commit();
}
QString recordedEnd(const QString &folder){
    if(folder.isEmpty())return {};
    QFile f(QDir(folder).filePath("seam_end.json"));
    if(!f.open(QIODevice::ReadOnly))return {};
    const auto o=QJsonDocument::fromJson(f.read(16384)).object();
    if(!o["confirmed"].isBool())return "原终点记录无法读取";
    return (o["confirmed"].toBool()?QString("原采集 · "):QString("原采集未自动确认 · "))+o["summary"].toString().left(240);
}
}
