#pragma once
#include "hand_eye.h"
#include <QFile>
#include <deque>
#include <memory>
#include <functional>
#include <chrono>

namespace alignment {
constexpr qint64 ms=1000000;
constexpr qint64 maxSpan=450*ms,maxRoundTrip=80*ms,maxAge=750*ms;
inline qint64 nanos(std::chrono::steady_clock::time_point t=std::chrono::steady_clock::now()){
    return std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count();
}
enum class Source { CameraOnly, CameraClock, Arrival };
struct Anchor { quint64 tick=0; qint64 begin=0,end=0; };
struct FrameStamp {
    quint64 ticks=0,hz=0;
    qint64 host=0,target=0;
    Anchor anchor;
    QString error;
};
class Clock {
    Anchor anchor;
    qint64 last=0;
    quint64 previous=0;
    bool broken=false;
public:
    bool sample(Anchor a,quint64 hz);
    FrameStamp frame(quint64 ticks,quint64 hz,qint64 host,Source source,qint64 advance);
};
struct Observation {
    FrameStamp time;
    int index=0;
    quint64 deviceId=0;
    QString event;
    ScanPosition camera{};
    qint64 deadline=0;
    bool probe=false; // Check pose continuity without inventing a weld point.
};
struct Pose {
    qint64 at=0,rtt=0,seq=0;
    eye::Pose matrix=eye::Pose::eye();
    QString error;
    qint64 bits=-1;
};
struct Output {
    Observation input;
    std::optional<cv::Vec3d> base;
    std::optional<eye::Pose> pose;
    QString status;
    Pose left,right;
    QString stateNote() const {
        if(!pose)return {};
        if((left.bits>=0&&(left.bits&4))||(right.bits>=0&&(right.bits&4)))return "急停标志";
        if(left.bits<0||right.bits<0)return "状态未知";
        return ((left.bits|right.bits)&2)?QString("暂停标志"):QString();
    }
    bool preview() const {return input.event=="preview";}
    double ratio=0;
    qint64 emitted=0;
    int userIndex=-1;
    std::optional<cv::Vec3d> user;
    const std::optional<cv::Vec3d> &point() const {return userIndex<0?base:user;}
};
QString explanation(const QString &status);
eye::Pose interpolate(const eye::Pose &a,const eye::Pose &b,double alpha);
class Session {
    HandEye hand;
    std::deque<Pose> history;
    std::deque<Observation> queue;
    QString ended;
    qint64 lastTarget=0;
    QFile matches,points,poses,comparison;
    std::unique_ptr<Session> other;
    bool secondary=false;
    std::deque<Output> primaryRows,secondaryRows;
    void ingestOne(const QJsonObject &raw,qint64 now);
    void pollOne(qint64 now,const std::function<void(const Output&)> &receive);
    void writePair(const Output &base,const Output &user);
    std::deque<QByteArray> preRoll;
    bool opened=false;
    void write(const Output &out);
    void record(QJsonObject o);
public:
    const int userIndex;
    QString frameName() const {return userIndex<0?QString("基座"):QString("用户系 %1").arg(userIndex);}
    explicit Session(const HandEye &v,int user=-1):hand(v),userIndex(user){}
    // Only the selected session drives the UI, planner, end detector and optional base link.
    void enableComparison(int user);
    const Session *companion() const {return other.get();}
    void open(const QString &dir);
    void ingest(const QJsonObject &raw,qint64 now);
    void disconnect(QString why="disconnected");
    void submit(Observation point);
    // Record matching evidence for a frame with no usable 3D measurement.
    void submitFramePose(const FrameStamp &time,int index,quint64 deviceId);
    void poll(qint64 now,const std::function<void(const Output&)> &receive);
    bool pending() const {return !queue.empty()||(other&&other->pending());}
    int accepted=0,skipped=0,previews=0;
    QString ioError,lastFault;
};
}
