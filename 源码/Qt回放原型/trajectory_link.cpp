#include "trajectory_link.h"
#include <QDateTime>
#include <QDir>
#include <QJsonDocument>
#include <QNetworkProxy>
#include <QUuid>
#include <chrono>
#include <cmath>

namespace wire {
namespace {
constexpr int maxWait=1000;
qint64 now(){
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}
QByteArray encode(const QJsonObject &o){return QJsonDocument(o).toJson(QJsonDocument::Compact)+'\n';}
}
Link::Link(){
    socket.setProxy(QNetworkProxy::NoProxy);
    socket.setReadBufferSize(4097);
    timeout.setSingleShot(true);
    timeout.setTimerType(Qt::PreciseTimer);
    connect(&timeout,&QTimer::timeout,this,[this]{
        cancel(waiting?"等待接收确认超时":"连接超时");
    });
    connect(&socket,&QTcpSocket::connected,this,[this]{
        if(phase!=Connecting)return;
        socket.setSocketOption(QAbstractSocket::LowDelayOption,1);
        enqueue("hello",{{"test",test}});
    });
    connect(&socket,&QTcpSocket::readyRead,this,[this]{read();});
    connect(&socket,&QTcpSocket::errorOccurred,this,[this]{cancel("TCP 异常 · "+socket.errorString());});
    connect(&socket,&QTcpSocket::disconnected,this,[this]{cancel("接收端断线");});
}
Link::~Link(){
    changed={};accepted={};
    cancel("工作台退出");
    socket.disconnect(this);
    socket.abort();
}
void Link::update(State value,const QString &text){
    phase=value;detail=text;
    if(changed)changed();
}
void Link::open(const QHostAddress &host,quint16 port,const QString &seamId,bool demo){
    if(busy())return;
    socket.abort();timeout.stop();
    file.close();file.setFileName({});
    id=QUuid::createUuid().toString(QUuid::WithoutBraces);
    name=seamId.trimmed();test=demo;
    peer=host.toString()+":"+QString::number(port);
    next=points=received=0;last={};queue.clear();waiting=false;
    if(!port||host.protocol()!=QAbstractSocket::IPv4Protocol||!host.toIPv4Address()||
       host.isMulticast()||host==QHostAddress::Broadcast||name.isEmpty()||name.size()>64||
       (test&&!host.isLoopback())){
        update(Failed,"请核对接收地址、端口和焊缝编号");return;
    }
    update(Connecting,"连接并核对协议中");
    timeout.start(3000);
    socket.connectToHost(host,port);
}
bool Link::log(const QString &event,const QJsonObject &data){
    if(!file.isOpen())return true;
    auto bytes=encode({{"utc",QDateTime::currentDateTimeUtc().toString(Qt::ISODateWithMs)},
                       {"event",event},{"session",id},{"peer",peer},{"data",data}});
    return file.write(bytes)==bytes.size()&&file.flush();
}
void Link::cancel(const QString &reason){
    if(!busy())return;
    phase=Failed;timeout.stop();
    log("failed",{{"reason",reason},{"acked_points",received},{"pending",queued()}});
    file.close();queue.clear();waiting=false;
    socket.abort();
    update(Failed,reason+" · 已停止发送");
}
void Link::begin(const QString &directory,bool start,int tool,const QString &clock){
    if(phase!=Ready)return;
    file.setFileName(QDir(directory).filePath("transmission.jsonl"));
    if(directory.isEmpty()||!file.open(QIODevice::WriteOnly|QIODevice::NewOnly)){
        cancel("无法创建发送记录");return;
    }
    isStart=start;
    update(Streaming,"正在发送");
    enqueue("begin",{{"mode",start?"start":"track"},{"seam_id",name},{"test",test},
        {"coordinate_frame","base"},{"unit","mm"},{"tool",tool},{"clock",clock}});
}
void Link::point(int index,quint64 frame,qint64 target,double x,double y,double z){
    if(phase!=Streaming)return;
    const int previous=last["index"].toInt();
    if(index<=previous||target<=last["target_ns"].toString().toLongLong()||
       !std::isfinite(x)||!std::isfinite(y)||!std::isfinite(z)||(isStart&&points)){
        cancel("轨迹点无效或顺序异常");return;
    }
    const auto oldFrame=last["frame_id"].toString().toULongLong();
    const bool adjacent=frame==oldFrame+1||(oldFrame==65535&&frame==1);
    last={{"order",++points},{"index",index},{"frame_id",QString::number(frame)},
          {"target_ns",QString::number(target)},{"gap",previous>0&&(index!=previous+1||!adjacent)},
          {"x_mm",x},{"y_mm",y},{"z_mm",z}};
    enqueue(isStart?"start":"point",last);
}
void Link::finish(const QString &reason,const QJsonObject &end){
    if(phase!=Streaming)return;
    update(Draining,"等待接收端确认");
    if(!end.isEmpty()){
        if(isStart||!points||!end["confirmed"].toBool()||end["event"]!="auto_end"||
           end["index"]!=last["index"]||end["target_ns"].toInteger()!=last["target_ns"].toString().toLongLong()||
           end["confirmation_index"].toInt()<=last["index"].toInt()){
            cancel("终点与最后一个轨迹点不一致");return;
        }
        auto event=last;
        event["confirmation_index"]=end["confirmation_index"];
        event["reason"]="auto_end";
        enqueue("end",event);
    }else enqueue("finish",{{"reason",reason},{"count",points}});
}
void Link::enqueue(const QString &type,QJsonObject item){
    if(queue.size()>=32){cancel("待确认消息过多");return;}
    item["protocol"]="WV1";item["session"]=id;item["seq"]=next++;item["type"]=type;
    queue.push_back({item,now()});
    pump();
}
void Link::pump(){
    if(waiting||queue.empty()||!busy())return;
    const auto item=queue.front();
    const auto bytes=encode(item.data);
    if(now()-item.queuedAt>=maxWait){cancel("队列积压，已丢弃未发送消息");return;}
    if(!log("send",item.data)){cancel("发送记录写入失败");return;}
    sentAt=now();waiting=true;
    timeout.start(maxWait);
    if(socket.write(bytes)!=bytes.size()){cancel("TCP 写入失败");return;}
    if(changed)changed();
}
void Link::read(){
    if(!busy())return;
    if(!waiting||queue.empty()||socket.bytesAvailable()>4096){
        cancel("收到超长或未请求的回执");return;
    }
    if(!socket.canReadLine())return;
    const auto line=socket.readLine();
    const auto ack=QJsonDocument::fromJson(line).object();
    const auto item=queue.front().data;
    const auto type=item["type"].toString();
    const auto elapsed=now()-sentAt;
    if(elapsed>=maxWait){cancel("接收确认超时");return;}
    if(socket.bytesAvailable()||ack["protocol"]!="WV1"||ack["type"]!="ack"||
        ack["session"].toString()!=id||ack["seq"]!=item["seq"]||!ack["ok"].toBool()){
        cancel("接收端拒绝或回执不匹配 · 序号 "+QString::number(item["seq"].toInt()));return;
    }
    timeout.stop();queue.pop_front();waiting=false;
    if(type=="start"||type=="point")++received;
    if(!log("ack",{{"seq",ack["seq"]},{"type",type},{"rtt_ms",elapsed}})){
        cancel("回执记录写入失败");return;
    }
    if(accepted)accepted(item,int(elapsed));
    if(type=="hello"){update(Ready,"握手通过 · 仅启用下一次定位");return;}
    if(type=="finish"||type=="end"){
        phase=Complete;file.close();socket.disconnectFromHost();
        update(Complete,type=="end"?"终点已确认接收":isStart&&points?"起点已确认接收":"发送完成 · 未发送终点");
        return;
    }
    pump();
    if(changed)changed();
}
}
