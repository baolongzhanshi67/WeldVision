#pragma once
#include <QFile>
#include <QJsonObject>
#include <QTcpSocket>
#include <QTimer>
#include <deque>
#include <functional>

namespace wire {
// One connection per measurement. At most one unacknowledged record on the wire.
class Link final : public QObject {
public:
    enum State { Idle, Connecting, Ready, Streaming, Draining, Complete, Failed };
    State state() const {return phase;}
    bool busy() const {return phase>=Connecting&&phase<=Draining;}
    int confirmed() const {return received;}
    int count() const {return points;}
    int queued() const {return int(queue.size());}
    QString session() const {return id;}
    QString message() const {return detail;}
    QString logPath() const {return file.fileName();}
    std::function<void()> changed;
    std::function<void(const QJsonObject&,int)> accepted;

    Link();
    ~Link() override;
    void open(const QHostAddress &host,quint16 port,const QString &seamId,bool demo);
    void begin(const QString &directory,bool start,int tool,const QString &clock);
    void point(int index,quint64 frame,qint64 target,double x,double y,double z);
    void finish(const QString &reason,const QJsonObject &end={});
    void cancel(const QString &reason);
private:
    struct Item {QJsonObject data; qint64 queuedAt=0;};
    State phase=Idle;
    QString id,name,detail,peer;
    int next=0,points=0,received=0;
    bool waiting=false,isStart=false,test=false;
    qint64 sentAt=0;
    std::deque<Item> queue;
    QJsonObject last;
    QTcpSocket socket;
    QTimer timeout;
    QFile file;
    void enqueue(const QString &type,QJsonObject obj={});
    void pump();
    void read();
    bool log(const QString &event,const QJsonObject &data);
    void update(State value,const QString &text);
};
}
