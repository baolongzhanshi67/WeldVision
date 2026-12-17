#pragma once
#include "run_log.h"
#include <array>
#include <optional>

class RobotPanel final : public QWidget {
public:
    RobotPanel(RunLog *log,QLabel *header);
    ~RobotPanel() override;
private:
    void begin(bool check);
    void request();
    void consume();
    void receive(const QJsonObject &sample);
    void shutdown();
    void fail(const QString &why);
    void finished();
    void clearReadings();
    void showState(const QString &state,const QString &message,bool alarm=false);
    void openRecord();
    void writeRecord(const QJsonObject &sample);
    void recordError();

    QPointer<RunLog> log;
    QPointer<QLabel> header;
    QLineEdit address;
    QSpinBox port,tool,period;
    QPushButton connectButton,disconnectButton,checkButton;
    QLabel info,mode,flags,raw,received,timing,count,fileInfo,toolLabel;
    std::array<QLabel,6> values;
    QProcess reader;
    QTimer poll,watchdog,stale;
    QFile csv;
    QString folder,endpoint;
    int samples=0;
    std::optional<quint32> previous;
    bool checking=false,stopping=false,success=false,failed=false,waiting=false;
};
