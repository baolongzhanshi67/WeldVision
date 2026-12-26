#pragma once
#include "run_log.h"
#include <array>
#include <functional>
#include <optional>

class RobotPanel final : public QWidget {
public:
    RobotPanel(RunLog *log,QLabel *header);
    ~RobotPanel() override;
    void requestMatrices(bool on){wantMatrix=on;paired=false;eyeUser=-1;matrixSample={};}
    void requestEyeMatrices(int index,bool both=false){wantMatrix=true;paired=both;eyeUser=index;matrixSample={};}
    int userNumber() const {return userIndex.value();}
    std::function<void(const QJsonObject&)> onMatrix;
    std::function<void()> onLoss;
    QJsonObject matrixReading() const {return matrixSample;}
    int toolNumber() const {return tool.value();}
    QString controller() const {return address.text().trimmed()+":"+QString::number(port.value());}
    bool online() const {return samples>0&&!failed&&!stopping&&reader.state()==QProcess::Running;}
    int interval() const {return period.value();}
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
    QComboBox display;
    QSpinBox userIndex;
    QLabel displayNote;
    QPushButton connectButton,disconnectButton,checkButton;
    QLabel info,mode,flags,raw,received,timing,count,fileInfo,toolLabel;
    std::array<QLabel,6> values;
    QProcess reader;
    QTimer poll,watchdog,stale;
    QFile csv;
    QString folder,endpoint;
    bool wantMatrix=false,paired=false;
    int eyeUser=-1;
    QJsonObject matrixSample;
    int samples=0;
    std::optional<quint32> previous;
    bool checking=false,stopping=false,success=false,failed=false,waiting=false;
};
