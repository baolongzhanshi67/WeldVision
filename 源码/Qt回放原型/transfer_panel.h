#pragma once
#include "trajectory_link.h"
#include "run_log.h"
#include "live_experiment.h"
#include <QTcpServer>

class TransferPanel : public QWidget {
public:
    TransferPanel(RunLog *log,QLabel *badge);
    ~TransferPanel() override;
    bool canRun(int outputMode);
    void setMeasuring(bool value);
    void begin(const ExperimentSettings &cfg);
    void openLog(const QString &folder);
    void sendPoint(const alignment::Output &o);
    void fail(const QString &reason);
    void finish(ExperimentSummary &result,const QJsonObject &end,bool manual,bool stopped);
private:
    friend struct WorkbenchTests;
    wire::Link link;
    QTcpServer server;
    QPointer<QTcpSocket> receiver;
    QPointer<RunLog> log;
    QPointer<QLabel> badge;
    QLabel state,stats;
    QLineEdit address,name;
    QSpinBox port;
    QComboBox mode;
    QPushButton arm,off,self,open;
    QTableWidget table;
    bool measuring=false,requested=false,testing=false,starting=false;
    int toolNumber=0;
    QString clockName,previous,sessionLabel;
    bool historical=false;
    void connectOnce(bool demo);
    void refresh();
    void receive(const QJsonObject &item,int ms);
    void closeServer();
};
