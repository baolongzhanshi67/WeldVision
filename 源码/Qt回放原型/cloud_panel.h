#pragma once
#include "live_experiment.h"
#include "vertical_cloud.h"
#include <QtWidgets>

class CloudView;
class CloudPanel final : public QWidget {
public:
    CloudPanel(std::function<void()> start,std::function<QString()> root);
    int frameLimit()const{return limit.value();}
    void setCapturing(bool busy);
    void started();
    void progress(const ExperimentFrame &f);
    void matched(const alignment::Output &o);
    void saveMatches(ExperimentSummary &r);
    void finished(QString dir,QString message,bool success);
private:
    void run(QString path);
    void showStripe(const QImage &image);
    void refresh();
    std::function<QString()> output;
    QFutureWatcher<vertical::Result> job;
    QSpinBox limit,threshold;
    QComboBox direction;
    QPushButton record,save,reopen;
    QLabel message,summary;
    QCheckBox single;
    QWidget *controls;
    CloudView *view;
    QTableWidget sections;
    QByteArray matches;
    int good=0,total=0,lastThreshold=0,lastDirection=0;
    bool busy=false,loading=false;
    QString previous,lastPath;
    QImage still;
};
