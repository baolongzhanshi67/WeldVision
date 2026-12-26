#pragma once
#include "live_experiment.h"
#include "vertical_cloud.h"
#include <QtWidgets>

class CloudView;
class CloudPanel final : public QWidget {
public:
    CloudPanel(std::function<void()> start,std::function<QString()> root);
    std::function<void(const vertical::Result &,bool)> preview;
    int outputUser()const{return reference.value();}
    int frameLimit()const{return limit.value();}
    void setCapturing(bool busy);
    void started();
    void progress(const ExperimentFrame &f);
    void matched(const alignment::Output &o);
    void saveMatches(ExperimentSummary &r);
    void finished(QString dir,QString message,bool success);
private:
    friend struct WorkbenchTests;
    void run(QStringList paths);
    void add(QStringList paths);
    QStringList layers,pending;
    QSpinBox reference;
    QCheckBox append;
    QPushButton plan,remove;
    QComboBox order;
    QLabel layerInfo;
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
    vertical::PoseStats stats;
    int lastThreshold=0,lastDirection=0;
    bool busy=false,loading=false;
    QImage still;
};
