#pragma once
#include "trajectory_plan.h"
#include <QtWidgets>
#include <functional>
class PlanView;
class PlanPanel : public QWidget {
public:
    explicit PlanPanel(std::function<QJsonObject()> selected);
    void begin(int user,int seam,int tool);
    void append(const planning::Sample &point);
    void finish();
    void setSources(std::vector<planning::Input> items);
private:
    friend struct WorkbenchTests;
    planning::Window buffer;
    std::vector<planning::Input> sources;
    planning::Input input;
    planning::Options options;
    planning::Plan plan;
    PlanView *view;
    QWidget *graph;
    QComboBox source,rate;
    QPushButton play,save,follow;
    QLabel summary,info,values,liveCount,notice;
    QSlider slider;
    QTimer timer,refresh;
    QElapsedTimer elapsed;
    QDoubleSpinBox spacing,speed,acceleration,angular,work,lead,roll,azimuth;
    QSpinBox smooth;
    double time=0;
    bool tracking=false,active=false,dirty=false;
    QString load(const QString &file);
    void rebuild();
    void tick(double t);
    void updateWindow();
    void pause();
    void demo();
    bool write(const QString &path);
};
