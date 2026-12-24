#include "trajectory_plan.h"
#include <QTemporaryDir>
#include <QFile>
#include <QJsonArray>
#include <stdexcept>
#include <cmath>
using namespace planning;
void checkPlanning(){
    auto check=[](bool ok){if(!ok)throw std::runtime_error("trajectory preview invariant");};
    Options o;o.work=o.lead=0;o.speed=10;o.acceleration=20;o.spacing=.5;
    auto line=build({{0,0,0},{100,0,0}},o);
    check(line.nodes.size()==201&&std::abs(line.nodes.back().time-10.5)<1e-7);
    check(std::abs(line.at(.25).p[0]-.625)<1e-6&&line.at(22).speed==0);
    check(line.at(1).axes(2,2)<-.9999);
    check(!build({{1,1,1},{1,1,1}},o).error.isEmpty());
    check(!build({{1,1,1},{NAN,1,1}},o).error.isEmpty());
    check(!build({{0,0,0},{100000,0,0}},o).error.isEmpty());
    auto shortLine=build({{0,0,0},{0,0,.1}},o);
    check(shortLine.nodes.size()==3&&shortLine.peak<o.speed&&shortLine.at(.05).axes(0,2)<-.999);
    o.smooth=0;o.work=31;o.lead=15;o.roll=70;o.angular=20;
    std::vector<V> curve={{10,0,1},{3,1,1},{0,1,1},{-5,0,1},{-8,0,12},{-8,0,20}};
    auto plan=build(curve,o);
    check(plan.error.isEmpty()&&plan.nodes.front().p==curve.front()&&plan.nodes.back().p==curve.back());
    for(size_t i=1;i<plan.nodes.size();++i){
        auto &a=plan.nodes[i-1],&b=plan.nodes[i];
        check(b.s>a.s&&b.time>a.time&&b.speed<=o.speed&&std::abs(a.acceleration)<o.acceleration+1e-6);
        auto p=plan.at((a.time+b.time)*.5);
        check(std::abs(cv::determinant(p.axes)-1)<1e-7&&p.s>=a.s&&p.s<=b.s);
        double theta=std::acos(std::clamp((cv::trace(a.axes.t()*b.axes)-1)*.5,-1.,1.));
        check(theta*std::max(a.speed,b.speed)/(b.s-a.s)<o.angular*CV_PI/180+1e-5);
    }
    Window w;
    for(int i=1;i<=5000;++i)w.push({{double(i),0,0},i,quint64(i),i});
    check(w.samples.size()==4096&&w.discarded==904);
    w.push({{5001,0,0},5002,5002,5002});
    check(w.samples.size()==1&&w.breaks==1);
    QTemporaryDir dir;QFile f(dir.filePath("points.csv"));
    check(f.open(QIODevice::WriteOnly));
    f.write("index,frame_id,target_ns,x_mm,y_mm,z_mm,coordinate_frame\n1,65535,1,0,0,0,user_1\n2,1,2,1,0,0,user_1\n4,3,4,3,0,0,user_1\n");
    f.close();std::vector<Input> parts;
    check(readCSV(f.fileName(),parts).isEmpty()&&parts.size()==2&&parts.front().raw.size()==2);
    check(f.open(QIODevice::Append));f.write("5,4,5,4,0,0,base\n");f.close();
    check(!readCSV(f.fileName(),parts).isEmpty()&&parts.size()==2);
    auto doc=serialize(parts.front(),o,plan);
    check(doc["preview_only"].toBool()&&doc["trajectory"].toArray().size()==plan.nodes.size());
}
