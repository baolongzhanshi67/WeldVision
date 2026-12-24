#pragma once
#include <opencv2/core.hpp>
#include <QJsonObject>
#include <deque>
#include <vector>

namespace planning {
using V=cv::Vec3d;
using R=cv::Matx33d;
struct Sample {
    V p;
    int index=0;
    quint64 frame=0;
    qint64 stamp=0;
};
struct Window {
    static constexpr int capacity=4096;
    std::deque<Sample> samples;
    QString frame,warning;
    int seam=0,tool=-1,discarded=0,breaks=0;
    void push(const Sample &s);
};
struct Options {
    double spacing=2, speed=12, acceleration=30, angular=45;
    double work=40, lead=10, roll=0, azimuth=0;
    int smooth=2;
};
struct Node {
    V p{}, rpy{};
    R axes=R::eye(); // columns = local X,Y,Z in the input frame. +Z points at work.
    double s=0, time=0, speed=0, acceleration=0;
};
struct Plan {
    std::vector<Node> nodes;
    QString error;
    double peak=0;
    Node at(double seconds) const;
};
struct Input {
    std::vector<V> raw;
    QString name,frame;
    int seam=0,tool=-1;
    QString note;
};
Plan build(const std::vector<V> &points,const Options &opt);
QString readCSV(const QString &path,std::vector<Input> &out);
QJsonObject serialize(const Input &input,const Options &opt,const Plan &plan);
}
