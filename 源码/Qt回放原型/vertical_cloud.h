#pragma once
#include "hand_eye.h"
#include <opencv2/core.hpp>
#include <QString>

namespace vertical {
using Point=cv::Vec3d;
using Points=std::vector<Point>;
struct Section {
    Point point;
    int a=0,b=0,segment=0;
    QString issue;
};
struct Result {
    Points points;
    std::vector<unsigned char> face;
    std::vector<Section> rows;
    int count=0,segments=0,skipped=0,used=0;
    double angle=0,tilt=0;
    QString source,error,folder;
};
Points example();
void extract(Result &r);
std::vector<cv::Point2d> stripe(const cv::Mat &gray,int threshold,int direction);
Points project(const std::vector<cv::Point2d> &pixels,const CameraCalibration &camera,const eye::Pose &pose);
Result process(QString file,int threshold,int direction);
void save(const Result &r,const QString &root,int threshold,int direction,QString &folder);
}
