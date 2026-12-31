#pragma once
#include "hand_eye.h"
#include <opencv2/core.hpp>
#include <QStringList>
#include <QMap>
#include <QRect>
#include <QJsonObject>
#include <optional>

namespace vertical {
constexpr int JointScan=3; // Offline scan of both image axes inside a single tracking ROI.
using Point=cv::Vec3d;
using Points=std::vector<Point>;
struct TrackingRegion {
    QSize image;
    QRect box;
    QString camera;
};
struct Section {
    Point point;
    int a=0,b=0,segment=0;
    QString issue;
};
struct PoseStats {
    int total=0,matched=0;
    QMap<QString,int> failures;
    void add(const QString &code);
    QString summary()const;
    QString advice()const;
};
struct Result {
    PoseStats poses;
    int missingImages=0,shortProfiles=0;
    Points points;
    std::vector<unsigned char> face;
    std::vector<Section> rows;
    int count=0,segments=0,skipped=0,used=0;
    double angle=0,tilt=0;
    QString source,error,folder,frame,review;
    QString sectionReview,orderReview;
    QString layerReview,limitReview;
    bool joinBlocked=false;
    // Observed bounds only. Neither is an instruction to extend the preview.
    std::optional<Point> raisedStart,lowerTop;
    int passes=0,tool=-1;
    std::optional<Point> notch;
    Points edge;
    double height=0,width=0;
    bool floorFound=false;
    QStringList regionNotes;
};
Points example();
Points sweep(double low,double high,bool hole=true);
Result combine(QStringList paths,int threshold,int direction,std::optional<TrackingRegion> manual={});
std::vector<Points> tracks(const Result &r,bool descending);
void extract(Result &r);
std::vector<cv::Point2d> stripe(const cv::Mat &gray,int threshold,int direction,QRect box={});
Points project(const std::vector<cv::Point2d> &pixels,const CameraCalibration &camera,const eye::Pose &pose);
Result process(QString file,int threshold,int direction);
// Reuse calibrated projection and frame validation, without assuming an inner fillet.
Result measurementCloud(const QString &path,int threshold,int direction,QJsonObject &identity);
void save(const Result &r,const QString &root,int threshold,int direction,QString &folder);
}
