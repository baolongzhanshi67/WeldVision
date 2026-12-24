#pragma once
#include "calibration_review.h"
#include "plane_fit.h"
#include <QStringList>

namespace splitplane {
struct Photos {
    QString off,on;
    bool unassigned=false;
};
struct Sample {
    Photos files;
    BoardPose board;
    StripeSample stripe;
    double span=0, clipped=0, angle=0,shiftPx=0;
    int registeredCorners=0;
    QString error;
    QStringList warnings;
    bool usable() const {return error.isEmpty() && stripe.points.size()>=40;}
};
struct Import {
    std::vector<Photos> pairs;
    QString summary;
};
Import discover(const QString &dir,const CameraCalibration &cam,int role,cv::Size grid,double mm);
Sample analyze(Photos files,const CameraCalibration &cam,cv::Size grid,double pitch);
PlaneResult solveReviewed(const std::vector<const Sample*>& samples,const std::optional<cv::Vec4d>& other,CalibrationReview &review);
PlaneResult solve(const std::vector<const Sample*>& chosen,const std::optional<cv::Vec4d>& other);
}