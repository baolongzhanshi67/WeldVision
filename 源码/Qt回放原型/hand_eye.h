#pragma once
#include "calibration_review.h"
#include "camera_calibration.h"
#include <QJsonArray>
#include <vector>

namespace eye {
using Pose = cv::Matx44d;
struct Pair {
    Pose referenceFromTool, cameraFromBoard;
};
struct Result {
    Pose toolFromCamera;
    std::vector<double> heldMm, heldDeg;
    double rms=0, maxAngle=0;
    int worst=0;
};
constexpr int minimum=8,trialMinimum=3;
void check(const Pose &p);
Pose matrix(const QJsonValue &rows);
QJsonArray rows(const Pose &p);
QJsonObject encode(const HandEye &eye);
HandEye decode(const QJsonObject &fields);
double angle(const Pose &a,const Pose &b);
double distance(const Pose &a,const Pose &b);
void checkStill(const Pose &a,const Pose &b);
cv::Vec3d toReference(const HandEye &eye, const Pose &referenceFromTool,int tool,const QString &controller,cv::Vec3d point);
inline cv::Vec3d toBase(const HandEye &eye,const Pose &baseFromTool,int tool,const QString &controller,cv::Vec3d point){
    return toReference(eye,baseFromTool,tool,controller,point);
}
Result solve(const std::vector<Pair> &pairs);
Result solveReviewed(const std::vector<Pair>& samples,CalibrationReview &review);
}
