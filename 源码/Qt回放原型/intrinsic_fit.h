#pragma once
#include "calibration_review.h"
#include "camera_calibration.h"

namespace intrinsics {
constexpr int minViews = 10, trialViews = 3;
using Corners = std::vector<cv::Point2f>;
struct Result {
    CameraCalibration camera{};
    double rms=0, coverage=0;
    std::vector<double> errors;
    QString warning;
};
Corners detect(const cv::Mat &gray, cv::Size board);
bool similar(const Corners &a,const Corners &b);
Result solve(const std::vector<Corners>& views,cv::Size board,double pitch,
             cv::Size imageSize,const QString& serial,CalibrationReview *review=nullptr);
}
