#pragma once
#include "camera_calibration.h"

struct PlaneResult {
    cv::Vec4d plane{};
    double rms = 0, heldOutMax = 0, reprojectionMax = 0;
    int poses = 0, points = 0;
};

PlaneResult fitLightPlane(const QString &directory, const CameraCalibration &camera,
                          cv::Size corners, double pitch);
