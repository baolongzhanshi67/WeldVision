#pragma once

#include "scan_workflow.h"

#include <QJsonObject>
#include <opencv2/core.hpp>

struct HandEye
{
    cv::Matx44d toolFromCamera = cv::Matx44d::eye();
    int tool = 0;
    QString controller;
};

struct CameraCalibration
{
    QString serial;
    int width;
    int height;
    cv::Matx33d intrinsic;
    std::vector<double> distortion;
    std::optional<cv::Vec4d> plane;
    std::optional<HandEye> eye;
    QJsonObject intrinsicRefs;
};

QJsonObject readCameraCalibrationFile(const QString &fileName);
std::optional<cv::Vec4d> parseLaserPlane(const QJsonValue &field);
CameraCalibration parseCameraCalibration(const QJsonObject &fields);
QJsonObject calibrationOutputFields(const CameraCalibration &calibration);
std::optional<ScanPosition> projectLaserPixel(const CameraCalibration &calibration, weld::PixelPoint pixel);
