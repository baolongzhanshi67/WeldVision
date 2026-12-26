#pragma once
#include <QStringList>
#include "camera_calibration.h"

struct PlaneResult {
    cv::Vec4d plane{};
    double rms = 0, heldOutMax = 0, reprojectionMax = 0;
    int poses = 0, points = 0;
    std::vector<double> omittedRms, depthRms;
};

struct BoardPose {
    std::vector<cv::Point2f> corners;
    cv::Vec3d normal;
    double offset = 0, rms = 0, centerZ = 0;
    cv::Matx44d cameraFromBoard=cv::Matx44d::eye();
};
struct StripeSample {
    std::vector<cv::Point2d> pixels;
    std::vector<cv::Vec3d> points;
};
BoardPose findEyeBoard(const cv::Mat &off,const CameraCalibration &cam,cv::Size corners,double pitch);
BoardPose boardFromCorners(const std::vector<cv::Point2f>& pts,const CameraCalibration &cam,cv::Size corners,double pitch);
PlaneResult trialPlane(const std::vector<std::vector<cv::Vec3d>>& clouds,double reprojection,QStringList &warnings);
PlaneResult solveSinglePlane(const std::vector<std::vector<cv::Vec3d>>& clouds,double reprojection);
