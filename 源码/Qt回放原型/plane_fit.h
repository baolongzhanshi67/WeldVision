#pragma once
#include <array>
#include <QStringList>
#include "camera_calibration.h"

struct PlaneResult {
    cv::Vec4d plane{};
    double rms = 0, heldOutMax = 0, reprojectionMax = 0;
    int poses = 0, points = 0;
    std::vector<double> omittedRms, depthRms;
};

PlaneResult fitLightPlane(const QString &directory, const CameraCalibration &camera,
                          cv::Size corners, double pitch);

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
struct DualPose {
    BoardPose board;
    std::array<StripeSample,2> stripes;
};
using DualResult = std::array<PlaneResult,2>;
BoardPose findEyeBoard(const cv::Mat &off,const CameraCalibration &cam,cv::Size corners,double pitch);
BoardPose findBoardPose(const cv::Mat &off,const CameraCalibration &cam,cv::Size corners,double pitch);
BoardPose boardFromCorners(const std::vector<cv::Point2f>& pts,const CameraCalibration &cam,cv::Size corners,double pitch);
PlaneResult trialPlane(const std::vector<std::vector<cv::Vec3d>>& clouds,double reprojection,QStringList &warnings);
PlaneResult solveSinglePlane(const std::vector<std::vector<cv::Vec3d>>& clouds,double reprojection);
StripeSample measureStripe(const cv::Mat &off,const cv::Mat &on,const CameraCalibration &cam,const BoardPose &board);
void checkDistinctLasers(const DualPose &pose);
DualResult solveDualPlanes(const std::vector<DualPose> &poses);
QJsonObject dualPlaneFields(const CameraCalibration &cam,const DualResult &r);
