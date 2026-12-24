#pragma once
#include "run_log.h"
#include "live_experiment.h"
#include <array>
using LaserPlanes = std::array<std::optional<cv::Vec4d>,2>;
bool calibrateSeparate(QWidget *parent,const CameraCalibration &cam,const ExperimentSettings &cfg,RunLog *log,LaserPlanes &planes,int target=-1);