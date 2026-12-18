#pragma once
#include "live_experiment.h"
#include "run_log.h"
#include <array>
bool calibrateDual(QWidget *parent,const CameraCalibration &cam,const ExperimentSettings &settings,
                   RunLog *log,std::array<std::optional<cv::Vec4d>,2> &planes);
