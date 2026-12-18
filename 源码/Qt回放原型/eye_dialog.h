#pragma once
#include "live_experiment.h"
#include "robot_panel.h"
bool runHandEye(QWidget *parent,RobotPanel *robot,CameraCalibration &camera,
                const std::array<std::optional<cv::Vec4d>,2> &planes,
                const ExperimentSettings &settings,RunLog *log);
