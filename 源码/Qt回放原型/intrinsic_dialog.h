#pragma once
#include "live_experiment.h"
#include "run_log.h"

std::optional<CameraCalibration> calibrateIntrinsics(QWidget *parent,const ExperimentSettings &cfg,
                                                     const QJsonObject &previous,RunLog *log);
