#pragma once

#include "camera_calibration.h"
#include "seam_end.h"
#include "corner_end.h"

#include <QImage>
#include <QString>

#include <atomic>
#include <functional>

struct CameraDevice
{
    QString model;
    QString serial;
};

enum class ExperimentMode { Preview, Capture, FindStart, Track, Cloud };

struct ExperimentSettings
{
    ExperimentMode mode = ExperimentMode::Preview;
    QString serial;
    double fps = 10;
    bool manualExposure = false;
    double exposureUs = 1000;
    double gainDb = 0;
    int frameLimit = 0;
    QString outputRoot;
    bool saveTrackingImages = false;
    alignment::Source timeSource=alignment::Source::CameraOnly;
    qint64 advanceNs=0;
    weld::FitOptions fit;
    QSize fitImageSize;
    std::optional<CameraCalibration> calibration;
    QJsonObject measurementCalibration;
    int measurementPlane=-1;
    ScanPosition rough{0, 0, 0};
    ScanPosition roughEnd{0, 0, 0};
    QJsonObject importedSeam;
    int outputUser=-1,pairedUser=-1;
    bool displayCamera=false;
    std::optional<seam::EndConfig> automaticEnd;
    corner::Mode endMode=corner::Free;
};

struct ExperimentFrame
{
    int index = 0;
    quint64 deviceId = 0;
    double elapsedSeconds = 0;
    std::optional<weld::PixelPoint> pixel;
    std::optional<ScanPosition> position;
    QString coordinateFrame;
    QString status;
    weld::EntryMode entryMode = weld::EntryMode::Pending;
    QImage image;
    weld::JointFit fit;
    bool stable = false;
    QString search, review, regionMode;
    weld::FitOptions searched;
    double fitMs = 0;
    alignment::FrameStamp time;
    qint64 deadlineNs=0;
    QString resultFolder;
    std::vector<cv::Point2d> contour;
};

struct ExperimentSummary
{
    QString message;
    QString folder;
    enum Outcome { Success, Notice, Failure } outcome = Success;
};

std::vector<CameraDevice> discoverCameras();
ExperimentSummary runLiveExperiment(const ExperimentSettings &settings, const std::atomic_bool &stop,
                                     const std::atomic_bool &markEnd,
                                     const std::function<void(const ExperimentFrame &)> &publish);
