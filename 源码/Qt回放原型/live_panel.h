#pragma once

#include "image_preview.h"
#include "live_experiment.h"

#include <QtWidgets>
#include <QFutureWatcher>

#include <array>
#include <functional>

class LivePanel : public QWidget
{
public:
    explicit LivePanel(const std::function<void(const QString &)> &replayResult);
    ~LivePanel() override;

private:
    void refreshDevices();
    void selectOutputFolder();
    void editFitSettings();
    void editCalibration();
    void start(ExperimentMode mode);
    void showFrame(const ExperimentFrame &frame);
    void setBusy(bool busy, bool activeStream);

    QWidget inputs;
    QComboBox camera;
    QCheckBox manualExposure, trackingImages, fixedBase, appearance;
    QDoubleSpinBox fps, exposure, gain, searchRadius;
    QSpinBox imageCount, trackingLimit;
    std::array<QDoubleSpinBox, 3> rough;
    QLineEdit outputFolder;
    QLabel status, latest, calibrationState;
    QPushButton preview, capture, seek, track, markEnd, stop, openOutput, replayOutput;
    ImagePreview sensorView;
    QTableWidget trajectory;
    QFutureWatcher<ExperimentSummary> worker;
    std::atomic_bool stopRequested{false};
    std::atomic_bool markEndRequested{false};
    QString lastFolder;
    ExperimentMode mode = ExperimentMode::Preview;
    std::array<weld::FitOptions, 2> fit{weld::FitOptions{}, weld::FitOptions{950, 1450, -1}};
    std::optional<CameraCalibration> calibration;
    std::array<std::optional<cv::Vec4d>, 2> laserPlanes;
    QString imageCameraSerial, regionCameraSerial;
    QSize regionImageSize;
    std::optional<quint64> shownPreviewFrame;
};
