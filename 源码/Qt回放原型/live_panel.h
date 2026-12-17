#pragma once

#include "image_preview.h"
#include "diagnostics.h"
#include "run_log.h"
#include "live_experiment.h"

#include <QtWidgets>
#include <QFutureWatcher>

#include <array>
#include <functional>

bool editRegions(QWidget *parent, const QImage &image, std::array<weld::FitOptions,2> &fit, bool both);

class LivePanel : public QWidget
{
public:
    LivePanel(QWidget *replayPage, RunLog *log, const std::function<void(const QString &)> &replayResult);
    ~LivePanel() override;
    QString experimentRoot() const {return outputFolder.text();}

private:
    friend struct WorkbenchTests;
    void refreshDevices();
    void selectOutputFolder();
    void editFitSettings();
    void setupCalibration();
    void setupProfiles(QHBoxLayout *bar);
    QJsonObject snapshot() const;
    bool loadProfile(const QString &path, bool automatic);
    bool saveProfile(const QString &path);
    void scheduleSave();
    std::function<void()> refreshCalibration;
    QTimer saveTimer;
    QString autoPath, preferredCamera;
    QPushButton importProfile, exportProfile;
    bool restoring = false;
    void updateReadiness();
    void notify(const QString &text, Severity severity = Severity::Info);
    QString module() const;
    void start(ExperimentMode mode);
    void showFrame(const ExperimentFrame &frame);
    void setBusy(bool busy, bool activeStream);

    RunLog *log;
    QTabWidget *tabs;
    QWidget *taskInputs, *calibrationPage;
    QLabel deviceState, counts, regionState, deviceLatest;
    ImagePreview deviceView;
    QLabel quality;
    PixelTrend trend;
    int stablePoints = 0;
    int detected = 0, converted = 0, missing = 0;
    quint64 previousFrame = 0;
    bool intersectionFailed = false;
    QWidget *inputs;
    QComboBox camera;
    QCheckBox manualExposure, trackingImages, fixedBase, appearance;
    QDoubleSpinBox fps, exposure, gain, searchRadius;
    QSpinBox imageCount, trackingLimit;
    std::array<QDoubleSpinBox, 3> rough, roughEnd;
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
