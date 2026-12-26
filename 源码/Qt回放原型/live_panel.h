#pragma once

#include "image_preview.h"
#include "calibration_parts.h"
#include "diagnostics.h"
#include "run_log.h"
#include "live_experiment.h"

#include <QtWidgets>
#include <QFutureWatcher>

#include <array>
#include <memory>
#include <functional>

bool editLaserRegion(QWidget *parent,const QImage &image,weld::FitOptions &fit,int line,bool replay);

class TransferPanel;
class CloudPanel;
class PlanPanel;
class RobotPanel;
class LivePanel : public QWidget
{
public:
    LivePanel(QWidget *replayPage, RunLog *log, const std::function<void(const QString &)> &replayResult);
    ~LivePanel() override;
    CalibrationParts calibrationSnapshot() const {return parts;}
    QString experimentRoot() const {return outputFolder.text();}

private:
    friend struct WorkbenchTests;
    void refreshDevices();
    void selectOutputFolder();
    void editFitSettings(int line);
    void setupCalibration();
    void setupPath(QGridLayout *grid);
    QString importPath(const QString &file);
    void selectPath(int index);
    void applyRough(ExperimentSettings &settings) const;
    QJsonArray paths;
    QComboBox seamChoice,planeChoice;
    QPushButton previousSeam,nextSeam,seamInfo;
    QSpinBox pathUser;
    std::array<double,6> manualDraft{};
    void refreshOutputHint();
    bool cameraDisplay=false;
    bool usingPath=false,manualAutoEnd=false;
    void setupSync(QGridLayout *grid);
    bool beginBase(ExperimentSettings &settings);
    void submitBase(const ExperimentFrame &frame,bool candidate,int row);
    void pollBase();
    void syncStatus(const QString &code);
    void finishExperiment();
    void endBase(ExperimentSummary &result);
    QCheckBox autoEnd;
    QComboBox endMode;
    QLabel cornerStatus;
    std::unique_ptr<corner::Monitor> monitor;
    void updateEndMode();
    QDoubleSpinBox endRadius;
    std::unique_ptr<seam::EndDetector> endDetector;
    int receivedIndex=0;
    QComboBox outputMode;
    QDoubleSpinBox advance;
    QLabel baseHint;
    QTimer syncTimer;
    std::unique_ptr<alignment::Session> baseSession;
    bool finishing=false;
    QString lastSyncState;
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
    RobotPanel *robotPanel;
    TransferPanel *transfer;
    CloudPanel *cloud;
    PlanPanel *planner;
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
    QCheckBox manualExposure, trackingImages;
    QDoubleSpinBox fps, exposure, gain;
    QLabel entryState;
    QSpinBox imageCount, trackingLimit;
    std::array<QDoubleSpinBox, 3> rough, roughEnd;
    QLineEdit outputFolder;
    QLabel status, latest, calibrationState, pointReadout;
    QPushButton preview, capture, seek, track, markEnd, stop, openOutput, replayOutput;
    ImagePreview sensorView;
    QTableWidget trajectory;
    QFutureWatcher<ExperimentSummary> worker;
    std::atomic_bool stopRequested{false};
    std::atomic_bool markEndRequested{false};
    QString lastFolder, lastRegionMode;
    ExperimentMode mode = ExperimentMode::Preview;
    std::array<weld::FitOptions, 2> fit{};
    std::array<int,2> shownDirections{};
    CalibrationParts parts;
    QString imageCameraSerial, regionCameraSerial;
    QSize regionImageSize;
    std::optional<quint64> shownPreviewFrame;
};
