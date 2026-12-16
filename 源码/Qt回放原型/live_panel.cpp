#include "live_panel.h"
#include "replay_data.h"

#include <QDesktopServices>
#include <QDir>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QSaveFile>
#include <QUrl>
#include <QtConcurrentRun>

namespace {

constexpr int visibleResultRows = 300;

QString coordinateLabel(const QString &frame)
{
    if (frame == "fixed_base")
        return "固定基座";
    if (frame == "camera")
        return "相机";
    return {};
}

QString fitLabel(const QString &status)
{
    if (status == "appearance_candidate") return "进入候选（待核实）";
    if (status == "joint") return "有效折点";
    if (status == "start_confirmed") return "起点确认";
    if (status == "manual_end") return "试验终点";
    if (status == "invalid_laser_intersection") return "光平面求交失败";
    if (status == "insufficient_stripe_rows") return "条纹行数不足";
    if (status == "junction_local_support_missing") return "折点附近支持不足";
    return "未找到折点";
}

QString value(double number)
{
    return QString::number(number, 'f', 3);
}

QRect fitRegion(const weld::FitOptions &options)
{
    return {options.firstColumn, options.firstRow, options.endColumn - options.firstColumn,
            options.endRow - options.firstRow};
}

bool fillCalibrationMetadata(QJsonObject &fields, const QString &selectedSerial, QWidget *parent)
{
    const auto fileSerial = fields["camera_serial"].toString().trimmed();
    const auto serial = fileSerial.isEmpty() ? selectedSerial : fileSerial;
    const int imageWidth = fields["image_width"].toInt();
    const int imageHeight = fields["image_height"].toInt();
    if (!serial.isEmpty() && imageWidth > 0 && imageHeight > 0) {
        fields["camera_serial"] = serial;
        return true;
    }

    QDialog dialog(parent);
    dialog.setWindowTitle("补全标定信息");
    QFormLayout form(&dialog);
    auto *help = new QLabel("请按标定时使用的相机和原始标定图填写。宽、高使用像素单位。");
    help->setWordWrap(true);
    form.addRow(help);
    QLineEdit serialField(serial);
    serialField.setReadOnly(!serial.isEmpty());
    QSpinBox width, height;
    for (auto *field : {&width, &height}) {
        field->setRange(0, 65535);
        field->setSpecialValueText("待填写");
    }
    width.setValue(imageWidth);
    height.setValue(imageHeight);
    width.setReadOnly(imageWidth > 0);
    height.setReadOnly(imageHeight > 0);
    form.addRow("相机序列号", &serialField);
    form.addRow("原图宽度", &width);
    form.addRow("原图高度", &height);
    QDialogButtonBox actions(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
    form.addRow(&actions);
    const auto update = [&] {
        actions.button(QDialogButtonBox::Ok)->setEnabled(!serialField.text().trimmed().isEmpty() &&
                                                         width.value() > 0 && height.value() > 0);
    };
    update();
    QObject::connect(&serialField, &QLineEdit::textChanged, &dialog, update);
    QObject::connect(&width, &QSpinBox::valueChanged, &dialog, update);
    QObject::connect(&height, &QSpinBox::valueChanged, &dialog, update);
    QObject::connect(&actions, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    QObject::connect(&actions, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    if (dialog.exec() != QDialog::Accepted)
        return false;
    fields["camera_serial"] = serialField.text().trimmed();
    fields["image_width"] = width.value();
    fields["image_height"] = height.value();
    return true;
}

void addField(QGridLayout *layout, int row, int column, const QString &name, QWidget &field)
{
    layout->addWidget(new QLabel(name), row, column);
    layout->addWidget(&field, row, column + 1);
}

void configure(QDoubleSpinBox &box, double min, double max, double current, int decimals = 1)
{
    box.setDecimals(decimals);
    box.setRange(min, max);
    box.setValue(current);
}

}  // namespace

LivePanel::LivePanel(const std::function<void(const QString &)> &replayResult)
{
    auto *root = new QVBoxLayout(this);
    root->setContentsMargins(20, 14, 20, 14);
    root->setSpacing(8);
    auto *devices = new QGridLayout(&inputs);
    devices->setContentsMargins(0, 0, 0, 0);
    auto *refresh = new QPushButton("刷新相机");
    refresh->setObjectName("refreshCameras");
    devices->addWidget(refresh, 0, 0);
    devices->addWidget(new QLabel("相机"), 0, 1);
    devices->addWidget(&camera, 0, 2, 1, 2);
    devices->addWidget(new QLabel("预览和存图保留两条激光线的整帧画面"), 0, 4, 1, 3);
    camera.setObjectName("experimentCamera");
    camera.addItem("等待刷新");

    configure(fps, 1, 23.5, 10);
    configure(exposure, 1, 1000000, 1000);
    configure(gain, 0, 24, 0);
    manualExposure.setText("手动曝光和增益");
    manualExposure.setToolTip("勾选后按输入值设置；默认沿用相机当前设置。");
    exposure.setEnabled(false);
    gain.setEnabled(false);
    addField(devices, 1, 0, "目标帧率", fps);
    devices->addWidget(&manualExposure, 1, 2);
    addField(devices, 1, 3, "曝光 µs", exposure);
    addField(devices, 1, 5, "增益 dB", gain);

    imageCount.setRange(1, 5000);
    imageCount.setValue(30);
    trackingLimit.setRange(0, 100000);
    trackingLimit.setSpecialValueText("手动停止");
    trackingImages.setText("保存识别原图");
    trackingImages.setToolTip("勾选后保存每一帧原图，包括漏检帧，供回放核对。");
    addField(devices, 2, 0, "独立存图张数", imageCount);
    addField(devices, 2, 3, "跟踪帧数", trackingLimit);
    devices->addWidget(&trackingImages, 2, 5);
    appearance.setText("从缝外进入（试验）");
    appearance.setToolTip("仅用于实时找起点。先拍至少 5 帧有条纹但无折点的画面，再进入焊缝。建议 10 帧/秒。仅提示候选，需回放核实。");
    devices->addWidget(&appearance, 2, 6);

    outputFolder.setText(QDir::toNativeSeparators(defaultExperimentFolder()));
    auto *chooseFolder = new QPushButton("选择目录");
    openOutput.setText("打开本次结果");
    openOutput.setEnabled(false);
    devices->addWidget(new QLabel("输出目录"), 3, 0);
    devices->addWidget(&outputFolder, 3, 1, 1, 4);
    devices->addWidget(chooseFolder, 3, 5);
    devices->addWidget(&openOutput, 3, 6);

    devices->addWidget(new QLabel("粗起点（mm）"), 4, 0);
    auto *coordinates = new QHBoxLayout;
    coordinates->setSpacing(8);
    const QStringList axes{"X", "Y", "Z"};
    for (int index = 0; index < 3; ++index) {
        auto &input = rough[index];
        configure(input, -100000, 100000, 0, 3);
        input.setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
        input.setAccessibleName(QString("粗起点 %1（mm）").arg(axes[index]));
        input.setToolTip("用于基座坐标下的粗起点核验。像素试验时可沿用默认值。");
        auto *axis = new QLabel(axes[index]);
        axis->setAlignment(Qt::AlignCenter);
        axis->setFixedWidth(18);
        axis->setBuddy(&input);
        coordinates->addWidget(axis);
        coordinates->addWidget(&input);
    }
    coordinates->addStretch();
    devices->addLayout(coordinates, 4, 1, 1, 6);
    configure(searchRadius, 0.1, 1000, 10);
    searchRadius.setToolTip("实机找起点启用固定基座变换时，核验起点候选与粗起点的距离。");
    addField(devices, 5, 0, "粗点搜索半径 mm", searchRadius);
    fixedBase.setText("使用固定相机到基座变换");
    fixedBase.setToolTip("相机相对基座固定时使用。移动相机的机器人位姿由后续接口接入。");
    devices->addWidget(&fixedBase, 5, 2, 1, 3);
    auto *fitButton = new QPushButton("两条激光线选区");
    auto *calibrationButton = new QPushButton("标定配置");
    fitButton->setObjectName("fitSettings");
    calibrationButton->setObjectName("calibrationSettings");
    devices->addWidget(fitButton, 5, 5);
    devices->addWidget(calibrationButton, 5, 6);
    devices->setColumnStretch(2, 1);
    devices->setColumnStretch(4, 1);
    devices->setColumnStretch(6, 1);
    root->addWidget(&inputs);

    calibrationState.setText("一台相机共用一份内参。为两条激光线分别标定光平面后可输出相机 XYZ。");
    calibrationState.setWordWrap(true);
    root->addWidget(&calibrationState);

    auto *actions = new QHBoxLayout;
    preview.setText("预览图像");
    capture.setText("采集图像");
    capture.setObjectName("captureImages");
    seek.setText("实时找起点（5 秒）");
    seek.setObjectName("liveFindStart");
    track.setText("实时跟踪出点");
    track.setObjectName("liveTrack");
    markEnd.setText("标记试验终点");
    markEnd.setToolTip("把跟踪到的有效折点记录为本轮终点事件。");
    markEnd.setEnabled(false);
    stop.setText("停止");
    stop.setEnabled(false);
    replayOutput.setText("回放本次结果");
    replayOutput.setEnabled(false);
    for (auto *button : {&preview, &capture, &seek, &track, &markEnd, &stop, &replayOutput})
        actions->addWidget(button);
    root->addLayout(actions);

    status.setObjectName("liveStatus");
    status.setWordWrap(true);
    status.setText("连接相机后刷新设备表并选择序列号。台架移动由现场操作，图像和逐帧结果在这里查看。");
    latest.setText("等待图像");
    latest.setObjectName("liveLatest");
    latest.setWordWrap(true);
    root->addWidget(&status);
    root->addWidget(&latest);

    trajectory.setObjectName("liveTrajectory");
    trajectory.setColumnCount(7);
    trajectory.setHorizontalHeaderLabels({"相机帧号", "时间 s", "折点 (u, v)", "X mm", "Y mm", "Z mm", "坐标系 / 状态"});
    trajectory.verticalHeader()->hide();
    trajectory.horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    trajectory.horizontalHeader()->setStretchLastSection(true);
    trajectory.setEditTriggers(QAbstractItemView::NoEditTriggers);
    trajectory.setAlternatingRowColors(true);
    auto *split = new QSplitter;
    sensorView.setMinimumSize(290, 210);
    split->addWidget(&sensorView);
    split->addWidget(&trajectory);
    split->setSizes({510, 675});
    split->setChildrenCollapsible(false);
    root->addWidget(split, 1);

    setStyleSheet(R"(
        QWidget { font: 14px "Microsoft YaHei UI"; color: #20313d; }
        QLabel#liveStatus { background: #e7eef4; border-radius: 5px; padding: 8px; }
        QPushButton { min-height: 26px; padding: 3px 9px; }
        QPushButton#captureImages, QPushButton#liveTrack { background: #12665d; color: white; border-radius: 4px; }
        QPushButton#captureImages:disabled, QPushButton#liveTrack:disabled { background: #c4d3d2; color: #344c4b; }
        QTableWidget { background: white; alternate-background-color: #eef4f8; }
    )");

    connect(refresh, &QPushButton::clicked, this, [this] { refreshDevices(); });
    connect(chooseFolder, &QPushButton::clicked, this, [this] { selectOutputFolder(); });
    connect(fitButton, &QPushButton::clicked, this, [this] { editFitSettings(); });
    connect(calibrationButton, &QPushButton::clicked, this, [this] { editCalibration(); });
    connect(&manualExposure, &QCheckBox::toggled, &exposure, &QWidget::setEnabled);
    connect(&manualExposure, &QCheckBox::toggled, &gain, &QWidget::setEnabled);
    connect(&preview, &QPushButton::clicked, this, [this] { start(ExperimentMode::Preview); });
    connect(&capture, &QPushButton::clicked, this, [this] { start(ExperimentMode::Capture); });
    connect(&seek, &QPushButton::clicked, this, [this] { start(ExperimentMode::FindStart); });
    connect(&track, &QPushButton::clicked, this, [this] { start(ExperimentMode::Track); });
    connect(&markEnd, &QPushButton::clicked, this, [this] {
        markEndRequested = true;
        markEnd.setEnabled(false);
        status.setText("等待下一条有效折点作为本次试验终点…");
    });
    connect(&stop, &QPushButton::clicked, this, [this] {
        stopRequested = true;
        stop.setEnabled(false);
        status.setText("正在停止并保存本次记录…");
    });
    connect(&openOutput, &QPushButton::clicked, this, [this] { QDesktopServices::openUrl(QUrl::fromLocalFile(lastFolder)); });
    connect(&replayOutput, &QPushButton::clicked, this, [this, replayResult] { replayResult(lastFolder); });
    connect(&worker, &QFutureWatcher<ExperimentSummary>::finished, this, [this] {
        const auto result = worker.result();
        if (!result.folder.isEmpty())
            lastFolder = result.folder;
        status.setText(result.message + (result.folder.isEmpty() ? QString() : "  " + QDir::toNativeSeparators(result.folder)));
        setBusy(false, false);
    });
}

LivePanel::~LivePanel()
{
    stopRequested = true;
    worker.waitForFinished();
}

void LivePanel::setBusy(bool busy, bool activeStream)
{
    inputs.setEnabled(!busy);
    for (auto *button : {&preview, &capture, &seek, &track})
        button->setEnabled(!busy);
    stop.setEnabled(activeStream);
    if (!busy)
        markEnd.setEnabled(false);
    openOutput.setEnabled(!busy && !lastFolder.isEmpty());
    replayOutput.setEnabled(!busy && !lastFolder.isEmpty());
}

void LivePanel::refreshDevices()
{
    status.setText("正在枚举大恒相机…");
    // Enumeration has a short SDK timeout. The capture/analysis worker remains independent.
    try {
        const auto devices = discoverCameras();
        const auto previous = camera.currentData();
        camera.clear();
        for (const auto &device : devices)
            camera.addItem(QString("%1 · %2").arg(device.model, device.serial), device.serial);
        if (devices.empty())
            camera.addItem("未发现设备");
        else if (const int match = camera.findData(previous); match >= 0)
            camera.setCurrentIndex(match);
        status.setText(devices.empty() ? "SDK 枚举到 0 台相机。请检查网口链路和相机 IP，再刷新。"
                       : QString("发现 %1 台相机。选择实验相机，预览画面后为两条激光线分别框选区域。")
                             .arg(static_cast<qulonglong>(devices.size())));
    } catch (const std::exception &error) {
        status.setText(QString::fromUtf8(error.what()));
    }
}

void LivePanel::selectOutputFolder()
{
    const auto selected = QFileDialog::getExistingDirectory(this, "选择实验输出目录", outputFolder.text());
    if (!selected.isEmpty())
        outputFolder.setText(QDir::toNativeSeparators(selected));
}

void LivePanel::editFitSettings()
{
    const auto &image = sensorView.currentImage();
    if (image.isNull() || imageCameraSerial != camera.currentData().toString()) {
        QMessageBox::information(this, "两条激光线选区", "先预览这台相机的画面，能看到激光线后点「停止」，再来框选。");
        return;
    }

    QDialog dialog(this);
    dialog.setWindowTitle("两条激光线选区");
    dialog.resize(820, 680);
    QVBoxLayout layout(&dialog);
    auto *help = new QLabel("选择激光线，在图上拖框，包含这条线拐点上下两段。给条纹移动留些余量，两个框分别只包含各自的线。");
    help->setWordWrap(true);
    layout.addWidget(help);
    auto *lineChoice = new QComboBox;
    lineChoice->addItems({"起点激光线（蓝框）", "跟踪激光线（橙框）"});
    layout.addWidget(lineChoice);
    auto *editor = new ImagePreview;
    editor->setMinimumSize(420, 280);
    editor->showImage(image);
    layout.addWidget(editor, 1);

    std::array<QRect, 2> bounds;
    if (regionCameraSerial == imageCameraSerial && regionImageSize == image.size())
        bounds = {fitRegion(fit[0]), fitRegion(fit[1])};
    auto *summary = new QLabel;
    summary->setWordWrap(true);
    layout.addWidget(summary);
    const auto redraw = [&] {
        editor->showRegions(bounds);
        const auto description = [](const QRect &region) {
            return region.isEmpty() ? QString("待框选") : QString("%1 × %2 像素").arg(region.width()).arg(region.height());
        };
        summary->setText(QString("起点激光线 %1　　跟踪激光线 %2").arg(description(bounds[0]), description(bounds[1])));
    };
    redraw();
    editor->onRegionSelected([&](const QRect &region) {
        if (region.width() > 24 && region.height() >= 150) {
            bounds[lineChoice->currentIndex()] = region;
            redraw();
        } else {
            summary->setText("框太小了。请把这条线拐点上下两段一起框进去。");
        }
    });

    auto *parameters = new QGridLayout;
    parameters->addWidget(new QLabel("激光线"), 0, 0);
    parameters->addWidget(new QLabel("下半条纹方向"), 0, 1);
    parameters->addWidget(new QLabel("最低峰值灰度"), 0, 2);
    std::array<QComboBox, 2> sign;
    std::array<QDoubleSpinBox, 2> peak;
    for (int line = 0; line < 2; ++line) {
        sign[line].addItem("向右倾斜", 1);
        sign[line].addItem("向左倾斜", -1);
        sign[line].setCurrentIndex(fit[line].lowerSlopeSign == 1 ? 0 : 1);
        configure(peak[line], 1, 255, fit[line].minPeak);
        parameters->addWidget(new QLabel(line == 0 ? "起点激光线" : "跟踪激光线"), line + 1, 0);
        parameters->addWidget(&sign[line], line + 1, 1);
        parameters->addWidget(&peak[line], line + 1, 2);
    }
    layout.addLayout(parameters);
    QDialogButtonBox buttons(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
    layout.addWidget(&buttons);
    connect(&buttons, &QDialogButtonBox::accepted, &dialog, [&] {
        if (bounds[0].intersects(bounds[1])) {
            QMessageBox::warning(&dialog, "两条激光线选区", "两个框有重叠。请缩小或重画，让每个框只包含对应的激光线。");
            return;
        }
        dialog.accept();
    });
    connect(&buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    if (dialog.exec() != QDialog::Accepted)
        return;
    for (int line = 0; line < 2; ++line) {
        const auto &region = bounds[line];
        fit[line] = {region.y(), region.y() + region.height(), sign[line].currentData().toInt(),
                     peak[line].value(), region.x(), region.x() + region.width()};
    }
    regionCameraSerial = imageCameraSerial;
    regionImageSize = image.size();
    sensorView.showRegions(bounds);
}

void LivePanel::editCalibration()
{
    QDialog dialog(this);
    dialog.setWindowTitle("标定配置");
    dialog.resize(670, 250);
    QVBoxLayout layout(&dialog);
    auto *description = new QLabel("相机内参只需导入一次。每条激光线各用自己的光平面。完成光平面标定后，可在导出的 JSON 中填入对应的系数，再导入这个文件。");
    description->setWordWrap(true);
    layout.addWidget(description);
    auto *summary = new QLabel;
    summary->setWordWrap(true);
    layout.addWidget(summary);
    auto *actions = new QHBoxLayout;
    auto *load = new QPushButton("导入标定文件");
    auto *save = new QPushButton("导出标定 JSON");
    auto *clear = new QPushButton("清除标定");
    actions->addWidget(load);
    actions->addWidget(save);
    actions->addWidget(clear);
    layout.addLayout(actions);
    const auto updateSummary = [&] {
        const auto description = QString("相机内参 %1　·　起点光平面 %2　·　跟踪光平面 %3")
            .arg(calibration ? calibration->serial : QString("待导入"),
                 laserPlanes[0] ? "已导入" : "待导入", laserPlanes[1] ? "已导入" : "待导入");
        summary->setText(description);
        calibrationState.setText(description);
        save->setEnabled(calibration.has_value());
        clear->setEnabled(calibration.has_value());
    };
    updateSummary();

    connect(load, &QPushButton::clicked, &dialog, [&] {
        const auto path = QFileDialog::getOpenFileName(&dialog, "打开相机标定文件", {}, "相机标定 (*.yml *.yaml *.json)");
        if (path.isEmpty())
            return;
        try {
            auto fields = readCameraCalibrationFile(path);
            const QString selected = camera.currentData().toString();
            const auto serialInFile = fields["camera_serial"].toString().trimmed();
            if (!selected.isEmpty() && !serialInFile.isEmpty() && selected != serialInFile) {
                QMessageBox::warning(&dialog, "标定配置", "文件中的序列号与当前选择的相机不一致。");
                return;
            }
            if (!fillCalibrationMetadata(fields, selected, &dialog))
                return;
            auto loaded = parseCameraCalibration(fields);
            std::array planes{parseLaserPlane(fields["start_laser_plane"]), parseLaserPlane(fields["tracking_laser_plane"])};
            if (loaded.plane && !fields.contains("start_laser_plane") && !fields.contains("tracking_laser_plane")) {
                bool accepted = false;
                const QStringList choices{"起点激光线", "跟踪激光线"};
                const auto choice = QInputDialog::getItem(&dialog, "导入单个光平面",
                    "这个光平面对应哪条激光线？", choices, 0, false, &accepted);
                if (!accepted)
                    return;
                if (calibration && calibration->serial == loaded.serial && calibration->width == loaded.width &&
                    calibration->height == loaded.height && calibration->distortion == loaded.distortion &&
                    cv::norm(calibration->intrinsic - loaded.intrinsic) == 0)
                    planes = laserPlanes;
                planes[choices.indexOf(choice)] = loaded.plane;
            }
            loaded.plane.reset();
            calibration = std::move(loaded);
            laserPlanes = std::move(planes);
            updateSummary();
        } catch (const std::exception &error) {
            QMessageBox::warning(&dialog, "标定配置", QString::fromUtf8(error.what()));
        }
    });
    connect(save, &QPushButton::clicked, &dialog, [&] {
        const auto path = QFileDialog::getSaveFileName(&dialog, "保存标定 JSON", "dual_laser_calibration.json", "标定 JSON (*.json)");
        if (path.isEmpty())
            return;
        auto fields = calibrationOutputFields(*calibration);
        fields.remove("laser_plane");
        for (int line = 0; line < 2; ++line) {
            const auto &plane = laserPlanes[line];
            const QString key = line == 0 ? "start_laser_plane" : "tracking_laser_plane";
            if (plane)
                fields[key] = QJsonArray{(*plane)[0], (*plane)[1], (*plane)[2], (*plane)[3]};
            else
                fields[key] = QJsonValue::Null;
        }
        QSaveFile file(path);
        const auto bytes = QJsonDocument(fields).toJson();
        if (!file.open(QIODevice::WriteOnly) || file.write(bytes) != bytes.size() || !file.commit())
            QMessageBox::warning(&dialog, "标定配置", "保存标定 JSON 失败，请检查路径。");
    });
    connect(clear, &QPushButton::clicked, &dialog, [&] {
        calibration.reset();
        laserPlanes = {};
        updateSummary();
    });
    QDialogButtonBox buttons(QDialogButtonBox::Close);
    layout.addWidget(&buttons);
    connect(&buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    dialog.exec();
}

void LivePanel::start(ExperimentMode requested)
{
    if (worker.isRunning())
        return;
    const bool analyze = requested == ExperimentMode::FindStart || requested == ExperimentMode::Track;
    const int line = requested == ExperimentMode::Track ? 1 : 0;
    ExperimentSettings settings;
    settings.mode = requested;
    settings.appearanceTrial = requested == ExperimentMode::FindStart && appearance.isChecked();
    settings.serial = camera.currentData().toString();
    if (settings.serial.isEmpty()) {
        status.setText("请先刷新相机并选择本次使用的相机序列号。");
        return;
    }
    if (analyze && (settings.serial != regionCameraSerial || fitRegion(fit[line]).isEmpty())) {
        status.setText("请先预览整张图像，停止预览后，在「两条激光线选区」中框选本次要用的激光线。");
        return;
    }
    settings.fps = fps.value();
    settings.manualExposure = manualExposure.isChecked();
    settings.exposureUs = exposure.value();
    settings.gainDb = gain.value();
    settings.frameLimit = requested == ExperimentMode::Capture ? imageCount.value() :
                          requested == ExperimentMode::Track ? trackingLimit.value() : 0;
    settings.outputRoot = outputFolder.text();
    settings.saveTrackingImages = analyze && trackingImages.isChecked();
    if (analyze) {
        settings.fit = fit[line];
        settings.fitImageSize = regionImageSize;
        settings.calibration = calibration;
        if (settings.calibration)
            settings.calibration->plane = laserPlanes[line];
    }
    settings.useFixedBase = analyze && fixedBase.isChecked();
    settings.rough = {rough[0].value(), rough[1].value(), rough[2].value()};
    settings.searchRadiusMm = searchRadius.value();
    mode = requested;
    stopRequested = false;
    markEndRequested = false;
    shownPreviewFrame.reset();
    imageCameraSerial = settings.serial;
    sensorView.showImage({});
    trajectory.setRowCount(0);
    latest.setText("等待相机首帧");
    status.setText(analyze && !settings.useFixedBase && mode == ExperimentMode::FindStart
        ? "正在接入相机。请在粗起点附近手动移动台架，搜索范围以你的实际扫描为准。"
        : "正在打开相机并开始采集…");
    setBusy(true, true);
    worker.setFuture(QtConcurrent::run([this, settings] {
        return runLiveExperiment(settings, stopRequested, markEndRequested, [this](const ExperimentFrame &frame) {
            QMetaObject::invokeMethod(this, [this, frame] { showFrame(frame); }, Qt::QueuedConnection);
        });
    }));
}

void LivePanel::showFrame(const ExperimentFrame &frame)
{
    if (!frame.image.isNull()) {
        if (imageCameraSerial == regionCameraSerial && frame.image.size() == regionImageSize)
            sensorView.showRegions({fitRegion(fit[0]), fitRegion(fit[1])});
        else
            sensorView.showRegions({});
        const QPointF marker = frame.pixel ? QPointF(frame.pixel->u, frame.pixel->v) : QPointF();
        sensorView.showImage(frame.image, marker, frame.pixel.has_value());
        shownPreviewFrame = frame.deviceId;
    }
    const QString shown = shownPreviewFrame ? QString("  ·  画面帧号 %1").arg(*shownPreviewFrame) : QString();
    if (frame.status == "start_confirmed" || frame.status == "appearance_candidate")
        latest.setText(QString("起点候选来自相机帧号 %1，采集时间 %2 s。").arg(frame.deviceId).arg(value(frame.elapsedSeconds)));
    else
        latest.setText(QString("记录 %1 张，最新帧号 %2，采集后 %3 s%4。").arg(frame.index).arg(frame.deviceId)
                       .arg(value(frame.elapsedSeconds), shown));
    if (mode != ExperimentMode::Track && mode != ExperimentMode::FindStart)
        return;
    if (mode == ExperimentMode::Track && frame.pixel && !markEndRequested && worker.isRunning())
        markEnd.setEnabled(true);
    QStringList fields{QString::number(frame.deviceId), value(frame.elapsedSeconds), {}, {}, {}, {}, fitLabel(frame.status)};
    if (frame.pixel)
        fields[2] = QString("(%1, %2)").arg(value(frame.pixel->u), value(frame.pixel->v));
    if (frame.position) {
        fields[3] = value(frame.position->x);
        fields[4] = value(frame.position->y);
        fields[5] = value(frame.position->z);
        fields[6] += " · " + coordinateLabel(frame.coordinateFrame);
    }
    if (trajectory.rowCount() >= visibleResultRows)
        trajectory.removeRow(0);
    const int row = trajectory.rowCount();
    trajectory.insertRow(row);
    for (int column = 0; column < fields.size(); ++column)
        trajectory.setItem(row, column, new QTableWidgetItem(fields[column]));
    trajectory.scrollToBottom();
}
