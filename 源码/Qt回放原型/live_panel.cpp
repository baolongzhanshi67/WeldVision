#include "live_panel.h"
#include "plan_panel.h"
#include "robot_panel.h"
#include "transfer_panel.h"
#include "cloud_panel.h"
#include "corner_panel.h"
#include "laser_regions.h"
#include "replay_data.h"
#include "split_dialog.h"
#include "intrinsic_dialog.h"
#include "eye_dialog.h"
#include "tracking_report.h"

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
    if (frame == "camera")
        return "相机";
    return {};
}

QString fitLabel(const QString &status)
{
    if (status == "appearance_candidate") return "进入候选（待核实）";
    if (status == "joint") return "单帧折点";
    if (status == "track_pending") return "候选 · 待连续确认";
    if (status == "track_stable") return "稳定跟踪";
    if (status == "uncertain_line") return "目标线位置不明确";
    if (status == "stripe_mismatch") return "折点偏离亮带";
    if (status == "ambiguous_direction") return "方向不明确，跳过本帧";
    if (status == "upper_branch_gap") return "上段断开，拒绝外推";
    if (status == "start_confirmed") return "位置变化候选（待核实）";
    if (status == "manual_end") return "试验终点";
    if (status == "invalid_laser_intersection") return "无有效深度，请核对光面";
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

LivePanel::LivePanel(QWidget *replayPage, RunLog *logger, const std::function<void(const QString &)> &replayResult)
    : log(logger)
{
    auto *root = new QVBoxLayout(this);
    root->setContentsMargins(14, 8, 14, 8);
    root->setSpacing(6);
    auto *header = new QHBoxLayout;
    auto *title = new QLabel("焊缝视觉精定位");
    title->setObjectName("brand");
    header->addWidget(title);
    header->addStretch();
    auto *deliveryState=new QLabel;
    header->addWidget(deliveryState);
    header->addSpacing(12);
    header->addWidget(&deviceState);
    header->addSpacing(12);
    auto *robotState=new QLabel("机械臂 · 未连接");
    header->addWidget(robotState);
    header->addSpacing(12);
    stop.setText("停止采集");
    stop.setToolTip("停止当前相机采集任务，包括实时定位和跟踪。");
    stop.setObjectName("stopStream");
    stop.setEnabled(false);
    header->addWidget(&stop);
    root->addLayout(header);
    tabs = new QTabWidget;
    tabs->setObjectName("pages");
    auto *live = new QWidget;
    auto *device = new QWidget;
    calibrationPage = new QWidget;
    tabs->addTab(live, "实时定位");
    tabs->addTab(device, "设备调试");
    tabs->addTab(calibrationPage, "系统标定");
    tabs->addTab(replayPage, "实验回放");
    robotPanel=new RobotPanel(log,robotState);
    tabs->addTab(robotPanel, "机器人通信");
    transfer=new TransferPanel(log,deliveryState);
    tabs->addTab(transfer,"轨迹发送");
    cloud=new CloudPanel([this]{start(ExperimentMode::Cloud);},[this]{return experimentRoot();});
    cloud->cameraFrame=[this](QString &serial){
        if(imageCameraSerial.isEmpty()||imageCameraSerial!=camera.currentData().toString())return QImage{};
        serial=imageCameraSerial;
        return sensorView.currentImage();
    };
    tabs->addTab(cloud,"立焊点云");
    planner=new PlanPanel([this]{
        if(usingPath)return paths.at(seamChoice.currentIndex()-1).toObject();
        QJsonArray a,b;
        for(int i=0;i<3;++i){a.append(rough[i].value());b.append(roughEnd[i].value());}
        return QJsonObject{{"start_point",a},{"end_point",b},{"manual",true}};
    });
    tabs->addTab(planner,"轨迹规划");
    cloud->preview=[this](const vertical::Result &r,bool descending){
        std::vector<planning::Input> paths;
        auto segments=vertical::tracks(r,descending);
        int index=0;
        for(auto &points:segments){
            const int number=descending?int(segments.size())-index:index+1;
            QString name=QString("立焊 · 段 %1 · %2").arg(number).arg(descending?"向下":"向上");
            planning::Input item{std::move(points),name,r.frame,0,r.tool};
            item.note=r.source+" · 观测段，端点待核。"+r.review;
            paths.push_back(std::move(item));++index;
        }
        if(paths.empty())return;
        planner->setSources(std::move(paths));tabs->setCurrentWidget(planner);
    };
    auto *stack = new QSplitter(Qt::Vertical);
    stack->setChildrenCollapsible(false);
    stack->addWidget(tabs);
    stack->addWidget(log);
    stack->setStretchFactor(0,1);
    stack->setStretchFactor(1,0);
    stack->setSizes({620,36});
    stack->setHandleWidth(8);
    root->addWidget(stack, 1);
    auto *run = new QVBoxLayout(live);
    auto *debug = new QHBoxLayout(device);
    run->setSpacing(6);
    debug->setSpacing(7);
    inputs = new QWidget;
    auto *canvas = new QVBoxLayout;
    deviceView.setObjectName("devicePreview");
    deviceView.setMinimumSize(310,240);
    canvas->addWidget(&deviceView, 1);
    canvas->addWidget(deviceView.viewTools());
    debug->addLayout(canvas, 3);
    auto *side = new QScrollArea;
    side->setWidgetResizable(true);
    side->setFrameShape(QFrame::NoFrame);
    side->setMinimumWidth(392);
    side->setMaximumWidth(520);
    side->setWidget(inputs);
    debug->addWidget(side, 2);
    auto *devices = new QGridLayout(inputs);
    devices->setContentsMargins(12,5,8,6);
    devices->setHorizontalSpacing(10);
    devices->setVerticalSpacing(8);
    devices->setColumnStretch(1,1);
    devices->setColumnStretch(3,1);
    auto heading = [&](int row,const QString &name){
        auto *label = new QLabel(name);
        label->setObjectName("section");
        devices->addWidget(label,row,0,1,4);
    };
    heading(0,"相机与成像");
    auto *refresh = new QPushButton("刷新相机");
    refresh->setObjectName("refreshCameras");
    devices->addWidget(refresh, 1, 3);
    devices->addWidget(&camera, 1, 0, 1, 3);
    camera.setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    camera.setObjectName("experimentCamera");
    camera.addItem("等待刷新");

    configure(fps, 1, 23.5, 10);
    configure(exposure, 1, 1000000, 1000);
    configure(gain, 0, 24, 0);
    manualExposure.setText("手动曝光和增益");
    manualExposure.setToolTip("勾选后按输入值设置；默认沿用相机当前设置。");
    exposure.setEnabled(false);
    gain.setEnabled(false);
    addField(devices, 2, 0, "目标帧率", fps);
    devices->addWidget(&manualExposure, 2, 2, 1, 2);
    addField(devices, 3, 0, "曝光 µs", exposure);
    addField(devices, 3, 2, "增益 dB", gain);
    heading(6,"图像与记录");
    imageCount.setRange(1, 5000);
    imageCount.setValue(30);
    trackingImages.setText("保存识别原图");
    trackingImages.setToolTip("勾选后保存每一帧原图，包括漏检帧，供回放核对。");
    addField(devices, 7, 0, "存图张数", imageCount);
    imageCount.setToolTip("仅用于「采集图像」，与跟踪帧数独立。");
    devices->addWidget(&trackingImages, 7, 2, 1, 2);


    outputFolder.setText(QDir::toNativeSeparators(defaultExperimentFolder()));
    auto *chooseFolder = new QPushButton("选择目录");
    openOutput.setText("打开本次结果");
    openOutput.setEnabled(false);
    devices->addWidget(&outputFolder, 9, 0, 1, 3);
    devices->addWidget(chooseFolder, 9, 3);
    outputFolder.setToolTip(outputFolder.text());
    connect(&outputFolder,&QLineEdit::textChanged,this,[this](const QString &path){outputFolder.setToolTip(path);});
    auto *startRegion=new QPushButton("起点线选区");
    auto *trackRegion=new QPushButton("跟踪线选区");
    startRegion->setObjectName("startRegion");
    trackRegion->setObjectName("trackRegion");
    for(auto button:{startRegion,trackRegion})
        button->setToolTip("停止预览后设置这一条线的初始位置。运行时自动随线调整。");
    preview.setText("预览图像");
    capture.setText("采集图像");
    capture.setObjectName("captureImages");
    devices->addWidget(&preview, 4, 0, 1, 2);
    devices->addWidget(startRegion,4,2);
    devices->addWidget(trackRegion,4,3);
    regionState.setWordWrap(true);
    devices->addWidget(&regionState, 5, 0, 1, 4);
    devices->addWidget(&capture, 10, 0, 1, 4);
    quality.setWordWrap(true);
    quality.setToolTip("每 8 行采样，统计超过最低灰度及达到 255 的行占比。多亮带仅提示，双激光也可触发。");
    devices->addWidget(&quality,11,0,1,4);
    devices->setRowStretch(11,1);
    deviceLatest.setWordWrap(true);
    deviceLatest.setText("预览后停止，选择要设置的起点线或跟踪线。");
    devices->addWidget(&deviceLatest,12,0,1,4);
    taskInputs = new QWidget;
    auto *grid = new QGridLayout(taskInputs);
    grid->setContentsMargins(0,0,0,0);
    const QStringList axes{"X","Y","Z"};
    for (int col : {2,4,6})
        grid->setColumnStretch(col, 1);
    for (int row = 0; row < 2; ++row) {
        const QString name = row ? "粗终点" : "粗起点";
        grid->addWidget(new QLabel(name + "（mm）"), row, 0);
        for (int i = 0; i < 3; ++i) {
            auto &field = row ? roughEnd[i] : rough[i];
            configure(field, -100000, 100000, 0, 3);
            field.setAccessibleName(name + axes[i]);
            field.setToolTip("机器人基座坐标，单位 mm。自动终点用粗起点到粗终点确定扫描方向。");
            addField(grid, row, 2*i+1, axes[i], field);
        }
    }
    entryState.setText("起点模式 · 自动判断");
    entryState.setObjectName("entryState");
    entryState.setToolTip("连续 5 帧有条纹但无折点，等待折点出现。已有稳定折点时检查位置变化。小幅变化需要前 5 帧作参照、后 3 帧复核，确认后回取候选帧。");
    grid->addWidget(&entryState,0,7);
    auto *endBar=new QHBoxLayout;
    autoEnd.setText("自由端自动终点");
    autoEnd.setToolTip("仅实时跟踪使用。手动输入用基座输出，导入直线焊道用用户系输出。进入半径且向前扫描，条纹可见但连续 5 帧无折点，确认后结束采集。");
    endRadius.setRange(1,100);endRadius.setDecimals(1);endRadius.setValue(10);endRadius.setSuffix(" mm");
    endRadius.setToolTip("最后稳定点与粗终点的三维距离上限。按粗定位误差设置。");
    endRadius.setMinimumWidth(130);
    endRadius.setEnabled(false);
    connect(&autoEnd,&QCheckBox::toggled,&endRadius,&QDoubleSpinBox::setEnabled);
    endBar->addWidget(&autoEnd);endBar->addWidget(new QLabel("半径"));endBar->addWidget(&endRadius);
    grid->addLayout(endBar,1,7);
    setupSync(grid);
    auto *cornerBar=new QHBoxLayout;
    cornerBar->addWidget(new QLabel("跟踪终点"));
    endMode.setObjectName("cornerMode");
    endMode.addItems({"按粗焊道","自由端","板面相接","板面相接＋查孔","自动识别（试验）","T 型 · 焊缝直线＋孔边（试验）"});
    endMode.setToolTip("平焊粗终点与板面相接时默认按焊缝直线筛选，手填粗点需手选 T 型。原端板拟合仍可选。仅记录候选，手动停止。");
    cornerBar->addWidget(&endMode);
    auto *demo=new QPushButton("终点模拟");
    demo->setObjectName("cornerDemo");
    connect(demo,&QPushButton::clicked,this,[this]{corner::review(this);});
    cornerBar->addWidget(demo);
    cornerStatus.setObjectName("cornerStatus");
    cornerStatus.setStyleSheet("color:#145d75;font-weight:600;");
    cornerStatus.setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Preferred);
    cornerBar->addWidget(&cornerStatus,1);
    grid->addLayout(cornerBar,4,0,1,8);
    connect(&endMode,&QComboBox::currentIndexChanged,this,[this]{updateEndMode();});
    setupPath(grid);
    updateEndMode();
    run->addWidget(taskInputs);
    auto *actions = new QHBoxLayout;
    seek.setText("起点精定位（5 秒）");
    seek.setObjectName("liveFindStart");
    seek.setToolTip(entryState.toolTip());
    track.setText("实时跟踪");
    track.setObjectName("liveTrack");
    markEnd.setText("标记试验终点");
    markEnd.setToolTip("把下一条稳定跟踪点记录为本轮终点事件。");
    markEnd.setEnabled(false);
    for (auto *button : {&seek, &track, &markEnd})
        actions->addWidget(button);
    planeChoice.addItems({"光面随任务","用起点光面","用跟踪光面"});
    planeChoice.setToolTip("选区仍随任务。试算时按实际照到的激光选择对应标定，不改原标定。");
    actions->addWidget(&planeChoice);
    actions->addStretch();
    auto *setup = new QPushButton("前往设备调试");
    connect(setup, &QPushButton::clicked, this, [this]{ tabs->setCurrentIndex(1); });
    actions->addWidget(&counts);
    actions->addWidget(setup);
    run->addLayout(actions);
    latest.setText("等待图像");
    latest.setObjectName("liveLatest");
    latest.setWordWrap(true);
    run->addWidget(&latest);
    status.setObjectName("liveStatus");
    status.setWordWrap(true);
    status.setText("请到「设备调试」刷新相机。已保存的选区可直接复用。");
    replayOutput.setText("回放本次结果");
    replayOutput.setEnabled(false);
    auto *footer = new QHBoxLayout;
    footer->addWidget(&status,1);
    footer->addWidget(&openOutput);
    footer->addWidget(&replayOutput);
    auto *activity = new QWidget;
    footer->setContentsMargins(0,0,0,0);
    activity->setLayout(footer);
    root->insertWidget(1,activity);
    connect(tabs,&QTabWidget::currentChanged,this,[this,activity](int index){
        activity->setVisible((index != 3 && index != 7) || stop.isEnabled());
    });
    setupCalibration();

    trajectory.setObjectName("liveTrajectory");
    trajectory.setColumnCount(7);
    trajectory.setHorizontalHeaderLabels({"相机帧号", "时间 s", "折点 (u, v)", "X mm", "Y mm", "Z mm", "坐标系 / 状态"});
    trajectory.verticalHeader()->hide();
    trajectory.horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    trajectory.horizontalHeader()->setStretchLastSection(true);
    trajectory.setEditTriggers(QAbstractItemView::NoEditTriggers);
    trajectory.setAlternatingRowColors(true);
    auto *split = new QSplitter;
    sensorView.setMinimumSize(290, 160);
    sensorView.setEmptyMessage("等待相机图像");
    deviceView.setEmptyMessage("等待预览");
    split->addWidget(&sensorView);
    auto *right = new QSplitter(Qt::Vertical);
    auto *results=new QWidget;
    auto *column=new QVBoxLayout(results);
    column->setContentsMargins(0,0,0,0);
    pointReadout.setStyleSheet("color:#0d5265;background:#dff2f2;font-size:16px;font-weight:bold;padding:6px;");
    pointReadout.setWordWrap(true);
    pointReadout.setObjectName("livePointReadout");
    column->addWidget(&pointReadout);
    column->addWidget(&trajectory,1);
    right->addWidget(results);
    right->addWidget(&trend);
    right->setSizes({285,105});
    split->addWidget(right);
    split->setSizes({510, 675});
    split->setChildrenCollapsible(false);
    run->addWidget(split, 1);

    setStyleSheet(R"(
        QWidget {font: 14px "Microsoft YaHei UI"; color:#1b3749;}
        LivePanel, QTabWidget::pane {background:#f3f7fa;}
        QTabWidget::pane {border:1px solid #ccd9e1;}
        QTabBar::tab {padding:8px 19px; background:#dde8ef; border-right:2px solid #f3f7fa;}
        QTabBar::tab:selected {background:#173e55; color:white;}
        QLabel#brand {font-size:21px;font-weight:bold;color:#143f56;}
        QLabel#section {font-size:16px;font-weight:bold;}
        QLabel#liveStatus {background:#dfedf2; padding:6px;}
        QLineEdit,QSpinBox,QDoubleSpinBox,QComboBox {min-height:25px;}
        QPushButton {min-height:24px; padding:3px 10px; border-radius:4px; border:1px solid #b4c7d2; background:white;}
        QPushButton:hover {border-color:#14746c;}
        QPushButton#captureImages, QPushButton#liveTrack, QPushButton#liveFindStart {background:#12695e;color:white;border-color:#12695e;}
        QPushButton#stopStream:enabled {background:#ac382a;color:white;}
        QPushButton:disabled, QPushButton#captureImages:disabled, QPushButton#liveTrack:disabled, QPushButton#liveFindStart:disabled {background:#e1e9ed;color:#72848c;border-color:#d0dce1;}
        QTableWidget {background:white;alternate-background-color:#eff5f8;}
        QSplitter::handle {background:#ccdae1;}
    )");
    connect(&camera, &QComboBox::currentIndexChanged, this, [this]{updateReadiness();});
    updateReadiness();
    log->add("系统", "工作台已启动。机器人通信仅供只读监测，需手动连接。");
    connect(refresh, &QPushButton::clicked, this, [this] { refreshDevices(); });
    connect(chooseFolder, &QPushButton::clicked, this, [this] { selectOutputFolder(); });
    connect(startRegion,&QPushButton::clicked,this,[this]{editFitSettings(0);});
    connect(trackRegion,&QPushButton::clicked,this,[this]{editFitSettings(1);});

    connect(&manualExposure, &QCheckBox::toggled, &exposure, &QWidget::setEnabled);
    connect(&manualExposure, &QCheckBox::toggled, &gain, &QWidget::setEnabled);
    connect(&preview, &QPushButton::clicked, this, [this] { start(ExperimentMode::Preview); });
    connect(&capture, &QPushButton::clicked, this, [this] { start(ExperimentMode::Capture); });
    connect(&seek, &QPushButton::clicked, this, [this] { start(ExperimentMode::FindStart); });
    connect(&track, &QPushButton::clicked, this, [this] { start(ExperimentMode::Track); });
    connect(&markEnd, &QPushButton::clicked, this, [this] {
        if(endDetector)endDetector->cancel(receivedIndex,"已选择人工标记");
        markEndRequested = true;
        markEnd.setEnabled(false);
        notify("等待下一条稳定跟踪点作为本次试验终点…");
    });
    connect(&stop, &QPushButton::clicked, this, [this] {
        if(endDetector)endDetector->cancel(receivedIndex,"已人工停止");
        stopRequested = true;
        stop.setEnabled(false);
        notify("正在停止并保存本次记录…");
    });
    connect(&openOutput, &QPushButton::clicked, this, [this] {
        if (!QDesktopServices::openUrl(QUrl::fromLocalFile(lastFolder)))
            log->add("文件", "无法打开实验目录 " + lastFolder, Severity::Error);
    });
    connect(&replayOutput, &QPushButton::clicked, this, [this, replayResult] { tabs->setCurrentIndex(3); replayResult(lastFolder); });
    connect(&worker, &QFutureWatcher<ExperimentSummary>::finished, this, [this] {
        if(baseSession&&worker.result().outcome==ExperimentSummary::Failure)
            baseSession->disconnect("cancelled");
        pollBase();
        if(baseSession&&baseSession->pending()){
            finishing=true;stop.setEnabled(false);markEnd.setEnabled(false);
            latest.setText("采集结束，等待最后的位姿匹配…");return;
        }
        finishExperiment();
    });
    setupProfiles(header);
}

void LivePanel::finishExperiment()
{
        auto result = worker.result();
        endBase(result);
        if(mode==ExperimentMode::Track)planner->finish();
        if (!result.folder.isEmpty())
            lastFolder = result.folder;
        if (mode == ExperimentMode::Preview || mode == ExperimentMode::Capture)
            deviceLatest.setText(result.message);
        notify(result.message, result.outcome == ExperimentSummary::Failure ? Severity::Error :
                               result.outcome == ExperimentSummary::Notice ? Severity::Warning : Severity::Info);
        if (!result.folder.isEmpty())
            log->add("文件", "实验目录 " + QDir::toNativeSeparators(result.folder));
        if(mode==ExperimentMode::Track && !result.folder.isEmpty()) {
            try {
                const auto rows=loadRecordedAnalysis(recordedAnalysisPath(result.folder));
                const auto path=QDir(result.folder).filePath("tracking_report.html");
                if(writeTrackReport(path,"实机记录 · "+result.folder,rows,seam::recordedEnd(result.folder)))log->add("实验报告",path);
                else log->add("实验报告","保存报告失败。",Severity::Warning);
            } catch(const std::exception &e){log->add("实验报告",QString::fromUtf8(e.what()),Severity::Warning);}
        }
        setBusy(false, false);
        if(mode==ExperimentMode::Cloud)
            cloud->finished(result.folder,result.message,result.outcome!=ExperimentSummary::Failure);
        updateReadiness();
        if(result.outcome==ExperimentSummary::Failure) deviceState.setText("任务异常 · 查看日志");
        else if(!camera.currentData().toString().isEmpty()) deviceState.setText("已停止 · "+camera.currentData().toString());
}

LivePanel::~LivePanel()
{
    stopRequested = true;
    worker.waitForFinished();
    if(baseSession){
        robotPanel->onMatrix={};robotPanel->onLoss={};
        baseSession->disconnect("cancelled");
        baseSession->poll(alignment::nanos(),[](const auto&){});
    }
    if (saveTimer.isActive()) saveProfile(autoPath);
}

void LivePanel::setBusy(bool busy, bool activeStream)
{
    cloud->setCapturing(busy);
    transfer->setMeasuring(busy);
    importProfile.setEnabled(!busy);
    inputs->setEnabled(!busy);
    taskInputs->setEnabled(!busy);
    planeChoice.setEnabled(!busy);
    calibrationPage->setEnabled(!busy);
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
    mode = ExperimentMode::Preview;
    notify("正在枚举大恒相机…");
    // Enumeration has a short SDK timeout. The capture/analysis worker remains independent.
    try {
        const auto devices = discoverCameras();
        const auto previous = preferredCamera;
        camera.clear();
        for (const auto &device : devices)
            camera.addItem(QString("%1 · %2").arg(device.model, device.serial), device.serial);
        if (devices.empty())
            camera.addItem("未发现设备");
        else if (const int match = camera.findData(previous); match >= 0)
            camera.setCurrentIndex(match);
        deviceLatest.setText(devices.empty() ? "等待相机连接" : "预览后停止，选择要设置的激光线。");
        notify(devices.empty() ? "SDK 枚举到 0 台相机。请检查网口链路和相机 IP，再刷新。"
                       : QString("发现 %1 台相机。已有选区可直接定位，首次请预览后设置所需选区。")
                             .arg(static_cast<qulonglong>(devices.size())), devices.empty() ? Severity::Warning : Severity::Info);
    } catch (const std::exception &error) {
        camera.clear();
        camera.addItem("刷新失败");
        notify(QString::fromUtf8(error.what()), Severity::Error);
    }
}

void LivePanel::selectOutputFolder()
{
    const auto selected = QFileDialog::getExistingDirectory(this, "选择实验输出目录", outputFolder.text());
    if (!selected.isEmpty())
        outputFolder.setText(QDir::toNativeSeparators(selected));
}

void LivePanel::editFitSettings(int line)
{
    const auto &image = sensorView.currentImage();
    if (image.isNull() || imageCameraSerial != camera.currentData().toString()) {
        log->add("设备调试","没有当前相机的预览图，无法设置选区。",Severity::Warning);
        QMessageBox::information(this, "激光线选区", "请先预览这台相机，目标条纹清晰后停止预览。");
        return;
    }

    auto choice = fit;
    if (regionCameraSerial != imageCameraSerial || regionImageSize != image.size())
        for(auto &r : choice) r.endColumn = r.firstColumn = 0;
    if (!editLaserRegion(this,image,choice[line],line,false)) return;
    fit = choice;
    std::array<QRect,2> bounds{};
    for(int i=0;i<2;++i){
        auto r=fitRegion(fit[i]);
        if(!r.isEmpty()&&image.rect().contains(r))bounds[i]=r;
    }
    regionCameraSerial = imageCameraSerial;
    regionImageSize = image.size();
    scheduleSave();
    sensorView.showRegions(bounds);
    deviceView.showRegions(bounds);
    updateReadiness();
    log->add("设备调试",regionState.text());
    status.setText(line?"跟踪线选区已保存，运行时橙框自动跟随。":"起点线选区已保存，运行时蓝框自动跟随。");
}

bool editLaserRegion(QWidget *parent,const QImage &image,weld::FitOptions &fit,int line,bool replay)
{
    QDialog dialog(parent);
    const QString role=line?"跟踪线":"起点线";
    dialog.setWindowTitle((replay?QString("回放 · "):QString("设备调试 · "))+role+"选区");
    dialog.resize(820,670);
    QVBoxLayout layout(&dialog);
    auto *help=new QLabel("本次只选"+role+"。每框只放一条光纹，折点上下留足长度。可手动拖框试识别，或点「自动找线」切换候选。");
    help->setWordWrap(true);
    layout.addWidget(help);
    auto *tools=new QHBoxLayout;
    auto *find=new QPushButton("自动找线");
    auto *next=new QPushButton("下一条候选");
    find->setObjectName("findLaser");
    next->setObjectName("nextLaser");
    QDoubleSpinBox peak;
    configure(peak,1,255,fit.minPeak);
    peak.setMinimumWidth(120);
    tools->addWidget(find);
    tools->addWidget(next);
    tools->addStretch();
    tools->addWidget(new QLabel("最低峰值灰度"));
    tools->addWidget(&peak);
    layout.addLayout(tools);
    auto *editor=new ImagePreview;
    editor->setMinimumSize(420,280);
    layout.addWidget(editor,1);
    auto *summary=new QLabel;
    summary->setObjectName("laserSummary");
    summary->setWordWrap(true);
    summary->setMinimumHeight(summary->fontMetrics().lineSpacing()*2+10);
    layout.addWidget(summary);
    QRect box=fitRegion(fit);
    if(!image.rect().contains(box))box={};
    std::vector<weld::LaserCandidate> choices;
    int index=0;
    const auto gray=image.convertToFormat(QImage::Format_Grayscale8);
    const cv::Mat input(gray.height(),gray.width(),CV_8UC1,const_cast<uchar*>(gray.constBits()),gray.bytesPerLine());
    const auto scan=[&]{
        choices.clear();
        try {choices=weld::laserCandidates(input,peak.value(),line==0);}
        catch(const std::exception &){return false;}
        index=0;
        return true;
    };
    const auto settings=[&]{
        return weld::FitOptions{box.top(),box.bottom()+1,0,peak.value(),box.left(),box.right()+1};
    };
    auto draw=[&](const QString &note){
        std::array<QRect,2> boxes{};
        boxes[line]=box;
        editor->showRegions(boxes);
        editor->showImage(image);
        next->setEnabled(choices.size()>1);
        const auto feedback=[&](const QString& text,bool success=false){
            summary->setStyleSheet(success?"color:#11584c;background:#e2f4ee;padding:5px":"color:#843f0f;background:#fff0e1;padding:5px");
            summary->setText(note+"　"+text);
        };
        if(box.isEmpty()){feedback("未选择光条。");return;}
        int inside=0;
        const weld::LaserCandidate *hint=nullptr;
        for(const auto& c:choices)if(box.contains(qRound(c.joint.u),qRound(c.joint.v))){
            ++inside;hint=&c;
        }
        if(inside>1){
            feedback("框内有多个候选，请点「自动找线」后逐条选择。两路要分别保存。");
            return;
        }
        try {
            // Use the same first-frame search as acquisition, with no retained tracking history.
            auto frame=weld::LaserTracker{}.push(input,settings(),false,0,line==0);
            const auto &joint=frame.primary.fit;
            if(joint.point){
                const auto p=*joint.point;
                editor->showImage(image,{p.u,p.v},true);
                editor->showFit(joint);
                feedback(QString("单帧折点 (%1, %2) px · 转角 %3°　请确认对应%4。")
                         .arg(p.u,0,'f',1).arg(p.v,0,'f',1).arg(joint.angleDeg,0,'f',1).arg(role),true);
                return;
            }
            QString why=fitLabel(QString::fromLatin1(joint.reason));
            if(hint)why="框内未检出，建议点「自动找线」扩大到上下两段。";
            else if(!choices.empty())why="框内未检出，框外有候选，请点「自动找线」。";
            else why+="。请检查条纹是否过宽、反光或断开，或把折点上下两段都框入。";
            feedback(why+"　"+stripeQuality(gray,box,peak.value()));
        } catch(const std::exception&){feedback("本帧分析失败，请重新选区或换一帧。");}
    };
    auto select=[&]{
        const auto &c=choices[index];
        box=fitRegion(c.box);
        draw(QString("候选 %1 / %2").arg(index+1).arg(choices.size()));
    };
    auto locate=[&]{
        if(!scan()){draw("全图分析失败，请手动拖框。");return;}
        if(choices.empty()){draw("未找到自动候选。可手动拖框或换一帧。");return;}
        index=line?int(choices.size())-1:0;
        if(!box.isEmpty()){
            const auto dist=[&](const auto &c){return std::hypot(c.joint.u-box.center().x(),c.joint.v-box.center().y());};
            for(int i=0;i<int(choices.size());++i)if(dist(choices[i])<dist(choices[index]))index=i;
        }
        select();
    };
    editor->onRegionSelected([&](const QRect &r){
        if(r.width()<=24 || r.height()<150){
            draw("新框过小，未采用。请把上下两段框进去。"+QString(box.isEmpty()?"":"下方为原框结果。"));
            return;
        }
        box=r;
        draw("手动选区");
    });
    QObject::connect(find,&QPushButton::clicked,&dialog,locate);
    QObject::connect(next,&QPushButton::clicked,&dialog,[&]{
        if(choices.empty())return;
        index=(index+1)%int(choices.size());
        select();
    });
    peak.setKeyboardTracking(false);
    QObject::connect(&peak,&QDoubleSpinBox::valueChanged,&dialog,[&]{
        if(box.isEmpty())locate();
        else {scan();draw("已更新最低峰值");}
    });
    if(box.isEmpty())locate();else {scan();draw("已载入"+role+"原选区");}
    QDialogButtonBox buttons(QDialogButtonBox::Ok|QDialogButtonBox::Cancel);
    buttons.button(QDialogButtonBox::Ok)->setText(replay?"确认并分析":"保存并复用");
    buttons.button(QDialogButtonBox::Cancel)->setText("取消");
    layout.addWidget(&buttons);
    QObject::connect(&buttons,&QDialogButtonBox::accepted,&dialog,[&]{
        if(box.isEmpty()){summary->setText("请先选中一条激光线。");return;}
        dialog.accept();
    });
    QObject::connect(&buttons,&QDialogButtonBox::rejected,&dialog,&QDialog::reject);
    if(dialog.exec()!=QDialog::Accepted)return false;
    fit=settings();
    return true;
}

void LivePanel::setupCalibration()
{
    using Part=CalibrationParts::Part;
    const std::array<QString,5> names{"相机内参","起点激光平面","跟踪激光平面","机械臂手眼","全部标定"};
    const std::array<QString,5> ids{"intrinsics","start_plane","tracking_plane","hand_eye","calibration"};
    const std::array<QString,4> hints{"关闭双激光，拍摄不同角度的棋盘。","每组拍两张，关灯拍棋盘，再单开起点激光。",
        "每组拍两张，关灯拍棋盘，再单开跟踪激光。","固定棋盘，关闭双激光，采集图像和机械臂位姿。"};
    auto *outer=new QVBoxLayout(calibrationPage);
    outer->setContentsMargins(0,0,0,0);
    auto *scroll=new QScrollArea;
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    outer->addWidget(scroll);
    auto *body=new QWidget;
    scroll->setWidget(body);
    auto *layout=new QVBoxLayout(body);
    layout->setContentsMargins(16,12,16,12);
    layout->setSpacing(10);
    auto *bar=new QHBoxLayout;
    auto *heading=new QLabel("系统标定");
    heading->setStyleSheet("font-size:19px;font-weight:600;color:#17364a");
    bar->addWidget(heading);
    bar->addStretch();
    auto *load=new QPushButton("导入完整标定");
    auto *save=new QPushButton("导出全部标定");
    auto *clear=new QPushButton("清除全部");
    bar->addWidget(load);bar->addWidget(save);bar->addWidget(clear);
    layout->addLayout(bar);
    calibrationState.setWordWrap(true);
    calibrationState.setTextFormat(Qt::PlainText);
    layout->addWidget(&calibrationState);

    auto *grid=new QGridLayout;
    grid->setSpacing(12);
    layout->addLayout(grid);
    std::array<QLabel*,4> badges{},details{};
    std::array<QPushButton*,4> wizard{};
    std::array<QPushButton*,5> imports{},exports{};
    imports[Part::All]=load;exports[Part::All]=save;
    const std::array<QString,4> wizardNames{"intrinsicWizard","splitWizard","trackingWizard","eyeWizard"};
    for(int i=0;i<4;++i){
        auto *card=new QFrame;
        card->setObjectName("calibrationCard");
        card->setStyleSheet("QFrame#calibrationCard{background:white;border:1px solid #cbdbe4;border-radius:7px;}");
        auto *box=new QVBoxLayout(card);
        box->setContentsMargins(15,13,15,13);
        box->setSpacing(9);
        auto *top=new QHBoxLayout;
        auto *title=new QLabel(QString("0%1   ").arg(i+1)+names[i]);
        title->setStyleSheet("font-size:17px;font-weight:600;color:#16384e");
        top->addWidget(title);top->addStretch();
        top->addWidget(badges[i]=new QLabel);
        box->addLayout(top);
        details[i]=new QLabel;
        details[i]->setTextFormat(Qt::PlainText);
        details[i]->setWordWrap(true);
        details[i]->setMinimumHeight(2*details[i]->fontMetrics().lineSpacing()+4);
        details[i]->setStyleSheet("color:#37586b");
        box->addWidget(details[i],1);
        auto *row=new QHBoxLayout;
        wizard[i]=new QPushButton("采集与计算");
        wizard[i]->setObjectName(wizardNames[i]);
        wizard[i]->setStyleSheet("background:#12687a;color:white;font-weight:600;padding:6px 12px;border-radius:4px");
        wizard[i]->setToolTip(hints[i]);
        row->addWidget(wizard[i],2);
        row->addWidget(imports[i]=new QPushButton("导入"),1);
        row->addWidget(exports[i]=new QPushButton("导出"),1);
        box->addLayout(row);
        grid->addWidget(card,i/2,i%2);
        grid->setColumnStretch(i%2,1);
    }
    layout->addStretch();

    refreshCalibration=[this,badges,details,exports,hints,clear]{
        const auto &cam=parts.camera;
        bool warn=false;
        for(int i=0;i<4;++i){
            auto p=Part(i);
            bool ready=parts.has(p),review=parts.review(p);
            warn|=review;
            exports[i]->setEnabled(ready);
            badges[i]->setText(!ready?"待标定":!cam?"待补内参":review?"需复核":"已载入");
            badges[i]->setStyleSheet(QString("border-radius:4px;padding:3px 8px;font-weight:600;")+
                (!ready?"background:#eff3f6;color:#516675":!cam||review?"background:#fff0df;color:#935000":
                 "background:#dff4ed;color:#116657"));
            QString text=hints[i];
            if(ready && p==Part::Intrinsics){
                const auto &k=cam->intrinsic;
                text=QString("%1 × %2 px   ·   焦距 fx %3   fy %4\n主点 cx %5   cy %6")
                    .arg(cam->width).arg(cam->height).arg(value(k(0,0)),value(k(1,1)),value(k(0,2)),value(k(1,2)));
            }else if(ready && p==Part::Eye){
                const auto &e=*parts.eyeValue();
                text=QString("相机 → 工具 %1   ·   %2\n平移 (mm)   %3   %4   %5").arg(e.tool)
                    .arg(e.controller,value(e.toolFromCamera(0,3)),value(e.toolFromCamera(1,3)),value(e.toolFromCamera(2,3)));
            }else if(ready){
                const auto &v=*parts.planes[i-1];
                text=QString("平面系数   A %1    B %2\nC %3    D %4 mm")
                    .arg(QString::number(v[0],'g',6),QString::number(v[1],'g',6),
                         QString::number(v[2],'g',6),QString::number(v[3],'g',6));
            }
            details[i]->setText(text);
        }
        exports[Part::All]->setEnabled(parts.has(Part::All));
        clear->setEnabled(parts.has(Part::All));
        QString tip=warn?"部分结果的内参不同或来源未知。参数已保留，请复核标记项后再使用。":
            "单项导入只更新当前区域。完整导入仅更新文件中已有的项目。采集光平面和手眼前请先准备内参。";
        if(!parts.serial.isEmpty())tip="相机 "+parts.serial+"    "+tip;
        calibrationState.setText(tip);
        calibrationState.setStyleSheet(warn?"background:#fff0df;color:#874700;padding:8px":"background:#e6f1f6;color:#234f69;padding:8px");
    };
    const auto updateSummary=[this]{refreshCalibration();updateReadiness();scheduleSave();};
    refreshCalibration();
    for(int i=0;i<5;++i){
        const auto part=Part(i);
        const auto name=names[i],id=ids[i];
        imports[i]->setObjectName("import_"+id);
        exports[i]->setObjectName("export_"+id);
        imports[i]->setAccessibleName("导入"+name);
        exports[i]->setAccessibleName("导出"+name);
        imports[i]->setToolTip(part==Part::All?"导入文件中已有项目，缺少的项目会保留":"仅提取"+name+"，保留其他项目");
        connect(imports[i],&QPushButton::clicked,this,[this,part,name,updateSummary]{
            const auto path=QFileDialog::getOpenFileName(calibrationPage,"导入"+name,{},"标定文件 (*.json *.yml *.yaml)");
            if(path.isEmpty())return;
            try{
                auto fields=readCameraCalibrationFile(path);
                const auto selected=camera.currentData().toString();
                if((part==Part::Intrinsics || part==Part::All) && fields.contains("camera_matrix") &&
                   !fillCalibrationMetadata(fields,selected,calibrationPage))return;
                if(part==Part::All && fields["laser_plane"].isArray() &&
                   !fields.contains("start_laser_plane") && !fields.contains("tracking_laser_plane")){
                    bool ok=false;
                    const auto role=QInputDialog::getItem(this,"单个光平面","请选择文件对应的激光",{"起点激光","跟踪激光"},0,false,&ok);
                    if(!ok)return;
                    fields[role=="起点激光"?"start_laser_plane":"tracking_laser_plane"]=fields.take("laser_plane");
                }
                auto next=parts.merged(fields,part,selected);
                parts=std::move(next);
                updateSummary();
                log->add("系统标定","已导入"+name+"  "+path);
            }catch(const std::exception &e){
                log->add("系统标定",QString::fromUtf8(e.what()),Severity::Warning);
                QMessageBox::warning(this,"标定未更改",QString::fromUtf8(e.what()));
            }
        });
        connect(exports[i],&QPushButton::clicked,this,[this,part,id,name]{
            const auto path=QFileDialog::getSaveFileName(calibrationPage,"导出"+name,id+".json","标定 JSON (*.json)");
            if(path.isEmpty())return;
            QSaveFile file(path);
            const auto bytes=QJsonDocument(parts.fields(part)).toJson();
            if(!file.open(QIODevice::WriteOnly)||file.write(bytes)!=bytes.size()||!file.commit()){
                log->add("系统标定","导出失败 "+path+"  "+file.errorString(),Severity::Error);
                QMessageBox::warning(this,"导出失败","无法保存标定文件，请检查路径和写入权限。");
            }else log->add("系统标定","已导出"+name+"  "+path);
        });
    }
    connect(clear,&QPushButton::clicked,this,[this,updateSummary]{
        if(QMessageBox::question(this,"清除全部标定","确认清除工作台内的所有标定参数？磁盘文件将保留。",
                                 QMessageBox::Yes|QMessageBox::No,QMessageBox::No)!=QMessageBox::Yes)return;
        parts={};
        updateSummary();
        log->add("系统标定","已清除全部标定。");
    });
    const auto config=[this]{
        ExperimentSettings cfg;
        cfg.serial=camera.currentData().toString();
        cfg.fps=fps.value();cfg.manualExposure=manualExposure.isChecked();
        cfg.exposureUs=exposure.value();cfg.gainDb=gain.value();cfg.outputRoot=outputFolder.text();
        return cfg;
    };
    connect(wizard[0],&QPushButton::clicked,this,[this,config,updateSummary]{
        if(auto result=calibrateIntrinsics(this,config(),parts.fields(),log)){
            parts=parts.merged(calibrationOutputFields(*result),Part::Intrinsics);
            updateSummary();
        }
    });
    connect(wizard[3],&QPushButton::clicked,this,[this,config,updateSummary]{
        if(!parts.camera){QMessageBox::information(this,"机械臂手眼标定","请先标定或导入相机内参。");return;}
        if(runHandEye(this,robotPanel,*parts.camera,parts.planes,config(),log)){
            parts.solved(Part::Eye);
            updateSummary();
        }
    });
    for(int i=0;i<2;++i)connect(wizard[i+1],&QPushButton::clicked,this,[this,i,config,updateSummary]{
        if(!parts.camera){QMessageBox::information(this,"光平面标定","请先标定或导入相机内参。");return;}
        auto cfg=config();cfg.manualExposure=true;
        if(calibrateSeparate(this,*parts.camera,cfg,log,parts.planes,i)){
            parts.solved(i?Part::Tracking:Part::Start);
            updateSummary();
        }
    });

}

QString LivePanel::module() const
{
    switch (mode) {
    case ExperimentMode::Cloud: return "立焊点云";
    case ExperimentMode::Track: return "实时跟踪";
    case ExperimentMode::FindStart: return "起点定位";
    case ExperimentMode::Capture: return "原图采集";
    default: return "相机";
    }
}

void LivePanel::notify(const QString &text, Severity severity)
{
    status.setMinimumHeight(status.fontMetrics().horizontalAdvance(text)>status.width()-24?
                            2*status.fontMetrics().lineSpacing()+16:0);
    status.setToolTip(text);
    status.setText(text);
    log->add(module(), text, severity);
}

void LivePanel::updateReadiness()
{
    const QString sn = camera.currentData().toString();
    deviceState.setText(sn.isEmpty() ? "相机未选择" : "已枚举 · " + sn);
    const auto ready = [&](int i) {
        return !sn.isEmpty() && sn == regionCameraSerial && !fitRegion(fit[i]).isEmpty()
            ? "已配置" : "待配置";
    };
    regionState.setText(QString("起点线 %1　跟踪线 %2").arg(ready(0), ready(1)));
    if (!worker.isRunning())
        latest.setText(regionState.text());
}

void LivePanel::updateEndMode(){
    const auto path=usingPath?paths.at(seamChoice.currentIndex()-1).toObject():QJsonObject{};
    auto chosen=corner::selectMode(endMode.currentIndex(),path);
    autoEnd.setEnabled(chosen==corner::Free);
    endRadius.setEnabled(autoEnd.isEnabled()&&autoEnd.isChecked());
    QString note=chosen==corner::Free?QString("自由端 · 勾选上方自动终点后按连续失点复核"):
        QString("%1 · 需跟踪光面和只读位姿，手动停止，仅记录候选")
            .arg(chosen==corner::SeamLine?"T 型 · 先扫直线段，Z 轴向上":chosen==corner::Wall?"端板求交":chosen==corner::Inspect?"端板求交及查孔":"自由端或墙角");
    cornerStatus.setText(note);cornerStatus.setToolTip(note);
}

void LivePanel::start(ExperimentMode requested)
{
    if (worker.isRunning() || !taskInputs->isEnabled())
        return;
    const bool analyze = requested == ExperimentMode::FindStart || requested == ExperimentMode::Track;
    const int line = requested == ExperimentMode::Track ? 1 : 0;
    ExperimentSettings settings;
    mode = requested;
    settings.mode = requested;
    settings.serial = camera.currentData().toString();
    if (settings.serial.isEmpty()) {
        notify("请先到「设备调试」刷新相机并选择本次使用的相机序列号。", Severity::Warning);
        return;
    }
    if (analyze && (settings.serial != regionCameraSerial || fitRegion(fit[line]).isEmpty())) {
        notify(line?"请在设备调试中设置跟踪线选区。":"请在设备调试中设置起点线选区。", Severity::Warning);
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
        log->add(module(),line?"只分析跟踪线，橙框自动跟随。":"只分析起点线，蓝框自动跟随。");
        settings.fitImageSize = regionImageSize;
        settings.calibration = parts.camera;
        settings.measurementPlane=planeChoice.currentIndex()?planeChoice.currentIndex()-1:line;
        if(settings.calibration){
            settings.calibration->plane=parts.planes[settings.measurementPlane];
            settings.measurementCalibration=parts.fields();
        }
        log->add(module(),settings.measurementPlane?"坐标使用跟踪光面":"坐标使用起点光面");
    }
    if(analyze)applyRough(settings);
    if(requested==ExperimentMode::Cloud){
        if(!transfer->canRun(0)){
            notify("立焊点云只记录数据，请先在轨迹发送页断开发送。",Severity::Warning);
            return;
        }
        settings.frameLimit=cloud->frameLimit();
        settings.outputUser=cloud->outputUser();
        settings.calibration=parts.camera;
        if(settings.calibration)settings.calibration->plane=parts.planes[1];
        const auto issue=cloud->prepareCapture(settings);
        if(!issue.isEmpty()){notify(issue,Severity::Warning);return;}
        if(!beginBase(settings))return;
        cloud->started();
    }
    if(requested==ExperimentMode::Track){
        settings.endMode=corner::selectMode(endMode.currentIndex(),settings.importedSeam);
        if(settings.endMode>=corner::Wall){
            if(usingPath&&settings.importedSeam["weld_position"].toArray().first().toInt()!=0){
                notify("墙角分析仅用于直线平焊。",Severity::Warning);return;
            }
            if(settings.measurementPlane!=1||!transfer->canRun(0)){
                notify("墙角试验请使用跟踪光面，关闭轨迹发送。",Severity::Warning);return;
            }
            if(outputMode.currentIndex()==0&&(!robotPanel->online()||!settings.calibration||!settings.calibration->eye||!settings.calibration->plane)){
                notify("墙角分析需要已连接的只读位姿和完整标定。只看图像可选择自由端。",Severity::Warning);return;
            }
        }
    }
    if(requested==ExperimentMode::Track&&settings.endMode==corner::Free&&autoEnd.isChecked()){
        if(usingPath&&settings.importedSeam["weld_position"].toArray().first().toInt()==2){
            notify("圆弧焊不能按起终点直线判断方向。请取消自动终点，按需手动标记。",Severity::Warning);
            return;
        }
        if(!usingPath&&settings.outputUser>=0){
            notify("手动粗点属于基座系。请取消自动终点，或选择基座输出。",Severity::Warning);
            return;
        }
        if(usingPath&&settings.outputUser<0){
            notify("导入的粗终点在用户系。请选择用户系输出，核对用户系号，或取消自动终点。",Severity::Warning);
            return;
        }
        settings.automaticEnd=seam::EndConfig{settings.rough,settings.roughEnd,endRadius.value(),settings.outputUser};
        if(!settings.automaticEnd->valid()){
            notify("请填写同一坐标系的粗起点和粗终点，两点距离应大于终点半径。",Severity::Warning);
            return;
        }
        if(!outputMode.currentIndex()){
            notify("自动终点需要基座坐标输出。仅调试图像时请取消勾选。",Severity::Warning);
            return;
        }
    }
    if(analyze&&settings.measurementPlane!=line&&!transfer->canRun(0)){
        notify("跨光面试算只在本机记录，请先断开轨迹发送。",Severity::Warning);
        return;
    }
    if(analyze&&settings.outputUser>=0&&!transfer->canRun(0)){
        notify("用户系结果只在本机记录，请先到「轨迹发送」断开发送。",Severity::Warning);
        return;
    }
    if(analyze&&!transfer->canRun(outputMode.currentIndex())){
        notify("请先等待发送就绪并选择基座坐标输出。仅做视觉试验可到「轨迹发送」断开。",Severity::Warning);
        return;
    }
    if(analyze&&!beginBase(settings))return;
    if(settings.endMode>=corner::Wall){
        if(!baseSession){notify("请核对只读连接及工具号，再开始墙角分析。",Severity::Warning);return;}
        std::optional<corner::P> goal;
        auto &p=settings.roughEnd;
        if(usingPath&&settings.outputUser>=0)goal=corner::P(p.x,p.y,p.z);
        monitor=std::make_unique<corner::Monitor>(*settings.calibration,settings.outputUser,settings.endMode,goal,
                                                settings.timeSource==alignment::Source::Arrival);
        cornerStatus.setText("等待轮廓 · 仅记录候选，采集结束请手动停止");
        log->add("墙角分析",goal?"粗终点附近 50 mm 分析 · 仅测量":"按当前扫描段分析 · 未使用粗终点约束");
    }
    if(requested==ExperimentMode::Track)
        planner->begin(baseSession&&!cameraDisplay?settings.outputUser:-2,settings.importedSeam.value("seam_id").toInt(),
                      baseSession?robotPanel->toolNumber():-1);
    stopRequested = false;
    markEndRequested = false;
    shownDirections = {};
    lastRegionMode.clear();
    shownPreviewFrame.reset();
    imageCameraSerial = settings.serial;
    sensorView.resetZoom();
    deviceView.resetZoom();
    sensorView.showImage({});
    deviceView.showImage({});
    detected = converted = missing = stablePoints = 0;
    trend.reset();
    quality.clear();
    intersectionFailed = false;
    counts.clear();
    deviceLatest.setText("等待相机首帧");
    if (requested != ExperimentMode::Preview)
        lastFolder.clear();
    log->add(module(),QString("相机 %1  目标 %2 fps  %3").arg(settings.serial).arg(settings.fps)
        .arg(settings.manualExposure ? QString("曝光 %1 µs  增益 %2 dB").arg(settings.exposureUs).arg(settings.gainDb) : "沿用相机曝光和增益"));
    if (analyze)
        log->add(module(), QString("选区 %1,%2 至 %3,%4  方向自动  灰度阈值 %5  %6")
            .arg(settings.fit.firstColumn).arg(settings.fit.firstRow).arg(settings.fit.endColumn).arg(settings.fit.endRow)
            .arg(settings.fit.minPeak)
            .arg(settings.calibration && settings.calibration->plane ? "启用三维换算" : "仅像素"));
    trajectory.setRowCount(0);
    refreshOutputHint();
    if(analyze&&cameraDisplay&&!baseSession)baseHint.setText("仅记录相机 · 未启用机器人坐标");
    latest.setText("等待相机首帧");
    entryState.setText(mode == ExperimentMode::FindStart ? "自动判断 · 等待初始参照" : "起点模式 · 自动判断");
    notify(mode == ExperimentMode::FindStart
        ? "先保持起点线清晰稳定，再平稳扫过起点。跟踪线可以在焊件外。"
        : "正在打开相机并开始采集…");
    deviceState.setText("连接中 · " + settings.serial);
    setBusy(true, true);
    worker.setFuture(QtConcurrent::run([this, settings] {
        return runLiveExperiment(settings, stopRequested, markEndRequested, [this](const ExperimentFrame &frame) {
            QMetaObject::invokeMethod(this, [this, frame] { showFrame(frame); }, Qt::QueuedConnection);
        });
    }));
}

void LivePanel::showFrame(const ExperimentFrame &frame)
{
    if(endDetector&&endDetector->confirmed())return;
    const auto showDirection = [&](int i,int sign) {
        if (!sign || sign == shownDirections[i]) return;
        shownDirections[i] = sign;
        log->add(module(),QString("第 %1 帧 · %2下半条纹自动锁定向%3")
                 .arg(frame.index).arg(i ? "跟踪线" : "起点线").arg(sign>0 ? "右" : "左"));
    };
    showDirection(mode==ExperimentMode::Track ? 1 : 0,frame.fit.lockedDirection);
    if (mode == ExperimentMode::FindStart && frame.entryMode != weld::EntryMode::Pending) {
        const auto label = "自动判断 · " + entryModeLabel(frame.entryMode);
        if (label != entryState.text()) {
            entryState.setText(label);
            log->add("起点定位",QString("第 %1 帧 · ").arg(frame.index) + label);
        }
    }
    if (frame.regionMode!=lastRegionMode && !frame.regionMode.isEmpty()) {
        lastRegionMode=frame.regionMode;
        if(frame.regionMode!="fixed")
            log->add(module(),QString("第 %1 帧 · ").arg(frame.index)+regionLabel(frame.regionMode),
                     frame.regionMode=="hold"?Severity::Warning:Severity::Info);
    }
    if (!frame.image.isNull()) {
        const bool match=imageCameraSerial==regionCameraSerial && frame.image.size()==regionImageSize;
        std::array<QRect,2> areas{};
        if (match) {
            if(mode==ExperimentMode::FindStart || mode==ExperimentMode::Track)
                areas[mode==ExperimentMode::Track?1:0]=fitRegion(frame.searched);

        }
        sensorView.showRegions(areas);
        deviceView.showRegions(areas);
        const QPointF marker = frame.pixel ? QPointF(frame.pixel->u, frame.pixel->v) : QPointF();
        sensorView.showImage(frame.image, marker, frame.pixel.has_value());
        deviceView.showImage(frame.image, marker, frame.pixel.has_value());
        sensorView.showFit(frame.fit);
        deviceView.showFit(frame.fit);
        QStringList hints;
        if(match) for(int i=0;i<2;++i) {
            const auto area=areas[i];
            if(!area.isEmpty()) hints << (i?"跟踪线  ":"起点线  ")+stripeQuality(frame.image,area,fit[i].minPeak);
        }
        quality.setText(hints.isEmpty()?"全图  "+stripeQuality(frame.image):hints.join("\n"));
        shownPreviewFrame = frame.deviceId;
    }
    const QString shown = shownPreviewFrame ? QString("  ·  画面帧号 %1").arg(*shownPreviewFrame) : QString();
    if (frame.status == "start_confirmed" || frame.status == "appearance_candidate")
        latest.setText(QString("起点候选来自相机帧号 %1，采集时间 %2 s。").arg(frame.deviceId).arg(value(frame.elapsedSeconds)));
    else
        latest.setText(QString("记录 %1 张，最新帧号 %2，采集后 %3 s%4。").arg(frame.index).arg(frame.deviceId)
                       .arg(value(frame.elapsedSeconds), shown));
    if (!frame.search.isEmpty())
        latest.setText(latest.text() + QString("  %1 %2 ms").arg(frame.regionMode=="fixed"?searchLabel(frame.search):regionLabel(frame.regionMode)).arg(frame.fitMs,0,'f',1));
    deviceLatest.setText(latest.text());
    const bool candidate = frame.status == "start_confirmed" || frame.status == "appearance_candidate";
    if (frame.index == 1 && !candidate)
        deviceState.setText("采集中 · " + imageCameraSerial);
    if (frame.index == 1 && !candidate)
        log->add("相机",QString("首帧 %1  %2 × %3  %4 s").arg(frame.deviceId).arg(frame.image.width()).arg(frame.image.height()).arg(value(frame.elapsedSeconds)));
    if (!candidate && frame.index > 1 && !(frame.deviceId > previousFrame && frame.deviceId - previousFrame == 1)
        && !(previousFrame == 65535 && frame.deviceId == 1))
        log->add("相机",QString("帧号不连续 %1 → %2").arg(previousFrame).arg(frame.deviceId),Severity::Warning);
    previousFrame = frame.deviceId;
    if(mode==ExperimentMode::Cloud && baseSession){
        baseSession->open(frame.resultFolder);
        baseSession->submit({frame.time,frame.index,frame.deviceId,"cloud_profile",{},0,true});
        cloud->progress(frame);
        pollBase();
        return;
    }
    if (mode != ExperimentMode::Track && mode != ExperimentMode::FindStart)
        return;
    if (!candidate) {
        if (frame.pixel) {
            if (!detected || missing)
                log->add(module(),QString("帧 %1 检出折点 (%2, %3) px，前段未检出 %4 帧")
                    .arg(frame.deviceId).arg(value(frame.pixel->u),value(frame.pixel->v)).arg(missing));
            ++detected;
            missing = 0;
            converted += frame.position.has_value();
            if (frame.status == "invalid_laser_intersection" && !intersectionFailed)
                log->add("系统标定",QString("帧 %1 已检出折点，当前光面无有效深度。请核对所框激光与光面标定是否对应。").arg(frame.deviceId),Severity::Warning);
            intersectionFailed = frame.status == "invalid_laser_intersection";
        } else if (++missing == 1 || missing == 10) {
            log->add(module(),QString("帧 %1 连续 %2 帧未检出 · %3").arg(frame.deviceId).arg(missing).arg(fitLabel(frame.status)),
                     detected || (mode == ExperimentMode::Track && missing >= 10) ? Severity::Warning : Severity::Info);
        }
        stablePoints += frame.stable;
        trend.push(frame.pixel);
        counts.setText(QString("单帧 %1 / %2    三维点 %3").arg(detected).arg(frame.index).arg(converted)
            +(mode==ExperimentMode::Track ? QString("    稳定跟踪 %1").arg(stablePoints):QString()));
    }
    if (!frame.review.isEmpty()) {
        const auto note=QString("帧 %1 · ").arg(frame.index)+reviewLabel(frame.review);
        if(endDetector&&frame.review=="end_review")
            log->add("终点确认","视觉连续 5 帧未检出折点，结合机器人位姿和运动复核。");
        else log->add(module(),note,frame.review=="reacquired"?Severity::Info:Severity::Warning);
        if(!endDetector&&(frame.review=="end_review" || frame.review=="reacquired"))status.setText(note);
    }
    if (mode == ExperimentMode::Track)
        markEnd.setEnabled(frame.stable && !markEndRequested && worker.isRunning());
    QStringList fields{QString::number(frame.deviceId), value(frame.elapsedSeconds), {}, {}, {}, {}, fitLabel(frame.status)};
    if (frame.pixel)
        fields[2] = QString("(%1, %2)").arg(value(frame.pixel->u), value(frame.pixel->v));
    if(frame.pixel&&!frame.position){
        fields[6]+=frame.status=="invalid_laser_intersection"?QString():QString(" · 无三维坐标");
        pointReadout.setText(QString("帧 %1 · 已检出折点，请核对所用激光光面    X —    Y —    Z —").arg(frame.deviceId));
    }
    if (frame.position&&(!baseSession||cameraDisplay)) {
        fields[3] = value(frame.position->x);
        fields[4] = value(frame.position->y);
        fields[5] = value(frame.position->z);
        fields[6] += " · " + coordinateLabel(frame.coordinateFrame);
        pointReadout.setText(QString("相机 · 帧 %1    X %2    Y %3    Z %4 mm")
            .arg(frame.deviceId).arg(fields[3],fields[4],fields[5]));
    }
    if (trajectory.rowCount() >= visibleResultRows)
        trajectory.removeRow(0);
    const int row = trajectory.rowCount();
    trajectory.insertRow(row);
    for (int column = 0; column < fields.size(); ++column)
        trajectory.setItem(row, column, new QTableWidgetItem(fields[column]));
    submitBase(frame,candidate,row);
    trajectory.scrollToBottom();
}
