#include "replay_data.h"
#include "trace_view.h"
#include "run_log.h"
#include "live_panel.h"
#include "tracking_report.h"
#include "seam_end.h"
#include "corner_panel.h"
#include "groove_panel.h"

#include <QtWidgets>
#include <QFutureWatcher>
#include <QJsonArray>
#include <QJsonObject>
#include <QtConcurrentRun>

#include <algorithm>
#include <limits>
#include <utility>

struct ReplayOutcome
{
    QJsonObject result;
    QString error;
};

namespace {

bool hasPixelPoint(const QJsonObject &row)
{
    return row["u"].isDouble() && row["v"].isDouble();
}

QString recordedStatus(const QJsonObject &row)
{
    const auto reason = row["reason"].toString();
    static const QHash<QString, QString> labels{
        {"joint", "单帧检出"},
        {"uncertain_pair","目标线位置不明确"},
        {"uncertain_line","目标线位置不明确"},
        {"stripe_mismatch","折点偏离亮带"},
        {"ambiguous_direction", "方向不明确，跳过本帧"},
        {"track_stable","稳定跟踪"},
        {"track_pending","候选 · 待确认"},
        {"upper_branch_gap","上段断开，拒绝外推"},
        {"appearance_candidate", "起点候选（待核实）"},
        {"manual_end", "人工标记终点"},
        {"start_confirmed", "起点候选已确认"},
        {"outside_rough_search", "候选超出粗定位范围或无法换算"},
        {"invalid_laser_intersection", "已检出 · 原光面无有效深度"},
        {"insufficient_stripe_rows", "可用条纹行数不足"},
        {"junction_local_support_missing", "折点附近条纹支持不足"},
        {"no_supported_two_branch_joint", "未找到符合条件的两段条纹"},
    };
    return labels.value(reason, reason);
}

}  // namespace

class FrameStrip : public QSlider
{
public:
    FrameStrip() : QSlider(Qt::Horizontal)
    {
        setFixedHeight(24);
        setToolTip("拖动定位。青色表示检出折点，橙色表示未检出，灰色表示未分析。");
        setAccessibleName("回放进度");
    }
    void setFrames(const QJsonArray &rows,bool analyzed)
    {
        colors.clear();
        for (const auto &row : rows)
            colors.push_back(!analyzed ? QColor("#99afbf") :
                hasPixelPoint(row.toObject()) ? QColor("#198577") : QColor("#dca46c"));
        setRange(0,std::max(0,int(colors.size())-1));
        update();
    }
protected:
    void paintEvent(QPaintEvent *) override
    {
        QPainter p(this);
        const double w=width()-12;
        p.fillRect(QRectF(6,7,w,10),QColor("#c6d5df"));
        if(colors.empty()) return;
        for (int i=0;i<int(colors.size());++i)
            p.fillRect(QRectF(6+w*i/colors.size(),7,w/colors.size()+.5,10),colors[i]);
        const double x=6+w*(value()+.5)/colors.size();
        p.setPen(QPen(Qt::white,1.5));
        p.setBrush(QColor("#173e55"));
        p.drawRoundedRect(QRectF(x-4,1,8,22),3,3);
    }
    void mousePressEvent(QMouseEvent *event) override
    {
        if (event->button()==Qt::LeftButton) {
            setSliderDown(true);
            seekAt(event->position().x());
        }
    }
    void mouseMoveEvent(QMouseEvent *event) override
    {
        if (isSliderDown()) seekAt(event->position().x());
    }
    void mouseReleaseEvent(QMouseEvent *) override { setSliderDown(false); }
private:
    void seekAt(double x)
    {
        setValue(std::clamp(int((x-6)*colors.size()/std::max(1,width()-12)),0,maximum()));
    }
    std::vector<QColor> colors;
};

class ReplayWindow : public QWidget
{
public:
    explicit ReplayWindow(RunLog *logger) : log(logger)
    {
        setWindowTitle("焊缝精定位 · 离线回放");
        resize(1150, 740);
        auto *root = new QHBoxLayout(this);
        root->setContentsMargins(9,8,9,8);
        auto *split = new QSplitter;
        split->setChildrenCollapsible(false);
        root->addWidget(split);
        auto *panel = new QWidget;
        auto *imageArea = new QVBoxLayout(panel);
        imageArea->setContentsMargins(0,0,0,0);
        imageArea->setSpacing(4);
        preview.setMinimumSize(310,220);
        preview.setObjectName("replayPreview");
        preview.setEmptyMessage("请打开采集目录");
        imageArea->addWidget(&preview,1);
        imageArea->addWidget(preview.viewTools(true));
        auto *sourceBar=new QHBoxLayout;
        coordChoice.addItems({"原采集折点","当前折点 · 起点光面","当前折点 · 跟踪光面"});
        coordChoice.setToolTip("选择光面只换算已有折点。要重新识别原图，点「分析工具 → 按原选区复算」。不写回实验。");
        sourceBar->addWidget(&coordChoice);
        coordInfo.setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Preferred);
        coordInfo.setWordWrap(true);
        sourceBar->addWidget(&coordInfo,1);
        imageArea->addLayout(sourceBar);
        auto *numbers=new QGridLayout;
        numbers->setSpacing(2);
        const QStringList names{"坐标 / mm","X","Y","Z","相机","","","","基座","","","","用户系","","",""};
        for(int i=0;i<16;++i){
            auto &label=coordCells[i];
            label.setText(names[i].isEmpty()?QString("—"):names[i]);
            label.setAlignment(Qt::AlignCenter);
            label.setTextInteractionFlags(Qt::TextSelectableByMouse);
            label.setStyleSheet(i<4?"background:#254963;color:white;padding:3px;":
                i%4==0?"background:#dcebf1;color:#21475a;padding:3px;":"background:white;color:#125c57;font-weight:600;padding:3px;");
            numbers->addWidget(&label,i/4,i%4);
        }
        for(int i=1;i<=3;++i)numbers->setColumnStretch(i,1);
        imageArea->addLayout(numbers);
        coordChoice.setObjectName("replaySource");
        connect(&coordChoice,&QComboBox::currentIndexChanged,this,[this]{
            if(traceToggle.isChecked())refreshTrace();
            else showCoordinates();
        });
        showCoordinates();
        split->addWidget(panel);
        auto *sidebar = new QWidget;
        sidebar->setMinimumWidth(425);
        auto *outer = new QVBoxLayout(sidebar);
        outer->setContentsMargins(6,0,0,0);
        outer->setSpacing(6);
        split->addWidget(sidebar);
        split->setStretchFactor(0,3);
        split->setStretchFactor(1,2);
        split->setSizes({640,465});
        auto sources = new QHBoxLayout;
        folderField.setReadOnly(true);
        folderField.setPlaceholderText("选择包含逐帧识别结果或原图的实验目录");
        openButton.setText("打开采集目录");
        folderField.setMinimumWidth(0);
        sources->addWidget(&openButton);
        history.setText("实验记录");
        sources->addWidget(&history);
        auto *menu = new QMenu(&tools);
        tools.setText("分析工具");
        tools.setMenu(menu);
        sources->addWidget(&tools);
        originalRefit=menu->addAction("按原选区复算",this,[this]{
            if(!originalRefit->isEnabled()||replayWatcher.isRunning())return;
            const QSignalBlocker guard(&coordChoice);
            coordChoice.setCurrentIndex(originalStart?1:2);
            applyRegion(originalOptions,originalStart);
        });
        originalRefit->setObjectName("originalRefit");
        originalRefit->setEnabled(false);
        startRegionAction=menu->addAction("起点线选区与分析",this,[this]{configureLaser(true);});
        trackRegionAction=menu->addAction("跟踪线选区与分析",this,[this]{configureLaser(false);});
        startRegionAction->setEnabled(false);
        trackRegionAction->setEnabled(false);
        menu->addAction("墙角与过焊孔分析…",this,[this]{corner::review(this,activeFolder);});
        menu->addAction("多层多道 · 对接坡口复核…",this,[this]{groove::review(this,activeFolder);})
            ->setObjectName("grooveReview");
        menu->addAction("终点模拟…",this,[this]{corner::review(this);});
        reportAction=menu->addAction("导出跟踪报告",this,[this] {
            const auto path=QFileDialog::getSaveFileName(this,"导出报告","tracking_replay.html","网页 (*.html)");
            if(path.isEmpty())return;
            const auto desc=QString("%1 · %2 · %3").arg(activeFolder,analysisSource,status.text());
            if(!writeTrackReport(path,desc,tableResults,seam::recordedEnd(activeFolder),recordedTiming()))QMessageBox::warning(this,"导出失败","请检查目标目录。");
            else log->add("实验报告",path);
        });
        simulateAction=menu->addAction("机械臂传送时序试算",this,[this]{ showTiming(); });
        simulateAction->setObjectName("timingReview");
        reportAction->setEnabled(false);
        simulateAction->setEnabled(false);
        connect(&history,&QPushButton::clicked,this,[this]{ chooseHistory(); });
        traceToggle.setText("三维折点");
        traceToggle.setObjectName("traceToggle");
        traceToggle.setCheckable(true);
        traceToggle.setEnabled(false);
        traceToggle.setToolTip("按坐标查看整组折点，点击疑似跳点回看原图");
        sources->addWidget(&traceToggle);
        outer->addLayout(sources);
        outer->addWidget(&folderField);
        auto *pages=new QStackedWidget;
        auto *list=new QWidget;
        auto *layout=new QVBoxLayout(list);
        layout->setContentsMargins(0,0,0,0);
        pages->addWidget(list);
        pages->addWidget(&traceView);
        outer->addWidget(pages,1);
        traceView.seek=[this](int row){
            stopPlayback();
            if(row>=0&&row<table.rowCount())table.selectRow(row);
        };
        connect(&traceToggle,&QPushButton::toggled,this,[this,pages](bool on){
            stopPlayback();
            traceToggle.setText(on?"逐帧列表":"三维折点");
            pages->setCurrentIndex(on?1:0);
            refreshTrace();
        });
        startControls.hide();

        auto controls = new QGridLayout(&startControls);
        addControl(controls, 0, "起始帧", first);
        addControl(controls, 1, "结束帧", last);
        addControl(controls, 2, "拟合起始行 (px)", roiTop);
        addControl(controls, 3, "拟合结束行 (px)", roiBottom);
        for (auto field : {&roiTop, &roiBottom})
            field->setRange(0, 65535);
        roiTop.setValue(950);
        roiBottom.setValue(1450);
        runButton.setText("运行 5 秒窗口回放");
        runButton.setObjectName("runButton");
        runButton.setEnabled(false);
        controls->setContentsMargins(0,0,0,0);
        controls->addWidget(&runButton, 3, 2);
        layout->addWidget(&startControls);

        auto *transportLayout = new QGridLayout(&transport);
        transportLayout->setContentsMargins(0, 0, 0, 0);
        play.setText("播放");
        play.setObjectName("playRecording");
        nextMiss.setText("下一段未检出");
        jumpEntry.setText("定位起点候选");
        analysis.setWordWrap(true);
        analysis.setTextInteractionFlags(Qt::TextSelectableByMouse);
        analysis.hide();
        nextMiss.setObjectName("nextMiss");
        auto *jump = new QHBoxLayout;
        jump->addWidget(&jumpEntry);
        jump->addWidget(&nextMiss);
        transportLayout->addLayout(jump,0,0,1,3);
        auto *navigation = new QHBoxLayout;
        back.setText("上一帧");
        forward.setText("下一帧");
        speed.addItem("0.25 ×",.25);
        speed.addItem("0.5 ×",.5);
        speed.addItem("1 ×",1.);
        speed.addItem("2 ×",2.);
        speed.setCurrentIndex(2);
        for (auto *button : {&back,&play,&forward})
            navigation->addWidget(button);
        navigation->addWidget(&speed);
        navigation->addStretch();
        auto *legend = new QLabel("<span style='color:#107267'>■ 检出</span>　<span style='color:#975119'>■ 未检出</span>");
        legend->setStyleSheet("font-size:12px");
        navigation->addWidget(legend);
        navigation->addSpacing(8);
        navigation->addWidget(&counter);
        imageArea->addWidget(&strip);
        imageArea->addLayout(navigation);
        strip.setObjectName("timeline");
        play.setEnabled(false);
        back.setEnabled(false);
        forward.setEnabled(false);
        strip.setEnabled(false);
        connect(&back,&QPushButton::clicked,this,[this]{ step(-1); });
        connect(&forward,&QPushButton::clicked,this,[this]{ step(1); });
        connect(&strip,&QSlider::sliderPressed,this,[this]{stopPlayback();});
        connect(&strip,&QSlider::valueChanged,this,[this](int row){
            stopPlayback();
            if (row>=0 && row<table.rowCount()) table.selectRow(row);
        });
        connect(&speed,&QComboBox::currentIndexChanged,this,[this]{queueNextFrame();});
        auto *compareBar=new QHBoxLayout;
        threshold.setRange(1,255);
        threshold.setDecimals(1);
        threshold.setPrefix("阈值 ");
        threshold.setKeyboardTracking(false);
        threshold.setMinimumWidth(124);
        threshold.setToolTip("选区内最低峰值灰度。修改后自动分析整组原图。");
        compare.setText("参数对比");
        compare.setToolTip("自动判断条纹方向，比较三个灰度阈值");
        traces.setText("拟合过程");
        traces.setToolTip("按本帧实际搜索范围、方向和阈值显示拟合。蓝色为上段、橙色为下段、绿点为支持样本、红叉为被拒交点。");
        compareBar->addWidget(&threshold);
        compareBar->addWidget(&compare);
        compareBar->addWidget(&traces);
        transportLayout->addLayout(compareBar,1,0,1,3);
        connect(&traces,&QCheckBox::toggled,this,[this]{updatePreview();});
        refreshTimer.setSingleShot(true);
        connect(&refreshTimer, &QTimer::timeout, this, [this]{ analyzeSelectedLaser(); });
        const auto changed = [this] {
            stopPlayback();
            compare.setEnabled(false);
            openButton.setEnabled(false);
            history.setEnabled(false);
            tools.setEnabled(false);
            status.setText("参数已修改，正在更新整组结果…");
            refreshTimer.start(400);
        };
        connect(&threshold, &QDoubleSpinBox::valueChanged, this, changed);
        connect(&compare,&QPushButton::clicked,this,[this]{compareSettings();});
        transport.hide();
        layout->addWidget(&transport);
        playbackTimer.setSingleShot(true);
        playbackTimer.setTimerType(Qt::PreciseTimer);

        status.setObjectName("status");
        status.setText("打开采集目录后，自动分析有完整原图和选区的跟踪实验。");
        status.setWordWrap(true);
        status.setTextInteractionFlags(Qt::TextSelectableByMouse);
        layout->addWidget(&status);
        layout->addWidget(&analysis);
        table.setColumnCount(4);
        table.setHorizontalHeaderLabels({"帧序号", "相机帧号", "相对时间 (s)", "结果"});
        table.verticalHeader()->hide();
        table.horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
        table.horizontalHeader()->setStretchLastSection(true);
        table.setSelectionBehavior(QAbstractItemView::SelectRows);
        table.setEditTriggers(QAbstractItemView::NoEditTriggers);
        table.setAlternatingRowColors(true);

        table.setMinimumHeight(74);
        table.setSelectionMode(QAbstractItemView::SingleSelection);
        table.setHorizontalHeaderLabels({"序号","帧号","时间 s","识别状态"});
        table.setWordWrap(false);
        layout->addWidget(&table,1);
        caption.setWordWrap(true);
        caption.setTextInteractionFlags(Qt::TextSelectableByMouse);
        outer->addWidget(&caption);
        setStyleSheet(R"(
            QWidget { font: 14px "Microsoft YaHei UI"; color: #20313d; }

            QLabel#title { font-size: 26px; font-weight: bold; color: #17313d; }
            QLabel#status { background: #e7eef4; border-radius: 5px; padding: 6px; }
            QPushButton, QLineEdit, QSpinBox, QComboBox { min-height: 24px; padding: 2px 7px; }
            QPushButton#runButton { background: #12665d; color: white; border-radius: 4px; padding: 4px 14px; }
            QPushButton#runButton:disabled { background: #c4d3d2; color: #344c4b; }
            QPushButton#traceToggle:enabled { background: #12665d; color: white; border-radius: 4px; padding: 3px 9px; }
            QPushButton#traceToggle:hover { background: #218274; }
            QTableWidget { background: white; alternate-background-color: #eef4f8; }
            QTableWidget::item:selected { color: white; background: #28786e; }
        )");

        connect(&openButton, &QPushButton::clicked, this, [this] {
            const QString base = activeFolder.isEmpty()
                ? (recordRoot ? recordRoot() : defaultExperimentFolder()) : QFileInfo(activeFolder).absolutePath();
            auto folder = QFileDialog::getExistingDirectory(this, "选择实验目录", base);
            if (!folder.isEmpty())
                loadFolder(folder);
        });
        connect(&runButton, &QPushButton::clicked, this, [this] { runReplay(); });
        connect(&table, &QTableWidget::itemSelectionChanged, this, [this] { updatePreview(); });
        connect(&play, &QPushButton::clicked, this, [this] {
            if (playing) {
                stopPlayback();
                return;
            }
            if (table.currentRow() >= table.rowCount() - 1)
                table.selectRow(0);
            playing = true;
            play.setText("暂停");
            queueNextFrame();
        });
        connect(&playbackTimer, &QTimer::timeout, this, [this] {
            const int next = table.currentRow() + 1;
            if (next < table.rowCount())
                table.selectRow(next);
            else
                stopPlayback();
        });
        connect(&nextMiss, &QPushButton::clicked, this, [this] {
            stopPlayback();
            const int next = nextMissRow();
            if (next >= 0)
                table.selectRow(next);
        });
        connect(&jumpEntry, &QPushButton::clicked, this, [this] {
            stopPlayback();
            if (entryRow >= 0) {
                table.selectRow(entryRow);
                table.scrollToItem(table.item(entryRow,0),QAbstractItemView::PositionAtCenter);
            }
        });
        connect(&replayWatcher, &QFutureWatcher<ReplayOutcome>::finished, this, [this] {
            const auto outcome = replayWatcher.result();
            if (!outcome.error.isEmpty() && outcome.result.contains("refit")) {
                // A failed reanalysis must never show the other task's stored points.
                showRecordedResultsTable({},outcome.error);
                report(outcome.error,Severity::Error);
            } else if (!outcome.error.isEmpty())
                report(outcome.error, Severity::Error);
            else if (outcome.result.contains("comparison")) {
                report(beforeCompare);
                QMessageBox::information(this,"同组原图参数对比",outcome.result["comparison"].toString());
            }
            else if (outcome.result.contains("refit"))
                showRecordedResultsTable(outcome.result["frames"].toArray(), {}, true);
            else
                showResult(outcome.result);
            setBusy(false);
        });
    }

    std::function<QString()> recordRoot;
    std::function<CalibrationParts()> currentCalibration;
    void openRecording(const QString &folder)
    {
        if (openButton.isEnabled() && !replayWatcher.isRunning())
            loadFolder(folder);
        else
            report("回放正在计算，完成后请再次点击回放本次结果。", Severity::Warning);
    }

protected:
    void hideEvent(QHideEvent *event) override
    {
        stopPlayback();
        QWidget::hideEvent(event);
    }

private:
    void addControl(QGridLayout *grid, int column, const QString &label, QWidget &field)
    {
        grid->addWidget(new QLabel(label), (column/3)*2, column%3);
        grid->addWidget(&field, (column/3)*2+1, column%3);
    }

    void setBusy(bool busy)
    {
        if (busy) stopPlayback();
        transport.setEnabled(!busy);
        traceToggle.setEnabled(!busy&&recordedResults&&!originalRows.isEmpty()&&!tableResults.isEmpty());
        traceView.setEnabled(!busy);
        coordChoice.setEnabled(!busy&&recordedResults);
        play.setEnabled(!busy && tableResults.size()>1);
        strip.setEnabled(!busy && tableResults.size()>1);
        openButton.setEnabled(!busy);
        table.setEnabled(!busy);
        back.setEnabled(!busy && table.currentRow() > 0);
        forward.setEnabled(!busy && table.currentRow() + 1 < table.rowCount());
        history.setEnabled(!busy);
        tools.setEnabled(!busy);
        runButton.setEnabled(!busy && !recordedResults && !paths.isEmpty());
        for (auto field : {&first, &last, &roiTop, &roiBottom})
            field->setEnabled(!busy);
    }

    void loadFolder(const QString &folder)
    {
        stopPlayback();
        try {
            const QString analysisPath = recordedAnalysisPath(folder);
            const bool showRecordedResults = !analysisPath.isEmpty();
            auto analysisRows = showRecordedResults ? loadRecordedAnalysis(analysisPath) : QJsonArray();
            std::vector<RecordedFrame> sourceFrames;
            QString manifestError;
            if (!showRecordedResults || QDir(folder).exists("frames.csv")) {
                try {
                    sourceFrames = loadRecordedFrames(folder);
                } catch (const std::exception &error) {
                    if (!showRecordedResults)
                        throw;
                    manifestError = QString::fromUtf8(error.what());
                }
            }

            log->add("实验回放", "加载 " + QDir::toNativeSeparators(folder));
            refreshTimer.stop();
            traceToggle.setChecked(false);
            traceView.load({},coords,0);
            activeFolder = folder;
            frames = std::move(sourceFrames);
            recordedResults = showRecordedResults;
            startControls.setVisible(!recordedResults);
            transport.setVisible(recordedResults);
            analysis.setVisible(recordedResults);
            const QSignalBlocker lock1(&threshold);
            QFile settings(QDir(folder).filePath("experiment.json"));
            const auto data=settings.open(QIODevice::ReadOnly)?QJsonDocument::fromJson(settings.readAll()).object():QJsonObject{};
            threshold.setValue(data["minimum_peak"].toDouble(24));
            box = recordedAnalysisRegion(folder);
            preview.resetZoom();
            preview.showRegions({});
            preview.setEmptyMessage(recordedResults ? "本帧原图不可用" : "等待读取原图");
            folderField.setText(QDir::toNativeSeparators(activeFolder));
            folderField.setToolTip(folderField.text());
            reportAction->setEnabled(false);
            simulateAction->setEnabled(false);
            startRecording=QFileInfo(analysisPath).fileName().startsWith("start_points");
            replayBoxes={};
            if(!box.isEmpty() && recordedResults)
                replayBoxes[startRecording?0:1]={box.top(),box.bottom()+1,0,threshold.value(),box.left(),box.right()+1};
            startRegionAction->setEnabled(!frames.empty());
            trackRegionAction->setEnabled(!frames.empty());
            originalRows = std::move(analysisRows);
            originalRefit->setEnabled(false);
            coords.load(folder,data,originalRows,currentCalibration?currentCalibration():CalibrationParts{});
            {QSignalBlocker guard(&coordChoice);coordChoice.setCurrentIndex(0);}
            coordChoice.setEnabled(recordedResults);
            if (!recordedResults) {
                showManifest();
            } else {
                paths.clear();
                QHash<int, const RecordedFrame *> byNumber;
                for (const auto &frame : frames)
                    byNumber.insert(frame.number, &frame);
                for (const auto &item : originalRows) {
                    const auto row = item.toObject();
                    const auto *frame = byNumber.value(row["pair"].toInt());
                    if (frame && frame->deviceId == row["device_id"].toInteger() && QFileInfo::exists(frame->imagePath))
                        paths.insert(frame->number, frame->imagePath);
                }
                showAnalysisRegions();
                // Preserve start confirmation and any manual end annotations.
                // Only a complete, aligned tracking sequence can be reanalyzed as tracking.
                const bool track = QFileInfo(analysisPath).fileName() == "path_points.csv";
                const bool complete = paths.size() == originalRows.size() &&
                    frames.size() == static_cast<size_t>(originalRows.size());
                if(complete&&!box.isEmpty()&&!originalRows.isEmpty()){
                    originalStart=startRecording;
                    originalOptions=replayBoxes[originalStart?0:1];
                    originalRefit->setText(originalStart?"按原选区复算起点":"按原选区复算跟踪");
                    originalRefit->setEnabled(true);
                }else originalRefit->setText("按原选区复算（需完整原图和选区）");
                if (track && complete && !box.isEmpty()) {
                    tableResults = {};
                    showTable(-1, -1, false);
                    preview.showFrame(frames.front().imagePath);
                    caption.clear();
                    counter.clear();
                    analysis.clear();
                    analyzeSelectedLaser();
                    return;
                }
                if (!manifestError.isEmpty())
                    manifestError.prepend("原图索引读取失败。");
                else if (paths.isEmpty())
                    manifestError = "没有匹配的原图。";
                else if (!complete)
                    manifestError = QString("仅匹配 %1 张原图。").arg(paths.size());
                else if (track)
                    manifestError = "缺少原选区。";
                showRecordedResultsTable(originalRows, manifestError);
            }
        } catch (const std::exception &error) {
            report(QString::fromUtf8(error.what()), Severity::Error);
        }
        setBusy(false);
    }

    void showAnalysisRegions(const QJsonObject &row={})
    {
        auto primary=box;
        if(row.contains("left")){
            const int x=row["left"].toInt(),y=row["top"].toInt();
            primary=QRect(x,y,row["right"].toInt()-x,row["bottom"].toInt()-y);
        }
        std::array<QRect,2> bounds{};
        bounds[startRecording?0:1]=primary;
        preview.showRegions(bounds);
    }

    void configureLaser(bool findStart)
    {
        stopPlayback();
        if(frames.empty())return;
        auto image=preview.currentImage();
        if(image.isNull())image=QImage(frames.front().imagePath);
        if(image.isNull()){report("无法获取选区参考图。",Severity::Warning);return;}
        auto opt=replayBoxes[findStart?0:1];
        if(!editLaserRegion(this,image,opt,findStart?0:1,true))return;
        applyRegion(opt,findStart);
    }

    void applyRegion(const weld::FitOptions &o,bool findStart)
    {
        refreshTimer.stop();
        const QSignalBlocker lock1(&threshold);
        startRecording=findStart;
        replayBoxes[findStart?0:1]=o;
        box=QRect(o.firstColumn,o.firstRow,o.endColumn-o.firstColumn,o.endRow-o.firstRow);
        threshold.setValue(o.minPeak);
        recordedResults=true;
        startControls.hide();
        transport.show();
        analysis.show();
        paths.clear();
        for (const auto &frame:frames) paths.insert(frame.number,frame.imagePath);
        showAnalysisRegions();
        analyzeSelectedLaser();
    }

    void analyzeSelectedLaser()
    {
        setBusy(true);
        const double peak = threshold.value();
        replayBoxes[startRecording?0:1].minPeak=peak;
        report(QString("正在分析 %1 帧%2原图…").arg(frames.size()).arg(startRecording?"起点线":"跟踪线"));
        const weld::FitOptions opt{box.y(),box.bottom()+1,0,peak,box.x(),box.right()+1};
        replayWatcher.setFuture(QtConcurrent::run([input = frames, opt, start=startRecording]() -> ReplayOutcome {
            try {
                return {QJsonObject{{"refit", true}, {"frames", analyzeTracks(input,opt,start)}}, {}};
            } catch (const std::exception &e) {
                return {QJsonObject{{"refit", true}}, "分析失败。" + QString::fromUtf8(e.what())};
            }
        }));
    }

    void showRecordedResultsTable(QJsonArray rows, const QString &manifestError, bool recalculated = false)
    {
        const int oldRow = table.currentRow();
        const int selected = recalculated && oldRow >= 0 && oldRow < tableResults.size()
            ? tableResults.at(oldRow).toObject()["pair"].toInt() : -1;
        int found = 0, stable = 0;
        bool tracking = recalculated && !startRecording;
        missedStarts.clear();
        bool previousFound = true;
        for (int index = 0; index < rows.size(); ++index) {
            const auto row = rows[index].toObject();
            const bool hasPoint = hasPixelPoint(row);
            if (!hasPoint && previousFound)
                missedStarts.push_back(index);
            previousFound = hasPoint;
            found += hasPoint;
            const auto reason = row["reason"].toString();
            tracking |= row.contains("track_stable") || reason == "track_stable" || reason == "track_pending";
            stable += row["track_stable"].toBool(reason == "track_stable");
            if (!startRecording && recalculated && index<originalRows.size() &&
                originalRows.at(index).toObject()["pair"]==row["pair"] &&
                originalRows.at(index).toObject()["reason"] == "manual_end") {
                auto annotated = row;
                annotated["manual_end"] = true;
                rows[index] = annotated;
            }
        }
        tableResults = std::move(rows);
        const int missed = tableResults.size() - found;
        const auto lastResult = tableResults.isEmpty() ? QJsonObject{} : tableResults.last().toObject();
        const auto directionText = [&](const char *key) -> QString {
            const int dir=lastResult[key].toInt();
            return dir>0 ? "向右" : dir<0 ? "向左" : "未锁定";
        };
        const QString source = recalculated ? (startRecording?"当前算法 · 起点线":"当前算法 · 跟踪线") : "仅显示采集时记录";
        analysisSource=source;
        const bool isTracking=!startRecording && (recalculated || QFileInfo(recordedAnalysisPath(activeFolder)).fileName()=="path_points.csv");
        reportAction->setEnabled(isTracking && !tableResults.isEmpty());
        simulateAction->setEnabled(isTracking && ((stable>0 && tableResults.first().toObject().contains("fit_ms"))||
            (recordedAnalysisPath(activeFolder).endsWith("path_points.csv")&&
             (QDir(activeFolder).exists("user_points.csv")||QDir(activeFolder).exists("base_points.csv")))));
        QString orientation;
        if (lastResult.contains("locked_direction")) {
            orientation = " · 自动判向 " + directionText("locked_direction");
        } else if (const int sign = recordedDirection(activeFolder)) {
            orientation = sign>0 ? " · 原设置向右" : " · 原设置向左";
        }
        QString summary = source + orientation + QString("　共 %1 帧，检出 %2 帧，未检出 %3 帧。")
                              .arg(tableResults.size()).arg(found).arg(missed);
        for (QWidget *control : std::array<QWidget *,3>{&threshold, &compare, &traces})
            control->setVisible(recalculated);
        compare.setVisible(recalculated && !startRecording);
        compare.setEnabled(recalculated && !startRecording);
        if (!found && recalculated)
            summary += " 请检查选区内的上下两段条纹和灰度阈值。";
        if (!manifestError.isEmpty())
            summary += " " + manifestError;
        if (recalculated)
            summary += QString(" 阈值 %1%2").arg(threshold.value()).arg(tracking?"，":"。");
        if (tracking)
            summary += QString("稳定跟踪 %1 帧。").arg(stable);
        const auto originalEnd=isTracking?seam::recordedEnd(activeFolder):QString();
        if(!originalEnd.isEmpty())summary+=" "+originalEnd;
        else for(const auto &item:tableResults) {
            const auto row=item.toObject();
            if(row["review"]=="end_review"){
                summary+=QString(" 第 %1 帧提示疑似终点，需核实。").arg(row["pair"].toInt());
                break;
            }
        }
        int outside=0,held=0,solo=0;
        for (const auto &item:tableResults) {
            const auto flag=item.toObject()["region_mode"].toString();
            outside+=flag=="outside";
            held+=flag=="hold";
            solo+=flag=="track_only";
        }
        if(solo)summary+=QString(" 跟踪线独立搜索 %1 帧。").arg(solo);
        if(outside||held)summary+=QString(" 框外检出 %1 帧，目标线不明确 %2 帧。").arg(outside).arg(held);
        report(summary, manifestError.isEmpty() && found > 0 ? Severity::Info : Severity::Warning);
        if(startRecording) summarizeScan();
        else {
            entryRow=stableRow=-1;
            jumpEntry.setEnabled(false);
            analysis.setText(QString("仅分析跟踪线　稳定跟踪 %1 帧。需要复查起点时，请在分析工具中选择起点线。").arg(stable));
        }
        jumpEntry.setVisible(startRecording);
        play.setEnabled(tableResults.size() > 1);
        showTable(selected, -1, true);
    }

    void summarizeScan()
    {
        entryRow = stableRow = -1;
        int interruption = -1;
        const auto entry = replayStart(tableResults, &interruption);
        jumpEntry.setEnabled(entry.candidate.has_value());
        const QString prefix = "前 5 秒离线分析（不计处理耗时） · " + entryModeLabel(entry.mode) + "　";
        const auto describeBreak = [this](int i) {
            const auto row = tableResults[i].toObject();
            const auto frame = row["pair"].toInt();
            const auto issue = i > 0 ? startContinuityIssue(tableResults[i-1].toObject(), row) : QString();
            if (!issue.isEmpty()) return QString("第 %1 帧%2。").arg(frame).arg(issue);
            if (hasPixelPoint(row)) return QString("请核对第 %1 帧。").arg(frame);
            int last = i;
            while (last + 1 < tableResults.size()) {
                const auto next = tableResults[last+1].toObject();
                if (hasPixelPoint(next) || !startContinuityIssue(tableResults[last].toObject(), next).isEmpty())
                    break;
                ++last;
            }
            const auto range = last == i ? QString::number(frame) :
                QString("%1–%2").arg(frame).arg(tableResults[last].toObject()["pair"].toInt());
            return QString("第 %1 帧未检出折点，首帧%2。").arg(range, recordedStatus(row));
        };
        if (!entry.candidate) {
            analysis.setText(prefix + entryMessage(entry) +
                             (interruption >= 0 ? describeBreak(interruption) : QString()));
            return;
        }
        for (int i=0; i<tableResults.size(); ++i) {
            const int number = tableResults[i].toObject()["pair"].toInt();
            if (number==entry.candidate->sequence) entryRow=i;
            if (number==entry.confirmationSequence) stableRow=i;
        }
        if (entryRow<0 || stableRow<entryRow) {
            jumpEntry.setEnabled(false);
            analysis.setText("起点与原帧索引不匹配。");
            return;
        }
        int lastGood = stableRow;
        for (int i = stableRow + 1; i < tableResults.size(); ++i) {
            const auto prev = tableResults[i-1].toObject(), row = tableResults[i].toObject();
            if (!hasPixelPoint(row) || !startContinuityIssue(prev, row).isEmpty())
                break;
            lastGood = i;
        }
        QString detail = QString("第 %1 帧起点候选，第 %2 帧稳定（%3 s）。第 %1–%4 帧连续检出，共 %5 帧。")
            .arg(entry.candidate->sequence).arg(entry.confirmationSequence).arg(entry.recordedConfirmationSeconds, 0, 'f', 3)
            .arg(tableResults[lastGood].toObject()["pair"].toInt()).arg(lastGood-entryRow+1);
        if (lastGood+1 < tableResults.size())
            detail += describeBreak(lastGood + 1);
        analysis.setText(prefix + detail);
        log->add("实验回放", detail);
    }

    std::vector<RecordedTiming> recordedTiming()const
    {
        std::vector<RecordedTiming> result;
        if(!recordedAnalysisPath(activeFolder).endsWith("path_points.csv"))return result;
        for(bool user:{true,false}){
            const auto file=QDir(activeFolder).filePath(user?"user_points.csv":"base_points.csv");
            if(QFileInfo::exists(file))result.push_back(readRecordedTiming(file,originalRows,user));
        }
        return result;
    }

    void showTiming()
    {
        stopPlayback();
        QDialog dialog(this);
        dialog.setWindowTitle("机械臂传送时序试算 · 离线");
        QVBoxLayout layout(&dialog);
        QLabel help("输入沿焊缝方向的实际前视距离和焊速。默认值为示例，模拟按顺序逐点发送、等待应答。不连接机械臂。");
        help.setWordWrap(true);
        layout.addWidget(&help);
        QFormLayout inputs;
        const auto recorded=recordedTiming();
        QComboBox source;
        source.setObjectName("timingSource");
        source.addItem("当前列表 · 按参数估算");
        for(const auto &r:recorded)source.addItem("原采集出点 · "+r.system);
        inputs.addRow("时序依据",&source);
        QDoubleSpinBox lead,speedBox,image,transform,send,buffer;
        const auto field=[&](const QString &name,QDoubleSpinBox &edit,double v,double minimum) {
            edit.setRange(minimum,60000);
            edit.setValue(v);
            inputs.addRow(name,&edit);
        };
        field("交点领先焊丝落点 mm",lead,timing.leadMm,.01);
        field("焊接速度 mm/s",speedBox,timing.speedMmS,.01);
        field("传图与接收 ms",image,timing.imageMs,0);
        field("位姿同步与三维换算 ms",transform,timing.transformMs,0);
        field("每点发送到应答 ms",send,timing.sendAckMs,0);
        field("控制器提前量 ms",buffer,timing.bufferMs,0);
        layout.addLayout(&inputs);
        QLabel stats;
        stats.setObjectName("timingStats");
        stats.setWordWrap(true);
        stats.setMinimumWidth(480);
        stats.setStyleSheet("background:#e7eff4;padding:9px;");
        layout.addWidget(&stats);
        QDialogButtonBox buttons(QDialogButtonBox::Close);
        auto save=buttons.addButton("导出逐点时序 CSV",QDialogButtonBox::ActionRole);
        layout.addWidget(&buttons);
        Simulation sim;
        const auto recalc=[&] {
            timing={lead.value(),speedBox.value(),image.value(),transform.value(),send.value(),buffer.value()};
            try {
                const int index=source.currentIndex()-1;
                image.setEnabled(index<0);
                transform.setEnabled(index<0);
                if(index>=0){
                    const auto &r=recorded.at(index);
                    sim=simulateRecorded(r,timing);
                    stats.setText(r.summary()+QString("\n按原出点时刻模拟逐点应答，最小余量 %1 ms，超时或无余量 %2 点。"
                        "\n未重复计入传图和位姿换算。原时刻来自配对日志，未测量控制器接收时间。仅对已有点试算。")
                        .arg(sim.minSlackMs,0,'f',1).arg(sim.late));
                    save->setEnabled(true);
                    return;
                }
                sim=simulateDelivery(tableResults,timing);
                const double available=1000*timing.leadMm/timing.speedMmS;
                const double first=available-3*sim.periodMs-sim.maxFitMs-timing.imageMs-timing.transformMs-timing.sendAckMs-timing.bufferMs;
                stats.setText(QString("焊速 %1 mm/min　枪尖到达约 %2 s\n预计点间距 %3 mm　稳定点最大间距 %4 mm\n首次三帧估算余量 %5 ms（按典型帧周期，无丢帧）\n已判稳 %6 点，按拍摄时刻计算最小余量 %7 ms，超时或无余量 %8 点。\n只模拟有点的帧，漏点仍需单独检查。")
                    .arg(timing.speedMmS*60).arg(available/1000,0,'f',3)
                    .arg(sim.periodMs*timing.speedMmS/1000,0,'f',2).arg(sim.maxSpacingMm,0,'f',2)
                    .arg(first,0,'f',1).arg(sim.packets.size()).arg(sim.minSlackMs,0,'f',1).arg(sim.late));
                save->setEnabled(true);
            } catch(const std::exception &e) {
                stats.setText(QString::fromUtf8(e.what()));
                save->setEnabled(false);
            }
        };
        connect(&source,&QComboBox::currentIndexChanged,&dialog,recalc);
        for(auto *edit:{&lead,&speedBox,&image,&transform,&send,&buffer})
            connect(edit,&QDoubleSpinBox::valueChanged,&dialog,recalc);
        connect(save,&QPushButton::clicked,&dialog,[&]{
            const auto file=QFileDialog::getSaveFileName(&dialog,"导出离线模拟记录","delivery_simulation.csv","CSV (*.csv)");
            if(file.isEmpty())return;
            if(!saveSimulation(file,sim,timing))QMessageBox::warning(&dialog,"导出失败","无法保存时序记录。");
            else log->add("离线时序",file);
        });
        connect(&buttons,&QDialogButtonBox::rejected,&dialog,&QDialog::reject);
        recalc();
        dialog.exec();
    }

    void compareSettings()
    {
        stopPlayback();
        beforeCompare=status.text();
        const double peak=threshold.value();
        setBusy(true);
        report("正在自动判向并对比灰度阈值，原图与记录保持不变…");
        replayWatcher.setFuture(QtConcurrent::run([region=box,input=frames,peak,previous=beforeCompare]() -> ReplayOutcome {
            try {
                QStringList lines{"自动判向 / 阈值　单帧检出　稳定跟踪　最长连续稳定段"};
                for (double level : {std::max(1.,peak*.75),peak,std::min(255.,peak*1.5)}) {
                    const auto rows=analyzeTracks(input,{region.y(),region.bottom()+1,0,level,region.x(),region.right()+1});
                    const int side = rows.isEmpty() ? 0 : rows.last().toObject()["locked_direction"].toInt();
                    int total=0,stable=0,run=0,best=0;
                    for(const auto &item:rows) {
                        const auto row=item.toObject();
                        total+=hasPixelPoint(row);
                        const bool ok=row["reason"].toString()=="track_stable";
                        stable+=ok;
                        run=ok?run+1:0;
                        best=std::max(best,run);
                    }
                    lines << QString("%1 / %2　　 %3 / %4　　 %5　　 %6")
                        .arg(side>0?"右":side<0?"左":"未锁定").arg(level).arg(total).arg(rows.size()).arg(stable).arg(best);
                }
                lines<<"检出数量只供比较，请查看原图核实误检。";
                return {QJsonObject{{"comparison",lines.join("\n")}},{}};
            }catch(const std::exception &e){return {{},previous+"  对比失败 "+QString::fromUtf8(e.what())};}
        }));
    }

    void chooseHistory()
    {
        stopPlayback();
        QDialog dialog(this);
        dialog.setWindowTitle("实验记录");
        dialog.resize(860,490);
        QVBoxLayout v(&dialog);
        QHBoxLayout bar;
        QLineEdit filter;
        filter.setPlaceholderText("搜索日期、目录名、模式或曝光参数");
        QPushButton other("更换根目录");
        bar.addWidget(&filter);bar.addWidget(&other);v.addLayout(&bar);
        QLabel path;
        v.addWidget(&path);
        QTableWidget list(0,6);
        list.setHorizontalHeaderLabels({"实验目录","模式","曝光 µs","增益 dB","下半方向","原记录检出 / 总帧"});
        list.setSelectionBehavior(QAbstractItemView::SelectRows);
        list.setEditTriggers(QAbstractItemView::NoEditTriggers);
        list.horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
        v.addWidget(&list);
        QDialogButtonBox actions(QDialogButtonBox::Open|QDialogButtonBox::Cancel);
        v.addWidget(&actions);
        const auto search=[&]{
            for(int i=0;i<list.rowCount();++i){
                QString row;
                for(int j=0;j<list.columnCount();++j)row+=list.item(i,j)->text()+" ";
                list.setRowHidden(i,!row.contains(filter.text().trimmed(),Qt::CaseInsensitive));
            }
        };
        const auto scan=[&](const QString &root){
            list.setRowCount(0);path.setText(root);
            for(const auto &name:QDir(root).entryList(QDir::Dirs|QDir::NoDotAndDotDot,QDir::Name|QDir::Reversed)){
                const QDir dir(QDir(root).filePath(name));
                const auto csv=recordedAnalysisPath(dir.absolutePath());
                if(csv.isEmpty()&&!dir.exists("frames.csv"))continue;
                QFile file(dir.filePath("experiment.json"));
                const auto data=file.open(QIODevice::ReadOnly)?QJsonDocument::fromJson(file.readAll()).object():QJsonObject{};
                QString counts;
                try {
                    if(csv.isEmpty()) counts=QString("— / %1").arg(loadRecordedFrames(dir.absolutePath()).size());
                    else {
                        const auto rows=loadRecordedAnalysis(csv);
                        int hits=0;
                        for(const auto &r:rows)hits+=hasPixelPoint(r.toObject());
                        counts=QString("%1 / %2").arg(hits).arg(rows.size());
                    }
                }catch(const std::exception &){counts="索引异常";}
                const auto mode=data["mode"].toString();
                const QStringList fields{name,mode=="track"?"跟踪":mode=="find_start"?"找起点":"采集",
                    data["requested_exposure_us"].toVariant().toString(),data["requested_gain_db"].toVariant().toString(),
                    csv.isEmpty()?"—":data["stripe_direction"]=="auto"?"自动":data["lower_slope_sign"].toInt()>0?"右":data["lower_slope_sign"].toInt()<0?"左":"—",counts};
                const int i=list.rowCount();list.insertRow(i);
                for(int j=0;j<fields.size();++j)list.setItem(i,j,new QTableWidgetItem(fields[j]));
            }
            search();
        };
        scan(recordRoot?recordRoot():defaultExperimentFolder());
        connect(&filter,&QLineEdit::textChanged,&dialog,search);
        connect(&other,&QPushButton::clicked,&dialog,[&]{
            const auto root=QFileDialog::getExistingDirectory(&dialog,"选择包含各组实验的目录",path.text());
            if(!root.isEmpty()) scan(root);
        });
        connect(&actions,&QDialogButtonBox::accepted,&dialog,&QDialog::accept);
        connect(&actions,&QDialogButtonBox::rejected,&dialog,&QDialog::reject);
        connect(&list,&QTableWidget::cellDoubleClicked,&dialog,&QDialog::accept);
        if(dialog.exec()==QDialog::Accepted && list.currentRow()>=0 && !list.isRowHidden(list.currentRow()))
            loadFolder(QDir(path.text()).filePath(list.item(list.currentRow(),0)->text()));
    }

    void runReplay()
    {
        if (!paths.contains(first.value()) || !paths.contains(last.value()) ||
            first.value() > last.value() || roiTop.value() >= roiBottom.value()) {
            report("请检查起止帧与拟合行范围。");
            return;
        }
        const int begin = first.value();
        const int end = last.value();
        const weld::FitOptions options{roiTop.value(), roiBottom.value(), 0};
        setBusy(true);
        report("正在读取原图并拟合条纹…");
        replayWatcher.setFuture(QtConcurrent::run([recording = frames, begin, end, options]() -> ReplayOutcome {
            try {
                return {replayFrames(recording, begin, end, options), {}};
            } catch (const std::exception &error) {
                return {{}, QString::fromUtf8(error.what())};
            }
        }));
    }

    void showManifest()
    {
        paths.clear();
        tableResults = {};
        const double origin = frames.front().elapsedSeconds;
        for (const auto &frame : frames) {
            paths.insert(frame.number, frame.imagePath);
            tableResults.append(QJsonObject{{"pair", frame.number}, {"device_id", frame.deviceId},
                                {"arrival_s", frame.elapsedSeconds - origin}});
        }
        const int begin = frames.front().number;
        const int end = frames.back().number;
        first.setRange(begin, end);
        last.setRange(begin, end);
        first.setValue(begin);
        last.setValue(end);
        report(QString("已加载 %1 帧。请确认拟合行范围，条纹方向自动判断。").arg(frames.size()));
        showTable(first.value(), -1, false);
    }

    void showResult(const QJsonObject &result)
    {
        const int candidate = result["candidate_frame"].toInt(-1);
        const int confirmation = result["confirmation_frame"].toInt(-1);
        tableResults = result["frames"].toArray();
        QString summary;
        if (candidate >= 0) {
            summary = QString("起点候选第 %1 帧，确认第 %2 帧。像素 (%3, %4)，离线估算 %5 s。")
                          .arg(candidate).arg(confirmation)
                          .arg(result["candidate_u_px"].toDouble(), 0, 'f', 1)
                          .arg(result["candidate_v_px"].toDouble(), 0, 'f', 1)
                          .arg(result["modeled_result_s"].toDouble(), 0, 'f', 2);
        } else {
            summary = result["message"].toString();
        }
        const int sign=tableResults.isEmpty()?0:tableResults.last().toObject()["locked_direction"].toInt();
        summary = result["entry_method"].toString() + (sign>0?" · 自动判向 向右 · ":sign<0?" · 自动判向 向左 · ":" · ") + summary;
        report(summary + QString("分析 %1 帧，读图与拟合中位耗时 %2 ms/帧。")
                       .arg(tableResults.size()).arg(result["median_fit_ms"].toDouble(), 0, 'f', 0));
        showTable(candidate, confirmation, true);
    }

    void showTable(int selected, int confirmation, bool analyzed)
    {
        stopPlayback();
        {
            QSignalBlocker blocker(&strip);
            strip.setFrames(tableResults,analyzed);
        }
        table.blockSignals(true);
        table.clearContents();
        table.setRowCount(tableResults.size());
        int selectedRow = 0;
        for (int index = 0; index < tableResults.size(); ++index) {
            const auto row = tableResults[index].toObject();
            const int number = row["pair"].toInt();
            if (number == selected)
                selectedRow = index;
            QString state;
            if (recordedResults) {
                state = recordedStatus(row);
                const auto note = reviewLabel(row["review"].toString());
                if (!note.isEmpty()) state = note + " · " + state;
                if (row["manual_end"].toBool())
                    state += " · 原人工终点";
                if (index == entryRow || index == stableRow)
                    state += index == entryRow ? " · 起点候选" : " · 稳定帧";
            }
            else if (analyzed) {
                if (number == selected)
                    state = "起点候选";
                else if (number == confirmation)
                    state = "确认帧";
                else
                    state = row["u"].isDouble() ? "拟合成功" : "未检出折点";
            }
            const QStringList fields = {QString::number(number), QString::number(row["device_id"].toInteger()),
                                        QString::number(row["arrival_s"].toDouble(), 'f', 3), state};
            for (int col = 0; col < fields.size(); ++col) {
                auto *item = new QTableWidgetItem(fields[col]);
                if (recordedResults && !hasPixelPoint(row))
                    item->setForeground(QColor("#a52723"));
                if (recordedResults && col == 3)
                    item->setToolTip(row["reason"].toString());
                table.setItem(index, col, item);
            }
        }
        table.selectRow(selectedRow);
        table.blockSignals(false);
        if(tableResults.isEmpty())traceToggle.setChecked(false);
        traceToggle.setEnabled(recordedResults&&!originalRows.isEmpty()&&!tableResults.isEmpty()&&table.isEnabled());
        if(traceToggle.isChecked())refreshTrace();
        else updatePreview();
        if (auto *item = table.item(selectedRow, 0))
            table.scrollToItem(item, QAbstractItemView::PositionAtCenter);
    }

    ReplayCoordinates coords;
    QPushButton traceToggle;
    TraceView traceView;
    void refreshTrace(){
        const bool on=traceToggle.isChecked();
        if(on)traceView.load(tableResults,coords,coordChoice.currentIndex());
        QJsonArray display;
        if(on&&!coordChoice.currentIndex()){
            for(const auto &item:tableResults)display.append(coords.originalFor(item.toObject()));
        }else display=tableResults;
        {QSignalBlocker guard(&strip);strip.setFrames(display,true);}
        updatePreview();
    }
    QComboBox coordChoice;
    QLabel coordInfo;
    std::array<QLabel,16> coordCells;
    void showCoordinates(){
        ReplayMeasurement result;
        const int current=table.currentRow();
        if(recordedResults&&current>=0&&current<tableResults.size())
            result=coords.at(tableResults[current].toObject(),coordChoice.currentIndex());
        else result.info=recordedResults?"请选择一帧":"等待实验坐标";
        coordInfo.setText(result.info);
        coordInfo.setToolTip(result.info);
        coordCells[12].setText(result.userIndex>=0?QString("用户系 %1").arg(result.userIndex):QString("用户系"));
        int first=5;
        for(auto &p:{result.camera,result.base,result.user}){
            for(int k=0;k<3;++k){
                auto &cell=coordCells[first+k];
                cell.setText(p?QString::number(k==0?p->x:k==1?p->y:p->z,'f',3):QString("—"));
            }
            first+=4;
        }
    }
    void updatePreview()
    {
        showCoordinates();
        if (table.currentRow() < 0 || table.currentRow() >= tableResults.size())
            return;
        const int current = table.currentRow();
        back.setEnabled(current>0);
        forward.setEnabled(current+1<table.rowCount());
        counter.setText(QString("%1 / %2").arg(current+1).arg(table.rowCount()));
        {
            QSignalBlocker blocker(&strip);
            strip.setValue(current);
        }
        if(traceToggle.isChecked())traceView.select(current);
        auto row = tableResults[current].toObject();
        const int number = row["pair"].toInt();
        if(traceToggle.isChecked()&&!coordChoice.currentIndex()){
            row=coords.originalFor(row);
            if(row.isEmpty())row["reason"]="无匹配记录";
        }
        const QString file = paths.value(number);
        const bool hasPoint = hasPixelPoint(row);
        preview.showFrame(file, {row["u"].toDouble(), row["v"].toDouble()}, hasPoint);
        if (recordedResults) {
            showAnalysisRegions(row);
            const QString detail = hasPoint
                ? QString("折点 (%1, %2) px").arg(row["u"].toDouble(), 0, 'f', 1).arg(row["v"].toDouble(), 0, 'f', 1)
                : recordedStatus(row);
            const QString image = preview.currentImage().isNull() ? "本帧原图不可用" : QFileInfo(file).fileName();
            caption.setText(QString("第 %1 帧  ·  %2  ·  %3").arg(number).arg(detail, image));
            if(!traceToggle.isChecked() && !traces.isHidden() && traces.isChecked() && !box.isEmpty() && !preview.currentImage().isNull()) {
                const auto gray=preview.currentImage().convertToFormat(QImage::Format_Grayscale8);
                const weld::FitOptions opt{row["top"].toInt(box.y()),row["bottom"].toInt(box.bottom()+1),row["search_sign"].toInt(),threshold.value(),row["left"].toInt(box.x()),row["right"].toInt(box.right()+1)};
                const QRect area(opt.firstColumn,opt.firstRow,opt.endColumn-opt.firstColumn,opt.endRow-opt.firstRow);
                if(gray.rect().contains(area) && !area.isEmpty() && row["region_mode"]!="hold") {
                    const cv::Mat mat(gray.height(),gray.width(),CV_8UC1,const_cast<uchar*>(gray.constBits()),gray.bytesPerLine());
                    auto fit=weld::detectJoint(mat,opt);
                    if (row["reason"]=="ambiguous_direction" || row["reason"]=="stripe_mismatch") {
                        fit.point.reset();
                        fit.reason=row["reason"]=="stripe_mismatch"?"stripe_mismatch":"ambiguous_direction";
                    }
                    const auto point=fit.point?fit.point:fit.rejected;
                    preview.showImage(gray,point?QPointF(point->u,point->v):QPointF(),point.has_value());
                    preview.showFit(fit);
                    const QString reason=fit.point?"单帧检出":recordedStatus(QJsonObject{{"reason",fit.reason}});
                    caption.setText(QString("第 %1 帧 · 拟合详情 · %2　上段 %3 / 下段 %4").arg(number).arg(reason)
                        .arg(fit.upperSupport).arg(fit.lowerSupport)
                        +(fit.nearSupport<0?QString():QString("　近端 %1/20").arg(fit.nearSupport))
                        +"\n"+stripeQuality(gray,area,threshold.value()));
                }
            }
            const auto regionNote=regionLabel(row["region_mode"].toString());
            if(!regionNote.isEmpty()) caption.setText(caption.text()+"  ·  "+regionNote);
            if(row.contains("search") && row["region_mode"]!="hold")
                caption.setText(caption.text()+QString("  ·  %1 %2 ms").arg(searchLabel(row["search"].toString())).arg(row["fit_ms"].toDouble(),0,'f',1));
            nextMiss.setEnabled(nextMissRow() >= 0);
        } else {
            caption.setText(QString("第 %1 帧  ·  %2").arg(number).arg(QFileInfo(file).fileName()));
        }
        queueNextFrame();
    }

    void step(int delta)
    {
        stopPlayback();
        const int row = table.currentRow() + delta;
        if (row>=0 && row<table.rowCount()) table.selectRow(row);
    }

    int nextMissRow() const
    {
        const auto next = std::upper_bound(missedStarts.begin(), missedStarts.end(), table.currentRow());
        return next == missedStarts.end() ? -1 : *next;
    }

    void stopPlayback()
    {
        playbackTimer.stop();
        playing = false;
        play.setText("播放");
    }

    void queueNextFrame()
    {
        if (!playing)
            return;
        const int index = table.currentRow();
        if (index < 0 || index + 1 >= tableResults.size()) {
            stopPlayback();
            return;
        }
        const double delta = tableResults[index + 1].toObject()["arrival_s"].toDouble() -
                             tableResults[index].toObject()["arrival_s"].toDouble();
        playbackTimer.start(qRound(std::clamp(1000 * delta / speed.currentData().toDouble(), 1.0, double(std::numeric_limits<int>::max()))));
    }

    RunLog *log;
    void report(const QString &text, Severity level = Severity::Info)
    {
        status.setText(text);
        log->add("实验回放", text, level);
    }

    QLineEdit folderField;
    QWidget startControls, transport;
    QPushButton openButton, runButton, play, nextMiss, jumpEntry;
    FrameStrip strip;
    QCheckBox traces;
    QDoubleSpinBox threshold;
    QPushButton compare,history,tools;
    QAction *startRegionAction, *trackRegionAction, *reportAction, *simulateAction;
    QAction *originalRefit;
    weld::FitOptions originalOptions{};
    bool originalStart=false;
    QString analysisSource;
    TimingOptions timing;
    std::array<weld::FitOptions,2> replayBoxes{};
    QString beforeCompare;
    QRect box;
    QPushButton back, forward;
    QLabel counter;
    QComboBox speed;
    QLabel analysis;
    int entryRow = -1, stableRow = -1;
    QTimer playbackTimer, refreshTimer;
    QSpinBox first, last, roiTop, roiBottom;
    QLabel status, caption;
    QTableWidget table;
    ImagePreview preview;
    QFutureWatcher<ReplayOutcome> replayWatcher;
    std::vector<RecordedFrame> frames;
    QJsonArray tableResults, originalRows;
    QHash<int, QString> paths;
    std::vector<int> missedStarts;
    QString activeFolder;
    bool recordedResults = false, startRecording = false;
    bool playing = false;
};

#include "robot_reader.h"

int main(int argc, char **argv)
{
    if(argc>=2 && QByteArray(argv[1])=="--siasun-reader"){
        QCoreApplication reader(argc,argv);
        return robot::runReader();
    }
    QApplication app(argc, argv);
    app.setApplicationName("WeldVision");
    auto *log = new RunLog;
    auto *replay = new ReplayWindow(log);
    LivePanel workbench(replay, log, [replay](const QString &folder) { replay->openRecording(folder); });
    replay->currentCalibration=[&workbench]{return workbench.calibrationSnapshot();};
    replay->recordRoot=[&workbench]{ return workbench.experimentRoot(); };
    workbench.setWindowTitle("焊缝视觉精定位系统");
    workbench.resize(QSize(1280, 840).boundedTo(app.primaryScreen()->availableGeometry().size() - QSize(24, 60)));
    workbench.show();
    return app.exec();
}
