#include "scan_window.h"

#include "replay_data.h"

#include <QGridLayout>
#include <QHeaderView>
#include <QHBoxLayout>
#include <QMetaObject>
#include <QSplitter>
#include <QVBoxLayout>
#include <QtConcurrentRun>

namespace {

QString number(double value)
{
    return QString::number(value, 'f', 3);
}

QString formatPosition(const ScanPosition &position)
{
    return QString("(%1, %2, %3) mm").arg(number(position.x), number(position.y), number(position.z));
}

QWidget *imagePanel(const QString &title, ImagePreview &image, QLabel &caption)
{
    auto *panel = new QWidget;
    auto *layout = new QVBoxLayout(panel);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->addWidget(new QLabel(title));
    image.setMinimumSize(200, 220);
    layout->addWidget(&image, 1);
    layout->addWidget(&caption);
    return panel;
}

}  // namespace

ScanWindow::ScanWindow(const std::function<void()> &openReplay)
{
    setWindowTitle("焊缝线扫精定位 · 流程仿真");
    resize(1180, 760);
    auto *layout = new QVBoxLayout(this);
    layout->setContentsMargins(22, 18, 22, 16);
    layout->setSpacing(12);
    auto *header = new QHBoxLayout;
    auto *title = new QLabel("焊缝线扫精定位");
    title->setObjectName("pageTitle");
    auto *replayButton = new QPushButton("打开回放调试");
    header->addWidget(title, 1);
    header->addWidget(replayButton);
    layout->addLayout(header);
    connect(replayButton, &QPushButton::clicked, this, openReplay);
    layout->addWidget(new QLabel("旧设备的双相机录像仿真。毫米坐标和终点信号由示例生成，原图与折点由录像和算法提供。"));

    auto *inputs = new QGridLayout;
    const QStringList axes{"粗起点 X (mm)", "粗起点 Y (mm)", "粗起点 Z (mm)"};
    for (int axis = 0; axis < static_cast<int>(coarse.size()); ++axis) {
        auto &input = coarse[axis];
        input.setRange(-10000, 10000);
        input.setDecimals(3);
        input.setValue(axis == 0 ? 100 : 0);
        input.setObjectName(QString("rough%1").arg(axis));
        inputs->addWidget(new QLabel(axes[axis]), 0, axis);
        inputs->addWidget(&input, 1, axis);
    }
    startButton.setText("开始精扫仿真");
    startButton.setObjectName("startScan");
    inputs->addWidget(&startButton, 1, 3);
    layout->addLayout(inputs);

    state.setObjectName("scanState");
    state.setWordWrap(true);
    state.setText("填写粗起点后开始。示例按仿真 X 正方向扫描。");
    layout->addWidget(&state);
    startStatus.setText("起点坐标待确认");
    startStatus.setObjectName("startResult");
    trackingStatus.setText("路径点 0，暂失帧 0");
    trackingStatus.setObjectName("trackingResult");
    endStatus.setText("终点通知待生成");
    endStatus.setObjectName("endResult");
    for (auto *caption : {&startStatus, &trackingStatus, &endStatus}) {
        caption->setWordWrap(true);
        layout->addWidget(caption);
    }

    points.setObjectName("scanResults");
    points.setColumnCount(7);
    points.setHorizontalHeaderLabels({"事件", "帧", "时间 s", "X mm", "Y mm", "Z mm", "折点 px"});
    points.horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    points.horizontalHeader()->setStretchLastSection(true);
    points.verticalHeader()->hide();
    points.setSelectionBehavior(QAbstractItemView::SelectRows);
    points.setEditTriggers(QAbstractItemView::NoEditTriggers);
    points.setAlternatingRowColors(true);
    auto *split = new QSplitter;
    split->addWidget(&points);
    auto *previews = new QWidget;
    auto *previewLayout = new QHBoxLayout(previews);
    previewLayout->setContentsMargins(0, 0, 0, 0);
    previewLayout->addWidget(imagePanel("起点侧相机", startPreview, startFrameLabel));
    previewLayout->addWidget(imagePanel("跟踪侧相机", trackingPreview, trackingFrameLabel));
    split->addWidget(previews);
    split->setChildrenCollapsible(false);
    split->setSizes({575, 570});
    layout->addWidget(split, 1);

    setStyleSheet(R"(
        QWidget { font: 14px "Microsoft YaHei UI"; color: #20313d; }
        QLabel#pageTitle { font-size: 26px; font-weight: bold; color: #17313d; }
        QLabel#scanState { background: #e7eef4; border-radius: 5px; padding: 10px; }
        QPushButton, QDoubleSpinBox { min-height: 28px; padding: 3px 8px; }
        QPushButton#startScan { background: #12665d; color: white; border-radius: 4px; padding: 4px 14px; }
        QPushButton#startScan:disabled { background: #c4d3d2; color: #344c4b; }
        QTableWidget { background: white; alternate-background-color: #eef4f8; }
        QTableWidget::item:selected { color: white; background: #28786e; }
    )");

    connect(&startButton, &QPushButton::clicked, this, [this] { startScan(); });
    connect(&worker, &QFutureWatcher<void>::finished, this, [this] {
        startButton.setEnabled(true);
        for (auto &input : coarse)
            input.setEnabled(true);
    });
    connect(&points, &QTableWidget::cellClicked, this, [this](int row, int) {
        const auto &event = rows[row];
        if (event.type == ScanEventType::StartFound)
            showImage(startPreview, startFrameLabel, event);
        else if (!event.imagePath.isEmpty())
            showImage(trackingPreview, trackingFrameLabel, event);
    });
}

ScanWindow::~ScanWindow()
{
    worker.waitForFinished();
}

void ScanWindow::startScan()
{
    const ScanPosition rough{coarse[0].value(), coarse[1].value(), coarse[2].value()};
    const QString recording = sampleRecordingFolder();
    startButton.setEnabled(false);
    for (auto &input : coarse)
        input.setEnabled(false);
    state.setText("正在加载双侧录像…");
    startStatus.setText("起点坐标待确认");
    trackingStatus.setText("路径点 0，暂失帧 0");
    endStatus.setText("终点通知待生成");
    startPreview.showFrame({});
    trackingPreview.showFrame({});
    startFrameLabel.clear();
    trackingFrameLabel.clear();
    rows.clear();
    points.setRowCount(0);
    pathCount = 0;
    gapCount = 0;

    worker.setFuture(QtConcurrent::run([this, recording, rough] {
        const auto publish = [this](const ScanEvent &event) {
            QMetaObject::invokeMethod(this, [this, event] { receiveEvent(event); }, Qt::QueuedConnection);
        };
        try {
            runSimulatedScan(recording, rough, publish);
        } catch (const std::exception &error) {
            publish({ScanEventType::Failed, QString::fromUtf8(error.what())});
        }
    }));
}

void ScanWindow::receiveEvent(const ScanEvent &event)
{
    QString label;
    switch (event.type) {
    case ScanEventType::Searching:
        state.setText(event.text);
        return;
    case ScanEventType::StartFound:
        label = "起点确认";
        state.setText(event.text);
        startStatus.setText(QString("仿真起点 %1，确认耗时 %2 s。").arg(formatPosition(*event.position), number(event.elapsedSeconds)));
        showImage(startPreview, startFrameLabel, event);
        break;
    case ScanEventType::PathPoint:
        label = "路径点";
        ++pathCount;
        if (points.currentRow() < 0 && (pathCount == 1 || pathCount % 8 == 0))
            showImage(trackingPreview, trackingFrameLabel, event);
        break;
    case ScanEventType::TrackingGap:
        label = "暂失";
        ++gapCount;
        break;
    case ScanEventType::EndFound:
        label = "仿真终点";
        state.setText(event.text);
        endStatus.setText(QString("模拟终点通知第 %1 帧，仿真坐标 %2。").arg(event.frame).arg(formatPosition(*event.position)));
        showImage(trackingPreview, trackingFrameLabel, event);
        break;
    case ScanEventType::Failed:
        state.setText(event.text);
        return;
    }
    trackingStatus.setText(QString("路径点 %1，暂失帧 %2。").arg(pathCount).arg(gapCount));
    QStringList values{label, QString::number(event.frame), number(event.elapsedSeconds), {}, {}, {}, {}};
    if (event.position) {
        values[3] = number(event.position->x);
        values[4] = number(event.position->y);
        values[5] = number(event.position->z);
    }
    if (event.pixel)
        values[6] = QString("(%1, %2)").arg(number(event.pixel->u), number(event.pixel->v));
    const int row = points.rowCount();
    rows.push_back(event);
    points.insertRow(row);
    for (int column = 0; column < values.size(); ++column)
        points.setItem(row, column, new QTableWidgetItem(values[column]));
    if (points.currentRow() < 0)
        points.scrollToBottom();
}

void ScanWindow::showImage(ImagePreview &view, QLabel &caption, const ScanEvent &event)
{
    QPointF point;
    if (event.pixel)
        point = {event.pixel->u, event.pixel->v};
    view.showFrame(event.imagePath, point, event.pixel.has_value());
    caption.setText(QString("第 %1 帧").arg(event.frame));
}
