#pragma once

#include "image_preview.h"
#include "scan_workflow.h"

#include <QDoubleSpinBox>
#include <QFutureWatcher>
#include <QLabel>
#include <QPushButton>
#include <QTableWidget>
#include <array>
#include <vector>

class ScanWindow : public QWidget
{
public:
    explicit ScanWindow(const std::function<void()> &openReplay);
    ~ScanWindow() override;

private:
    void startScan();
    void receiveEvent(const ScanEvent &event);
    void showImage(ImagePreview &view, QLabel &caption, const ScanEvent &event);

    std::array<QDoubleSpinBox, 3> coarse;
    QPushButton startButton;
    QLabel state, startStatus, trackingStatus, endStatus;
    QLabel startFrameLabel, trackingFrameLabel;
    ImagePreview startPreview, trackingPreview;
    QTableWidget points;
    std::vector<ScanEvent> rows;
    QFutureWatcher<void> worker;
    int pathCount = 0;
    int gapCount = 0;
};
