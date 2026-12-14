#pragma once

#include "weld_start.h"

#include <QString>

#include <functional>
#include <optional>

struct ScanPosition
{
    double x;
    double y;
    double z;
};

enum class ScanEventType { Searching, StartFound, PathPoint, TrackingGap, EndFound, Failed };

struct ScanEvent
{
    ScanEventType type;
    QString text;
    int frame = 0;
    double elapsedSeconds = 0;
    std::optional<weld::PixelPoint> pixel;
    std::optional<ScanPosition> position;
    QString imagePath;
};

// Run the start and tracking stages with recorded camera images and a simulated position source.
void runSimulatedScan(const QString &recording, const ScanPosition &roughStart,
                      const std::function<void(const ScanEvent &)> &publish);
