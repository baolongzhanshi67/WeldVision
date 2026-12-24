#pragma once

#include "camera_calibration.h"
#include <array>

// Importing a part never supplies the other parts, even from a combined file.
// Keep partial results available for export until intrinsics are supplied.
struct CalibrationParts
{
    enum Part { Intrinsics, Start, Tracking, Eye, All };
    std::optional<CameraCalibration> camera;
    std::array<std::optional<cv::Vec4d>,2> planes{};
    std::optional<HandEye> pendingEye;
    QString serial;
    int width=0, height=0;
    QJsonObject pendingSources;
    const QJsonObject& sources() const { return camera ? camera->intrinsicRefs : pendingSources; }

    const std::optional<HandEye>& eyeValue() const { return camera ? camera->eye : pendingEye; }
    bool has(Part part) const;
    bool review(Part part) const;
    void solved(Part part);
    QJsonObject fields(Part part=All) const;
    CalibrationParts merged(QJsonObject input, Part part, const QString &selected={}) const;
};
