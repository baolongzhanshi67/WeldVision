#pragma once

#include "weld_start.h"

#include <QJsonArray>
#include <QJsonObject>
#include <QRect>
#include <QString>

#include <vector>

struct RecordedFrame
{
    int number;
    qint64 deviceId;
    double elapsedSeconds;
    QString imagePath;
    int ordinal;
    QString trackingImagePath;
};

QString sampleRecordingFolder();
QString defaultExperimentFolder();
std::vector<RecordedFrame> loadRecordedFrames(const QString &folder);
QString recordedAnalysisPath(const QString &folder);
QJsonArray loadRecordedAnalysis(const QString &fileName);
QString appearanceMessage(weld::EntryStatus status);
weld::EntryResult replayAppearance(const QJsonArray &rows);
int recordedDirection(const QString &folder);
QJsonArray refitRecording(const QString &folder, const std::vector<RecordedFrame> &frames, int direction, double threshold = 0);
QRect recordedAnalysisRegion(const QString &folder);
weld::JointFit fitRecordedFrame(const RecordedFrame &frame, const weld::FitOptions &options,
                                bool trackingSide = false);
QJsonObject replayFrames(const std::vector<RecordedFrame> &frames, int first, int last,
                         const weld::FitOptions &options);
