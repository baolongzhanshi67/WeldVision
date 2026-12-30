#pragma once

#include "weld_start.h"
#include "calibration_parts.h"
#include "corner_end.h"
#include <QMap>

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
};

QString defaultExperimentFolder();
std::vector<RecordedFrame> loadRecordedFrames(const QString &folder);
QString recordedAnalysisPath(const QString &folder);
QJsonArray loadRecordedAnalysis(const QString &fileName);
QString entryModeLabel(weld::EntryMode mode);
QString entryMessage(const weld::EntryResult &entry);
// Zero-based row where the current reference was lost, or continuity broke.
weld::EntryResult replayStart(const QJsonArray &rows, int *interruption = nullptr);
QString startContinuityIssue(const QJsonObject &previous, const QJsonObject &row);
int recordedDirection(const QString &folder);
QJsonArray refitRecording(const QString &folder, const std::vector<RecordedFrame> &frames, int direction, double threshold = 0);
QJsonArray analyzeTracks(const std::vector<RecordedFrame> &frames, const weld::FitOptions &options,
                         bool findStart = false);
inline QString reviewLabel(const QString &event) {
    if(event=="lost") return "跟踪中断";
    if(event=="end_review") return "疑似终点 · 连续 5 帧未检出，需核实";
    if(event=="reacquired") return "重新跟稳";
    if(event=="frame_gap") return "帧间隔异常";
    return {};
}
inline QString searchLabel(const QString &scope) {
    return scope=="hold" ? "暂停出点" : scope=="local" ? "局部跟随" : scope=="retry" ? "扩大复查" : "全区搜索";
}
inline QString regionLabel(const QString &mode) {
    if(mode=="outside")return "已跟出原框";
    if(mode=="follow")return "双框跟随";
    if(mode=="start_only")return "起点线独立搜索";
    if(mode=="track_only")return "跟踪线独立搜索";
    if(mode=="hold")return "目标线不明确，暂停出点";
    return {};
}
QRect recordedAnalysisRegion(const QString &folder);
weld::JointFit fitRecordedFrame(const RecordedFrame &frame, const weld::FitOptions &options);
QJsonObject replayFrames(const std::vector<RecordedFrame> &frames, int first, int last,
                         const weld::FitOptions &options);

struct ReplayMeasurement {
    std::optional<ScanPosition> camera,base,user;
    QString info;
    int userIndex=-1;
};
class ReplayCoordinates {
    struct Frame {
        QJsonObject original;
        std::optional<ScanPosition> camera,base,user;
        qint64 target=0,arrival=0;
        // Shared by single-frame XYZ, 3D traces and historical corner reconstruction.
        alignment::Anchor anchor{};
        bool reconstructed=false;
        bool rejectedClock=false;
        bool conflictingTargets=false;
        quint64 tick=0,hz=0;
        int userIndex=-1;
    };
    QHash<int,Frame> frames;
    QMap<qint64,QJsonObject> poses[2];
    CalibrationParts recorded,local;
    std::optional<CameraCalibration> camera;
    int user=-1,plane=-1;
    bool latched=false;
    void resolveTimes(const std::vector<RecordedFrame> &manifest,qint64 advance);
    QString clockIssue(const Frame &f) const;
    std::optional<eye::Pose> poseFor(const Frame &f,int index,const HandEye &hand,QString *reason=nullptr) const;
    friend corner::Scan corner::loadAnalysis(const QString &folder);
public:
    void load(const QString &folder,const QJsonObject &details,const QJsonArray &rows,CalibrationParts current);
    ReplayMeasurement at(const QJsonObject &row,int choice) const;
    QJsonObject originalFor(const QJsonObject &row) const {
        auto it=frames.constFind(row["pair"].toInt());
        if(it==frames.cend()||it->original["device_id"]!=row["device_id"])return {};
        return it->original;
    }
};
