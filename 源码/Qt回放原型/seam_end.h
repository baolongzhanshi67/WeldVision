#pragma once
#include "base_sync.h"

namespace seam {
constexpr int lossFrames=5;
constexpr double minApproach=1., minAdvance=.5;
struct EndConfig {
    ScanPosition start{},end{};
    double radius=10.;
    bool valid() const;
    QJsonObject json() const;
};

// Camera observations arrive before pose interpolation finishes. A reacquired
// joint or a bad sample cancels all outstanding evidence for that loss.
class EndDetector {
public:
    explicit EndDetector(EndConfig settings);
    bool observe(int index,bool stablePoint,bool clearLoss);
    void cancel(int through,const QString &why);
    bool matched(const alignment::Output &sample);
    bool confirmed() const {return !result.isEmpty();}
    QString state() const {return note;}
    QJsonObject record() const;
    bool save(const QString &folder) const;
private:
    EndConfig config;
    cv::Vec3d direction,goal;
    int ignoreThrough=0,lastStable=0,missing=0;
    std::deque<cv::Vec3d> path;
    std::optional<alignment::Output> point;
    alignment::Observation previous{};
    QString note="等待连续稳定基座点";
    QJsonObject result;
    double distance=0.,travel=0.;
};
QString recordedEnd(const QString &folder);
}
