#pragma once
#include <QJsonArray>
#include <QString>
#include <vector>

struct RecordedTiming {
    struct Point {int index; double targetMs,outputMs;};
    std::vector<Point> points;
    QString system,error;
    int breaks=0,maxBatch=0,worstFrame=0;
    double maxGapMs=0,medianMs=0,p95Ms=0,maxLatencyMs=0;
    QString summary() const;
};
RecordedTiming readRecordedTiming(const QString &file,const QJsonArray &original,bool user);
bool writeTrackReport(const QString &path,const QString &source,const QJsonArray &rows,const QString &endNote={},
                      const std::vector<RecordedTiming> &recorded={});
struct TimingOptions {
    double leadMm=27.2, speedMmS=10;
    double imageMs=50, transformMs=5, sendAckMs=20, bufferMs=100;
};
struct PacketTiming {
    int frame;
    double captureMs,readyMs,ackMs,dueMs,slackMs;
};
struct Simulation {
    QString recordedSystem;
    std::vector<PacketTiming> packets;
    double minSlackMs=0, maxSpacingMm=0, periodMs=0, maxFitMs=0;
    int late=0;
};
Simulation simulateDelivery(const QJsonArray &rows,const TimingOptions &options);
Simulation simulateRecorded(const RecordedTiming &recorded,const TimingOptions &options);
bool saveSimulation(const QString &path,const Simulation &result,const TimingOptions &options);
