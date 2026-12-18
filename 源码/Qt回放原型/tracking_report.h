#pragma once
#include <QJsonArray>
#include <QString>
#include <vector>

bool writeTrackReport(const QString &path,const QString &source,const QJsonArray &rows,const QString &endNote={});
struct TimingOptions {
    double leadMm=27.2, speedMmS=10;
    double imageMs=50, transformMs=5, sendAckMs=20, bufferMs=100;
};
struct PacketTiming {
    int frame;
    double captureMs,readyMs,ackMs,dueMs,slackMs;
};
struct Simulation {
    std::vector<PacketTiming> packets;
    double minSlackMs=0, maxSpacingMm=0, periodMs=0, maxFitMs=0;
    int late=0;
};
Simulation simulateDelivery(const QJsonArray &rows,const TimingOptions &options);
bool saveSimulation(const QString &path,const Simulation &result,const TimingOptions &options);
