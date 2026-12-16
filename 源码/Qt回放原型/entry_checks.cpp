#include "replay_data.h"
#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QTextStream>
#include <QTemporaryFile>
#include <cmath>
#include <stdexcept>

static void require(bool ok, const char *what)
{
    if (!ok)
        qFatal("%s",what);
}

int main(int argc, char **argv)
{
    QCoreApplication app(argc, argv);
    QTextStream log(stdout);
    using namespace weld;
    const auto test = [](std::string pattern, int gap = -1, double duration = 0) {
        AppearanceDetector d;
        int n = 0;
        for (char c : pattern) {
            ++n;
            std::optional<PixelPoint> point;
            if (c == '+' || c == 'x')
                point = PixelPoint{c == '+' ? 10.0 : 40.0, 10};
            d.push({n == gap ? n+1 : n, 0.1*n, point, duration}, c == '.');
        }
        return d.result();
    };
    require(test(".....+++").confirmationSequence == 8, "appearance");
    for (auto pattern : {"............","+++++++++","+.....++++",".....+....++++","....+++","-----+++",".....x+x++++"})
        require(!test(pattern).candidate, pattern);
    require(!test(".....++++",7).candidate, "frame gap");
    require(!test(".....++++",-1,0.8).candidate, "processing timeout");
    require(!test(std::string(48,'.')+"+++").candidate, "late confirmation");
    require(test(std::string(47,'.')+"+++").candidate.has_value(), "deadline inclusive");
    TrackGate gate;
    const PixelPoint p{10,10};
    require(!gate.push(p,true,.1) && !gate.push(p,true,.2) && gate.push(p,true,.3), "three frames");
    require(!gate.push({},true,.4) && !gate.push(p,true,.5) && !gate.push(p,true,.6), "lost track");
    require(!gate.push(p,false,.7) && !gate.push(p,true,.8) && !gate.push(p,true,1.2), "missing id or time gap");
    require(!gate.push(p,true,1.3) && !gate.push(PixelPoint{10,19},true,1.4), "jump");
    QTemporaryFile file;
    require(file.open(), "temporary csv");
    file.write("index,frame_id,elapsed_s,event,u_px,v_px,track_stable\n"
               "1,17,0.1,track_pending,1,2,0\n2,18,0.2,track_pending,1,2,0\n3,19,0.3,manual_end,1,2,1\n");
    file.close();
    const auto csv = loadRecordedAnalysis(file.fileName());
    require(csv.size()==3 && csv[2].toObject()["track_stable"].toBool() &&
            !csv[1].toObject()["track_stable"].toBool(true), "independent tracking marker");
    log << "Synthetic checks passed" << Qt::endl;
    if (argc < 2)
        return 0;
    QDir root(app.arguments().at(1));
    int cases = 0;
    for (const auto &name : root.entryList({"20261211_*"}, QDir::Dirs | QDir::NoDotAndDotDot)) {
        const auto folder = root.filePath(name);
        const auto path = recordedAnalysisPath(folder);
        if (path.isEmpty())
            continue;
        ++cases;
        const auto original = loadRecordedAnalysis(path);
        const auto entry = replayAppearance(original);
        const int expected = name.contains("_181734_") ? 20 : name.contains("_181638_") ? 22 : 0;
        log << name << " candidate=" << (entry.candidate ? entry.candidate->sequence : 0)
            << " stable=" << entry.confirmationSequence << " time=" << entry.recordedConfirmationSeconds;
        require((entry.candidate ? entry.candidate->sequence : 0) == expected, "unexpected onset");
        if (expected)
            require(entry.confirmationSequence == expected+2, "confirmation frame");
        if (QDir(folder).exists("frames.csv")) {
            const auto frames = loadRecordedFrames(folder);
            const auto rows = refitRecording(folder, frames, recordedDirection(folder));
            require(rows.size() == original.size(), "frame count");
            weld::TrackGate gate;
            int stableCount=0;
            for (int i=0;i<rows.size();++i) {
                const auto a = rows[i].toObject(), b = original[i].toObject();
                std::optional<weld::PixelPoint> p;
                if(a["u"].isDouble()) p=weld::PixelPoint{a["u"].toDouble(),a["v"].toDouble()};
                stableCount+=gate.push(p,true,a["arrival_s"].toDouble());
                if (name.contains("_181734_") && i==102) {
                    const auto fit=fitRecordedFrame(frames[i],{200,1687,1,24,598,1984});
                    log<<" 103 support="<<fit.upperSupport<<"/"<<fit.lowerSupport<<" near="<<fit.nearSupport<<" angle="<<fit.angleDeg<<" "<<fit.reason<<Qt::endl;
                    require(!p && fit.rejected && fit.rejected->u==b["u"].toDouble() && fit.rejected->v==b["v"].toDouble(),"gap not rejected");
                    continue;
                }
                for (auto key : {"u","v","pair","device_id"})
                    require(a[key] == b[key], "pixel/ID regression");
            }
            require(replayAppearance(rows).confirmationSequence == entry.confirmationSequence, "raw vs CSV");
            log << " checked=" << rows.size()<<" stable="<<stableCount;
            if (name.contains("_181210_")) {
                const auto fixed = refitRecording(folder, frames, 1);
                int valid = 0;
                for (const auto &r : fixed)
                    valid += r.toObject()["u"].isDouble();
                require(valid == 30 && !replayAppearance(fixed).candidate, "direction change");
                log << " reversed direction hits=" << valid;
            }
        }
        log << Qt::endl;
    }
    require(cases >= 7, "missing recordings");
    const auto legacy = replayFrames(loadRecordedFrames(app.arguments().at(2)),26,50,{});
    log << "Legacy " << legacy["candidate_frame"].toInt() << "/" << legacy["confirmation_frame"].toInt() << Qt::endl;
    require(legacy["candidate_frame"].toInt()==38 && legacy["confirmation_frame"].toInt()==40, "legacy regression");
}
