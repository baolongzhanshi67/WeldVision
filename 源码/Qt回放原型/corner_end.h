#pragma once
#include "base_sync.h"
#include <QJsonArray>
#include <map>

namespace corner {
using P=cv::Vec3d;
using Points=std::vector<P>;
// Values are persisted in corner_profiles.jsonl. Keep the older modes readable.
enum Mode { Default, Free, Wall, Inspect, Auto, SeamLine };
enum Shape { Plain, SideHole, EndHole, Open, Blind, Incomplete };
struct Slice {
    int index=0;
    qint64 id=0;
    Points points;
    std::optional<P> joint;
    QString issue;
    bool arrival=false;
};
struct Scan {
    std::vector<Slice> frames;
    QString frame,source,error;
    std::optional<P> target;
    Mode mode=Inspect;
    std::optional<P> truth;
    bool demo=false;
    int reviewIndex=0; // saved replay hint; validate against profiles before retaining a decision
};
struct Result {
    QString kind="unknown",message;
    std::optional<P> last,wall,end;
    P along{},lateral{},up{},normal{};
    double height=0,width=0,rms=0;
    int accepted=0,wallFrames=0,matched=0,estimated=0,lastIndex=0;
    Points rim;
    struct Pick { int index; P point; bool recovered; };
    std::vector<Pick> selected;
    // T-seam review only. A rejected intersection is never an endpoint.
    int gapBlockedAt=0,throughBlockedAt=0,oneThroughAt=0;
    int firstRimAt=0;
    double firstGapOffset=0;
    bool usedMidpoint=false;
    int confirmationIndex=0;
    int evidenceCount=0; // Nonzero only for a revalidated historical decision.
};
Mode selectMode(int selection,const QJsonObject &seam);
std::vector<cv::Point2d> ridges(const cv::Mat &gray,const weld::FitOptions &roi);
Scan simulate(Shape shape,double width=10,double height=5,double step=.5,bool disturbed=true);
Scan simulateConflict(bool continuing,bool disturbed);
Scan simulateContinuation(bool both,bool disturbed);
Result analyze(const Scan &scan,int through=-1);
Result analyzeSeamLine(const Scan &scan,int begin,int end);
// Independent offline consistency check. It never changes the chronological
// measurement or the original decision, and never supplies a motion point.
struct Continuation {
    int shown=0,floorAt=0,floorFrames=0,first=0,through=0,observations=0;
    double firstMm=0,throughMm=0;
    std::optional<P> start,finish;
};
Continuation reviewContinuation(const Scan &scan,const Result &r,int throughIndex);
QJsonObject reviewReport(const Scan &scan,int throughIndex);
QString xyz(const std::optional<P> &p);
QJsonObject report(const Scan &scan,const Result &r,int through);
Scan recorded(const QString &folder);
Scan loadAnalysis(const QString &folder);
class Monitor {
    CameraCalibration camera;
    std::map<int,std::vector<cv::Point2d>> pending;
    QFile file;
    bool failed=false;
    int total=0;
    void store(const Slice &s);
public:
    Scan scan;
    Result result;
    Monitor(const CameraCalibration &cal,int user,Mode mode,std::optional<P> target,bool arrival);
    void add(const QString &folder,int index,const std::vector<cv::Point2d> &pixels);
    void matched(const alignment::Output &out);
    QString summary()const;
    bool save(const QString &dir);
private:
    bool estimated=false;
};
}
