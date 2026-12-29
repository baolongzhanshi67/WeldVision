#pragma once
#include "weld_start.h"

namespace weld {

struct LaserCandidate {
    FitOptions box;
    PixelPoint joint;
};

// Setup only. Each candidate stands on its own, with no required count or order.
std::vector<LaserCandidate> laserCandidates(const cv::Mat &gray,double minimumPeak=24,bool findStart=false);

struct FrameSearch {
    TrackingSample primary;
    const char *regions = "fixed";
    double milliseconds = 0;
};

// A fresh instance per task. No other laser's settings or history enter here.
class LaserTracker {
public:
    FrameSearch push(const cv::Mat &gray,const FitOptions &seed,bool adjacent,double seconds,bool findStart=false);
private:
    AdaptiveTracker primary;
    std::optional<FitOptions> window;
    std::optional<PixelPoint> lastJoint;
    std::optional<double> stripeX;
    int direction=0;
    double lastSlope=0;
    double lastJointTime=0;
};

} // namespace weld
