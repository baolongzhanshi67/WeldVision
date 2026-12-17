#pragma once

#include "weld_start.h"
#include <array>

namespace weld {

enum class RegionStatus { Found, Missing, Ambiguous, Unverified };

struct RegionProposal {
    RegionStatus status = RegionStatus::Missing;
    // Image order only. The application assigns start/tracking roles separately.
    std::array<FitOptions,2> boxes{};
    std::array<PixelPoint,2> joints{};
};

RegionProposal proposeLaserRegions(const cv::Mat &image, std::array<double,2> minimumPeaks = {24,24});

struct FrameSearch {
    TrackingSample primary;
    std::optional<TrackingSample> other;
    const char *regions = "fixed";
    double milliseconds = 0;
};

// One instance per run. Saved boxes define identities, never mutable global state.
class LaserTracker {
public:
    FrameSearch push(const cv::Mat &gray, const FitOptions &seed, const std::optional<FitOptions> &other,
                     bool adjacent, double seconds, bool findStart=false);
private:
    AdaptiveTracker primary, secondary;
    std::optional<std::array<FitOptions,2>> lastBoxes;
};

} // namespace weld
