#pragma once

#include <opencv2/core/mat.hpp>

#include <deque>
#include <vector>
#include <optional>

namespace weld {

// Inside this band a nearly vertical lower arm has no reliable left/right sign.
inline constexpr double verticalSlopeTolerance = .045;

struct PixelPoint
{
    double u;
    double v;
};

struct FitOptions
{
    int firstRow = 950;
    int endRow = 1450;
    int lowerSlopeSign = 0; // 0 searches both sides. +/-1 restricts the fit after a stable lock.
    double minPeak = 24;
    int firstColumn = 0;
    int endColumn = 0; // Zero uses the right edge of the image.
};

struct JointFit
{
    std::optional<PixelPoint> point;
    const char *reason = "insufficient_stripe_rows";
    int stripeRows = 0;
    int structuralCandidates = 0;
    int upperSupport = 0;
    int lowerSupport = 0;
    double angleDeg = 0;
    double maxFitRmse = 0;
    double upperSlope = 0, lowerSlope = 0;
    int nearSupport = -1;
    int lockedDirection = 0;
    std::optional<PixelPoint> rejected;
    std::vector<PixelPoint> samples;
};

JointFit detectJoint(const cv::Mat &gray, const FitOptions &options = {},bool startScan=false);
// Start scan only. Read extra rows for fitting, but seed only inside the box.
JointFit crossAxisStart(const cv::Mat &gray,const FitOptions &box);

struct Observation
{
    int sequence;
    double arrivalSeconds;
    std::optional<PixelPoint> point;
    double processingSeconds = 0;
};

class TrackGate {
public:
    bool push(std::optional<PixelPoint> point, bool adjacent, double time);
private:
    int run = 0;
    double previousTime = 0;
    PixelPoint previous{};
};

// A visual loss event is a prompt for verification, never a robot stop command.
class TrackContinuity {
public:
    const char *push(bool visible, bool stable, bool adjacent, double seconds);
private:
    bool armed = false, interrupted = false;
    int missing = 0;
    double previous = 0;
};

struct TrackingSample {
    const char *event = "";
    JointFit fit;
    FitOptions searched;
    bool stable = false;
    const char *scope = "full";
    double milliseconds = 0;
};

class AdaptiveTracker {
public:
    TrackingSample push(const cv::Mat &image, const FitOptions &roi, bool adjacent, double seconds,
                        bool allowLocal = true, std::optional<PixelPoint> startHint = {});
    TrackingSample missing(const FitOptions &box, bool adjacent, double seconds);
private:
    int lockedDirection = 0, previousDirection = 0, lockedUpper = 0;
    TrackGate gate;
    TrackContinuity continuity;
    std::optional<PixelPoint> anchor;
    double lastTime = 0;
};

enum class EntryMode { Pending, Appearance, Shift };
const char *entryModeName(EntryMode mode);

enum class EntryStatus {
    Discontinuous,
    Confirmed,
    ProcessingCrossesDeadline,
    InsufficientInitialBaseline,
    TransitionNotConfirmed,
    NoObservedTransition
};

const char *statusName(EntryStatus status);

struct EntryResult
{
    EntryStatus status = EntryStatus::InsufficientInitialBaseline;
    std::optional<Observation> candidate;
    int confirmationSequence = 0;
    double baselineV = 0;
    double recordedConfirmationSeconds = 0;
    double modeledResultSeconds = 0;
    EntryMode mode = EntryMode::Pending;
};

class EntryDetector
{
public:
    EntryDetector(double windowStartSeconds, double windowEndSeconds);

    // Supply observations in acquisition order. True means the window has ended or a candidate is confirmed.
    bool push(const Observation &frame);
    EntryResult result() const;
    bool hasBaseline() const { return hadBaseline; }

private:
    double windowStart;
    double windowEnd;
    double readyTime;
    bool ended = false;
    bool processingCrossedDeadline = false;
    bool hadBaseline = false;
    bool sawShift = false;
    std::deque<Observation> baseline;
    std::deque<Observation> proposal;
    EntryResult confirmed;
};

// Input times are relative to acquisition start. Select one source of evidence
// per scan, so loss and reappearance do not re-arm an entry in the seam.
class AutoEntryDetector
{
public:
    static constexpr int confirmationFrames=4;
    bool push(const Observation &frame, bool backgroundStripe);
    EntryResult result() const { return outcome; }
private:
    EntryDetector shift{0,5};
    EntryResult outcome;
    int previous = 0, background = 0, visible = 0, missing = 0;
    double lastTime = 0, ready = 0;
    bool ended = false, sawPoint = false;
    std::deque<Observation> points;
    std::deque<Observation> shiftHistory;
    bool smallShift(const Observation &frame);
};

}  // namespace weld
