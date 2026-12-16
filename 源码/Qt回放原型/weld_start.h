#pragma once

#include <opencv2/core/mat.hpp>

#include <deque>
#include <vector>
#include <optional>

namespace weld {

struct PixelPoint
{
    double u;
    double v;
};

struct FitOptions
{
    int firstRow = 950;
    int endRow = 1450;
    int lowerSlopeSign = 1;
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
    std::optional<PixelPoint> rejected;
    std::vector<PixelPoint> samples;
};

JointFit detectJoint(const cv::Mat &gray, const FitOptions &options = {});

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

enum class EntryStatus {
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
};

class EntryDetector
{
public:
    EntryDetector(double windowStartSeconds, double windowEndSeconds);

    // Supply observations in acquisition order. True means the window has ended or a candidate is confirmed.
    bool push(const Observation &frame);
    EntryResult result() const;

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

// Bench trial only. A single leading run without a joint may arm this detector.
// Never re-arm on loss and recovery inside an already visible seam.
class AppearanceDetector
{
public:
    bool push(const Observation &frame, bool backgroundStripe);
    EntryResult result() const { return outcome; }
private:
    EntryResult outcome;
    int previous = 0, background = 0, visible = 0;
    double lastTime = 0, ready = 0;
    bool ended = false;
    std::deque<Observation> points;
};

}  // namespace weld
