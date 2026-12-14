#include "scan_workflow.h"

#include "replay_data.h"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace {

// This geometry drives the demonstration only. Installation calibration replaces it at integration.
constexpr double referenceX = 100;
constexpr double speedMmPerSecond = 5;
constexpr double searchHalfLength = 10;
constexpr double crossSectionTolerance = 5;
constexpr double startDeadlineSeconds = 5;
constexpr double millimetersPerPixel = 0.04;
constexpr int referenceFrame = 38;
constexpr int simulatedEndFrame = 260;
constexpr weld::PixelPoint startReferencePixel{294.491, 1118.848};
constexpr weld::PixelPoint trackingReferencePixel{278.669, 1121.605};
constexpr weld::FitOptions trackingFit{950, 1450, -1};

ScanPosition positionAt(const RecordedFrame &frame, double referenceTime, weld::PixelPoint point,
                        weld::PixelPoint origin)
{
    return {referenceX + (frame.elapsedSeconds - referenceTime) * speedMmPerSecond,
            (point.u - origin.u) * millimetersPerPixel,
            (point.v - origin.v) * millimetersPerPixel};
}

}  // namespace

void runSimulatedScan(const QString &recording, const ScanPosition &roughStart,
                      const std::function<void(const ScanEvent &)> &publish)
{
    const auto frames = loadRecordedFrames(recording);
    const auto reference = std::find_if(frames.begin(), frames.end(), [](const RecordedFrame &frame) {
        return frame.number == referenceFrame;
    });
    if (reference == frames.end() || frames.back().number < simulatedEndFrame) {
        publish({ScanEventType::Failed, "仿真需要完整的双侧示例录像。"});
        return;
    }

    const double referenceTime = reference->elapsedSeconds;
    const double left = roughStart.x - searchHalfLength;
    const double right = roughStart.x + searchHalfLength;
    const double start = referenceTime + (left - referenceX) / speedMmPerSecond;
    const double stop = referenceTime + (right - referenceX) / speedMmPerSecond;
    const double deadline = start + startDeadlineSeconds;
    auto cursor = std::lower_bound(frames.begin(), frames.end(), start - 1e-9,
                                   [](const RecordedFrame &f, double time) { return f.elapsedSeconds < time; });
    publish({ScanEventType::Searching, QString("起点侧精扫，仿真 X %1 至 %2 mm，确认上限 5 s。").arg(left, 0, 'f', 1)
              .arg(right, 0, 'f', 1)});

    weld::EntryDetector detector(start, deadline);
    for (; cursor != frames.end() && cursor->elapsedSeconds <= std::min(stop, deadline) + 1e-9; ++cursor) {
        const auto began = std::chrono::steady_clock::now();
        const auto fit = fitRecordedFrame(*cursor, {});
        const double processing = std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
        if (detector.push({cursor->ordinal, cursor->elapsedSeconds, fit.point, processing}))
            break;
    }
    const auto entry = detector.result();
    if (!entry.candidate) {
        const double elapsed = cursor == frames.end() ? frames.back().elapsedSeconds - start : cursor->elapsedSeconds - start;
        publish({ScanEventType::Failed,
                 entry.status == weld::EntryStatus::ProcessingCrossesDeadline
                     ? "起点确认超过 5 秒，仿真结束。" : "粗起点附近未确认起点，仿真结束。",
                 0, std::clamp(elapsed, 0.0, startDeadlineSeconds)});
        return;
    }
    const auto candidate = std::lower_bound(frames.begin(), cursor + 1, entry.candidate->sequence,
                                            [](const RecordedFrame &f, int key) { return f.ordinal < key; });
    const auto startPixel = *entry.candidate->point;
    const auto startPosition = positionAt(*candidate, referenceTime, startPixel, startReferencePixel);
    if (std::abs(startPosition.y - roughStart.y) > crossSectionTolerance ||
        std::abs(startPosition.z - roughStart.z) > crossSectionTolerance) {
        publish({ScanEventType::Failed, "起点候选超出粗起点的仿真横向或高度范围（±5 mm）。", candidate->number,
                 entry.modeledResultSeconds, startPixel, startPosition, candidate->imagePath});
        return;
    }
    publish({ScanEventType::StartFound, QString("第 %1 帧找到起点，第 %2 帧确认，跟踪侧开始输出路径点。")
                  .arg(candidate->number).arg(cursor->number), candidate->number, entry.modeledResultSeconds,
                  startPixel, startPosition, candidate->imagePath});

    std::optional<weld::PixelPoint> previous;
    int lastFrame = 0;
    for (++cursor; cursor != frames.end() && cursor->number <= simulatedEndFrame; ++cursor) {
        const auto fit = fitRecordedFrame(*cursor, trackingFit, true);
        const int gap = cursor->number - lastFrame;
        const bool plausible = fit.point && (!previous ||
            (std::abs(fit.point->u - previous->u) <= std::max(16.0, 6.0 * gap) &&
             std::abs(fit.point->v - previous->v) <= std::max(12.0, 4.0 * gap)));
        const double elapsed = cursor->elapsedSeconds - start;
        if (!plausible) {
            publish({ScanEventType::TrackingGap, "跟踪侧本帧暂失", cursor->number, elapsed,
                     {}, {}, cursor->trackingImagePath});
            continue;
        }
        const auto pixel = *fit.point;
        previous = pixel;
        lastFrame = cursor->number;
        const auto position = positionAt(*cursor, referenceTime, pixel, trackingReferencePixel);
        publish({ScanEventType::PathPoint, {}, cursor->number, elapsed, pixel, position, cursor->trackingImagePath});
        if (cursor->number == simulatedEndFrame) {
            publish({ScanEventType::EndFound, "模拟终点通知已生成（示例设定第 260 帧）。",
                     cursor->number, elapsed, pixel, position, cursor->trackingImagePath});
            return;
        }
    }
    publish({ScanEventType::Failed, "未在设定的仿真终点取得有效折点，仿真结束。"});
}
