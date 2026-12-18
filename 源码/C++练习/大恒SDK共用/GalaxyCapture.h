#pragma once

#include <GalaxyIncludes.h>

#include <chrono>
#include <cstdint>
#include <string>
#include <vector>

inline constexpr char cameraModel[] = "MER2-503-23GM-P";
inline constexpr std::uint32_t discoveryTimeoutMs = 1000;
inline constexpr std::uint32_t frameTimeoutMs = 1500;

using HostClock = std::chrono::steady_clock;

struct CapturedFrame
{
    int width = 0;
    int height = 0;
    std::uint64_t frameId = 0;
    std::uint64_t cameraTicks = 0;
    HostClock::time_point hostReceived;
    std::vector<std::uint8_t> pixels;
};

class GalaxySession
{
public:
    GalaxySession();
    ~GalaxySession();
    GalaxySession(const GalaxySession&) = delete;
    GalaxySession& operator=(const GalaxySession&) = delete;

    GxIAPICPP::gxdeviceinfo_vector listDevices();
    IGXFactory& factory();
    bool close() noexcept;

private:
    IGXFactory& factory_;
    bool initialized_ = false;
};

class CameraCapture
{
public:
    CameraCapture() = default;
    ~CameraCapture();
    CameraCapture(const CameraCapture&) = delete;
    CameraCapture& operator=(const CameraCapture&) = delete;

    bool open(GalaxySession& sdk);
    void openBySerial(GalaxySession& sdk, const std::string& serialNumber);
    void setFrameRate(double fps);
    void setExposureAndGain(double exposureUs, double gainDb);
    std::uint64_t cameraTickHz();
#ifdef WELD_CAPTURE_TIMING
    // Only the timing-enabled workbench requests a snapshot. Never reset device time.
    bool timestampLatch(std::uint64_t &value)
    {
        try {
            if(!features_->IsImplemented("TimestampLatch") ||
               !features_->IsImplemented("TimestampLatchValue"))return false;
            features_->GetCommandFeature("TimestampLatch")->Execute();
            const auto ticks=features_->GetIntFeature("TimestampLatchValue")->GetValue();
            if(ticks<=0)return false;
            value=static_cast<std::uint64_t>(ticks);
            return true;
        } catch(CGalaxyException &) {return false;}
    }
#endif
    void start();
    CapturedFrame grabFrame(std::uint32_t timeoutMs = frameTimeoutMs);
    bool close() noexcept;

private:
    CGXDevicePointer device_;
    CGXFeatureControlPointer features_;
    CGXStreamPointer stream_;
    bool streamStarted_ = false;
    bool acquisitionStarted_ = false;
    bool deviceOpen_ = false;
    bool streamOpen_ = false;
};

void printGalaxyError(CGalaxyException& error);
