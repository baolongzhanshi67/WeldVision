#include "GalaxyCapture.h"

#include <cstddef>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

namespace
{
// 清理中的某一步失败时记录错误，让后续的清理步骤继续执行。
template <typename Action>
bool cleanup(const char* operation, Action action) noexcept
{
    try
    {
        action();
        return true;
    }
    catch (CGalaxyException& error)
    {
        std::cerr << operation << ": ";
        printGalaxyError(error);
    }
    catch (const std::exception& error)
    {
        std::cerr << operation << ": " << error.what() << '\n';
    }
    catch (...)
    {
        std::cerr << operation << ": unknown error\n";
    }
    return false;
}
}

GalaxySession::GalaxySession() : factory_(IGXFactory::GetInstance())
{
    factory_.Init();
    initialized_ = true;
}

GalaxySession::~GalaxySession()
{
    close();
}

GxIAPICPP::gxdeviceinfo_vector GalaxySession::listDevices()
{
    // SDK 通过引用填好 devices，调用者用它查看型号和序列号。
    GxIAPICPP::gxdeviceinfo_vector devices;
    factory_.UpdateAllDeviceList(discoveryTimeoutMs, devices);
    return devices;
}

IGXFactory& GalaxySession::factory()
{
    return factory_;
}

bool GalaxySession::close() noexcept
{
    if (!initialized_)
        return true;

    initialized_ = false;
    return cleanup("Uninit", [&] { factory_.Uninit(); });
}

CameraCapture::~CameraCapture()
{
    close();
}

bool CameraCapture::open(GalaxySession& sdk)
{
    const auto devices = sdk.listDevices();
    GxIAPICPP::gxstring serialNumber;
    int matchingDevices = 0;
    for (std::size_t index = 0; index < devices.size(); ++index)
    {
        if (std::string(devices[index].GetModelName().c_str()) == cameraModel)
        {
            serialNumber = devices[index].GetSN();
            ++matchingDevices;
        }
    }

    if (matchingDevices == 0)
        return false;
    if (matchingDevices != 1)
        throw std::runtime_error("More than one matching camera. Connect one target camera.");

    openBySerial(sdk, serialNumber.c_str());
    return true;
}

void CameraCapture::openBySerial(GalaxySession& sdk, const std::string& serialNumber)
{
    device_ = sdk.factory().OpenDeviceBySN(serialNumber.c_str(), GX_ACCESS_CONTROL);
    if (device_.IsNull())
        throw std::runtime_error("OpenDeviceBySN returned an empty device.");
    deviceOpen_ = true;
    features_ = device_->GetRemoteFeatureControl();
    if (features_.IsNull())
        throw std::runtime_error("The camera did not provide feature controls.");

    // 这些是本次练习需要的相机参数。值与现有 C# 采集工具一致。
    features_->GetEnumFeature("TriggerMode")->SetValue("Off");
    features_->GetEnumFeature("AcquisitionMode")->SetValue("Continuous");
    features_->GetEnumFeature("PixelFormat")->SetValue("Mono8");
}

void CameraCapture::setFrameRate(double fps)
{
    features_->GetEnumFeature("AcquisitionFrameRateMode")->SetValue("On");
    features_->GetFloatFeature("AcquisitionFrameRate")->SetValue(fps);
}

void CameraCapture::setExposureAndGain(double exposureUs, double gainDb)
{
    features_->GetEnumFeature("ExposureAuto")->SetValue("Off");
    features_->GetEnumFeature("GainAuto")->SetValue("Off");
    auto exposure = features_->GetFloatFeature("ExposureTime");
    auto gain = features_->GetFloatFeature("Gain");
    if (exposureUs < exposure->GetMin() || exposureUs > exposure->GetMax())
        throw std::runtime_error("Requested exposure is outside the camera's current range.");
    if (gainDb < gain->GetMin() || gainDb > gain->GetMax())
        throw std::runtime_error("Requested gain is outside the camera's current range.");
    exposure->SetValue(exposureUs);
    gain->SetValue(gainDb);
}

std::uint64_t CameraCapture::cameraTickHz()
{
    if (!features_->IsImplemented("TimestampTickFrequency") ||
        !features_->IsReadable("TimestampTickFrequency"))
    {
        return 0;
    }

    const auto value = features_->GetIntFeature("TimestampTickFrequency")->GetValue();
    return value > 0 ? static_cast<std::uint64_t>(value) : 0;
}

void CameraCapture::start()
{
    // 设备参数设好后，打开传图通道并先准备好电脑端的接收。
    if (device_->GetStreamCount() == 0)
        throw std::runtime_error("No image stream on this camera.");
    stream_ = device_->OpenStream(0);
    if (stream_.IsNull())
        throw std::runtime_error("OpenStream returned an empty stream.");
    streamOpen_ = true;

    stream_->StartGrab();
    streamStarted_ = true;
    features_->GetCommandFeature("AcquisitionStart")->Execute();
    acquisitionStarted_ = true;
}

CapturedFrame CameraCapture::grabFrame(std::uint32_t timeoutMs)
{
    // DQBuf 借出 SDK 的一块图像缓冲区，QBuf 把它归还给 SDK。
    auto image = stream_->DQBuf(timeoutMs);
    const auto hostReceived = HostClock::now();
    if (image.IsNull())
        throw std::runtime_error("No frame buffer returned within the acquisition timeout.");

    CapturedFrame frame;
    try
    {
        if (image->GetStatus() != GX_FRAME_STATUS_SUCCESS)
            throw std::runtime_error("Incomplete camera frame.");
        if (image->GetPixelFormat() != GX_PIXEL_FORMAT_MONO8)
            throw std::runtime_error("Expected a Mono8 camera frame.");

        const auto width = image->GetWidth();
        const auto height = image->GetHeight();
        if (width == 0 || height == 0 ||
            width > std::numeric_limits<int>::max() || height > std::numeric_limits<int>::max())
        {
            throw std::runtime_error("Invalid image dimensions.");
        }

        // Mono8 每个像素占 1 字节。这里要求收到紧密排列的灰度像素。
        const auto byteCount = width * height;
        const auto* buffer = static_cast<const std::uint8_t*>(image->GetBuffer());
        if (buffer == nullptr || image->GetPayloadSize() != byteCount ||
            byteCount > frame.pixels.max_size())
        {
            throw std::runtime_error("Expected a tightly packed Mono8 payload (width * height bytes).");
        }

        frame.width = static_cast<int>(width);
        frame.height = static_cast<int>(height);
        frame.frameId = image->GetFrameID();
        frame.cameraTicks = image->GetTimeStamp();
        frame.hostReceived = hostReceived;

        // 指针 buffer 是像素地址，assign 把这段像素复制到我们自己的 vector。
        frame.pixels.assign(buffer, buffer + static_cast<std::size_t>(byteCount));
    }
    catch (...)
    {
        cleanup("QBuf", [&] { stream_->QBuf(image); });
        throw;
    }
    stream_->QBuf(image);
    return frame;
}

bool CameraCapture::close() noexcept
{
    bool ok = true;
    if (acquisitionStarted_)
    {
        acquisitionStarted_ = false;
        ok = cleanup("AcquisitionStop", [&] {
            features_->GetCommandFeature("AcquisitionStop")->Execute();
        }) && ok;
    }
    if (streamStarted_)
    {
        streamStarted_ = false;
        ok = cleanup("StopGrab", [&] { stream_->StopGrab(); }) && ok;
    }
    if (streamOpen_)
    {
        streamOpen_ = false;
        ok = cleanup("Close stream", [&] { stream_->Close(); }) && ok;
    }
    if (deviceOpen_)
    {
        deviceOpen_ = false;
        ok = cleanup("Close device", [&] { device_->Close(); }) && ok;
    }
    return ok;
}

void printGalaxyError(CGalaxyException& error)
{
    const int code = error.GetErrorCode();
    if (code == GX_STATUS_TIMEOUT)
        std::cerr << "Acquisition timed out. ";
    std::cerr << "Galaxy SDK error " << code << ": " << error.what() << '\n';
}
