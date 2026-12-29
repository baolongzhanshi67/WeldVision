#include "live_experiment.h"
#include "laser_regions.h"

#include "GalaxyCapture.h"
#include "replay_data.h"

#include <QDateTime>
#include <QDir>
#include <QFile>
#include <QJsonDocument>
#include <QJsonArray>
#include <QJsonObject>
#include <QLibrary>
#include <QSaveFile>
#include <QStringList>
#include <QUuid>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <stdexcept>

namespace {

void loadGalaxyRuntime()
{
    static QLibrary sdk;
    if (sdk.isLoaded())
        return;
    QStringList sdkRoots;
    for (const auto &variable : {"GALAXY_SDK_DEVELOPMENT", "GALAXY_GENICAM_ROOT"}) {
        const auto value = qEnvironmentVariable(variable);
        if (!value.isEmpty())
            sdkRoots << QDir::cleanPath(QDir::fromNativeSeparators(value) + "/..");
    }
    const QString programFiles = qEnvironmentVariable("ProgramFiles");
    if (!programFiles.isEmpty())
        sdkRoots << QDir(programFiles).filePath("Daheng Imaging/GalaxySDK");
    sdkRoots << "D:/GalaxySDK";
    sdkRoots.removeDuplicates();

    const auto match = std::find_if(sdkRoots.cbegin(), sdkRoots.cend(), [](const QString &root) {
        return QFile::exists(QDir(root).filePath("APIDll/Win64/GxIAPICPPEx.dll"));
    });
    if (match == sdkRoots.cend())
        throw std::runtime_error("未找到大恒 Galaxy Windows SDK。请安装 GigE Vision 组件后重新打开工作台。"
                                 "若使用自定义安装目录，请检查 GALAXY_SDK_DEVELOPMENT 环境变量。");

    const QString sdkRoot = *match;
    const QString native = sdkRoot + "/APIDll/Win64";
    const QString genicam = sdkRoot + "/GenICam/bin/Win64_x64";
    const QString library = native + "/GxIAPICPPEx.dll";
    const QByteArray oldPath = qgetenv("PATH");
    qputenv("PATH", QDir::toNativeSeparators(native + ";" + genicam).toLocal8Bit() + ';' + oldPath);
    sdk.setFileName(library);
    sdk.setLoadHints(QLibrary::PreventUnloadHint);
    if (!sdk.load()) {
        qputenv("PATH", oldPath);
        throw std::runtime_error(QString("大恒 SDK 加载失败：%1").arg(sdk.errorString()).toStdString());
    }
}

QString sdkError(CGalaxyException &error, const QString &operation)
{
    const auto code = error.GetErrorCode();
    QString message = QString("%1失败。大恒 SDK 错误 %2：%3")
        .arg(operation).arg(code).arg(QString::fromLocal8Bit(error.what()));
    if (code == GX_STATUS_INVALID_ACCESS)
        message += "。若 GalaxyView 正在连接这台相机，请先关闭该设备。";
    return message;
}

double secondsSince(HostClock::time_point first, HostClock::time_point now)
{
    return std::chrono::duration<double>(now - first).count();
}

QByteArray decimal(double value, int digits = 3)
{
    return QByteArray::number(value, 'f', digits);
}

void writeLine(QFile &file, const QByteArray &line)
{
    if (file.write(line) != line.size() || !file.flush())
        throw std::runtime_error("记录写入失败，请检查磁盘与输出目录。");
}

class ExperimentFiles
{
public:
    void open(const ExperimentSettings &settings, quint64 tickHz)
    {
        saveImages = settings.mode == ExperimentMode::Capture || settings.mode==ExperimentMode::Cloud || settings.saveTrackingImages;
        const bool saveAnalysis = settings.mode == ExperimentMode::Track || settings.mode == ExperimentMode::FindStart;
        if (!saveImages && !saveAnalysis)
            return;
        if (settings.outputRoot.trimmed().isEmpty())
            throw std::runtime_error("请选择输出目录。");
        const QString name = QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss_zzz_") +
                             QUuid::createUuid().toString(QUuid::Id128).left(8);
        folder = QDir(settings.outputRoot).absoluteFilePath(name);
        if (!QDir().mkpath(folder))
            throw std::runtime_error("无法创建本次实验输出目录。");
        if (saveImages) {
            images.setFileName(QDir(folder).filePath("frames.csv"));
            if (!images.open(QIODevice::WriteOnly))
                throw std::runtime_error("无法创建 frames.csv。");
            writeLine(images, "index,file,frame_id,camera_ticks,camera_tick_hz,camera_elapsed_ms,host_receive_ticks,host_tick_hz,host_elapsed_ms\n");
        }
        if (saveAnalysis) {
            analysis.setFileName(QDir(folder).filePath(settings.mode == ExperimentMode::Track ? "path_points.csv" : "start_points.csv"));
            if (!analysis.open(QIODevice::WriteOnly))
                throw std::runtime_error("无法创建逐帧识别记录。");
            tracking = settings.mode == ExperimentMode::Track;
            QByteArray header = "index,frame_id,elapsed_s,event,u_px,v_px,x_mm,y_mm,z_mm,coordinate_frame";
            if (tracking)
                header += ",track_stable,search,fit_ms,review";
            else
                header += ",entry_method";
            header += ",locked_direction,region_mode,left,top,right,bottom";
            writeLine(analysis, header + '\n');
        }
        QJsonObject details{
            {"mode", settings.mode == ExperimentMode::Track ? "track" : settings.mode == ExperimentMode::FindStart ? "find_start" : "capture"},
            {"camera_mount", "eye_in_hand"}, {"stripe_direction", "auto"},
            {"camera_serial", settings.serial}, {"target_fps", settings.fps},
            {"manual_exposure_and_gain", settings.manualExposure},
            {"requested_exposure_us", settings.manualExposure ? QJsonValue(settings.exposureUs) : QJsonValue()},
            {"requested_gain_db", settings.manualExposure ? QJsonValue(settings.gainDb) : QJsonValue()},
            {"frame_limit", settings.frameLimit}, {"roi_first_row", settings.fit.firstRow},
            {"roi_end_row", settings.fit.endRow}, {"lower_slope_sign", settings.fit.lowerSlopeSign},
            {"roi_first_column", settings.fit.firstColumn}, {"roi_end_column", settings.fit.endColumn},
            {"minimum_peak", settings.fit.minPeak}, {"camera_tick_hz", static_cast<qint64>(tickHz)},
            {"calibration_loaded", settings.calibration.has_value()},
            {"laser_plane_loaded", settings.calibration && settings.calibration->plane.has_value()},
            {"rough_x_mm", settings.rough.x}, {"rough_y_mm", settings.rough.y}, {"rough_z_mm", settings.rough.z},
            {"rough_end_x_mm", settings.roughEnd.x}, {"rough_end_y_mm", settings.roughEnd.y},
            {"rough_end_z_mm", settings.roughEnd.z}, {"rough_end_used_for_control", false},
            {"rough_start_used_for_control", false}
        };
        if(!settings.measurementCalibration.isEmpty()){
            details["measurement_calibration"]=settings.measurementCalibration;
            details["measurement_plane"]=settings.measurementPlane;
        }
        if(!settings.importedSeam.isEmpty()){
            details["rough_coordinate_frame"]="user";
            details["seam_id"]=settings.importedSeam["seam_id"];
            details["rough_seam"]=settings.importedSeam;
        }else if(tracking||settings.mode==ExperimentMode::FindStart)details["rough_coordinate_frame"]="base";
        if(settings.mode==ExperimentMode::Cloud){
            // Old readers must not silently project both lasers using one plane.
            const bool boxed=settings.fitImageSize.isValid();
            details["mode"]=boxed?"vertical_tracking_roi":"vertical_tracking_laser";
            if(boxed){
                details["roi_image_width"]=settings.fitImageSize.width();
                details["roi_image_height"]=settings.fitImageSize.height();
            }
        }
        if(settings.endMode>=corner::Wall)details["corner_mode"]=int(settings.endMode);
        if(settings.automaticEnd)details["automatic_end"]=settings.automaticEnd->json();
        if (settings.mode == ExperimentMode::FindStart) details["entry_selection"] = "auto";
        if (tracking || settings.mode==ExperimentMode::FindStart)
            details["region_policy"]="independent";
        if(settings.timeSource!=alignment::Source::CameraOnly){
            auto fields=calibrationOutputFields(*settings.calibration);
            QJsonObject output{
                {"calibration",fields},{"frame_clock",settings.timeSource==alignment::Source::CameraClock?"timestamp_latch":"host_arrival_estimate"},
                {"advance_ns",settings.advanceNs},{"pose_clock","ReadPOSE2_host_midpoint"},
                {"host_clock","steady_ns"},{"max_pose_interval_ns",alignment::maxSpan},
                {"max_matrix_rtt_ns",alignment::maxRoundTrip},{"max_age_ns",alignment::maxAge},
                {"motion_control",false},{"hardware_synced",false}};
            if(settings.pairedUser>=0){
                details["display_frame"]=settings.displayCamera?"camera":settings.outputUser<0?"base":"user";
                details["comparison_file"]="coordinates.csv";
                details["comparison_user"]=settings.pairedUser;
                auto other=output;
                if(settings.outputUser<0)other["user_index"]=settings.pairedUser;
                details[settings.outputUser<0?"user_output":"base_output"]=other;
            }
            if(settings.outputUser>=0)output["user_index"]=settings.outputUser;
            details[settings.outputUser<0?"base_output":"user_output"]=output;
        }
        QSaveFile setup(QDir(folder).filePath("experiment.json"));
        const auto bytes = QJsonDocument(details).toJson();
        if (!setup.open(QIODevice::WriteOnly) || setup.write(bytes) != bytes.size() || !setup.commit())
            throw std::runtime_error("无法写入本次实验参数。");
    }

    void writeImage(const CapturedFrame &frame, const ExperimentFrame &record, const QImage &image, quint64 tickHz)
    {
        if (!saveImages)
            return;
        const auto name = QString("frame_%1.bmp").arg(record.index, 6, 10, QChar('0'));
        QSaveFile bmp(QDir(folder).filePath(name));
        if (!bmp.open(QIODevice::WriteOnly) || !image.save(&bmp, "BMP") || !bmp.commit())
            throw std::runtime_error(QString("第 %1 张原图写入失败。").arg(record.index).toStdString());

        if (!firstFrameTick)
            firstFrameTick = frame.cameraTicks;
        const QByteArray cameraMs = tickHz > 0 && frame.cameraTicks >= *firstFrameTick
            ? decimal((frame.cameraTicks - *firstFrameTick) * 1000.0 / tickHz) : QByteArray();
        const auto hostNs = std::chrono::duration_cast<std::chrono::nanoseconds>(frame.hostReceived.time_since_epoch()).count();
        writeLine(images, QByteArray::number(record.index) + ',' + name.toUtf8() + ',' +
                  QByteArray::number(frame.frameId) + ',' + QByteArray::number(frame.cameraTicks) + ',' +
                  QByteArray::number(tickHz) + ',' + cameraMs + ',' + QByteArray::number(hostNs) +
                  ",1000000000," + decimal(record.elapsedSeconds * 1000) + '\n');
    }

    void writeAnalysis(const ExperimentFrame &frame)
    {
        if (!analysis.isOpen())
            return;
        QByteArray line = QByteArray::number(frame.index) + ',' + QByteArray::number(frame.deviceId) + ',' +
                          decimal(frame.elapsedSeconds, 6) + ',' + frame.status.toUtf8() + ',';
        line += frame.pixel ? decimal(frame.pixel->u) + ',' + decimal(frame.pixel->v) : QByteArray(",");
        line += ',';
        line += frame.position ? decimal(frame.position->x) + ',' + decimal(frame.position->y) + ',' +
                                 decimal(frame.position->z) : QByteArray(",,");
        line += ',' + frame.coordinateFrame.toUtf8();
        if (tracking)
            line += (frame.stable ? QByteArray(",1,") : QByteArray(",0,")) + frame.search.toUtf8() + ',' + decimal(frame.fitMs, 4);
        if (tracking) line += ',' + frame.review.toUtf8();
        if (!tracking) {
            line += ',';
            line += weld::entryModeName(frame.entryMode);
        }
        line += ',' + QByteArray::number(frame.fit.lockedDirection);
        const auto bounds=[](const weld::FitOptions &box) {
            return QByteArray::number(box.firstColumn)+','+QByteArray::number(box.firstRow)+','+
                   QByteArray::number(box.endColumn)+','+QByteArray::number(box.endRow);
        };
        line+=','+frame.regionMode.toUtf8()+','+bounds(frame.searched);
        writeLine(analysis, line + '\n');
    }

    QString folder;

private:
    QFile images, analysis;
    std::optional<quint64> firstFrameTick;
    bool saveImages = false, tracking = false;
};

void applyFit(const ExperimentSettings &settings, const CapturedFrame &frame, ExperimentFrame &record,
              weld::LaserTracker &tracker, bool adjacent)
{
    const cv::Mat gray(frame.height, frame.width, CV_8UC1, const_cast<std::uint8_t *>(frame.pixels.data()));
    const bool findStart=settings.mode==ExperimentMode::FindStart;
    auto result=tracker.push(gray,settings.fit,adjacent,record.elapsedSeconds,findStart);
    if(settings.endMode>=corner::Wall){
        auto roi=result.primary.searched;
        if(roi.endColumn<=roi.firstColumn)roi=settings.fit;
        // The fast joint search can crop the upper branch on the end plate.
        // Keep its lateral stripe selection and restore the configured height.
        if(roi.firstRow>=settings.fit.firstRow&&roi.endRow<=settings.fit.endRow){
            roi.firstRow=settings.fit.firstRow;roi.endRow=settings.fit.endRow;
        }
        record.contour=corner::ridges(gray,roi);
    }
    record.fit=std::move(result.primary.fit);
    record.searched=result.primary.searched;
    record.regionMode=result.regions;
    record.fitMs=result.milliseconds;
    record.search=result.primary.scope;
    if(!findStart){
        record.stable=result.primary.stable;
        record.review=result.primary.event;
    }
    const auto &fit = record.fit;
    record.pixel = fit.point;
    record.status = fit.point ? "joint" : QString::fromLatin1(fit.reason);
    if (!fit.point || !settings.calibration || !settings.calibration->plane)
        return;
    record.position = projectLaserPixel(*settings.calibration, *fit.point);
    if (!record.position) {
        record.status = "invalid_laser_intersection";
        return;
    }
    record.coordinateFrame = "camera";
}

bool isAdjacent(quint64 previous, quint64 current)
{
    return (current > previous && current - previous == 1) || (previous == 65535 && current == 1);
}

}  // namespace

std::vector<CameraDevice> discoverCameras()
{
    loadGalaxyRuntime();
    try {
        GalaxySession session;
        std::vector<CameraDevice> cameras;
        for (const auto &device : session.listDevices())
            cameras.push_back({QString::fromLocal8Bit(device.GetModelName().c_str()),
                               QString::fromLocal8Bit(device.GetSN().c_str())});
        return cameras;
    } catch (CGalaxyException &error) {
        throw std::runtime_error(sdkError(error, "枚举相机").toStdString());
    }
}

ExperimentSummary runLiveExperiment(const ExperimentSettings &settings, const std::atomic_bool &stop,
                                     const std::atomic_bool &markEnd,
                                     const std::function<void(const ExperimentFrame &)> &publish)
{
    ExperimentFiles files;
    int frameCount = 0;
    int validCount = 0, stableCount = 0;
    weld::LaserTracker tracker;
    int coordinateCount = 0;
    int discontinuities = 0;
    double firstArrival = 0;
    double lastArrival = 0;
    const bool analyze = settings.mode == ExperimentMode::Track || settings.mode == ExperimentMode::FindStart;
    const bool findStart = settings.mode == ExperimentMode::FindStart;
    constexpr double deadline = 5;
    QString operation = "初始化 SDK";
    weld::AutoEntryDetector detector;
    try {
        if (settings.serial.isEmpty())
            throw std::runtime_error("请先刷新相机并选择设备序列号。");
        const bool cloud=settings.mode==ExperimentMode::Cloud;
        if(cloud&&settings.timeSource!=alignment::Source::CameraClock)
            throw std::runtime_error("立焊点云需要相机时钟匹配。");
        if ((analyze||cloud) && settings.calibration && settings.calibration->serial != settings.serial)
            throw std::runtime_error("标定文件的相机序列号与所选设备不一致。");
        if(settings.timeSource!=alignment::Source::CameraOnly&&
           ((!analyze&&!cloud)||!settings.calibration||!settings.calibration->eye||!settings.calibration->plane))
            throw std::runtime_error("输出机器人坐标需要本侧光平面和手眼标定。");
        loadGalaxyRuntime();
        GalaxySession session;
        // Refresh the SDK device list in the session that will open the camera.
        operation = "重新枚举相机";
        const auto devices = session.listDevices();
        const auto selected = std::find_if(devices.begin(), devices.end(), [&](const auto &device) {
            return QString::fromLocal8Bit(device.GetSN().c_str()) == settings.serial;
        });
        if (selected == devices.end())
            return {QString("采集前未找到序列号 %1 的相机，请刷新相机并重新选择。").arg(settings.serial), {}, ExperimentSummary::Failure};
        if (stop)
            return {"已停止。", {}};
        operation = "打开所选相机";
        CameraCapture camera;
        camera.openBySerial(session, (*selected).GetSN().c_str());
        operation = "设置采集参数";
        if (settings.manualExposure)
            camera.setExposureAndGain(settings.exposureUs, settings.gainDb);
        camera.setFrameRate(settings.fps);
        const quint64 tickHz = camera.cameraTickHz();
        alignment::Clock frameClock;
        const auto latch=[&](int attempts){
            alignment::Anchor best{};
            for(int i=0;i<attempts;++i){
                std::uint64_t tick=0;
                auto begin=alignment::nanos();
                if(!camera.timestampLatch(tick))break;
                auto end=alignment::nanos();
                if(!best.tick||end-begin<best.end-best.begin)best={tick,begin,end};
            }
            return frameClock.sample(best,tickHz);
        };
        if(settings.timeSource==alignment::Source::CameraClock&&(!tickHz||!latch(3)))
            throw std::runtime_error("相机时钟无法锁存，未启用机器人坐标输出。检查设备支持与网络，台架可手动选收帧估算。");
        if (!findStart) {
            operation = "创建实验记录";
            files.open(settings, tickHz);
        }
        operation = "启动图像采集";
        camera.start();
        const auto started = HostClock::now();
        auto nextClockCheck=started+std::chrono::seconds(5);
        operation = "读取相机图像";
        if (findStart) {
            operation = "创建实验记录";
            files.open(settings, tickHz);
        }
        std::deque<std::pair<int, ExperimentFrame>> recent;
        int sequence = 0;
        quint64 previousId = 0;
        double lastPreview = -1;
        while (!stop && (settings.frameLimit == 0 || frameCount < settings.frameLimit)) {
            std::uint32_t timeout = frameTimeoutMs;
            if (findStart) {
                const double remaining = deadline - secondsSince(started, HostClock::now());
                if (remaining <= 0)
                    break;
                timeout = std::min(timeout, static_cast<std::uint32_t>(std::max(1.0, 1000 * remaining)));
            }
            operation = "读取相机图像";
            CapturedFrame frame;
            try {
                frame = camera.grabFrame(timeout);
            } catch (CGalaxyException &error) {
                if (error.GetErrorCode() == GX_STATUS_TIMEOUT) {
                    if (stop)
                        break;
                    if (findStart)
                        continue;
                }
                throw;
            }
            const double elapsed = secondsSince(started, frame.hostReceived);
            ExperimentFrame record;
            record.index = ++frameCount;
            record.deviceId = frame.frameId;
            record.elapsedSeconds = elapsed;
            if(settings.timeSource!=alignment::Source::CameraOnly){
                record.resultFolder=files.folder;
                record.time=frameClock.frame(frame.cameraTicks,tickHz,alignment::nanos(frame.hostReceived),
                                              settings.timeSource,settings.advanceNs);
                if(findStart)record.deadlineNs=alignment::nanos(started)+5000*alignment::ms;
                if(settings.timeSource==alignment::Source::CameraClock&&frame.hostReceived>=nextClockCheck){
                    latch(1);
                    nextClockCheck=frame.hostReceived+std::chrono::seconds(5);
                }
            }
            if (frameCount == 1)
                firstArrival = elapsed;
            const bool adjacent = frameCount == 1 || isAdjacent(previousId, frame.frameId);
            discontinuities += !adjacent;
            previousId = frame.frameId;
            lastArrival = elapsed;
            record.status = "frame";
            const QImage raw(frame.pixels.data(), frame.width, frame.height, frame.width, QImage::Format_Grayscale8);
            if(cloud&&(frame.width!=settings.calibration->width||frame.height!=settings.calibration->height))
                throw std::runtime_error("图像尺寸与标定不一致，立缝采集停止。");
            if (analyze) {
                operation = "识别与坐标换算";
                if (settings.calibration && (frame.width != settings.calibration->width || frame.height != settings.calibration->height))
                    throw std::runtime_error("实时图像尺寸与标定文件不一致，请核对相机图像设置。");
                if (QSize(frame.width, frame.height) != settings.fitImageSize)
                    throw std::runtime_error("当前图像尺寸与框选时不同，请用当前分辨率重新预览并框选。");
                applyFit(settings, frame, record, tracker, adjacent);
                if (!findStart) {
                    stableCount += record.stable;
                    if (record.pixel && !record.stable) {
                        if (record.status=="joint") record.status="track_pending";
                    } else if (record.stable && record.status=="joint") record.status="track_stable";
                }
                validCount += record.pixel.has_value();
                coordinateCount += record.position.has_value();
            }

            std::optional<weld::EntryResult> found;
            bool finished = false;
            if (findStart) {
                sequence += adjacent ? 1 : 2;
                const weld::Observation sample{sequence, elapsed, record.pixel, secondsSince(frame.hostReceived, HostClock::now())};
                finished = detector.push(sample, record.status == "no_supported_two_branch_joint");
                const auto result = detector.result();
                record.entryMode = result.mode;
                if (result.candidate) found = result;
                auto candidateFrame = record;
                candidateFrame.image = raw.copy();
                recent.emplace_back(sequence, std::move(candidateFrame));
                if (recent.size() > weld::AutoEntryDetector::confirmationFrames)
                    recent.pop_front();
            }
            const bool manualEnd = settings.mode == ExperimentMode::Track && markEnd && record.stable;
            if (manualEnd)
                record.status = "manual_end";
            if (elapsed - lastPreview >= 0.12 || found || manualEnd) {
                record.image = findStart ? recent.back().second.image : raw.copy();
                lastPreview = elapsed;
            }
            operation = "保存实验数据";
            files.writeImage(frame, record, raw, tickHz);
            files.writeAnalysis(record);
            publish(record);
            if (manualEnd)
                return {QString("试验终点已人工记录。相机帧号 %1，毫米坐标 %2 个。")
                        .arg(record.deviceId).arg(coordinateCount), files.folder};

            if (finished && !found)
                break;
            if (found) {
                operation = "核验并保存起点";
                auto item = std::find_if(recent.begin(), recent.end(), [&](const auto &sample) {
                    return sample.first == found->candidate->sequence;
                });
                if (item == recent.end())
                    throw std::runtime_error("无法关联起点候选与原始帧号。");
                auto &candidate = item->second;
                candidate.entryMode = found->mode;
                candidate.status = found->mode == weld::EntryMode::Appearance ? "appearance_candidate" : "start_confirmed";
                files.writeAnalysis(candidate);
                publish(candidate);
                return {QString("自动识别 · %1。第 %2 帧候选，第 %3 帧判稳，采集到判定 %4 s。请回放核实。")
                        .arg(entryModeLabel(found->mode)).arg(candidate.index).arg(frameCount)
                        .arg(found->modeledResultSeconds, 0, 'f', 3), files.folder};
            }
        }
    } catch (CGalaxyException &error) {
        return {sdkError(error, operation), files.folder, ExperimentSummary::Failure};
    } catch (const std::exception &error) {
        return {operation + " · " + QString::fromUtf8(error.what()), files.folder, ExperimentSummary::Failure};
    }

    if (findStart) {
        const auto result = detector.result();
        return {stop ? "已停止找起点。" : QString("未确认起点 · %1。%2")
                    .arg(entryModeLabel(result.mode),entryMessage(result)), files.folder, ExperimentSummary::Notice};
    }
    if (analyze)
        return {QString("跟踪结束。%1 帧，单帧检出 %2，稳定跟踪 %4，毫米坐标 %3 个。")
                    .arg(frameCount).arg(validCount).arg(coordinateCount).arg(stableCount), files.folder};
    QString summary = QString(settings.mode != ExperimentMode::Preview ? "采集结束，保存 %1 张灰度原图。" : "预览结束，收到 %1 帧。")
        .arg(frameCount);
    if (frameCount > 1 && lastArrival > firstArrival) {
        summary += QString(" 实测 %1 帧/秒，帧号不连续 %2 次。")
            .arg((frameCount - 1) / (lastArrival - firstArrival), 0, 'f', 2).arg(discontinuities);
    }
    return {summary, files.folder, discontinuities ? ExperimentSummary::Notice : ExperimentSummary::Success};
}
