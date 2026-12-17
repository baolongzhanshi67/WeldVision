#include "replay_data.h"
#include "laser_regions.h"

#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QMap>
#include <QStringList>
#include <QTextStream>
#include <opencv2/imgcodecs.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace {

// The camera manifests have one physical line per frame. Paths may be quoted.
QStringList csvFields(const QString &line)
{
    QStringList fields;
    QString field;
    bool quoted = false;
    for (qsizetype i = 0; i < line.size(); ++i) {
        const QChar ch = line[i];
        if (ch == '"') {
            if (quoted && i + 1 < line.size() && line[i + 1] == '"') {
                field += '"';
                ++i;
            } else {
                quoted = !quoted;
            }
        } else if (ch == ',' && !quoted) {
            fields.append(field);
            field.clear();
        } else {
            field += ch;
        }
    }
    if (quoted)
        throw std::runtime_error("CSV 中有未闭合的引号。");
    fields.append(field);
    return fields;
}

}  // namespace

QString sampleRecordingFolder()
{
    const QDir app(QCoreApplication::applicationDirPath());
    const QString packagedSample = app.absoluteFilePath("../样例/旧扫描示例");
    if (QDir(packagedSample).exists("frames.csv"))
        return QDir::cleanPath(packagedSample);
    return QDir::cleanPath(app.absoluteFilePath("../../../../扫描_20261202_172909_357524"));
}

QString defaultExperimentFolder()
{
    const QDir app(QCoreApplication::applicationDirPath());
    const QString output = app.absoluteFilePath("../输出");
    if (QDir(output).exists())
        return QDir::cleanPath(output + "/现场实验");
    return QDir::cleanPath(app.absoluteFilePath("../../../输出/现场实验"));
}

QString recordedAnalysisPath(const QString &folder)
{
    const QDir dir(folder);
    for (const auto &name : {QStringLiteral("path_points.csv"), QStringLiteral("start_points.csv")}) {
        if (dir.exists(name))
            return dir.absoluteFilePath(name);
    }
    return {};
}

QJsonArray loadRecordedAnalysis(const QString &fileName)
{
    QFile file(fileName);
    if (!file.open(QIODevice::ReadOnly | QIODevice::Text))
        throw std::runtime_error("无法打开逐帧识别结果。");

    QTextStream stream(&file);
    const auto header = csvFields(stream.readLine());
    const int indexCol = header.indexOf("index");
    const int idCol = header.indexOf("frame_id");
    const int timeCol = header.indexOf("elapsed_s");
    const int eventCol = header.indexOf("event");
    const int stableCol = header.indexOf("track_stable");
    const int auxCol = header.indexOf("aux_u");
    const int uCol = header.indexOf("u_px");
    const int vCol = header.indexOf("v_px");
    if (std::min({indexCol, idCol, timeCol, eventCol, uCol, vCol}) < 0)
        throw std::runtime_error("逐帧识别 CSV 缺少帧号、时间、状态或折点坐标。");

    QMap<int, QJsonObject> frames;
    for (int lineNumber = 2; !stream.atEnd(); ++lineNumber) {
        const auto line = stream.readLine();
        if (line.trimmed().isEmpty())
            continue;
        const auto fields = csvFields(line);
        bool indexOk, idOk, timeOk;
        const int number = fields.value(indexCol).toInt(&indexOk);
        const qint64 deviceId = fields.value(idCol).toLongLong(&idOk);
        const double seconds = fields.value(timeCol).toDouble(&timeOk);
        const auto event = fields.value(eventCol);
        if (!indexOk || number < 1 || !idOk || deviceId < 0 || !timeOk || !std::isfinite(seconds) ||
            seconds < 0 || event.isEmpty() || fields.size() < header.size())
            throw std::runtime_error(QString("逐帧识别 CSV 第 %1 行的数据不完整。").arg(lineNumber).toStdString());

        QJsonObject frame{{"pair", number}, {"device_id", deviceId}, {"arrival_s", seconds}, {"reason", event}};
        const auto uField = fields.value(uCol);
        const auto vField = fields.value(vCol);
        if (!uField.isEmpty() || !vField.isEmpty()) {
            bool uOk, vOk;
            const double u = uField.toDouble(&uOk);
            const double v = vField.toDouble(&vOk);
            if (!uOk || !vOk || !std::isfinite(u) || !std::isfinite(v))
                throw std::runtime_error(QString("逐帧识别 CSV 第 %1 行的折点坐标有误。").arg(lineNumber).toStdString());
            frame["u"] = u;
            frame["v"] = v;
        }
        if (stableCol >= 0) {
            const QString value = fields.value(stableCol);
            if ((value != "0" && value != "1") || (value == "1" && uField.isEmpty()))
                throw std::runtime_error(QString("逐帧识别 CSV 第 %1 行的跟踪标记有误。").arg(lineNumber).toStdString());
            frame["track_stable"] = value == "1";
        }
        if(header.contains("aux_active"))frame["aux_active"]=fields.value(header.indexOf("aux_active"))=="1";
        if (auxCol >= 0 && !fields.value(auxCol).isEmpty()) {
            frame["aux_u"] = fields.value(auxCol).toDouble();
            frame["aux_v"] = fields.value(header.indexOf("aux_v")).toDouble();
        }
        for (auto key : {"search","fit_ms","review","locked_direction","aux_locked_direction"}) {
            const auto col=header.indexOf(key);
            if (col>=0) frame[key] = QString(key).endsWith("_direction") ? QJsonValue(fields.value(col).toInt()) : QString(key)=="fit_ms" ? QJsonValue(fields.value(col).toDouble()) : QJsonValue(fields.value(col));
        }
        const int modeCol=header.indexOf("region_mode");
        if (modeCol>=0) {
            frame["region_mode"]=fields.value(modeCol);
            for(auto name:{"left","top","right","bottom","aux_left","aux_top","aux_right","aux_bottom"}){
                const int col=header.indexOf(name);
                if(col>=0 && !fields.value(col).isEmpty())frame[name]=fields.value(col).toInt();
            }
        }
        // The live start detector appends its confirmation to the earlier candidate frame.
        frames.insert(number, frame);
    }

    if (frames.isEmpty())
        throw std::runtime_error("逐帧识别 CSV 中没有可以回放的帧。");
    QJsonArray rows;
    for (const auto &frame : std::as_const(frames))
        rows.append(frame);
    return rows;
}

QString entryModeLabel(weld::EntryMode mode)
{
    if (mode == weld::EntryMode::Appearance) return "从缝外进入";
    if (mode == weld::EntryMode::Shift) return "折点位置变化";
    return "等待初始参照";
}

QString entryMessage(const weld::EntryResult &entry)
{
    switch (entry.status) {
    case weld::EntryStatus::Discontinuous: return "帧号或时间不连续，请保持连续采集并重新扫描。";
    case weld::EntryStatus::InsufficientInitialBaseline: return "初始参照不足。请先保持条纹清晰、位置稳定，再扫过起点。";
    case weld::EntryStatus::NoObservedTransition:
        return entry.mode == weld::EntryMode::Shift ? "已有折点，但未检测到足够的位置变化。" : "有条纹，但未见折点出现。请检查选区和扫描范围。";
    case weld::EntryStatus::TransitionNotConfirmed: return "变化后未连续稳定，请核对跳点、遮挡或窗口结束位置。";
    case weld::EntryStatus::ProcessingCrossesDeadline: return "处理超出 5 秒窗口。";
    default: return "已连续确认视觉起点候选。";
    }
}

weld::EntryResult replayStart(const QJsonArray &rows)
{
    weld::AutoEntryDetector detector;
    qint64 lastId = -1;
    for (const auto &value : rows) {
        const auto row = value.toObject();
        const auto id = row["device_id"].toInteger();
        const int index = row["pair"].toInt();
        const bool adjacent = lastId < 0 || (id > lastId && id - lastId == 1) || (lastId == 65535 && id == 1);
        lastId = id;
        std::optional<weld::PixelPoint> point;
        if (row["u"].isDouble() && row["v"].isDouble())
            point = weld::PixelPoint{row["u"].toDouble(), row["v"].toDouble()};
        if (detector.push({adjacent ? index : -1, row["arrival_s"].toDouble(), point},
                          row["reason"].toString() == "no_supported_two_branch_joint"))
            break;
    }
    return detector.result();
}

int recordedDirection(const QString &folder)
{
    QFile file(QDir(folder).filePath("experiment.json"));
    if (!file.open(QIODevice::ReadOnly))
        return 0;
    const int direction = QJsonDocument::fromJson(file.readAll()).object()["lower_slope_sign"].toInt();
    return direction == 1 || direction == -1 ? direction : 0;
}

static cv::Mat readGray(const RecordedFrame &frame, bool trackingSide);

QJsonArray refitRecording(const QString &folder, const std::vector<RecordedFrame> &frames, int direction, double threshold)
{
    const auto box = recordedAnalysisRegion(folder);
    QFile file(QDir(folder).filePath("experiment.json"));
    if (frames.empty() || box.isEmpty() || !file.open(QIODevice::ReadOnly))
        throw std::runtime_error("重算需要完整原图和原实验的选区参数。");
    const double peak = threshold>0 ? threshold : QJsonDocument::fromJson(file.readAll()).object()["minimum_peak"].toDouble(24);
    const weld::FitOptions options{box.top(), box.bottom()+1, direction, peak, box.left(), box.right()+1};
    return analyzeTracks(frames, options);
}

QJsonArray analyzeTracks(const std::vector<RecordedFrame> &frames, const weld::FitOptions &options,
                         std::optional<weld::FitOptions> auxiliary)
{
    QJsonArray rows;
    weld::LaserTracker tracker;
    int last=0;
    for (const auto &frame : frames) {
        const auto image = readGray(frame, false);
        const auto frameSearch = tracker.push(image,options,auxiliary,frame.ordinal==last+1,frame.elapsedSeconds);
        const auto &sample=frameSearch.primary;
        const auto &fit = sample.fit;
        const bool stable = sample.stable;
        QJsonObject row{{"pair", frame.number}, {"device_id", frame.deviceId}, {"arrival_s", frame.elapsedSeconds},
                        {"reason", fit.point ? (stable?"track_stable":"track_pending") : fit.reason}};
        row["search"] = sample.scope;
        row["search_sign"] = sample.searched.lowerSlopeSign;
        row["locked_direction"] = fit.lockedDirection;
        row["review"] = sample.event;
        row["top"] = sample.searched.firstRow;
        row["bottom"] = sample.searched.endRow;
        row["left"] = sample.searched.firstColumn;
        row["right"] = sample.searched.endColumn;
        row["region_mode"] = frameSearch.regions;
        row["fit_ms"] = frameSearch.milliseconds;
        row["track_stable"] = stable;
        if (frameSearch.other) {
            const auto &other=*frameSearch.other;
            row["aux_left"]=other.searched.firstColumn;
            row["aux_top"]=other.searched.firstRow;
            row["aux_right"]=other.searched.endColumn;
            row["aux_bottom"]=other.searched.endRow;
            if (other.fit.point) {
                row["aux_u"] = other.fit.point->u;
                row["aux_v"] = other.fit.point->v;
            }
            row["aux_locked_direction"] = other.fit.lockedDirection;
            row["aux_stable"] = other.stable;
        }
        last=frame.ordinal;
        if (fit.point) {
            row["u"] = fit.point->u;
            row["v"] = fit.point->v;
        }
        rows.append(row);
    }
    return rows;
}

QRect recordedAnalysisRegion(const QString &folder)
{
    QFile file(QDir(folder).filePath("experiment.json"));
    if (!file.open(QIODevice::ReadOnly))
        return {};
    const auto settings = QJsonDocument::fromJson(file.readAll()).object();
    const int x = settings["roi_first_column"].toInt();
    const int y = settings["roi_first_row"].toInt();
    const int right = settings["roi_end_column"].toInt();
    const int bottom = settings["roi_end_row"].toInt();
    if (x < 0 || y < 0 || right <= x || bottom <= y)
        return {};
    return {x, y, right - x, bottom - y};
}

std::vector<RecordedFrame> loadRecordedFrames(const QString &folder)
{
    const QDir dir(folder);
    QFile file(dir.filePath("frames.csv"));
    if (!file.open(QIODevice::ReadOnly | QIODevice::Text))
        throw std::runtime_error("无法打开采集目录中的 frames.csv。");

    QTextStream stream(&file);
    const QStringList header = csvFields(stream.readLine());
    const int idCol = header.indexOf("frame_id");
    const int phaseCol = header.indexOf("phase");
    const bool old = phaseCol >= 0 && header.contains("pair") && header.contains("host_elapsed_s") &&
                     header.contains("cam0");
    const int numberCol = header.indexOf(old ? "pair" : "index");
    const int elapsedCol = header.indexOf(old ? "host_elapsed_s" : "host_elapsed_ms");
    const int imageCol = header.indexOf(old ? "cam0" : "file");
    const int trackingCol = old ? header.indexOf("cam1") : -1;
    if (std::min({idCol, numberCol, elapsedCol, imageCol}) < 0)
        throw std::runtime_error("frames.csv 需要为旧扫描格式或大恒采集格式。");

    std::vector<RecordedFrame> frames;
    for (int lineNumber = 2; !stream.atEnd(); ++lineNumber) {
        const QString line = stream.readLine();
        if (line.isEmpty())
            continue;
        const auto fields = csvFields(line);
        if (old && fields.value(phaseCol) != "scan")
            continue;
        bool numberOk, deviceOk, timeOk;
        const int number = fields.value(numberCol).toInt(&numberOk);
        const qint64 deviceId = fields.value(idCol).toLongLong(&deviceOk);
        const double seconds = fields.value(elapsedCol).toDouble(&timeOk) / (old ? 1 : 1000);
        const QString fileName = fields.value(imageCol);
        if (!numberOk || !deviceOk || !timeOk || number < 1 || deviceId < 0 || !std::isfinite(seconds) ||
            fileName.isEmpty() || (!frames.empty() && (number <= frames.back().number || seconds < frames.back().elapsedSeconds)))
            throw std::runtime_error(QString("frames.csv 第 %1 行的数据或顺序有误。").arg(lineNumber).toStdString());

        int ordinal = 1;
        if (!frames.empty()) {
            const auto &previous = frames.back();
            const bool adjacentDevice = (deviceId > previous.deviceId && deviceId - previous.deviceId == 1) ||
                                        (previous.deviceId == 65535 && deviceId == 1);
            ordinal = previous.ordinal + (number - previous.number == 1 && adjacentDevice ? 1 : 2);
        }
        const QString trackingFile = fields.value(trackingCol);
        frames.push_back({number, deviceId, seconds, dir.absoluteFilePath(fileName), ordinal,
                          trackingFile.isEmpty() ? QString() : dir.absoluteFilePath(trackingFile)});
    }
    if (frames.empty())
        throw std::runtime_error("frames.csv 中没有可以回放的帧。");
    return frames;
}

static cv::Mat readGray(const RecordedFrame &frame, bool trackingSide)
{
    const QString &imagePath = trackingSide ? frame.trackingImagePath : frame.imagePath;
    if (imagePath.isEmpty())
        throw std::runtime_error(QString("第 %1 帧缺少另一侧相机原图记录。").arg(frame.number).toStdString());
    QFile file(imagePath);
    if (!file.open(QIODevice::ReadOnly))
        throw std::runtime_error(QString("无法读取第 %1 帧原图。%2").arg(frame.number).arg(imagePath).toStdString());
    const QByteArray bytes = file.readAll();
    if (bytes.isEmpty())
        throw std::runtime_error(QString("第 %1 帧的原图为空。").arg(frame.number).toStdString());
    const cv::Mat encoded(1, bytes.size(), CV_8U, const_cast<char *>(bytes.constData()));
    const auto image = cv::imdecode(encoded, cv::IMREAD_GRAYSCALE);
    if (image.empty())
        throw std::runtime_error(QString("第 %1 帧的原图无法解码。").arg(frame.number).toStdString());
    return image;
}

weld::JointFit fitRecordedFrame(const RecordedFrame &frame, const weld::FitOptions &options, bool trackingSide)
{
    const auto image = readGray(frame, trackingSide);
    if (options.firstRow < 0 || options.endRow <= options.firstRow || options.endRow > image.rows)
        throw std::runtime_error(QString("第 %1 帧的高度为 %2 px，请调整拟合行范围。")
                                .arg(frame.number).arg(image.rows).toStdString());
    return weld::detectJoint(image, options);
}

QJsonObject replayFrames(const std::vector<RecordedFrame> &frames, int first, int last,
                         const weld::FitOptions &options)
{
    const auto byNumber = [&](int number) {
        return std::lower_bound(frames.begin(), frames.end(), number,
                                [](const RecordedFrame &frame, int key) { return frame.number < key; });
    };
    const auto begin = byNumber(first);
    const auto end = byNumber(last);
    if (begin == frames.end() || end == frames.end() || begin->number != first || end->number != last || first > last)
        throw std::runtime_error("请选择有效的起始帧和结束帧。");

    const double start = begin->elapsedSeconds;
    const double deadline = start + 5.0;
    weld::AutoEntryDetector detector;
    QJsonArray rows;
    weld::AdaptiveTracker fitter;
    std::vector<double> durations;
    for (auto current = begin; current != end + 1 && current->elapsedSeconds <= deadline + 1e-9; ++current) {
        const auto tick = std::chrono::steady_clock::now();
        const auto image = readGray(*current,false);
        const bool adjacent = current==begin || current->ordinal==(current-1)->ordinal+1;
        const auto fit = fitter.push(image,options,adjacent,current->elapsedSeconds-start,false).fit;
        const double duration = std::chrono::duration<double>(std::chrono::steady_clock::now() - tick).count();
        detector.push({current->ordinal, current->elapsedSeconds-start, fit.point, duration},
                      QString::fromLatin1(fit.reason) == "no_supported_two_branch_joint");
        QJsonObject row{{"pair", current->number}, {"device_id", current->deviceId},
                        {"arrival_s", current->elapsedSeconds - start}, {"reason", fit.reason}};
        if (fit.point) {
            row["u"] = fit.point->u;
            row["v"] = fit.point->v;
        }
        row["locked_direction"] = fit.lockedDirection;
        rows.append(row);
        durations.push_back(duration);
    }

    std::sort(durations.begin(), durations.end());
    const auto center = durations.size() / 2;
    const double medianMs = 1000 * (durations.size() % 2 == 0 ?
                                     (durations[center - 1] + durations[center]) / 2 : durations[center]);
    const auto found = detector.result();
    QJsonObject result{{"frames", rows}, {"median_fit_ms", medianMs}, {"status", weld::statusName(found.status)}};
    result["entry_method"] = entryModeLabel(found.mode);
    result["message"] = entryMessage(found);
    if (found.candidate) {
        const auto numberFor = [&](int ordinal) {
            return std::lower_bound(begin, end + 1, ordinal,
                                    [](const RecordedFrame &frame, int key) { return frame.ordinal < key; })->number;
        };
        result["candidate_frame"] = numberFor(found.candidate->sequence);
        result["confirmation_frame"] = numberFor(found.confirmationSequence);
        result["candidate_u_px"] = found.candidate->point->u;
        result["candidate_v_px"] = found.candidate->point->v;
        result["modeled_result_s"] = found.modeledResultSeconds;
    }
    return result;
}
