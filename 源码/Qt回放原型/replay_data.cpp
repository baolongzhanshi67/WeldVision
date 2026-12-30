#include "replay_data.h"
#include "laser_regions.h"
#include "base_sync.h"
#include "vertical_cloud.h"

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
        for(auto key:{"x_mm","y_mm","z_mm"}){
            bool ok=false;
            const double value=fields.value(header.indexOf(key)).toDouble(&ok);
            if(ok&&std::isfinite(value))frame[key]=value;
        }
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
    case weld::EntryStatus::InsufficientInitialBaseline:
        if (entry.mode == weld::EntryMode::Shift)
            return "已有参照因连续未检出折点而失效，尚未重新建立。请复查中断前后的光条。";
        return "初始参照不足。请先保持条纹清晰、位置稳定，再扫过起点。";
    case weld::EntryStatus::NoObservedTransition:
        return entry.mode == weld::EntryMode::Shift ? "已有折点，但未检测到足够的位置变化。" : "有条纹，但未见折点出现。请检查选区和扫描范围。";
    case weld::EntryStatus::TransitionNotConfirmed: return "变化后未连续稳定，请核对跳点、遮挡或窗口结束位置。";
    case weld::EntryStatus::ProcessingCrossesDeadline: return "处理超出 5 秒窗口。";
    default: return "已连续确认视觉起点候选。";
    }
}

QString startContinuityIssue(const QJsonObject &previous, const QJsonObject &row)
{
    const auto a = previous["device_id"].toInteger(), b = row["device_id"].toInteger();
    const auto dt = row["arrival_s"].toDouble() - previous["arrival_s"].toDouble();
    if (row["pair"].toInteger() - previous["pair"].toInteger() != 1)
        return "记录序号不连续";
    if (!((b > a && b - a == 1) || (a == 65535 && b == 1)))
        return "相机帧号不连续";
    if (dt <= 0) return "收帧时刻未递增";
    if (dt > .35) return "收帧间隔超过 350 ms";
    return {};
}

weld::EntryResult replayStart(const QJsonArray &rows, int *interruption)
{
    weld::AutoEntryDetector detector;
    int lost = -1, lastPoint = -1, i = -1;
    if (interruption) *interruption = -1;
    qint64 lastId = -1;
    for (const auto &value : rows) {
        ++i;
        const auto row = value.toObject();
        const auto id = row["device_id"].toInteger();
        const int index = row["pair"].toInt();
        const bool adjacent = lastId < 0 || (id > lastId && id - lastId == 1) || (lastId == 65535 && id == 1);
        lastId = id;
        std::optional<weld::PixelPoint> point;
        if (row["u"].isDouble() && row["v"].isDouble())
            point = weld::PixelPoint{row["u"].toDouble(), row["v"].toDouble()};
        if (point) lastPoint = i;
        const bool done = detector.push({adjacent ? index : -1, row["arrival_s"].toDouble(), point},
                                        row["reason"].toString() == "no_supported_two_branch_joint");
        // Observe the detector's own reset. A later valid reference supersedes it.
        const auto state = detector.result();
        if (state.mode == weld::EntryMode::Shift &&
            state.status == weld::EntryStatus::InsufficientInitialBaseline) {
            if (lost < 0) lost = lastPoint + 1;
        } else {
            lost = state.status == weld::EntryStatus::Discontinuous ? i : -1;
        }
        if (done) break;
    }
    if (interruption) *interruption = lost;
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

static cv::Mat readGray(const RecordedFrame &frame);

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
                         bool findStart)
{
    QJsonArray rows;
    weld::LaserTracker tracker;
    int last=0;
    for (const auto &frame : frames) {
        const auto image = readGray(frame);
        const auto frameSearch = tracker.push(image,options,frame.ordinal==last+1,frame.elapsedSeconds,findStart);
        const auto &sample=frameSearch.primary;
        const auto &fit = sample.fit;
        const bool stable = sample.stable;
        QJsonObject row{{"pair", frame.number}, {"device_id", frame.deviceId}, {"arrival_s", frame.elapsedSeconds},
                        {"reason", fit.point ? (findStart?"joint":stable?"track_stable":"track_pending") : fit.reason}};
        row["search"] = sample.scope;
        row["search_sign"] = sample.searched.lowerSlopeSign;
        row["locked_direction"] = fit.lockedDirection;
        if(!findStart) row["review"] = sample.event;
        row["top"] = sample.searched.firstRow;
        row["bottom"] = sample.searched.endRow;
        row["left"] = sample.searched.firstColumn;
        row["right"] = sample.searched.endColumn;
        row["region_mode"] = frameSearch.regions;
        row["fit_ms"] = frameSearch.milliseconds;
        if(!findStart) row["track_stable"] = stable;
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
        frames.push_back({number, deviceId, seconds, dir.absoluteFilePath(fileName), ordinal});
    }
    if (frames.empty())
        throw std::runtime_error("frames.csv 中没有可以回放的帧。");
    return frames;
}

static cv::Mat readGray(const RecordedFrame &frame)
{
    const auto &imagePath=frame.imagePath;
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

weld::JointFit fitRecordedFrame(const RecordedFrame &frame, const weld::FitOptions &options)
{
    const auto image = readGray(frame);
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
    weld::LaserTracker fitter;
    std::vector<double> durations;
    for (auto current = begin; current != end + 1 && current->elapsedSeconds <= deadline + 1e-9; ++current) {
        const auto tick = std::chrono::steady_clock::now();
        const auto image = readGray(*current);
        const bool adjacent = current==begin || current->ordinal==(current-1)->ordinal+1;
        const auto search=fitter.push(image,options,adjacent,current->elapsedSeconds-start,true);
        const auto &fit=search.primary.fit;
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
        if(options.endColumn){
            const auto &b=search.primary.searched;
            row["region_mode"]=search.regions;
            row["left"]=b.firstColumn;row["right"]=b.endColumn;
            row["top"]=b.firstRow;row["bottom"]=b.endRow;
        }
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

// Original results stay separate from a refit or an explicit trial with a different laser.
void ReplayCoordinates::load(const QString &folder,const QJsonObject &details,const QJsonArray &rows,CalibrationParts current)
{
    *this={};
    const QDir dir(folder);
    for(auto item:rows){
        auto row=item.toObject();
        auto &f=frames[row["pair"].toInt()];
        f.original=row;
        if(row.contains("x_mm")&&row.contains("y_mm")&&row.contains("z_mm"))
            f.camera=ScanPosition{row["x_mm"].toDouble(),row["y_mm"].toDouble(),row["z_mm"].toDouble()};
    }
    const auto u=details["user_output"].toObject(),b=details["base_output"].toObject();
    user=u["user_index"].toInt(details["comparison_user"].toInt(-1));
    const auto cfg=b.isEmpty()?u:b;
    const auto serial=details["camera_serial"].toString();
    plane=details["measurement_plane"].toInt(details["mode"]=="find_start"?0:1);
    try{
        const auto snapshot=details["measurement_calibration"].toObject();
        if(!snapshot.isEmpty())recorded=CalibrationParts{}.merged(snapshot,CalibrationParts::All);
        if(cfg.contains("calibration"))camera=parseCameraCalibration(cfg["calibration"].toObject());
        else if(recorded.camera&&plane>=0&&plane<2){camera=recorded.camera;camera->plane=recorded.planes[plane];}
        if(camera&&camera->serial!=serial)camera.reset();
        if(recorded.serial!=serial)recorded={};
    }catch(const std::exception &){camera.reset();recorded={};}
    if(current.camera&&!serial.isEmpty()&&current.camera->serial==serial&&
       (!camera||(camera->width==current.camera->width&&camera->height==current.camera->height&&
        camera->distortion==current.camera->distortion&&cv::norm(camera->intrinsic-current.camera->intrinsic)<1e-8)))
        local=std::move(current);

    for(QString name:{"coordinates.csv","time_match.csv","time_match_user.csv","time_match_base.csv","frames.csv"}){
        QFile file(dir.filePath(name));
        if(!file.open(QIODevice::ReadOnly|QIODevice::Text))continue;
        QTextStream stream(&file);
        try{
            const auto header=csvFields(stream.readLine());
            while(!stream.atEnd()){
                const auto cols=csvFields(stream.readLine());
                auto field=[&](const QString &key){return cols.value(header.indexOf(key));};
                auto it=frames.find(field("index").toInt());
                bool valid=false;
                const auto id=field("frame_id").toLongLong(&valid);
                if(!valid||it==frames.end()||it->original["device_id"].toInteger()!=id)continue;
                auto &f=*it;
                auto read=[&](QString prefix,std::optional<ScanPosition> &point){
                    bool x,y,z;
                    ScanPosition p{field(prefix+"x_mm").toDouble(&x),field(prefix+"y_mm").toDouble(&y),field(prefix+"z_mm").toDouble(&z)};
                    if(x&&y&&z&&std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.z))point=p;
                };
                if(name=="frames.csv"){
                    f.tick=field("camera_ticks").toULongLong();
                    f.hz=field("camera_tick_hz").toULongLong();
                    if(field("host_tick_hz").toLongLong()==1000000000)
                        f.arrival=field("host_receive_ticks").toLongLong();
                    continue;
                }
                read("camera_",f.camera);read("base_",f.base);read("user_",f.user);
                if(!field("user_index").isEmpty())f.userIndex=field("user_index").toInt();
                const auto target=field("target_ns").toLongLong();
                if(target>0){
                    if(f.target>0&&target!=f.target)f.conflictingTargets=true;
                    f.target=target;
                }
                const auto status=field("status");
                if(name.startsWith("time_match")&&(status=="no_clock"||status.startsWith("clock_")))
                    f.rejectedClock=true;
                if(target>0&&field("status")=="ok"&&field("anchor_tick").toULongLong())
                    f.anchor={field("anchor_tick").toULongLong(),field("anchor_begin_ns").toLongLong(),
                              field("anchor_end_ns").toLongLong()};
            }
        }catch(const std::exception &){continue;} // A damaged optional log must not block image playback.
    }
    const bool latchBase=b["frame_clock"]=="timestamp_latch";
    const bool latchUser=u["frame_clock"]=="timestamp_latch";
    latched=latchBase||latchUser;
    // Both reference frames share the same exposure. Contradictory settings
    // cannot supply a common derived time for a previously missing point.
    const bool compatible=b.isEmpty()||u.isEmpty()||
        (latchBase==latchUser&&b["advance_ns"].toInteger()==u["advance_ns"].toInteger());
    if(latched&&compatible){
        std::vector<RecordedFrame> manifest;
        try{manifest=loadRecordedFrames(folder);}
        catch(const std::exception &){ /* Explicit records still work without a manifest. */ }
        resolveTimes(manifest,cfg["advance_ns"].toInteger());
    }
    for(QString name:{"robot_sync.jsonl","robot_sync_base.jsonl","robot_sync_user.jsonl"}){
        QFile file(dir.filePath(name));
        if(!file.open(QIODevice::ReadOnly))continue;
        while(!file.atEnd()){
            auto raw=QJsonDocument::fromJson(file.readLine()).object();
            int index=raw["matrix_user"].toInt(-1);
            auto time=raw["midpoint_ns"].toInteger();
            if(time>0&&(index==-1||index==user))poses[index>=0].insert(time,raw);
        }
    }
}

void ReplayCoordinates::resolveTimes(const std::vector<RecordedFrame> &manifest,qint64 advance)
{
    alignment::Clock clock;
    quint64 hz=0;
    int previous=0;
    for(const auto &raw:manifest){
        auto it=frames.find(raw.number);
        if(it==frames.end()||it->original["device_id"].toInteger()!=raw.deviceId||
           it->conflictingTargets||it->rejectedClock||it->arrival<=0){
            hz=0;
            continue;
        }
        auto &f=*it;
        // Ordinal accounts for file and device sequence, including counter wrap.
        if(previous+1!=raw.ordinal||hz!=f.hz)hz=0;
        previous=raw.ordinal;
        if(f.target){
            hz=0;
            clock={};
            if(!clock.sample(f.anchor,f.hz))continue;
            const auto s=clock.frame(f.tick,f.hz,f.arrival,alignment::Source::CameraClock,advance);
            if(s.error.isEmpty()&&std::abs(s.target-f.target)<=1)hz=f.hz;
        }else if(hz){
            const auto s=clock.frame(f.tick,hz,f.arrival,alignment::Source::CameraClock,advance);
            if(!s.error.isEmpty()){hz=0;continue;}
            f.target=s.target;
            f.reconstructed=true;
        }
    }
}

QString ReplayCoordinates::clockIssue(const Frame &f) const
{
    if(!latched)return {};
    if(f.conflictingTargets)return "相机时刻记录冲突，未配对";
    if(f.rejectedClock)return "原记录时钟异常，未配对";
    if(!f.target)return "缺少可核验相机时刻，未配对";
    return {};
}

ReplayMeasurement ReplayCoordinates::at(const QJsonObject &row,int choice) const
{
    ReplayMeasurement result;
    auto it=frames.constFind(row["pair"].toInt());
    if(it==frames.cend()||it->original["device_id"].toInteger()!=row["device_id"].toInteger()){
        result.info="无匹配记录";return result;
    }
    const auto &f=*it;
    result.userIndex=f.userIndex<0?user:f.userIndex;
    auto cal=camera;
    const auto pixel=choice?row:f.original;
    QStringList notes;
    if(!choice){
        result.camera=f.camera;result.base=f.base;result.user=f.user;
        if(latched&&(f.conflictingTargets||f.rejectedClock)){
            result.base.reset();result.user.reset();
        }
        notes<<"原记录";
        if(pixel["u"].isDouble()&&pixel["v"].isDouble()&&
           (!row["u"].isDouble()||!row["v"].isDouble()||std::abs(row["u"].toDouble()-pixel["u"].toDouble())>0.05||
            std::abs(row["v"].toDouble()-pixel["v"].toDouble())>0.05))
            notes<<QString("原折点 (%1, %2)").arg(pixel["u"].toDouble(),0,'f',1).arg(pixel["v"].toDouble(),0,'f',1);
    }else{
        const int laser=choice-1;
        const auto &parts=recorded.planes[laser]?recorded:local;
        if(!cal)cal=parts.camera;
        if(cal&&parts.planes[laser]){
            cal->plane=parts.planes[laser];
            notes<<(recorded.planes[laser]?"随录标定试算":"本机标定试算");
        }else if(cal&&cal->plane&&laser==plane)notes<<"随录标定试算";
        else{result.info="缺少匹配光面，请在系统标定中导入后重开";return result;}
    }
    try{
        if(!result.camera){
            if(!pixel["u"].isDouble()||!pixel["v"].isDouble()){result.info=notes.join(" · ")+" · 无折点";return result;}
            if(!cal||!cal->plane){result.info="仅像素 · 缺少随录标定";return result;}
            result.camera=projectLaserPixel(*cal,{pixel["u"].toDouble(),pixel["v"].toDouble()});
            if(!result.camera){result.info=notes.join(" · ")+" · 无有效深度，请核对光面";return result;}
            if(!choice)notes<<"相机补算";
        }
        const auto issue=clockIssue(f);
        if(!issue.isEmpty()){
            notes<<issue;
            result.info=notes.join(" · ");
            return result;
        }
        if(f.reconstructed)notes<<"相机时钟补算";
        const qint64 target=f.target?f.target:f.arrival;
        bool computed=false;
        QStringList missing;
        for(int i=0;i<2;++i){
            auto &point=i?result.user:result.base;
            if(point||!cal||!cal->eye||target<=0||(i&&result.userIndex<0))continue;
            QString reason;
            const auto pose=poseFor(f,i?result.userIndex:-1,*cal->eye,&reason);
            if(!pose){
                missing<<(i?QString("用户系 %1 ").arg(result.userIndex):QString("基座系 "))+reason;
                continue;
            }
            const auto &v=*result.camera;
            const auto p=eye::toReference(*cal->eye,*pose,cal->eye->tool,cal->eye->controller,{v.x,v.y,v.z});
            point=ScanPosition{p[0],p[1],p[2]};computed=true;
        }
        if(computed)notes<<(f.target?"位姿补算":"收帧估算");
        if(!missing.isEmpty()){
            if(!computed)notes<<(f.target?"按记录时刻":"按收帧时刻估算");
            notes<<missing;
        }else if(!result.base&&!result.user){
            notes<<(!cal||!cal->eye?"缺少匹配的手眼标定":"缺少图像时刻");
        }
    }catch(const std::exception &){notes<<"换算失败";}
    result.info=notes.join(" · ");
    return result;
}

std::optional<eye::Pose> ReplayCoordinates::poseFor(const Frame &f,int index,const HandEye &hand,QString *reason) const
{
    auto fail=[&](const QString &why)->std::optional<eye::Pose>{
        if(reason)*reason=why;
        return {};
    };
    const qint64 target=f.target?f.target:f.arrival;
    if(target<=0)return fail("缺少图像时刻");
    const auto &history=poses[index>=0];
    if(history.isEmpty())return fail("无位姿记录");
    auto right=history.lowerBound(target);
    if(right==history.end())
        return fail(QString("缺后一条位姿（比末条晚 %1 ms）").arg((target-history.lastKey())/1e6,0,'f',2));
    if(right==history.begin()&&right.key()!=target)
        return fail(QString("缺前一条位姿（比首条早 %1 ms）").arg((right.key()-target)/1e6,0,'f',2));
    auto left=right.key()==target?right:std::prev(right);
    // Reuse the live transform and bounds. Never extrapolate across missing samples.
    alignment::Session sync(hand,index);
    auto feed=[&](const QJsonObject &raw){
        const auto status=raw["match_status"].toString();
        if(status!="ok"&&status!="state"){
            if(reason)*reason=status.isEmpty()?"缺少位姿状态":alignment::explanation(status);
            return false;
        }
        sync.ingest(raw,raw["matrix_end_ns"].toInteger());return true;
    };
    if(!feed(*left)||(left!=right&&!feed(*right)))return {};
    alignment::Observation obs;
    obs.time.target=obs.time.host=target;
    obs.probe=true;
    sync.submit(obs);
    std::optional<eye::Pose> result;
    QString status;
    sync.poll(right->value("matrix_end_ns").toInteger(),[&](const alignment::Output &out){
        result=out.pose;status=out.status;
    });
    if(!result)return fail(status.isEmpty()?"无匹配位姿":alignment::explanation(status));
    return result;
}

corner::Scan corner::loadAnalysis(const QString &folder){
    QDir dir(folder);
    if(dir.exists("corner_profiles.jsonl"))return recorded(folder);
    Scan scan;
    auto fail=[&](QString why){scan.error=why;return scan;};
    try{
        if(!dir.exists("path_points.csv"))return fail("请选择平焊跟踪目录。起点和立焊采集不用于端板分析。");
        QFile setup(dir.filePath("experiment.json"));
        if(!setup.open(QIODevice::ReadOnly))return fail("缺少采集参数。");
        const auto cfg=QJsonDocument::fromJson(setup.readAll()).object();
        if(cfg["measurement_plane"].toInt(1)!=1)return fail("当前记录选用起点光面，请使用跟踪光面的实验。");
        const auto rows=loadRecordedAnalysis(dir.filePath("path_points.csv"));
        ReplayCoordinates reader;reader.load(folder,cfg,rows,{});
        if(!reader.camera||!reader.camera->eye||!reader.camera->plane)return fail("缺少随录光面、手眼或位姿。请用墙角模式重新记录。");
        auto &cam=*reader.camera;
        const int user=cfg["display_frame"]=="user"||!cfg.contains("base_output")?reader.user:-1;
        scan.frame=user<0?"基座系":QString("用户系 %1").arg(user);
        scan.source="历史原图重算 · 原跟踪选区";
        scan.mode=Auto;
        const auto box=recordedAnalysisRegion(folder);
        if(box.isEmpty())return fail("原跟踪选区无效。");
        const auto frames=loadRecordedFrames(folder);
        int matched=0,reconstructed=0;
        int unpairedClock=0;
        for(const auto &raw:frames){
            auto it=reader.frames.constFind(raw.number);
            if(it==reader.frames.cend()||it->original["device_id"].toInteger()!=raw.deviceId)continue;
            Slice slice;slice.index=raw.number;slice.id=raw.deviceId;
            const auto &timing=*it;
            slice.issue=reader.clockIssue(timing);
            if(!slice.issue.isEmpty()){
                ++unpairedClock;
                scan.frames.push_back(std::move(slice));
                continue;
            }
            reconstructed+=timing.reconstructed;
            auto pose=reader.poseFor(timing,user,*cam.eye,&slice.issue);
            if(!pose&&slice.issue.isEmpty())slice.issue="无匹配位姿";
            if(pose){
                const auto row=it->original;
                const auto image=readGray(raw);
                if(image.cols!=cam.width||image.rows!=cam.height)return fail("图像尺寸与随录标定不一致。");
                weld::FitOptions roi{row["top"].toInt(box.top()),row["bottom"].toInt(box.bottom()+1),0,
                    cfg["minimum_peak"].toDouble(24),row["left"].toInt(box.left()),row["right"].toInt(box.right()+1)};
                if(roi.firstRow>=box.top()&&roi.endRow<=box.bottom()+1){
                    roi.firstRow=box.top();roi.endRow=box.bottom()+1;
                }
                slice.points=vertical::project(ridges(image,roi),cam,*pose);
                slice.arrival=!timing.target;
                if(row["track_stable"].toBool()&&it->camera){
                    const auto p=*it->camera;
                    slice.joint=eye::toReference(*cam.eye,*pose,cam.eye->tool,cam.eye->controller,{p.x,p.y,p.z});
                }
                ++matched;
            }
            scan.frames.push_back(std::move(slice));
        }
        if(reconstructed)scan.source+=QString(" · 相机时钟补算 %1 帧").arg(reconstructed);
        if(unpairedClock)scan.source+=QString(" · 时钟待核 %1 帧").arg(unpairedClock);
        if(!matched)return fail(unpairedClock?"没有可配对的原图和位姿，请核对原相机时钟。":"没有可配对的原图和位姿。");
    }catch(const std::exception &e){return fail(QString::fromUtf8(e.what()));}
    return scan;
}
