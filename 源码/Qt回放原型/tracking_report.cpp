#include "tracking_report.h"
#include "replay_data.h"
#include <QSaveFile>
#include <QFile>
#include <QJsonObject>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace {
bool save(const QString &path,const QString &text)
{
    QSaveFile out(path);
    const auto data=text.toUtf8();
    return out.open(QIODevice::WriteOnly) && out.write(data)==data.size() && out.commit();
}
QString fmt(double value) {return QString::number(value,'f',2);}
QString point(const QJsonObject &r,const QString &prefix)
{
    auto x=r[prefix+"u"],y=r[prefix+"v"];
    if(!x.isDouble()||!y.isDouble())return "—";
    return fmt(x.toDouble())+", "+fmt(y.toDouble());
}
}

// The point files contain numeric fields and fixed ASCII event/frame names.
// Keep integer nanoseconds until subtracting a common time origin.
RecordedTiming readRecordedTiming(const QString &file,const QJsonArray &original,bool user)
{
    RecordedTiming result;
    result.system=user?"用户系":"基座系";
    auto reject=[&](QString reason){
        result.points.clear();result.error=reason;return result;
    };
    QFile input(file);
    if(!input.open(QIODevice::ReadOnly))return reject("坐标文件不可读");
    if(input.readLine().trimmed()!="order,index,frame_id,event,target_ns,x_mm,y_mm,z_mm,coordinate_frame,output_ns,span_ms,latency_ms")
        return reject("不支持的坐标记录格式");
    std::vector<double> delays;
    qint64 origin=0,lastTarget=0,lastOutput=0,lastId=0;
    QByteArray system;
    int batch=0;
    for(const auto &item:original){
        const auto row=item.toObject();
        if(!row["track_stable"].toBool(row["reason"]=="track_stable"))continue;
        const int index=row["pair"].toInt();
        auto fields=input.readLine().trimmed().split(',');
        auto fail=[&](QString why){return reject(QString("原第 %1 帧 · ").arg(index)+why);};
        if(fields.size()!=12||fields[3]!="track_stable"||fields[0].toInt()!=int(result.points.size())+1)
            return fail("缺少稳定点记录或顺序不符");
        bool ok=false;
        const auto id=fields[2].toLongLong(&ok);
        if(!ok||id<0||id!=row["device_id"].toInteger(-1)||fields[1].toInt()!=index||index<=0)
            return fail("源帧与原记录不符");
        const auto target=fields[4].toLongLong(),output=fields[9].toLongLong();
        if(target<=lastTarget||output<target||output<lastOutput)return fail("输出时刻异常");
        if(!origin){
            origin=target;system=fields[8];
            if(user){
                const int n=system.mid(5).toInt(&ok);
                if(!ok||n<0||n>128||system!="user_"+QByteArray::number(n))return fail("用户系号无效");
                result.system=QString("用户系 %1").arg(n);
            }else if(system!="base")return fail("基座系标识无效");
        }
        if(fields[8]!=system)return fail("坐标系发生变化");
        for(int k:{5,6,7,10,11}){
            double number=fields[k].toDouble(&ok);
            if(!ok||!std::isfinite(number)||(k==10&&number<0))return fail("坐标或时间数据无效");
            if(k==11&&std::abs(number-double(output-target)/1e6)>.00001)
                return fail("延迟与时间戳不符");
        }
        if(!result.points.empty()){
            const int previous=result.points.back().index;
            if(index<=previous)return fail("源帧重复或逆序");
            if(index-previous!=1||!((id>lastId&&id-lastId==1)||(lastId==65535&&id==1)))++result.breaks;
            result.maxGapMs=std::max(result.maxGapMs,double(output-lastOutput)/1e6);
        }
        const double latency=double(output-target)/1e6;
        if(!result.worstFrame||latency>result.maxLatencyMs){result.maxLatencyMs=latency;result.worstFrame=index;}
        delays.push_back(latency);
        batch=output==lastOutput?batch+1:1;
        result.maxBatch=std::max(result.maxBatch,batch);
        result.points.push_back({index,double(target-origin)/1e6,double(output-origin)/1e6});
        lastOutput=output;lastTarget=target;lastId=id;
    }
    if(!input.atEnd())return reject("存在多余坐标，无法与原稳定点一一对应");
    if(delays.empty())return reject("无原始稳定点");
    std::sort(delays.begin(),delays.end());
    const auto n=delays.size();
    result.medianMs=(delays[(n-1)/2]+delays[n/2])/2;
    result.p95Ms=delays[size_t(std::ceil(n*.95))-1];
    return result;
}

QString RecordedTiming::summary() const
{
    if(!error.isEmpty())return system+" · "+error+"，未进行原记录试算";
    return QString("%1 · 原稳定点 %2 个，源帧不连续 %3 处。目标时刻至软件出点中位数 %4 ms，95 分位 %5 ms，最大 %6 ms（第 %7 帧）。%8同一输出时刻最多 %9 点。")
        .arg(system).arg(points.size()).arg(breaks).arg(fmt(medianMs),fmt(p95Ms),fmt(maxLatencyMs)).arg(worstFrame)
        .arg(points.size()>1?"最长出点间隔 "+fmt(maxGapMs)+" ms，":QString()).arg(maxBatch);
}

bool writeTrackReport(const QString &path,const QString &source,const QJsonArray &rows,const QString &endNote,
                      const std::vector<RecordedTiming> &recorded)
{
    if(rows.isEmpty())return false;
    int hits=0,stable=0,run=0,best=0,first=0,last=0,local=0,retry=0,gaps=0;
    int outside=0,hold=0,solo=0,prior=0;
    qint64 priorId=0;
    std::vector<double> times;
    QString events,detail;
    bool known=false;
    for(const auto &item:rows){
        const auto r=item.toObject();
        const int frame=r["pair"].toInt();
        const auto id=r["device_id"].toInteger(-1);
        if(run&&(frame-prior!=1||r["review"]=="frame_gap"||
            (priorId>=0&&id>=0&&!((id>priorId&&id-priorId==1)||(priorId==65535&&id==1)))))run=0;
        prior=frame;priorId=id;
        const bool found=r["u"].isDouble(),ok=r["track_stable"].toBool();
        known|=r.contains("track_stable");
        hits+=found;
        stable+=ok;
        run=ok?run+1:0;
        if(run>best){best=run;last=frame;first=frame-run+1;}
        local+=r["search"]=="local";
        retry+=r["search"]=="retry";
        gaps+=r["review"]=="frame_gap";
        if(r["fit_ms"].isDouble())times.push_back(r["fit_ms"].toDouble());
        outside+=r["region_mode"]=="outside";
        hold+=r["region_mode"]=="hold";
        solo+=r["region_mode"]=="track_only";
        auto note=reviewLabel(r["review"].toString());
        if(!endNote.isEmpty()&&r["review"]=="end_review")note="连续 5 帧未检出折点，判定见自动终点记录";
        if(r["manual_end"].toBool() || r["reason"]=="manual_end") note+=" 人工标记终点";
        if(!note.isEmpty()) events+=QString("<li>第 %1 帧　%2</li>").arg(frame).arg(note);
        detail+=QString("<tr><td>%1</td><td>%2</td><td>%3</td><td>%4</td><td>%5</td><td>%6</td></tr>")
            .arg(frame).arg(fmt(r["arrival_s"].toDouble()),point(r,""),
            regionLabel(r["region_mode"].toString())+" "+(r.contains("search")?searchLabel(r["search"].toString()):"—"),
            r.contains("fit_ms")?fmt(r["fit_ms"].toDouble()):"—",
            note+" "+(ok?QString("稳定"):found?(known?QString("候选"):QString("检出")):QString("未检出"))+" "+r["reason"].toString().toHtmlEscaped());
    }
    QString html=R"(<!doctype html><meta charset="utf-8"><title>焊缝跟踪试验报告</title>
<style>body{max-width:1110px;margin:40px auto;padding:0 24px;font:16px/1.65 "Microsoft YaHei",sans-serif;color:#183852}
h1{border-bottom:3px solid #097368}h2{font-size:20px;color:#09695e}table{border-collapse:collapse;width:100%;font-size:14px}
td,th{text-align:left;padding:5px;border-bottom:1px solid #cfdde4}th{background:#16465f;color:white}tr:nth-child(even){background:#f2f7fb}small{color:#466278}</style>
<h1>焊缝跟踪试验报告</h1><small>)"+source.toHtmlEscaped()+"</small><h2>检测统计</h2>";
    html+=QString("共 %1 帧　单帧检出 %2　未检出 %3").arg(rows.size()).arg(hits).arg(rows.size()-hits);
    if(known)html+=QString("<br>稳定跟踪 %1 帧").arg(stable);
    if(best)html+=QString("　最长连续段 %1 帧（第 %2 至 %3 帧）").arg(best).arg(first).arg(last);
    if(!times.empty()) {
        std::sort(times.begin(),times.end());
        const int n=int(times.size());
        if(solo)html+=QString("<br>跟踪线独立搜索 %1 帧").arg(solo);
        if(outside||hold)html+=QString("<br>框外检出 %1 帧　目标线位置不明确 %2 帧").arg(outside).arg(hold);
        html+=QString("<br>跟随搜索 %1 帧　扩大复查 %2 帧　跟踪中断期间帧间隔异常 %3 次").arg(local).arg(retry).arg(gaps);
        html+=QString("<br>算法耗时中位数 %1 ms　95 分位 %2 ms　最大 %3 ms")
              .arg(fmt((times[(n-1)/2]+times[n/2])/2),fmt(times[int(std::ceil(.95*n))-1]),fmt(times.back()));
    }
    if(!endNote.isEmpty())html+="<h2>自动终点记录</h2><p>"+endNote.toHtmlEscaped()+"</p>";
    html+="<p>耗时统计仅含视觉识别和判稳。检出数无法衡量定位精度。中断需排查遮挡和反光。</p>";
    if(!events.isEmpty())html+="<h2>事件</h2><ul>"+events+"</ul>";
    if(!recorded.empty()){
        html+="<h2>原采集坐标输出节奏</h2><p>以下按原稳定点记录统计，独立于上方重算结果。出点时刻取自软件位姿配对记录，未测量网络或控制器接收时间。</p>";
        for(const auto &r:recorded)html+="<p>"+r.summary().toHtmlEscaped()+"</p>";
    }
    return save(path,html+"<h2>逐帧结果</h2><table><thead><tr><th>序号</th><th>时间 s</th><th>跟踪线 px</th><th>搜索</th><th>耗时 ms</th><th>状态与诊断</th></tr></thead><tbody>"+detail+"</tbody></table>");
}

Simulation simulateDelivery(const QJsonArray &rows,const TimingOptions &o)
{
    if(!(o.leadMm>0&&o.speedMmS>0&&o.imageMs>=0&&o.transformMs>=0&&o.sendAckMs>=0&&o.bufferMs>=0))
        throw std::runtime_error("请核实前视距离、焊速和各项延迟。");
    Simulation sim;
    double previous=-1,visionFree=0,linkFree=0;
    std::vector<double> intervals;
    for(const auto &item:rows) {
        const auto r=item.toObject();
        const double t=1000*r["arrival_s"].toDouble(), fit=r["fit_ms"].toDouble(-1);
        if(!std::isfinite(t)||t<0||t<=previous||!std::isfinite(fit)||fit<0)
            throw std::runtime_error("需要连续递增的时间和每帧算法耗时，请打开完整跟踪实验。");
        if(previous>=0)intervals.push_back(t-previous);
        previous=t;
        // Shift the common time origin so the recorded intervals stand for exposure intervals.
        sim.maxFitMs=std::max(sim.maxFitMs,fit);
        visionFree=std::max(t+o.imageMs,visionFree)+fit;
        if(!r["track_stable"].toBool()||!r["u"].isDouble()||!r["v"].isDouble())continue;
        visionFree+=o.transformMs;
        linkFree=std::max(visionFree,linkFree)+o.sendAckMs;
        const double due=t+1000*o.leadMm/o.speedMmS-o.bufferMs;
        const double slack=due-linkFree;
        if(sim.packets.empty())sim.minSlackMs=slack;
        else sim.maxSpacingMm=std::max(sim.maxSpacingMm,(t-sim.packets.back().captureMs)*o.speedMmS/1000);
        sim.minSlackMs=std::min(sim.minSlackMs,slack);
        sim.late+=slack<=0;
        sim.packets.push_back({r["pair"].toInt(),t,visionFree,linkFree,due,slack});
    }
    if(sim.packets.empty()||intervals.empty())throw std::runtime_error("没有已判稳的跟踪序列，无法模拟传送。");
    std::sort(intervals.begin(),intervals.end());
    sim.periodMs=intervals[intervals.size()/2];
    return sim;
}

Simulation simulateRecorded(const RecordedTiming &recorded,const TimingOptions &o)
{
    if(!recorded.error.isEmpty()||recorded.points.empty())
        throw std::runtime_error(recorded.summary().toStdString());
    if(!(o.leadMm>0&&o.speedMmS>0&&o.sendAckMs>=0&&o.bufferMs>=0))
        throw std::runtime_error("请核实前视距离、焊速和各项延迟。");
    Simulation sim;
    sim.recordedSystem=recorded.system;
    double linkFree=0;
    for(const auto &p:recorded.points){
        // The recorded output already includes capture, transfer and pose matching.
        linkFree=std::max(p.outputMs,linkFree)+o.sendAckMs;
        const double due=p.targetMs+1000*o.leadMm/o.speedMmS-o.bufferMs;
        const double slack=due-linkFree;
        if(sim.packets.empty()||slack<sim.minSlackMs)sim.minSlackMs=slack;
        sim.late+=slack<=0;
        sim.packets.push_back({p.index,p.targetMs,p.outputMs,linkFree,due,slack});
    }
    return sim;
}

bool saveSimulation(const QString &path,const Simulation &sim,const TimingOptions &o)
{
    QString csv=QString::fromUtf8("\xEF\xBB\xBF")+QString("模拟序号,源帧,拍摄估时_ms,坐标准备_ms,模拟应答_ms,应答截止_ms,余量_ms,结果,前视_mm,速度_mm_s,传图_ms,换算_ms,传送应答_ms,控制预留_ms\n");
    const bool original=!sim.recordedSystem.isEmpty();
    if(original)csv.replace("拍摄估时_ms,坐标准备_ms","原目标相对时刻_ms,原软件出点相对时刻_ms").replace("控制预留_ms","控制预留_ms,原记录坐标系");
    int i=0;
    for(const auto &p:sim.packets){
        csv+=QStringList{QString::number(++i),QString::number(p.frame),fmt(p.captureMs),fmt(p.readyMs),fmt(p.ackMs),
                        fmt(p.dueMs),fmt(p.slackMs),p.slackMs>0?"按时":"超时或无余量",fmt(o.leadMm),fmt(o.speedMmS),
                        original?QString():fmt(o.imageMs),original?QString():fmt(o.transformMs),fmt(o.sendAckMs),fmt(o.bufferMs)}.join(',')
                        +(original?","+sim.recordedSystem:QString())+"\n";
    }
    return save(path,csv);
}
