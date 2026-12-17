#include "tracking_report.h"
#include "replay_data.h"
#include <QSaveFile>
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

bool writeTrackReport(const QString &path,const QString &source,const QJsonArray &rows)
{
    if(rows.isEmpty())return false;
    int hits=0,stable=0,run=0,best=0,first=0,last=0,both=0,local=0,retry=0,gaps=0;
    int outside=0,hold=0,solo=0;
    std::vector<double> times;
    QString events,detail;
    bool dual=false,known=false;
    for(const auto &item:rows){
        const auto r=item.toObject();
        const int frame=r["pair"].toInt();
        const bool found=r["u"].isDouble(),ok=r["track_stable"].toBool();
        known|=r.contains("track_stable");
        dual|=r.contains("aux_stable")||r.contains("aux_u")||r["aux_active"].toBool();
        both+=found&&r["aux_u"].isDouble();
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
        if(r["manual_end"].toBool() || r["reason"]=="manual_end") note+=" 人工标记终点";
        if(!note.isEmpty()) events+=QString("<li>第 %1 帧　%2</li>").arg(frame).arg(note);
        detail+=QString("<tr><td>%1</td><td>%2</td><td>%3</td><td>%4</td><td>%5</td><td>%6</td><td>%7</td></tr>")
            .arg(frame).arg(fmt(r["arrival_s"].toDouble()),point(r,""),point(r,"aux_"),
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
    if(dual) html+=QString("　双线同时检出 %1").arg(both);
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
    html+="<p>时间仅含视觉识别和判稳。检出数无法衡量定位精度。中断需排查遮挡和反光，疑似终点仅供核实。</p>";
    if(!events.isEmpty())html+="<h2>事件</h2><ul>"+events+"</ul>";
    return save(path,html+"<h2>逐帧结果</h2><table><thead><tr><th>序号</th><th>时间 s</th><th>跟踪线 px</th><th>起点线 px</th><th>搜索</th><th>耗时 ms</th><th>状态与诊断</th></tr></thead><tbody>"+detail+"</tbody></table>");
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

bool saveSimulation(const QString &path,const Simulation &sim,const TimingOptions &o)
{
    QString csv=QString::fromUtf8("\xEF\xBB\xBF")+QString("模拟序号,源帧,拍摄估时_ms,坐标准备_ms,模拟应答_ms,应答截止_ms,余量_ms,结果,前视_mm,速度_mm_s,传图_ms,换算_ms,传送应答_ms,控制预留_ms\n");
    int i=0;
    for(const auto &p:sim.packets){
        csv+=QStringList{QString::number(++i),QString::number(p.frame),fmt(p.captureMs),fmt(p.readyMs),fmt(p.ackMs),
                        fmt(p.dueMs),fmt(p.slackMs),p.slackMs>0?"按时":"超时或无余量",fmt(o.leadMm),fmt(o.speedMmS),
                        fmt(o.imageMs),fmt(o.transformMs),fmt(o.sendAckMs),fmt(o.bufferMs)}.join(',')+"\n";
    }
    return save(path,csv);
}
