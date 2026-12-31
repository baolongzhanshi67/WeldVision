#include "live_panel.h"
#include "plan_panel.h"
#include "robot_panel.h"
#include "transfer_panel.h"
#include "cloud_panel.h"

void LivePanel::setupSync(QGridLayout *grid)
{
    auto *bar=new QHBoxLayout;
    outputMode.setObjectName("baseMode");
    outputMode.addItems({"相机坐标 / 像素","基座坐标 · 相机时钟","基座坐标 · 收帧估算",
                         "用户系 · 相机时钟","用户系 · 收帧估算"});
    outputMode.setCurrentIndex(3);
    advance.setMinimumWidth(135);
    advance.setObjectName("baseAdvance");
    advance.setRange(-250,250);advance.setDecimals(1);advance.setSuffix(" ms");
    advance.setToolTip("匹配时刻 = 图像时刻 − 补偿。正数向前找位姿。仅按实测调整。");
    baseHint.setObjectName("baseHint");
    baseHint.setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Preferred);
    baseHint.setStyleSheet("color:#12687a;font-weight:600;");
    bar->addWidget(new QLabel("折点显示"));bar->addWidget(&outputMode);
    pathUser.setRange(0,128);pathUser.setValue(1);
    pathUser.setMinimumWidth(155);
    pathUser.setPrefix("用户系号 ");
    pathUser.setToolTip("核对现场全局坐标系编号，与粗定位和手眼标定保持一致。只读查询。");
    bar->addWidget(&pathUser);
    bar->addWidget(new QLabel("时间补偿"));bar->addWidget(&advance);
    bar->addWidget(&baseHint,1);
    grid->addLayout(bar,2,0,1,8);
    connect(&outputMode,&QComboBox::currentIndexChanged,this,[this]{
        if(usingPath!=(outputMode.currentIndex()>=3)||outputMode.currentIndex()==0)autoEnd.setChecked(false);
        refreshOutputHint();
    });
    connect(&pathUser,&QSpinBox::valueChanged,this,[this]{refreshOutputHint();});
    refreshOutputHint();
    syncTimer.setInterval(20);
    connect(&syncTimer,&QTimer::timeout,this,[this]{pollBase();});
}
void LivePanel::refreshOutputHint(){
    const int index=outputMode.currentIndex();
    advance.setEnabled(index!=0);
    const auto frame=index>=3?QString("用户系 %1").arg(pathUser.value()):index==0?QString("相机"):QString("基座系");
    pointReadout.setText(frame+" · 等待折点    X —    Y —    Z — mm");
    baseHint.setText(index==0?"相机显示 · 联机且标定齐全时同存三系":
        QString("同步保存相机、基座、用户系 %1").arg(pathUser.value()));
    baseHint.setToolTip("表格显示所选坐标，三系对照见 coordinates.csv。用户系只在本机记录。手动粗点属于基座系，自动终点须与粗点同系。");
}
bool LivePanel::beginBase(ExperimentSettings &cfg)
{
    const bool profile=cfg.mode==ExperimentMode::Cloud;
    cameraDisplay=!profile&&outputMode.currentIndex()==0;
    auto fail=[&](QString txt){
        if(cameraDisplay){
            baseHint.setText("仅记录相机 · 未启用机器人坐标");
            log->add("时间匹配","仅记录相机。"+txt,Severity::Warning);
            return true;
        }
        notify(txt,Severity::Warning);baseHint.setText("未启动 · 查看提示");return false;
    };
    if(!cfg.calibration||!cfg.calibration->plane||!cfg.calibration->eye||cfg.calibration->serial!=cfg.serial)
        return fail("机器人坐标输出需要匹配当前相机的内参、本侧光平面和手眼标定。");
    if(!robotPanel->online())return fail("请先到「机器人通信」连接并读取新松位姿。");
    const auto &eye=*cfg.calibration->eye;
    if(eye.tool!=robotPanel->toolNumber()||eye.controller!=robotPanel->controller())
        return fail("控制器或工具号与手眼标定不符，未启动机器人坐标输出。");
    if(robotPanel->interval()>350)return fail("读取间隔过长，请断开后设置 200–350 ms 再连接。");
    const int index=outputMode.currentIndex();
    if(!profile&&((index>=3)!=(cfg.outputUser>=0)))
        return fail("请重新选择输出坐标系。");
    cfg.timeSource=(profile||cameraDisplay||index==1||index==3)?alignment::Source::CameraClock:alignment::Source::Arrival;
    cfg.advanceNs=(profile||cameraDisplay)?0:qRound64(advance.value()*alignment::ms);
    baseSession=std::make_unique<alignment::Session>(eye,cfg.outputUser);
    if(!profile){
        cfg.pairedUser=pathUser.value();
        cfg.displayCamera=cameraDisplay;
        baseSession->enableComparison(cfg.pairedUser);
        if(!cameraDisplay&&cfg.outputUser<0)transfer->begin(cfg);
    }
    receivedIndex=0;
    if(cfg.automaticEnd){
        endDetector=std::make_unique<seam::EndDetector>(*cfg.automaticEnd);
        log->add("终点确认",QString("自动终点 · %1，半径 %2 mm，连续 %3 帧复核").arg(baseSession->frameName()).arg(cfg.automaticEnd->radius).arg(seam::lossFrames));
    }
    lastSyncState.clear();
    robotPanel->onMatrix=[this](const QJsonObject &o){
        if(!baseSession)return;
        baseSession->ingest(o,alignment::nanos());
        if(!baseSession->lastFault.isEmpty()){
            if(endDetector)endDetector->cancel(receivedIndex,alignment::explanation(baseSession->lastFault));
            syncStatus(baseSession->lastFault);
        }
        pollBase();
    };
    robotPanel->onLoss=[this]{
        if(!baseSession)return;
        if(!cameraDisplay)pointReadout.setText("机器人断线 · 暂无同步坐标");
        if(endDetector)endDetector->cancel(receivedIndex,"机器人断线");
        if(mode==ExperimentMode::Cloud)stopRequested=true;
        else transfer->fail("机器人位姿连接中断");
        baseSession->disconnect();
        syncStatus("disconnected");
        pollBase();
    };
    if(!profile)robotPanel->requestEyeMatrices(cfg.pairedUser,true);
    else if(cfg.outputUser>=0)robotPanel->requestEyeMatrices(cfg.outputUser);
    else robotPanel->requestMatrices(true);
    syncTimer.start();
    baseHint.setText("等待前后位姿 · 只读");
    log->add("时间匹配",QString("%1  ·  工具 %2  ·  补偿 %3 ms  ·  位姿查询中点估计")
              .arg(profile?"立焊点云 · 相机时钟":outputMode.currentText()).arg(eye.tool).arg(cfg.advanceNs/double(alignment::ms)));
    return true;
}
void LivePanel::syncStatus(const QString &code)
{
    if(lastSyncState==code)return;
    lastSyncState=code;
    const auto reason=alignment::explanation(code);
    if(code!="ok"){
        baseHint.setText("暂缺坐标 · "+reason);
        if(!cameraDisplay&&mode!=ExperimentMode::Cloud)
            pointReadout.setText(baseSession->frameName()+" · "+reason+"    X —    Y —    Z —");
    }
    log->add("时间匹配",code=="ok"?"已匹配前后位姿，输出"+baseSession->frameName()+"坐标":reason,
             code=="ok"?Severity::Info:Severity::Warning);
}
void LivePanel::submitBase(const ExperimentFrame &f,bool candidate,int row)
{
    if(!baseSession)return;
    baseSession->open(f.resultFolder);
    if(!cameraDisplay&&baseSession->userIndex<0)transfer->openLog(f.resultFolder);
    if(!f.time.error.isEmpty())syncStatus(f.time.error);
    if(endDetector&&!markEndRequested&&!stopRequested){
        receivedIndex=f.index;
        // LaserTracker uses either a resolved bright contour or sufficient stripe rows.
        // Requiring both here would discard valid single-stripe frames at the edge.
        const bool clear=!f.pixel&&f.regionMode=="track_only"&&
            f.status!="ambiguous_direction"&&f.status!="uncertain_line"&&f.time.error.isEmpty()&&f.review!="frame_gap";
        const bool probe=endDetector->observe(f.index,f.stable&&f.position.has_value(),clear);
        if(probe){
            baseSession->submit({f.time,f.index,f.deviceId,"end_probe",{},0,true});
            pollBase();
            return;
        }
        status.setText("自动终点 · "+endDetector->state());
    }
    if(monitor){
        monitor->add(f.resultFolder,f.index,f.contour);
        if(!f.position){
            baseSession->submit({f.time,f.index,f.deviceId,"corner_profile",{},0,true});
            pollBase();
            return;
        }
    }
    if(!f.position){
        // A confirmed candidate is a second notification of a frame already logged.
        if(!candidate){
            baseSession->submitFramePose(f.time,f.index,f.deviceId);
            pollBase();
        }
        return;
    }
    const bool preview=!candidate&&(mode==ExperimentMode::FindStart||!f.stable);
    trajectory.item(row,0)->setData(Qt::UserRole+1,preview);
    trajectory.item(row,0)->setData(Qt::UserRole,f.index);
    if(!cameraDisplay)trajectory.item(row,6)->setText(baseSession->frameName()+" · 等待位姿");
    trajectory.item(row,6)->setToolTip(QString("相机 XYZ (mm)   %1   %2   %3").arg(f.position->x).arg(f.position->y).arg(f.position->z));
    baseSession->submit({f.time,f.index,f.deviceId,preview?QString("preview"):candidate?QString("start"):f.status,*f.position,f.deadlineNs});
    pollBase();
}
void LivePanel::pollBase()
{
    if(!baseSession)return;
    baseSession->poll(alignment::nanos(),[this](const alignment::Output &o){
        const auto &f=o.input;
        // The session has written both timing logs. This is not a seam observation.
        if(f.event=="frame_pose")return;
        syncStatus(o.status);
        if(f.event=="cloud_profile"){
            cloud->matched(o);
            return;
        }
        if(monitor){
            monitor->matched(o);
            const auto txt=monitor->summary();
            cornerStatus.setText(txt);cornerStatus.setToolTip(txt);
        }
        const QString note=o.stateNote();
        if(!note.isEmpty()){
            transfer->fail(note+" · 仅测量");
            if(endDetector)endDetector->cancel(f.index,note);
        }
        if(!o.preview()&&note.isEmpty()&&endDetector&&!stopRequested&&!markEndRequested){
            const bool done=endDetector->matched(o);
            status.setText(done?endDetector->state():"自动终点 · "+endDetector->state());
            if(done){
                stopRequested=true;
                stop.setEnabled(false);markEnd.setEnabled(false);
                log->add("终点确认",endDetector->state());
                const int last=endDetector->record()["index"].toInt();
                for(int i=trajectory.rowCount()-1;i>=0;--i)
                    if(trajectory.item(i,0)->data(Qt::UserRole).toInt()==last){
                        trajectory.item(i,6)->setText("自动终点 · "+baseSession->frameName());
                        break;
                    }
            }else if(f.probe&&f.index==receivedIndex)log->add("终点确认",endDetector->state());
        }
        if(f.probe||cameraDisplay)return;
        QString text=alignment::explanation(o.status);
        const auto title=baseSession->frameName()+QString(" · 折点帧 %1").arg(f.deviceId);
        if(!o.point())pointReadout.setText(title+" · "+text+"    X —    Y —    Z —");
        const auto &xyz=o.point();
        if(xyz){
            pointReadout.setText(title+(note.isEmpty()?QString():" · "+note+"仅测量")+QString("    X %1    Y %2    Z %3 mm")
                .arg((*xyz)[0],0,'f',3).arg((*xyz)[1],0,'f',3).arg((*xyz)[2],0,'f',3));
            if(!o.preview()&&note.isEmpty()&&mode==ExperimentMode::Track)
                planner->append({*xyz,f.index,f.deviceId,f.time.target});
            if(o.base&&!o.preview()&&note.isEmpty())transfer->sendPoint(o);
            const double span=double(o.right.at-o.left.at)/alignment::ms;
            const double lag=double(o.emitted-f.time.target)/alignment::ms;
            text=QString("%1 · %2").arg(f.event=="start"?"起点":f.event=="manual_end"?"标记终点":"跟踪",
                baseSession->frameName()+((outputMode.currentIndex()==2||outputMode.currentIndex()==4)?"估算":""));
            if(o.preview())text=baseSession->frameName()+" · 试算";
            if(!note.isEmpty())text=baseSession->frameName()+" · "+note+"仅测量";
            baseHint.setText(QString("%5 %1 点  ·  试算 %6 帧  ·  跳过 %2  ·  间隔 %3 ms  ·  延迟 %4 ms")
                .arg(baseSession->accepted).arg(baseSession->skipped).arg(span,0,'f',0).arg(lag,0,'f',0).arg(baseSession->frameName()).arg(baseSession->previews));
            if(f.event=="start")
                log->add("时间匹配",QString("起点帧 %1 · %5 XYZ (mm)  %2  %3  %4")
                    .arg(f.deviceId).arg((*xyz)[0],0,'f',3).arg((*xyz)[1],0,'f',3).arg((*xyz)[2],0,'f',3).arg(baseSession->frameName()));
        }
        for(int i=trajectory.rowCount()-1;i>=0;--i){
            if(trajectory.item(i,0)->data(Qt::UserRole).toInt()!=f.index||
               trajectory.item(i,0)->data(Qt::UserRole+1).toBool()!=o.preview())continue;
            trajectory.item(i,6)->setText(text);
            if(xyz)for(int k=0;k<3;++k)trajectory.item(i,k+3)->setText(QString::number((*xyz)[k],'f',3));
            break;
        }
    });
    if(!baseSession->ioError.isEmpty()){
        if(mode==ExperimentMode::Cloud)stopRequested=true;
        else transfer->fail("坐标记录写入失败");
        syncStatus("write");
    }
    if(finishing&&!baseSession->pending()){
        // Avoid clearing the active robot callback while it is being invoked.
        finishing=false;
        QTimer::singleShot(0,this,[this]{finishExperiment();});
    }
}
void LivePanel::endBase(ExperimentSummary &result)
{
    if(!baseSession)return;
    syncTimer.stop();
    robotPanel->onMatrix={};robotPanel->onLoss={};robotPanel->requestMatrices(false);
    const auto &s=*baseSession;
    if(mode==ExperimentMode::Cloud){
        if(!s.ioError.isEmpty()){result.outcome=ExperimentSummary::Failure;result.message+=s.ioError;}
        cloud->saveMatches(result);
        baseSession.reset();
        baseHint.setText("立焊采集已结束 · 查看立焊点云页");
        return;
    }
    if(monitor){
        const bool saved=monitor->save(result.folder);
        const auto txt=monitor->summary()+(saved?" · 已保存":" · 记录不完整");
        cornerStatus.setText(txt);cornerStatus.setToolTip(txt);
        log->add("墙角分析",txt,saved?Severity::Info:Severity::Warning);
        result.message+=saved?" 终点分析见实验回放。":" 墙角记录不完整。";
        if(!saved&&result.outcome==ExperimentSummary::Success)result.outcome=ExperimentSummary::Notice;
        monitor.reset();
    }
    QString summary=QString("%3输出 %1 点，未匹配 %2 点").arg(s.accepted).arg(s.skipped).arg(s.frameName());
    if(s.previews)summary+=QString(" · 另试算 %1 帧").arg(s.previews);
    if(const auto *aux=s.companion()){
        summary+=QString(" · %1 %2 点，未匹配 %3 点").arg(aux->frameName()).arg(aux->accepted).arg(aux->skipped);
        if(!s.ioError.isEmpty())summary+=" · 记录失败";
        else if(QFileInfo::exists(QDir(result.folder).filePath("coordinates.csv")))summary+=" · 对照见 coordinates.csv";
        if(aux->skipped||!aux->accepted){
            if(result.outcome==ExperimentSummary::Success)result.outcome=ExperimentSummary::Notice;
            if(!aux->lastFault.isEmpty())summary+=" · "+alignment::explanation(aux->lastFault);
        }
    }
    baseHint.setText(summary);
    result.message+="  "+summary+"。";
    if(s.skipped||!s.accepted){
        if(result.outcome==ExperimentSummary::Success)result.outcome=ExperimentSummary::Notice;
        if(!lastSyncState.isEmpty()&&lastSyncState!="ok")result.message+=alignment::explanation(lastSyncState);
    }
    if(!s.ioError.isEmpty()){result.message+=s.ioError;result.outcome=ExperimentSummary::Failure;}
    QJsonObject endEvent;
    if(endDetector){
        if(!endDetector->confirmed()){
            if(result.outcome==ExperimentSummary::Failure)endDetector->cancel(receivedIndex,"采集失败");
            else if(markEndRequested)endDetector->cancel(receivedIndex,"已选择人工标记");
            else if(!lastSyncState.isEmpty()&&lastSyncState!="ok")endDetector->cancel(receivedIndex,alignment::explanation(lastSyncState));
            if(result.outcome==ExperimentSummary::Success&&!markEndRequested)result.outcome=ExperimentSummary::Notice;
        }
        const QString message=(endDetector->confirmed()?QString():QString("未自动确认终点 · "))+endDetector->state();
        if(result.outcome!=ExperimentSummary::Failure){
            log->add("跟踪统计",result.message);
            if(!markEndRequested)result.message=message;
            else result.message=message+"。 "+result.message;
        }else result.message=message+"。 "+result.message;
        if(!endDetector->confirmed())log->add("终点确认",message,Severity::Warning);
        if(!result.folder.isEmpty()&&!endDetector->save(result.folder)){
            result.message+=" 终点记录写入失败。";result.outcome=ExperimentSummary::Failure;
        }
        if(endDetector->confirmed())endEvent=endDetector->record();
        endDetector.reset();
    }
    if(!cameraDisplay&&s.userIndex<0)transfer->finish(result,endEvent,markEndRequested,stopRequested);
    baseSession.reset();
}
