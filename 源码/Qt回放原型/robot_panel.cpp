#include "robot_panel.h"
#include "robot_reader.h"
#include <cmath>

namespace {
QLabel *heading(const QString &title)
{
    auto *label=new QLabel(title);
    label->setObjectName("section");
    return label;
}
QString robotPath()
{
    return QStandardPaths::writableLocation(QStandardPaths::AppLocalDataLocation)+"/robot";
}
QString modeName(quint32 bits)
{
    switch(bits&224u){
    case 32:return "示教模式";
    case 64:return "执行模式";
    case 128:return "远程模式";
    default:return (bits&224u)?"模式位冲突":"模式未报告";
    }
}
}

RobotPanel::RobotPanel(RunLog *logger,QLabel *indicator):log(logger),header(indicator)
{
    folder=robotPath();
    auto *page=new QVBoxLayout(this);
    page->setContentsMargins(16,12,16,12);
    page->setSpacing(10);
    auto *top=new QHBoxLayout;
    top->addWidget(heading("新松机器人   /   只读监测"));
    top->addStretch();
    auto *openFolder=new QPushButton("打开位姿记录");
    top->addWidget(&checkButton);
    top->addWidget(openFolder);
    page->addLayout(top);
    checkButton.setText("检查本机 SDK");
    checkButton.setToolTip("仅检查本机运行库、配置和授权，不连接控制器");
    checkButton.setObjectName("robotCheck");
    auto *settings=new QGridLayout;
    settings->setHorizontalSpacing(12);
    address.setObjectName("robotIp");
    address.setPlaceholderText("填写控制器 IPv4 地址");
    address.setMaxLength(15);
    address.setMinimumWidth(178);
    port.setObjectName("robotPort");
    port.setRange(1,65535);
    port.setToolTip("9999 为新松手册示例，请核对控制柜配置");
    tool.setObjectName("robotTool");
    tool.setRange(1,32);
    tool.setToolTip("查询指定工具的末端位姿。请与示教器核对工具号，此处不会切换机器人的工具。");
    period.setObjectName("robotPeriod");
    period.setRange(200,5000);
    period.setSingleStep(50);
    period.setToolTip("每轮读取完成后等待的时间，实际周期还包含通信耗时");
    QSettings prefs(folder+"/connection.ini",QSettings::IniFormat);
    address.setText(prefs.value("address").toString());
    port.setValue(prefs.value("port",9999).toInt());
    tool.setValue(prefs.value("tool",1).toInt());
    period.setValue(prefs.value("period",250).toInt());
    const auto field=[&](int c,QString title,QWidget *w){
        settings->addWidget(new QLabel(title),0,c);
        settings->addWidget(w,1,c);
    };
    field(0,"控制器 IP", &address);
    field(1,"UDP 端口",&port);
    field(2,"基座系工具号",&tool);
    field(3,"读取间隔（ms）",&period);
    settings->setColumnStretch(0,3);
    for(int i=1;i<4;++i)settings->setColumnStretch(i,1);
    connectButton.setObjectName("robotConnect");
    connectButton.setText("连接并读取");
    connectButton.setStyleSheet("QPushButton:enabled{background:#12695e;color:white;border:1px solid #12695e;}");
    disconnectButton.setText("断开连接");
    disconnectButton.setObjectName("robotDisconnect");
    disconnectButton.setEnabled(false);
    settings->addWidget(&connectButton,1,4);
    settings->addWidget(&disconnectButton,1,5);
    page->addLayout(settings);
    info.setWordWrap(true);
    info.setTextFormat(Qt::PlainText);
    info.setObjectName("robotMessage");
    page->addWidget(&info);

    auto *body=new QHBoxLayout;
    auto *position=new QFrame;
    auto *status=new QFrame;
    for(auto f:{position,status}){
        f->setObjectName("readout");
        f->setStyleSheet("QFrame#readout{background:white;border:1px solid #d4e1e8;border-radius:5px;}");
    }
    auto *pose=new QGridLayout(position);
    pose->setContentsMargins(16,14,16,14);
    display.setObjectName("robotDisplay");
    display.addItem("工具末端 · 世界系待核对","current");
    display.addItem("工具末端 · 基座系","base");
    display.addItem("工具末端 · 用户系","user");
    display.addItem("用户坐标系参数","frame");
    userIndex.setObjectName("robotUserIndex");
    userIndex.setRange(0,128);
    userIndex.setValue(1);
    userIndex.setMinimumWidth(105);
    userIndex.setToolTip("按现场用户坐标系号查询，不切换控制器坐标系");
    auto *selector=new QHBoxLayout;
    selector->addWidget(&display);
    selector->addStretch();
    selector->addWidget(&toolLabel);
    selector->addWidget(&userIndex);
    pose->addLayout(selector,0,0,1,3);
    displayNote.setObjectName("robotDisplayNote");
    displayNote.setWordWrap(true);
    pose->addWidget(&displayNote,5,0,1,3);
    const QStringList names{"X   mm","Y   mm","Z   mm","Rx   °","Ry   °","Rz   °"};
    for(int i=0;i<6;++i){
        const int row=1+(i/3)*2,col=i%3;
        pose->setColumnStretch(col,1);
        auto *name=new QLabel(names[i]);
        name->setStyleSheet("color:#516c80;");
        pose->addWidget(name,row,col);
        values[i].setObjectName("robotValue"+QString::number(i));
        values[i].setStyleSheet("font: bold 22px 'Consolas';color:#134868;");
        values[i].setTextInteractionFlags(Qt::TextSelectableByMouse);
        pose->addWidget(&values[i],row+1,col);
    }
    auto *state=new QVBoxLayout(status);
    state->setContentsMargins(16,14,16,14);
    state->addWidget(heading("控制器状态"));
    mode.setObjectName("robotMode");
    mode.setStyleSheet("font: bold 19px 'Microsoft YaHei UI';color:#134868;");
    state->addWidget(&mode);
    flags.setObjectName("robotFlags");
    flags.setWordWrap(true);
    state->addWidget(&flags);
    raw.setObjectName("robotBits");
    state->addWidget(&raw);
    body->addWidget(position,3);
    body->addWidget(status,2);
    page->addLayout(body,1);

    auto *stats=new QHBoxLayout;
    count.setObjectName("robotCount");
    stats->addWidget(&count);
    stats->addStretch();
    stats->addWidget(&received);
    stats->addStretch();
    stats->addWidget(&timing);
    page->addLayout(stats);
    fileInfo.setObjectName("robotFile");
    fileInfo.setTextInteractionFlags(Qt::TextSelectableByMouse);
    fileInfo.setText("连接后自动按会话保存 CSV，时间取自本机。");
    page->addWidget(&fileInfo);
    auto *hint=new QLabel("手眼标定使用用户系（现场全局），请核对用户系号和工具号。实时定位的基座输出和 CSV 主列仍为基座系。");
    hint->setWordWrap(true);
    hint->setStyleSheet("color:#526e81;");
    page->addWidget(hint);
    clearReadings();
    count.setText("有效记录  0");
    const auto updateView=[this]{
        const auto source=display.currentData().toString();
        const bool indexed=source=="frame"||source=="user";
        userIndex.setVisible(indexed);
        toolLabel.setText(indexed?"用户系号":source=="base"?QString("工具 %1").arg(tool.value()):QString("当前工具"));
        for(auto &v:values)v.setText("—");
        displayNote.setText(source=="frame"?"ReadUserCoord_RPY · 坐标系定义，不表示焊枪位置":
                            source=="user"?"ReadPOSE_RPY2 · 示教器当前工具在指定用户系下的位姿":
                            source=="base"?"ReadPOSE_RPY2 · 使用上方基座系工具号":
                            "ReadPOSE_RPY · 请与示教器「世界位置 Rpy」核对");
    };
    updateView();
    connect(&tool,&QSpinBox::valueChanged,this,updateView);
    connect(&display,&QComboBox::currentIndexChanged,this,updateView);
    connect(&userIndex,&QSpinBox::valueChanged,this,updateView);
    const auto missing=robot::missingRuntime();
    showState("未连接",missing.isEmpty()?"可先检查本机 SDK。端口 9999 为示例值，请按现场设置填写。":"程序目录缺少 "+missing,!missing.isEmpty());

    connect(openFolder,&QPushButton::clicked,this,[this]{
        if(!QDir().mkpath(folder)||!QDesktopServices::openUrl(QUrl::fromLocalFile(folder)))
            log->add("机器人通信","无法打开 "+folder,Severity::Warning);
    });
    connect(&connectButton,&QPushButton::clicked,this,[this]{begin(false);});
    connect(&checkButton,&QPushButton::clicked,this,[this]{begin(true);});
    connect(&disconnectButton,&QPushButton::clicked,this,[this]{shutdown();});
    for(auto timer:{&watchdog,&poll,&stale})timer->setSingleShot(true);
    poll.setTimerType(Qt::PreciseTimer);
    connect(&poll,&QTimer::timeout,this,[this]{request();});
    connect(&stale,&QTimer::timeout,this,[this]{
        if(!stopping && !failed){
            clearReadings();
            showState("等待应答","读取延迟，已清空过期位姿。",true);
            log->add("机器人通信","超过 1.5 秒未收到本次读取结果。",Severity::Warning);
        }
    });
    connect(&watchdog,&QTimer::timeout,this,[this]{
        fail("新松 SDK 响应超时，已结束本次通信。请检查网络和控制器。");
        reader.kill();
    });
    connect(&reader,&QProcess::readyReadStandardOutput,this,[this]{consume();});
    connect(&reader,&QProcess::readyReadStandardError,this,[this]{reader.readAllStandardError();});
    connect(&reader,&QProcess::errorOccurred,this,[this](QProcess::ProcessError e){
        if(e==QProcess::FailedToStart){
            fail("无法启动只读通信进程。"+reader.errorString());
            finished();
        }
    });
    connect(&reader,&QProcess::finished,this,[this](int,QProcess::ExitStatus){
        consume();
        if(!success && !failed)fail("只读通信进程意外退出，请检查新松 SDK、配置和授权。");
        finished();
    });
    connect(qApp,&QCoreApplication::aboutToQuit,this,[this]{
        if(reader.state()!=QProcess::NotRunning)shutdown();
    });
}

RobotPanel::~RobotPanel()
{
    reader.disconnect(this);
    if(reader.state()!=QProcess::NotRunning){
        reader.closeWriteChannel();
        if(!reader.waitForFinished(1800)){reader.kill();reader.waitForFinished(500);}
    }
}

void RobotPanel::clearReadings()
{
    matrixSample={};
    if(onLoss)onLoss();
    for(auto &v:values)v.setText("—");
    mode.setText("—");
    flags.setText("等待有效状态");
    raw.setText("状态字   —");
    received.setText("主机接收   —");
    timing.setText("本轮耗时   —");
}

void RobotPanel::showState(const QString &state,const QString &message,bool alarm)
{
    if(header)header->setText("机械臂 · "+state);
    info.setText(message);
    info.setStyleSheet(alarm?"background:#fff1e8;color:#9b321c;padding:8px;":"background:#dfedf2;color:#1b475d;padding:8px;");
}

void RobotPanel::begin(bool check)
{
    if(reader.state()!=QProcess::NotRunning)return;
    const auto ip=address.text().trimmed();
    if(!check && !robot::validAddress(ip)){
        showState("未连接","请填写控制器的有效 IPv4 地址。",true);
        log->add("机器人通信","控制器地址为空或格式错误。",Severity::Warning);
        return;
    }
    checking=check;
    failed=stopping=success=waiting=false;
    previous.reset();
    clearReadings();
    samples=0;
    count.setText("有效记录  0");
    fileInfo.setText(check?"本机检查不产生位姿记录。":"首次读取成功后开始记录。");
    fileInfo.setToolTip({});
    for(QWidget *w:std::array<QWidget*,6>{&address,&port,&tool,&period,&connectButton,&checkButton})w->setEnabled(false);
    disconnectButton.setEnabled(!check);
    endpoint=QString("%1:%2 · 基座系工具 %3 · 间隔 %4 ms").arg(ip).arg(port.value()).arg(tool.value()).arg(period.value());
    const auto msg=check?QString("正在检查本机 SDK，未连接控制器。"):"正在连接 "+endpoint;
    log->add("机器人通信",msg);
    showState(check?"检查中":"连接中",msg);
    QStringList args{"--siasun-reader"};
    if(check)args<<"check";
    else args<<ip<<QString::number(port.value())<<QString::number(tool.value());
    reader.setWorkingDirectory(QCoreApplication::applicationDirPath());
    watchdog.start(8000);
    reader.start(QCoreApplication::applicationFilePath(),args);
}

void RobotPanel::request()
{
    if(stopping || failed || waiting || reader.state()!=QProcess::Running)return;
    waiting=true;
    watchdog.start(6000);
    stale.start(1500);
    QByteArray command=wantMatrix?"matrix":"read";
    if(eyeUser>=0)command=(paired?"both user ":"eye user ")+QByteArray::number(eyeUser);
    else{
        const auto source=display.currentData().toByteArray();
        if(source!="base")command+=' '+source;
        if(source=="frame"||source=="user")command+=' '+QByteArray::number(userIndex.value());
    }
    command+='\n';
    if(reader.write(command)!=command.size())fail("无法向只读进程提交查询。");
}

void RobotPanel::consume()
{
    while(reader.canReadLine()){
        const auto line=reader.readLine();
        if(!line.startsWith("WV_ROBOT "))continue;
        const auto r=QJsonDocument::fromJson(line.mid(9)).object();
        const auto kind=r["kind"].toString();
        if(failed)continue;
        if(kind=="error"){fail(r["message"].toString());continue;}
        if(kind=="closed" || kind=="checked"){
            success=true;
            continue;
        }
        if(stopping)continue;
        if(kind=="ready"){
            showState("核对中","已取得连接 ID，正在核对状态与位姿。");
            request();
        }else if(kind=="sample" && waiting){
            waiting=false;
            stale.stop();
            watchdog.stop();
            receive(r);
            if(!failed)poll.start(period.value());
        }else fail("通信进程返回了未知消息。");
    }
}

void RobotPanel::receive(const QJsonObject &r)
{
    const auto p=r["pose"].toArray();
    const auto code=r["bits"].toInteger(-1);
    if(p.size()!=6 || code<0 || code>0xffffffffLL){fail("位姿或状态数据不完整。");return;}
    for(auto v:p)if(!v.isDouble()||!std::isfinite(v.toDouble())){fail("位姿无效。");return;}
    const quint32 bits=quint32(code);
    if(!samples){
        QSettings prefs(folder+"/connection.ini",QSettings::IniFormat);
        prefs.setValue("address",address.text().trimmed());
        prefs.setValue("port",port.value());
        prefs.setValue("tool",tool.value());
        prefs.setValue("period",period.value());
        log->add("机器人通信","状态和位姿读取成功。"+endpoint);
        openRecord();
    }
    ++samples;
    if(wantMatrix&&r.contains("matrixEnd")&&r["matrix_user"].toInt(-1)==eyeUser&&r.contains("base_sample")==paired){
        matrixSample=r;
        if(eyeUser>=0){
            // Only the two user-frame readings belong to this eye session.
            matrixSample["pose"]=r["displayValues"];
            matrixSample["poseTime"]=r["displayTime"];
            matrixSample["poseStart"]=r["userPoseStart"];
            matrixSample["mword"]=r["userWord"];
        }
        for(auto key:{"display","displayValues","displayError","displayTime","userIndex"})matrixSample.remove(key);
        matrixSample["tool"]=tool.value();
        matrixSample["controller"]=controller();
        matrixSample["seq"]=samples;
        if(onMatrix)onMatrix(matrixSample);
    }
    // A response can belong to the selection from before the operator switched views.
    const auto source=r["display"].toString("base");
    const bool showBase=paired&&display.currentData().toString()=="base";
    const bool matching=showBase||(source==display.currentData().toString() &&
        (!(source=="user"||source=="frame")||r["userIndex"].toInt(-1)==userIndex.value()));
    QString warning;
    if(matching){
        const auto data=(showBase||source=="base")?p:r["displayValues"].toArray();
        if(!showBase)warning=r["displayError"].toString();
        if(warning.isEmpty()&&data.size()!=6)warning="所选显示数据不完整";
        for(int i=0;i<6;++i)
            values[i].setText(warning.isEmpty()?QString::number(data[i].toDouble(),'f',3):QString("—"));
    }
    mode.setText(modeName(bits));
    flags.setText(QString("%1　%2　%3\n%4　%5")
        .arg(bits&1?"已上电":"未上电",bits&2?"暂停":"未暂停",bits&4?"急停触发":"急停未置位",
             bits&8?"作业运行":"作业未运行",bits&16?"机体运动":"机体静止"));
    raw.setText(QString("状态字   %1   /   0x%2").arg(bits).arg(bits,2,16,QChar('0')));
    if(!previous || *previous!=bits){
        log->add("机器人通信",QString("状态 %1  %2").arg(bits).arg(robot::statusText(bits)),bits&4?Severity::Warning:Severity::Info);
        previous=bits;
    }
    const auto t=QDateTime::fromString(r["displayTime"].toString(r["poseTime"].toString()),Qt::ISODateWithMs).toLocalTime();
    received.setText("主机接收  "+t.toString("HH:mm:ss.zzz"));
    timing.setText(QString("本轮耗时  %1 ms").arg(r["totalUs"].toDouble()/1000,0,'f',1));
    count.setText(QString("有效读取  %1").arg(samples));
    QString message=bits&4?"控制器报告急停，当前仅监测。":"只读连接正常   ·   "+endpoint;
    if(!warning.isEmpty())message=(bits&4?QString("控制器报告急停。"):QString())+"所选显示不可用，"+warning;
    showState("已连接",message,(bits&4)||!warning.isEmpty());
    if(csv.isOpen())writeRecord(r);
}

void RobotPanel::shutdown()
{
    if(stopping || failed || reader.state()==QProcess::NotRunning)return;
    stopping=true;
    poll.stop();
    stale.stop();
    disconnectButton.setEnabled(false);
    clearReadings();
    showState("断开中","正在释放通信连接。");
    reader.closeWriteChannel();
    watchdog.start(3500);
}

void RobotPanel::fail(const QString &why)
{
    if(failed)return;
    failed=true;
    poll.stop();
    stale.stop();
    clearReadings();
    disconnectButton.setEnabled(false);
    showState("未连接",why,true);
    log->add("机器人通信",why,Severity::Error);
    if(reader.state()!=QProcess::NotRunning){
        reader.closeWriteChannel();
        watchdog.start(2500);
    }
}

void RobotPanel::finished()
{
    poll.stop();
    watchdog.stop();
    stale.stop();
    csv.close();
    if(onLoss)onLoss();
    if(!failed){
        const auto message=checking?QString("本机 SDK 初始化和释放成功。尚未连接控制器。"):
             QString("已断开连接，共读取 %1 组有效数据。").arg(samples);
        showState("未连接",message);
        log->add("机器人通信",message);
    }
    for(QWidget *w:std::array<QWidget*,6>{&address,&port,&tool,&period,&connectButton,&checkButton})w->setEnabled(true);
    disconnectButton.setEnabled(false);
}

void RobotPanel::recordError()
{
    csv.close();
    fileInfo.setText("CSV 写入失败，本次继续显示位姿。请检查磁盘空间和目录权限。");
    log->add("机器人通信",fileInfo.text()+" "+folder,Severity::Error);
}

void RobotPanel::openRecord()
{
    const auto filename=QDateTime::currentDateTime().toString("'pose_'yyyyMMdd_HHmmss_zzz_")+
        QUuid::createUuid().toString(QUuid::WithoutBraces).left(8)+".csv";
    csv.setFileName(folder+'/'+filename);
    const QByteArray head="seq,controller_ip,udp_port,tool,frame,interval_ms,host_request_utc,host_status_utc,host_pose_request_utc,host_pose_utc,status_us,total_us,status_bits,power,paused,estop,job_running,moving,teach,play,remote,x_mm,y_mm,z_mm,rx_deg,ry_deg,rz_deg,mword,display_source,user_index,display_time_utc,display_x_mm,display_y_mm,display_z_mm,display_rx_deg,display_ry_deg,display_rz_deg\n";
    if(!QDir().mkpath(folder)||!csv.open(QIODevice::WriteOnly|QIODevice::NewOnly)||csv.write(head)!=head.size()||!csv.flush()){
        recordError();
        return;
    }
    fileInfo.setText("自动记录   ·   "+filename);
    fileInfo.setToolTip(QDir::toNativeSeparators(csv.fileName()));
    log->add("机器人通信","位姿记录 "+QDir::toNativeSeparators(csv.fileName()));
}

void RobotPanel::writeRecord(const QJsonObject &r)
{
    QStringList fields{QString::number(samples),address.text().trimmed(),QString::number(port.value()),
                       QString::number(tool.value()),"base",QString::number(period.value())};
    for(auto key:{"request","statusTime","poseStart","poseTime"})fields<<r[key].toString();
    for(auto key:{"statusUs","totalUs","bits"})fields<<QString::number(r[key].toInteger());
    for(int i=0;i<8;++i)fields<<QString::number((r["bits"].toInteger()>>i)&1);
    for(const auto &value:r["pose"].toArray())fields<<QString::number(value.toDouble(),'g',9);
    fields<<QString::number(r["mword"].toInt());
    const auto source=r["display"].toString("base");
    fields<<source<<(r.contains("userIndex")?QString::number(r["userIndex"].toInt()):QString())
          <<r["displayTime"].toString(r["poseTime"].toString());
    const auto shown=source=="base"?r["pose"].toArray():r["displayValues"].toArray();
    for(int i=0;i<6;++i)fields<<(shown.size()==6?QString::number(shown[i].toDouble(),'g',9):QString());
    const auto bytes=(fields.join(',')+'\n').toUtf8();
    if(csv.write(bytes)!=bytes.size() || !csv.flush())recordError();
}
