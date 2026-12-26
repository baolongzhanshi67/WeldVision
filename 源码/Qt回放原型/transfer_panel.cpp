#include "transfer_panel.h"
#include <QNetworkProxy>

TransferPanel::TransferPanel(RunLog *logger,QLabel *header):log(logger),badge(header){
    auto *page=new QVBoxLayout(this);
    page->setContentsMargins(16,12,16,12);page->setSpacing(12);
    auto *top=new QHBoxLayout;
    auto *title=new QLabel("焊缝坐标与终点通知   /   TCP · WV1");
    title->setObjectName("section");top->addWidget(title);top->addStretch();
    self.setText("本机收发自检");self.setObjectName("wireTest");
    self.setToolTip("使用本机 TCP 模拟接收端和 3 个示例点，不连接外部地址");
    open.setText("打开发送记录");top->addWidget(&self);top->addWidget(&open);
    page->addLayout(top);
    auto *hint=new QLabel("首次使用请先自检。正式联调须由控制端提供兼容的 TCP 接收程序。此处只传基座 XYZ 和测量事件，不发运动指令。");
    hint->setWordWrap(true);page->addWidget(hint);
    auto *grid=new QGridLayout;
    mode.addItems({"本机模拟接收","外部控制端 TCP"});
    address.setPlaceholderText("接收程序的 IPv4 地址");address.setMaxLength(15);
    QSettings prefs(QStandardPaths::writableLocation(QStandardPaths::AppLocalDataLocation)+"/transfer.ini",QSettings::IniFormat);
    address.setText(prefs.value("address").toString());
    port.setRange(1,65535);port.setValue(prefs.value("port",9106).toInt());name.setMaxLength(64);
    name.setText("W001");
    auto field=[&](int c,QString label,QWidget *w){
        grid->addWidget(new QLabel(label),0,c);grid->addWidget(w,1,c);
    };
    field(0,"接收方式",&mode);field(1,"接收端 IP",&address);
    field(2,"TCP 端口",&port);field(3,"焊缝编号",&name);
    grid->setColumnStretch(1,2);grid->setColumnStretch(3,1);
    arm.setText("连接并启用一次");off.setText("断开发送");
    arm.setStyleSheet("QPushButton:enabled{background:#12695e;color:white;border:1px solid #12695e;}");
    grid->addWidget(&arm,1,4);grid->addWidget(&off,1,5);
    page->addLayout(grid);
    state.setWordWrap(true);state.setTextFormat(Qt::PlainText);page->addWidget(&state);
    stats.setObjectName("section");page->addWidget(&stats);
    table.setColumnCount(7);
    table.setHorizontalHeaderLabels({"序号","已确认消息","图像序号","X mm","Y mm","Z mm","往返 ms"});
    table.horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    table.verticalHeader()->hide();table.setAlternatingRowColors(true);
    table.setEditTriggers(QAbstractItemView::NoEditTriggers);page->addWidget(&table,1);
    auto *guide=new QLabel("握手通过后，回到「实时定位」选择基座输出，再点「起点精定位」或「实时跟踪」。仅自动确认的终点会通知接收端。每轮需重新启用，失败后不会自动重发。");
    guide->setWordWrap(true);page->addWidget(guide);
    server.setProxy(QNetworkProxy::NoProxy);
    connect(&server,&QTcpServer::newConnection,this,[this]{
        auto *peer=server.nextPendingConnection();
        if(!peer)return;
        server.close();
        receiver=peer;
        peer->setReadBufferSize(4097);
        peer->setSocketOption(QAbstractSocket::LowDelayOption,1);
        connect(peer,&QTcpSocket::readyRead,this,[this,peer,seq=0,points=0]()mutable{
            while(peer->canReadLine()){
                const auto m=QJsonDocument::fromJson(peer->readLine()).object();
                const auto t=m["type"].toString();
                bool ok=m["protocol"]=="WV1"&&m["session"].toString()==link.session()&&
                    m["seq"].toInteger(-1)==seq;
                if(seq==0)ok&=t=="hello";
                else if(seq==1)ok&=t=="begin"&&m["unit"]=="mm"&&m["coordinate_frame"]=="base";
                else if(t=="point"||t=="start")ok&=m["order"].toInt()==++points&&
                    m["x_mm"].isDouble()&&m["y_mm"].isDouble()&&m["z_mm"].isDouble();
                else if(t=="end")ok&=points>0&&m["order"].toInt()==points&&m["reason"]=="auto_end";
                else ok&=t=="finish"&&m["count"].toInt(-1)==points;
                auto a=QJsonObject{{"protocol","WV1"},{"session",m["session"]},{"seq",seq++},{"type","ack"},{"ok",ok}};
                peer->write(QJsonDocument(a).toJson(QJsonDocument::Compact)+'\n');
            }
        });
    });
    link.changed=[this]{refresh();};
    link.accepted=[this](const QJsonObject &obj,int ms){receive(obj,ms);};
    connect(&mode,&QComboBox::currentIndexChanged,this,[this]{refresh();});
    connect(&arm,&QPushButton::clicked,this,[this]{connectOnce(false);});
    connect(&self,&QPushButton::clicked,this,[this]{connectOnce(true);});
    connect(&off,&QPushButton::clicked,this,[this]{link.cancel("手动断开");});
    connect(&open,&QPushButton::clicked,this,[this]{
        QDesktopServices::openUrl(QUrl::fromLocalFile(QFileInfo(link.logPath()).absolutePath()));
    });
    refresh();
}
TransferPanel::~TransferPanel(){
    link.changed={};link.accepted={};
    closeServer();
}
void TransferPanel::closeServer(){
    server.close();
    if(receiver){receiver->disconnect(this);receiver->abort();receiver->deleteLater();receiver=nullptr;}
}
void TransferPanel::connectOnce(bool demo){
    if(link.busy()||measuring)return;
    closeServer();
    testing=demo;historical=false;
    sessionLabel=testing?"自检":!mode.currentIndex()?"本机":"外部";
    table.setRowCount(0);previous.clear();
    const bool local=demo||!mode.currentIndex();
    QHostAddress host=local?QHostAddress(QHostAddress::LocalHost):QHostAddress(address.text().trimmed());
    if(local&&!server.listen(QHostAddress::LocalHost,0)){
        state.setText("本机接收端无法启动 · "+server.errorString());return;
    }
    if(log)log->add("轨迹发送",demo?"本机收发自检":local?"本机模拟接收":"连接外部接收端 "+host.toString()+":"+QString::number(port.value()));
    link.open(host,local?server.serverPort():port.value(),demo?"SELFTEST":name.text(),demo);
}
void TransferPanel::refresh(){
    using L=wire::Link;
    const bool free=!link.busy()&&!measuring;
    arm.setEnabled(free);self.setEnabled(free);off.setEnabled(link.busy());
    name.setEnabled(free);mode.setEnabled(free);
    address.setEnabled(free&&mode.currentIndex());port.setEnabled(address.isEnabled());
    open.setEnabled(!link.logPath().isEmpty()&&QFileInfo::exists(link.logPath()));
    const auto phase=link.state();
    const bool bad=phase==L::Failed;
    const auto &prefix=sessionLabel;
    const auto summary=phase==L::Idle?QString("尚未启用发送"):prefix+" · "+link.message();
    state.setText(historical&&phase!=L::Idle?"上次记录 · "+summary:summary);
    state.setStyleSheet(QString("background:#e4eff3;padding:10px;font-weight:bold;color:%1;").arg(bad?"#ad3020":"#11695f"));
    stats.setText(QString("已确认坐标 %1 / %2    待确认消息 %3").arg(link.confirmed()).arg(link.count()).arg(link.queued()));
    if(badge){
        badge->setText(historical||phase==L::Idle?"发送关闭":phase==L::Streaming||phase==L::Draining?
            QString("%1 · 已收 %2/%3").arg(prefix).arg(link.confirmed()).arg(link.count()):
            bad?"发送中断 · 查看日志":phase==L::Ready?prefix+" · 发送就绪":summary);
        badge->setToolTip(historical?"本轮未启用轨迹发送":summary);
        badge->setStyleSheet(!historical&&bad?"color:#aa3122":"color:#12695e");
    }
    if(summary!=previous&&phase!=L::Idle&&log){
        previous=summary;log->add("轨迹发送",summary,bad?Severity::Error:Severity::Info);
    }
    if(!link.busy())closeServer();
    if(testing&&phase==L::Ready){
        const auto localFolder=QStandardPaths::writableLocation(QStandardPaths::AppLocalDataLocation)+"/transfer/"+link.session();
        QDir().mkpath(localFolder);
        link.begin(localFolder,false,1,"simulated");
        for(int i=1;i<=3;++i)link.point(i,100+i,100000000LL*i,100.+i,50.,300.);
        link.finish({},{{"event","auto_end"},{"confirmed",true},{"index",3},
                         {"target_ns",300000000},{"confirmation_index",8}});
    }
}
void TransferPanel::receive(const QJsonObject &item,int ms){
    const auto t=item["type"].toString();
    if(t=="hello"&&sessionLabel=="外部"){
        auto ini=QStandardPaths::writableLocation(QStandardPaths::AppLocalDataLocation)+"/transfer.ini";
        QSettings prefs(ini,QSettings::IniFormat);
        prefs.setValue("address",address.text().trimmed());
        prefs.setValue("port",port.value());
    }
    const auto title=t=="hello"?"协议握手":t=="begin"?"开始测量":t=="point"?
        (item["gap"].toBool()?"轨迹点 · 间断":"轨迹点"):t=="start"?"精起点":t=="end"?"自动终点":"普通结束";
    auto val=[&](QString key){return item[key].isDouble()?QString::number(item[key].toDouble(),'f',3):QString();};
    QStringList row{QString::number(item["seq"].toInt()),title,item["index"].toVariant().toString(),
                    val("x_mm"),val("y_mm"),val("z_mm"),QString::number(ms)};
    if(table.rowCount()>=150)table.removeRow(0);
    int n=table.rowCount();table.insertRow(n);
    for(int c=0;c<row.size();++c)table.setItem(n,c,new QTableWidgetItem(row[c]));
    table.scrollToBottom();
}
bool TransferPanel::canRun(int outputMode){
    return !link.busy()||(!testing&&link.state()==wire::Link::Ready&&outputMode!=0);
}
void TransferPanel::setMeasuring(bool value){
    if(value&&!link.busy())historical=true;
    measuring=value;refresh();
}
void TransferPanel::begin(const ExperimentSettings &cfg){
    requested=link.state()==wire::Link::Ready&&!testing;
    if(!requested)return;
    starting=cfg.mode==ExperimentMode::FindStart;
    toolNumber=cfg.calibration->eye->tool;
    clockName=cfg.timeSource==alignment::Source::CameraClock?"timestamp_latch":"host_arrival_estimate";
}
void TransferPanel::openLog(const QString &folder){
    if(requested&&link.state()==wire::Link::Ready)link.begin(folder,starting,toolNumber,clockName);
}
void TransferPanel::sendPoint(const alignment::Output &o){
    if(!requested||!o.base||o.status!="ok"||o.input.probe||o.preview()||!o.stateNote().isEmpty())return;
    const auto &v=o.input;
    link.point(v.index,v.deviceId,v.time.target,(*o.base)[0],(*o.base)[1],(*o.base)[2]);
}
void TransferPanel::fail(const QString &reason){
    if(requested)link.cancel(reason);
}
void TransferPanel::finish(ExperimentSummary &result,const QJsonObject &end,bool manual,bool stopped){
    if(!requested)return;
    if(result.outcome==ExperimentSummary::Failure||link.state()==wire::Link::Ready)link.cancel("采集或记录失败");
    else link.finish(starting?(link.count()?"start_found":"no_start"):manual?"manual":stopped?"stop":"limit",end);
    if(link.state()==wire::Link::Failed){
        result.message+=" 轨迹发送中断。";
        if(result.outcome==ExperimentSummary::Success)result.outcome=ExperimentSummary::Notice;
    }
    requested=false;
}
