#include "eye_dialog.h"
#include "calibration_parts.h"
#include "board_fields.h"
#include "hand_eye.h"
#include "plane_fit.h"
#include "image_preview.h"
#include <QtConcurrentRun>
#include <QDesktopServices>
#include <QJsonDocument>
#include <QSaveFile>
#include <cmath>

namespace {
using eye::Pose;
struct Session {
    cv::Size corners;
    double pitch=0;
    int tool=0;
    QString controller,path;
    int user=-1; // -1 is reserved for legacy base-frame recordings.
    QString frame() const {return user<0?QString("基座系"):QString("用户系 %1（现场全局）").arg(user);}
};
struct Shot {
    QString id,error;
    QJsonObject before,after;
    qint64 hostMs=0;
    BoardPose board;
    eye::Pair pair;
};
struct Batch {
    Session session;
    std::vector<Shot> shots;
    QString error;
};
QString stamp(){return QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss_zzz_")+QUuid::createUuid().toString(QUuid::Id128).left(6);}
QString num(double x){return QString::number(x,'f',3);}
QString xyz(cv::Vec3d v){return QString("%1   %2   %3").arg(num(v[0]),num(v[1]),num(v[2]));}
void ensure(bool condition,const char *why){if(!condition)throw std::runtime_error(why);}
void saveJson(QString file,const QJsonObject &fields){
    QSaveFile f(file);
    const auto data=QJsonDocument(fields).toJson();
    ensure(f.open(QIODevice::WriteOnly)&&f.write(data)==data.size()&&f.commit(),"写入失败，请检查目录权限和磁盘空间。");
}
qint64 ms(const QJsonObject &o,const char *field){
    const auto t=QDateTime::fromString(o[field].toString(),Qt::ISODateWithMs);
    ensure(t.isValid(),"没有有效的主机查询时间。");
    return t.toMSecsSinceEpoch();
}
Pose checked(const QJsonObject &o,const Session &s){
    if(o.contains("matrixError"))throw std::runtime_error(o["matrixError"].toString().toStdString());
    ensure(o["tool"].toInt()==s.tool&&o["controller"].toString()==s.controller,"工具号或控制器不一致。");
    const auto bits=o["bits"].toInteger(-1);
    ensure(bits>=0&&!(bits&16)&&!(bits&4),"机器人报告运动或急停，请等待现场人员核对状态。");
    const auto begin=ms(o,"request"),end=ms(o,"matrixEnd");
    ensure(begin<=ms(o,"matrixStart")&&ms(o,"matrixStart")<=end&&end-begin<=1200,"本轮机器人读取延迟过大。");
    if(s.user>=0){
        ensure(o["matrix_user"].toInt(-1)==s.user&&o["active_tool"].toInt(-1)==s.tool&&
               !o.contains("base_from_tool"),"用户系号或工具号不符，禁止混用不同参考系的位姿。");
    }else ensure(!o.contains("matrix_user")&&!o.contains("user_from_tool"),"旧基座记录中出现用户系位姿。");
    Pose p=eye::matrix(o[s.user>=0?"user_from_tool":"base_from_tool"]);
    const auto values=o["pose"].toArray();
    ensure(values.size()==6,"缺少 TCP 读数。");
    for(int i=0;i<3;++i)ensure(values[i].isDouble()&&std::abs(values[i].toDouble()-p(i,3))<=.1,
        "两次 TCP 位置读数不一致，请确认已停稳。");
    return p;
}
Pose bracket(const Shot &shot,const Session &s){
    const auto p=checked(shot.before,s),q=checked(shot.after,s);
    const auto pre=ms(shot.before,"matrixEnd"),post=ms(shot.after,"request");
    ensure(pre<shot.hostMs&&post>shot.hostMs&&ms(shot.after,"matrixEnd")-pre<3500,
           "图像未被两次新鲜的静止位姿包围，请保持静止并重拍。");
    eye::checkStill(p,q);
    return p;
}
Shot process(Shot shot,QImage im,CameraCalibration cam,Session s)
{
    try{
        shot.pair.referenceFromTool=bracket(shot,s);
        ensure(!im.isNull()&&im.size()==QSize(cam.width,cam.height),"缺图或图像尺寸与内参不一致。");
        im=im.convertToFormat(QImage::Format_Grayscale8);
        cv::Mat off(im.height(),im.width(),CV_8UC1,im.bits(),im.bytesPerLine());
        shot.board=findEyeBoard(off,cam,s.corners,s.pitch);
        shot.pair.cameraFromBoard=shot.board.cameraFromBoard;
    }catch(const std::exception &e){shot.error=QString::fromUtf8(e.what());}
    return shot;
}
QJsonObject manifest(const CameraCalibration &cam,const Session &s){
    auto o=calibrationOutputFields(cam);o.remove("hand_eye");
    o["type"]=s.user<0?"WeldVision/static-hand-eye/1":"WeldVision/static-hand-eye/2";
    if(s.user>=0){o["reference_frame"]="user";o["user_index"]=s.user;}
    o["columns"]=s.corners.width;o["rows"]=s.corners.height;o["square_mm"]=s.pitch;
    o["controller"]=s.controller;o["tool"]=s.tool;
    return o;
}
Batch restore(QString folder,CameraCalibration cam)
{
    Batch b;
    try{
        QDir dir(folder);
        const auto o=readCameraCalibrationFile(dir.filePath("hand_session.json"));
        const auto saved=parseCameraCalibration(o);
        const bool user=o["type"]=="WeldVision/static-hand-eye/2";
        ensure((user||o["type"]=="WeldVision/static-hand-eye/1")&&saved.serial==cam.serial&&saved.width==cam.width&&saved.height==cam.height&&
               cv::norm(saved.intrinsic-cam.intrinsic)<1.e-7&&saved.distortion==cam.distortion,"目录类型、相机或内参不符。");
        b.session={{o["columns"].toInt(),o["rows"].toInt()},o["square_mm"].toDouble(),o["tool"].toInt(),o["controller"].toString(),folder};
        if(user){
            b.session.user=o["user_index"].toInt(-1);
            ensure(o["reference_frame"]=="user"&&b.session.user>=0&&b.session.user<=128,"采集目录的用户坐标系信息无效。");
        }else ensure(!o.contains("user_index")&&!o.contains("reference_frame"),"旧采集目录的参考系标识冲突。");
        const auto &s=b.session;
        ensure(s.corners.width>=3&&s.corners.width<=40&&s.corners.height>=3&&s.corners.height<=40&&s.pitch>=.01&&s.pitch<=500&&
            !s.controller.isEmpty()&&s.tool>=1&&s.tool<=32,"采集目录的棋盘或工具信息不完整。");
        const auto files=dir.entryList({"*_pose.json"},QDir::Files,QDir::Name);
        ensure(!files.isEmpty()&&files.size()<=200,"请选择有 1 至 200 组记录的手眼采集目录。");
        for(const auto &f:files){
            Shot shot;shot.id=f.chopped(10);
            try{
                auto record=readCameraCalibrationFile(dir.filePath(f));
                ensure(record["id"].toString()==shot.id,"图像与位姿编号不一致。");
                shot.before=record["before"].toObject();shot.after=record["after"].toObject();shot.hostMs=record["host_ms"].toInteger();
                shot=process(shot,QImage(dir.filePath(shot.id+".png")),cam,s);
            }catch(const std::exception &e){shot.error=QString::fromUtf8(e.what());}
            b.shots.push_back(std::move(shot));
        }
    }catch(const std::exception &e){b.error=QString::fromUtf8(e.what());}
    return b;
}

class EyeDialog : public QDialog {
public:
    EyeDialog(QWidget *parent,RobotPanel *robot,const CameraCalibration &camera,
              const std::array<std::optional<cv::Vec4d>,2> &planes,ExperimentSettings cfg,RunLog *l)
        :QDialog(parent),robot(robot),cam(camera),lasers(planes),settings(cfg),log(l)
    {
        setWindowTitle("机械臂手眼标定   /   相机随臂 · 静态采集");resize(1090,690);
        auto *root=new QVBoxLayout(this);
        root->setContentsMargins(16,14,16,14);
        auto *bar=new QHBoxLayout;root->addLayout(bar);
        addBoardFields(*bar,nx,ny,pitch);
        bar->addStretch();bar->addWidget(&load);bar->addWidget(&browse);
        auto *body=new QHBoxLayout;root->addLayout(body,1);
        auto *left=new QVBoxLayout;body->addLayout(left,6);
        left->addWidget(&image,1);left->addWidget(image.viewTools());
        caption.setWordWrap(true);left->addWidget(&caption);
        auto *right=new QVBoxLayout;body->addLayout(right,5);
        for(auto *label:{&identity,&state,&count,&caption,&message}){
            label->setWordWrap(true);label->setTextFormat(Qt::PlainText);
            label->setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Preferred);
        }
        identity.setStyleSheet("font-weight:bold;color:#165f75");
        right->addWidget(&identity);
        auto *ref=new QHBoxLayout;
        userNumber.setObjectName("eyeUserIndex");
        userNumber.setRange(0,128);
        userNumber.setValue(robot->userNumber());
        userNumber.setMinimumWidth(112);
        userNumber.setToolTip("使用示教器当前工具在该用户系下的完整位姿。请与现场全局坐标系号核对。");
        refLabel.setText("用户系号（现场全局）");
        ref->addWidget(&refLabel);ref->addWidget(&userNumber);ref->addStretch();
        right->addLayout(ref);
        auto *text=new QLabel("固定棋盘，关两条激光。请现场人员用示教器换姿态。\n每次停稳后采一组，直到提示已保存再改变姿态。");
        text->setWordWrap(true);right->addWidget(text);
        state.setMinimumHeight(42);right->addWidget(&state);
        auto *actions=new QHBoxLayout;
        actions->addWidget(&preview);actions->addWidget(&snap,1);
        right->addLayout(actions);
        snap.setObjectName("eyeCapture");preview.setObjectName("eyePreview");solve.setObjectName("eyeSolve");
        snap.setStyleSheet("QPushButton:enabled{background:#12687a;color:white;font-weight:600;padding:7px;border-radius:4px}");
        right->addWidget(&count);
        table.setColumnCount(5);table.setHorizontalHeaderLabels({"采用","组号","棋盘 Z","误差 px","留出 mm"});
        table.setSelectionBehavior(QAbstractItemView::SelectRows);
        table.setSelectionMode(QAbstractItemView::SingleSelection);
        table.setEditTriggers(QAbstractItemView::NoEditTriggers);
        table.setAlternatingRowColors(true);table.verticalHeader()->hide();
        table.horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
        table.setObjectName("eyeRecords");right->addWidget(&table,1);
        auto *last=new QHBoxLayout;last->addWidget(&solve,1);last->addWidget(&quit);right->addLayout(last);
        message.setMinimumHeight(58);root->addWidget(&message);
        for(auto *button:findChildren<QPushButton*>())button->setAutoDefault(false);
        connect(&quit,&QPushButton::clicked,this,&QDialog::reject);
        connect(&preview,&QPushButton::clicked,this,[this]{
            if(streaming){stop=true;resetShot();sync();return;}
            begin();
        });
        connect(&snap,&QPushButton::clicked,this,[this]{
            started=QDateTime::currentMSecsSinceEpoch();phase=Before;shot={};sync();
            note("正在核对拍照前后的静止位姿。请保持机械臂和棋盘不动。");
        });
        connect(&live,&QFutureWatcher<ExperimentSummary>::finished,this,[this]{
            this->robot->requestMatrices(false);streaming=false;fresh=false;resetShot();
            auto r=live.result();
            if(r.outcome==ExperimentSummary::Failure)note(r.message,true);
            else if(!streamError.isEmpty())note(streamError,true);
            else note("预览已停止。逐行复查，取消勾选异常组后求解。");
            sync();review(table.rowCount()-1);
        });
        connect(&analyzer,&QFutureWatcher<Shot>::finished,this,[this]{complete();});
        connect(&reader,&QFutureWatcher<Batch>::finished,this,[this]{
            busy=false;
            auto b=reader.result();
            if(!b.error.isEmpty()){note(b.error,true);sync();return;}
            session=b.session;offline=true;
            if(session.user>=0)userNumber.setValue(session.user);
            else refLabel.setText("基座系（旧记录）");
            userNumber.setVisible(session.user>=0);
            if(session.user>=0)refLabel.setText("用户系号（现场全局）");
            nx.setValue(session.corners.width);ny.setValue(session.corners.height);pitch.setValue(session.pitch);
            table.setRowCount(0);shots.clear();
            for(auto &v:b.shots)append(std::move(v));
            sync();table.selectRow(0);review(0);
            note("已从原图重新识别，异常组禁用。关闭后重新进入可以开始新采集。");
        });
        connect(&load,&QPushButton::clicked,this,[this]{
            auto dir=QFileDialog::getExistingDirectory(this,"打开含 hand_session.json 的目录",settings.outputRoot);
            if(!dir.isEmpty())openFolder(dir);
        });
        connect(&browse,&QPushButton::clicked,this,[this]{QDesktopServices::openUrl(QUrl::fromLocalFile(session.path));});
        connect(&table,&QTableWidget::itemChanged,this,[this]{clearErrors();sync();});
        connect(&table,&QTableWidget::currentCellChanged,this,[this](int i,int,int,int){review(i);});
        connect(&table,&QTableWidget::cellClicked,this,[this](int i,int){review(i);});
        connect(&solve,&QPushButton::clicked,this,[this]{compute();});
        connect(&timer,&QTimer::timeout,this,[this]{poll();});
        timer.start(40);
        caption.setText("停下预览后点击记录，复核角点和位姿。");
        note("试算至少 3 组，建议 12–16 组。应包含绕不同轴的转动，避免单纯平移。此页不发送运动指令。");
        sync();
    }
    ~EyeDialog()override{
        timer.stop();stop=true;robot->requestMatrices(false);
        live.waitForFinished();analyzer.waitForFinished();reader.waitForFinished();
    }
    std::optional<HandEye> result;
private:
    RobotPanel *robot;
    CameraCalibration cam;
    std::array<std::optional<cv::Vec4d>,2> lasers;
    ExperimentSettings settings;
    RunLog *log;
    ImagePreview image;
    QLabel caption,identity,state,count,message;
    QTableWidget table;
    QPushButton preview{"开始预览"},snap{"采集图像和位姿"},solve{"求解手眼标定"},load{"打开手眼目录"},browse{"查看文件"},quit{"关闭"};
    QSpinBox nx,ny,userNumber;
    QLabel refLabel;
    QDoubleSpinBox pitch;
    QFutureWatcher<ExperimentSummary> live;
    QFutureWatcher<Shot> analyzer;
    QFutureWatcher<Batch> reader;
    std::atomic_bool stop{false},unused{false};
    QTimer timer;
    bool busy=false,streaming=false,offline=false,fresh=false;
    Session session;
    std::vector<Shot> shots;
    Shot shot;
    QImage raw;
    enum Phase {Idle,Before,Frame,After};
    Phase phase=Idle;
    qint64 started=0,frameAt=0;
    int sequence=0,skip=0;
    QString streamError;
    void note(const QString &s,bool error=false){
        message.setText(s);message.setStyleSheet(error?"background:#fff0e7;color:#923d13;padding:8px":"background:#e7f3f7;color:#174b61;padding:8px");
        if(error)log->add("系统标定","手眼 · "+s,Severity::Warning);
    }
    void resetShot(){phase=Idle;raw={};}
    bool chosen(int i)const{return table.item(i,0)&&table.item(i,0)->checkState()==Qt::Checked;}
    void sync(){
        const bool free=!busy&&!streaming;
        const bool canEdit=free&&shots.empty();
        userNumber.setEnabled(canEdit&&!offline);
        nx.setEnabled(canEdit);ny.setEnabled(canEdit);pitch.setEnabled(canEdit);
        load.setEnabled(free);browse.setEnabled(!session.path.isEmpty());
        preview.setEnabled(!busy&&!offline&&(!streaming||!stop));preview.setText(streaming?"停止预览":"开始预览");
        snap.setEnabled(streaming&&fresh&&!busy&&!stop&&phase==Idle&&shots.size()<80);
        table.setEnabled(free);
        int n=0;for(int i=0;i<table.rowCount();i++)n+=chosen(i);
        count.setText(QString("已选 %1 / %2 组    ·    停止预览后自动筛选，至少 3 组").arg(n).arg(shots.size()));
        solve.setEnabled(free&&n>=eye::trialMinimum);
        const auto target=session.tool?QString("%1  ·  工具 %2").arg(session.controller).arg(session.tool):QString("等待采集");
        identity.setText(QString("相机 %1   /   %2").arg(cam.serial,target));
        if(!streaming)state.setText(offline?"离线复核  ·  不读取机械臂":robot->online()?"已连接 · 开始预览后检查工具位姿":"请先在「机器人通信」连接，或打开已采集的手眼目录。");
    }
    void begin(){
        if(settings.serial!=cam.serial||settings.outputRoot.trimmed().isEmpty()){note("请先在设备调试选择与内参对应的相机及输出目录。",true);return;}
        if(!robot->online()||robot->interval()>1000){note("先连接机器人，查询间隔设为 200–1000 ms，建议 250 ms。",true);return;}
        if(session.path.isEmpty())session={{nx.value(),ny.value()},pitch.value(),robot->toolNumber(),robot->controller(),{},userNumber.value()};
        if(session.user<0||session.user!=userNumber.value()){note("用户系号已变，请关闭后新建采集组。",true);return;}
        if(session.tool!=robot->toolNumber()||session.controller!=robot->controller()){note("控制器或工具号已变，需关闭后另建一组。",true);return;}
        stop=false;streaming=true;fresh=false;sequence=0;frameAt=0;streamError.clear();robot->requestEyeMatrices(session.user);
        image.showImage({});sync();note("等待画面和"+session.frame()+"下的工具位姿。请保持本组用户系定义和工具不变。");
        live.setFuture(QtConcurrent::run([this]{
            return runLiveExperiment(settings,stop,unused,[this](const ExperimentFrame &f){
                if(f.image.isNull()||stop)return;
                QMetaObject::invokeMethod(this,[this,im=f.image,at=QDateTime::currentMSecsSinceEpoch()]{
                    if(stop||!streaming||QDateTime::currentMSecsSinceEpoch()-at>800)return;
                    if(im.size()!=QSize(cam.width,cam.height)){streamError="相机画面尺寸和内参不符。";stop=true;return;}
                    image.showImage(im);frameAt=at;
                    if(phase==Frame&&at>ms(shot.before,"matrixEnd")&&--skip==0){
                        raw=im;shot.hostMs=at;phase=After;
                    }
                },Qt::QueuedConnection);
            });
        }));
    }
    void poll(){
        if(!streaming||stop)return;
        const auto now=QDateTime::currentMSecsSinceEpoch();
        const auto o=robot->matrixReading();
        try{
            ensure(robot->online()&&!o.isEmpty(),"等待机器人返回新位姿。");
            const auto p=checked(o,session);
            ensure(now>=ms(o,"matrixEnd")&&now-ms(o,"matrixEnd")<1500,"机器人读数过期。");
            ensure(now>=frameAt&&now-frameAt<1400,"等待实时相机画面。");
            const int seq=o["seq"].toInt();
            state.setText(session.frame()+"下的工具 XYZ (mm)\n"+xyz({p(0,3),p(1,3),p(2,3)}));
            if(!fresh){fresh=true;sync();}
            if(phase==Idle)return;
            ensure(now>=started&&now-started<6000,"本组等待超时，请检查网络、帧率和读取间隔。");
            if(phase==Before){
                if(ms(o,"request")<=started)return;
                sequence=seq;shot.before=o;phase=Frame;skip=2;
            }else if(seq!=sequence){
                ensure(seq==sequence+1,"位姿序列中断，请重拍。");
                sequence=seq;
                eye::checkStill(checked(shot.before,session),p);
                if(phase==After&&ms(o,"request")>shot.hostMs){
                    shot.after=o;phase=Idle;busy=true;sync();
                    note("静态配对完成，正在识别棋盘并检查误差…");
                    analyzer.setFuture(QtConcurrent::run(process,shot,raw,cam,session));
                }
            }
        }catch(const std::exception &e){
            const auto why=QString::fromUtf8(e.what());
            state.setText(why);
            if(phase!=Idle){resetShot();note("本组取消 · "+why,true);}
            if(fresh){fresh=false;sync();}
        }
    }
    void openFolder(const QString &path){
        busy=true;sync();note("正在重新识别标定原图和检查前后位姿…");
        reader.setFuture(QtConcurrent::run(restore,path,cam));
    }
    void complete(){
        busy=false;auto v=analyzer.result();
        try{
            if(!v.error.isEmpty())throw std::runtime_error(v.error.toStdString());
            for(const auto &a:shots)
                ensure(eye::distance(a.pair.referenceFromTool,v.pair.referenceFromTool)>=1.||
                       eye::angle(a.pair.referenceFromTool,v.pair.referenceFromTool)>=.5,"该姿态已经拍过，请改变观察角度。");
            if(session.path.isEmpty()){
                auto path=QDir(settings.outputRoot).absoluteFilePath("手眼标定/"+stamp());
                ensure(QDir().mkpath(path),"无法创建手眼标定目录。");
                saveJson(QDir(path).filePath("hand_session.json"),manifest(cam,session));
                session.path=path;log->add("系统标定","手眼采集目录 "+path);
            }
            QDir dir(session.path);
            int n=int(shots.size());
            do{v.id=QString("%1").arg(++n,4,10,QChar('0'));}
            while(dir.exists(v.id+".png")||dir.exists(v.id+"_pose.json"));
            QSaveFile file(dir.filePath(v.id+".png"));
            ensure(file.open(QIODevice::WriteOnly)&&raw.save(&file,"PNG")&&file.commit(),"原图写入失败，请检查磁盘。");
            saveJson(dir.filePath(v.id+"_pose.json"),{{"id",v.id},{"host_ms",v.hostMs},{"before",v.before},{"after",v.after},
                {"camera_from_board",eye::rows(v.pair.cameraFromBoard)},{"board_rms_px",v.board.rms}});
            const auto feedback=referencePoint(v);
            note(QString("第 %1 组已保存，角点误差 %2 px。可以换下一个姿态。").arg(v.id,num(v.board.rms))+
                (feedback.isEmpty()?QString():"\n"+feedback));
            append(std::move(v));clearErrors();
        }catch(const std::exception &e){note(QString::fromUtf8(e.what()),true);}
        resetShot();sync();
    }
    QString referencePoint(const Shot &v)const{
        if(!cam.eye)return {};
        if(cam.eye->tool!=session.tool||cam.eye->controller!=session.controller)return "当前手眼参数的控制器或工具号不符，未换算。";
        const auto &p=v.pair.cameraFromBoard;
        return "按已载入手眼参数换算棋盘中心  ·  "+session.frame()+" XYZ (mm)  "+
            xyz(eye::toReference(*cam.eye,v.pair.referenceFromTool,session.tool,session.controller,{p(0,3),p(1,3),p(2,3)}));
    }
    void append(Shot v){
        QSignalBlocker blocker(&table);
        shots.push_back(std::move(v));const auto &s=shots.back();
        int i=table.rowCount();table.insertRow(i);
        auto *use=new QTableWidgetItem;use->setCheckState(s.error.isEmpty()?Qt::Checked:Qt::Unchecked);
        if(!s.error.isEmpty())use->setFlags(Qt::NoItemFlags);
        table.setItem(i,0,use);table.setItem(i,1,new QTableWidgetItem(s.id));
        table.setItem(i,2,new QTableWidgetItem(s.error.isEmpty()?QString::number(s.board.centerZ,'f',1):"异常"));
        table.setItem(i,3,new QTableWidgetItem(s.error.isEmpty()?num(s.board.rms):"—"));
        table.setItem(i,4,new QTableWidgetItem("—"));
        table.scrollToBottom();
    }
    void clearErrors(){
        QSignalBlocker blocker(&table);
        for(int i=0;i<table.rowCount();++i)if(auto *v=table.item(i,4)){v->setText("—");v->setToolTip({});}
    }
    void review(int i){
        if(streaming||busy||i<0||i>=int(shots.size()))return;
        const auto &s=shots[i];
        auto im=QImage(QDir(session.path).filePath(s.id+".png")).convertToFormat(QImage::Format_RGB32);
        if(!s.error.isEmpty()){image.showImage(im);caption.setText(s.error);return;}
        if(!im.isNull()){
            QPainter pen(&im);pen.setPen(QPen(QColor("#14ab77"),std::max(2,im.width()/520)));
            for(const auto &pt:s.board.corners)pen.drawEllipse(QPointF(pt.x,pt.y),6,6);
            auto first=s.board.corners.front();
            pen.setPen(QPen(QColor("#fa7215"),std::max(4,im.width()/220)));pen.drawEllipse(QPointF(first.x,first.y),14,14);
        }
        image.showImage(im);
        const auto &p=s.pair.referenceFromTool;
        caption.setText(session.frame()+" · "+QString("第 %1 组  ·  工具 XYZ (mm)   %2\n%3").arg(s.id,xyz({p(0,3),p(1,3),p(2,3)}),
            cam.eye?referencePoint(s):QString("绿色为内角点，橙圈在各组中应对应同一个实体角点。")));
    }
    void compute(){
        try{
            std::vector<eye::Pair> pairs;
            std::vector<int> indices;
            for(int i=0;i<table.rowCount();i++)if(chosen(i)){pairs.push_back(shots[i].pair);indices.push_back(i);}
            CalibrationReview review;
            auto r=eye::solveReviewed(pairs,review);
            QJsonObject report;
            const auto selected=indices;
            auto notes=review.report(selected,report);
            {
                QSignalBlocker block(&table);
                for(auto it=review.skipped.cbegin();it!=review.skipped.cend();++it){
                    int row=selected.at(it.key());
                    table.item(row,0)->setCheckState(Qt::Unchecked);
                    table.item(row,4)->setText("排除");
                    table.item(row,4)->setToolTip(it.value());
                }
            }
            indices.clear();pairs.clear();
            for(int i:review.kept){
                int row=selected.at(i);indices.push_back(row);pairs.push_back(shots[row].pair);
                if(shots[row].board.rms>1.)notes+=QString("\n第 %1 组棋盘误差超过 1 px。").arg(row+1);
            }
            sync();
            const HandEye eyeValue{r.toolFromCamera,session.tool,session.controller};
            QJsonArray validation;
            QString details;
            {
                QSignalBlocker blocker(&table);
                for(int i=0;i<int(indices.size());++i){
                    const int row=indices[i];const auto &p=pairs[i].cameraFromBoard;
                    auto q=eye::toReference(eyeValue,pairs[i].referenceFromTool,session.tool,session.controller,{p(0,3),p(1,3),p(2,3)});
                    if(r.heldMm[i]<0){
                        table.item(row,4)->setText("未复核");
                        table.item(row,4)->setToolTip("剩余姿态不足以独立求解");
                        validation.append(QJsonObject{{"id",shots[row].id},{"held_center_mm",QJsonValue::Null},
                            {"held_angle_deg",QJsonValue::Null}});
                        continue;
                    }
                    table.item(row,4)->setText(num(r.heldMm[i]));
                    table.item(row,4)->setToolTip("留出方向差 "+num(r.heldDeg[i])+"°");
                    validation.append(QJsonObject{{"id",shots[row].id},{"held_center_mm",r.heldMm[i]},
                        {"held_angle_deg",r.heldDeg[i]},{session.user<0?"base_center_mm":"user_center_mm",QJsonArray{q[0],q[1],q[2]}}});
                    details+=session.frame()+QString(" · 组 %1   %2 mm   %3°   棋盘中心 %4\n").arg(shots[row].id,num(r.heldMm[i]),num(r.heldDeg[i]),xyz(q));
                }
            }
            int maxRot=int(std::max_element(r.heldDeg.begin(),r.heldDeg.end())-r.heldDeg.begin());
            auto text=session.frame()+" · "+QString("采用 %1 组    工具 %2\n留出中心 RMS %3 mm，最大 %4 mm（组 %5）\n最大方向差 %6°（组 %7）")
                .arg(indices.size()).arg(session.tool).arg(num(r.rms),num(r.heldMm[r.worst]),shots[indices[r.worst]].id,
                    num(r.maxAngle),shots[indices[maxRot]].id);
            if(r.rms<0)text=session.frame()+QString(" · 采用 %1 组，无法独立复核。").arg(indices.size());
            text+=notes;
            auto p=r.toolFromCamera;
            text+="\n相机原点在工具系的 XYZ (mm)\n"+xyz({p(0,3),p(1,3),p(2,3)});
            text+="\n仅表示静态一致性，绝对坐标须另行复核。仅保存不会替换当前参数。";
            QMessageBox box(notes.isEmpty()?QMessageBox::Question:QMessageBox::Warning,
                            "核对手眼标定",text,QMessageBox::NoButton,this);
            box.setDetailedText(details);
            auto *apply=box.addButton("保存并应用",QMessageBox::AcceptRole);
            auto *save=box.addButton("仅保存",QMessageBox::ActionRole);
            auto *back=box.addButton("返回检查",QMessageBox::RejectRole);
            box.setDefaultButton(back);box.exec();
            const bool use=box.clickedButton()==apply;
            if(!use&&box.clickedButton()!=save)return;
            auto full=cam;full.eye=eyeValue;
            full.intrinsicRefs.remove("hand_eye");
            auto fields=calibrationOutputFields(full);
            fields.remove("laser_plane");
            for(int i=0;i<2;i++)if(lasers[i]){
                const auto &v=*lasers[i];
                fields[i?"tracking_laser_plane":"start_laser_plane"]=QJsonArray{v[0],v[1],v[2],v[3]};
            }
            auto previous=fields;
            previous.remove("hand_eye");
            if(cam.eye)previous["hand_eye"]=eye::encode(*cam.eye);
            previous["intrinsic_refs"]=cam.intrinsicRefs;
            auto updated=CalibrationParts{}.merged(fields,CalibrationParts::All,cam.serial);
            updated.solved(CalibrationParts::Eye);
            fields=updated.fields();
            fields["hand_eye_review"]=report;
            fields["hand_eye_checks"]=validation;
            fields["hand_eye_reference"]=session.user<0?"base":"user";
            if(session.user>=0)fields["hand_eye_user_index"]=session.user;
            fields["hand_eye_rms_mm"]=r.rms<0?QJsonValue(QJsonValue::Null):QJsonValue(r.rms);
            fields["columns"]=session.corners.width;fields["rows"]=session.corners.height;fields["square_mm"]=session.pitch;
            auto file=QDir(session.path).filePath("hand_eye_"+stamp()+".json");
            if(use)saveJson(QDir(session.path).filePath("before_"+stamp()+".json"),previous);
            saveJson(file,fields);
            auto saved=CalibrationParts{}.merged(readCameraCalibrationFile(file),CalibrationParts::Eye,cam.serial);
            ensure(saved.has(CalibrationParts::Eye),"手眼文件回读失败。");
            if(!use){note("已保存手眼，工作台未更改。文件 "+file);log->add("系统标定","仅保存手眼 "+file);return;}
            log->add("系统标定","手眼已保存并应用  "+file+(r.rms<0?QString(" · 未复核"):" · 留出中心 RMS "+num(r.rms)+" mm"));
            result=eyeValue;
            accept();
        }catch(const std::exception &e){note(QString::fromUtf8(e.what()),true);}
    }
};
}

bool runHandEye(QWidget *parent,RobotPanel *robot,CameraCalibration &cam,
                const std::array<std::optional<cv::Vec4d>,2> &planes,
                const ExperimentSettings &settings,RunLog *log)
{
    EyeDialog dlg(parent,robot,cam,planes,settings,log);
    if(dlg.exec()!=QDialog::Accepted||!dlg.result)return false;
    cam.eye=dlg.result;
    return true;
}
