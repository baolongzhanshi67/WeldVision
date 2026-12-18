#include "dual_dialog.h"
#include "image_preview.h"
#include "plane_fit.h"
#include <QtConcurrentRun>
#include <QSaveFile>
#include <QDesktopServices>
#include <QJsonArray>
#include <QJsonDocument>
#include <algorithm>
#include <chrono>
#include <cmath>

namespace {
QString decimal(double d){ return QString::number(d,'f',3); }
QString stamp(){return QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss_zzz_")+QUuid::createUuid().toString(QUuid::Id128).left(6);}
const QStringList suffixes{"_off.png","_start.png","_track.png"};
const QStringList steps{"① 双灯关 · 拍棋盘","② 只开起点线 · 拍照","③ 只开跟踪线 · 拍照"};
void storeJson(const QString &path,const QJsonObject &o){
    QSaveFile f(path);
    auto bytes=QJsonDocument(o).toJson();
    if(!f.open(QIODevice::WriteOnly)||f.write(bytes)!=bytes.size()||!f.commit())
        throw std::runtime_error("保存 JSON 失败，请检查目录权限和剩余空间。");
}
cv::Mat gray(const QImage &im){
    if(im.format()!=QImage::Format_Grayscale8)throw std::runtime_error("需要灰度图。");
    return cv::Mat(im.height(),im.width(),CV_8UC1,const_cast<uchar*>(im.constBits()),im.bytesPerLine());
}
struct Sample {
    QString id,error;
    DualPose data;
};
struct Batch {
    QString error;
    std::vector<Sample> samples;
};
struct BoardSpec {
    cv::Size size;
    double pitch;
};
void processImage(Sample &s,int step,const QImage &off,const QImage &image,const CameraCalibration &cam,BoardSpec spec)
{
    if(step==0)s.data.board=findBoardPose(gray(off),cam,spec.size,spec.pitch);
    else s.data.stripes[step-1]=measureStripe(gray(off),gray(image),cam,s.data.board);
    if(step==2)checkDistinctLasers(s.data);
}
Batch readBatch(QString folder,CameraCalibration cam,BoardSpec spec){
    Batch out;
    QDir dir(folder);
    const auto files=dir.entryList({"*_off.png"},QDir::Files,QDir::Name);
    if(files.isEmpty()){out.error="目录中没有 *_off.png。请选择本模块保存的采集目录。";return out;}
    for(const auto &file:files){
        Sample s;
        s.id=file.chopped(suffixes[0].size());
        try {
            QImage off;
            for(int i=0;i<3;++i){
                auto image=QImage(dir.filePath(s.id+suffixes[i])).convertToFormat(QImage::Format_Grayscale8);
                if(image.isNull())throw std::runtime_error(("缺少或无法读取 "+s.id+suffixes[i]).toStdString());
                if(i==0)off=image;
                processImage(s,i,off,image,cam,spec);
            }
        }catch(const std::exception &e){s.error=QString::fromUtf8(e.what());}
        out.samples.push_back(std::move(s));
    }
    return out;
}
QImage overlay(const QImage &off,const DualPose &data){
    QImage image=off.convertToFormat(QImage::Format_RGB32);
    if(image.isNull())return {};
    QPainter p(&image);
    p.setPen(QPen(QColor("#39bb72"),std::max(2,image.width()/450)));
    for(auto c:data.board.corners)p.drawEllipse(QPointF(c.x,c.y),6,6);
    for(int i=0;i<2;++i){
        p.setPen(QPen(QColor(i?"#ff9126":"#00aaff"),std::max(3,image.width()/340)));
        for(auto v:data.stripes[i].pixels)p.drawPoint(QPointF(v.x,v.y));
    }
    return image;
}

class DualDialog : public QDialog {
public:
    DualDialog(QWidget *parent,CameraCalibration c,ExperimentSettings cfg,RunLog *l)
      : QDialog(parent),cam(c),settings(cfg),log(l)
    {
        setWindowTitle("双激光自动标定  ·  相机坐标系 / mm");
        resize(1080,680);
        auto *root=new QVBoxLayout(this);
        root->setContentsMargins(16,14,16,14);
        auto *bar=new QHBoxLayout;
        root->addLayout(bar);
        nx.setRange(3,40);ny.setRange(3,40);nx.setValue(11);ny.setValue(8);
        pitch.setDecimals(3);pitch.setRange(.01,500);pitch.setValue(8);pitch.setSuffix(" mm");
        bar->addWidget(new QLabel("内角点  列"));bar->addWidget(&nx);
        bar->addWidget(new QLabel("行"));bar->addWidget(&ny);
        bar->addWidget(new QLabel("实际格长"));bar->addWidget(&pitch);
        bar->addStretch();
        bar->addWidget(&load);bar->addWidget(&browse);
        auto *body=new QHBoxLayout;
        root->addLayout(body,1);
        auto *left=new QVBoxLayout;
        body->addLayout(left,6);
        auto *right=new QVBoxLayout;
        body->addLayout(right,5);
        left->addWidget(&view,1);left->addWidget(view.viewTools());
        auto *legend=new QLabel("绿色  棋盘角点     <font color='#0081c8'>蓝色  起点线</font>     <font color='#c26900'>橙色  跟踪线</font>     ·  停止预览后点表格复查");
        left->addWidget(legend);
        right->addWidget(new QLabel(QString("相机 %1  ·  %2 × %3").arg(cam.serial).arg(cam.width).arg(cam.height)));
        info.setWordWrap(true);right->addWidget(&info);
        auto *tips=new QLabel("每组固定棋盘，手动切换激光，按提示拍 3 张。\n组间改变前后距离并稍微倾斜。建议 6–10 组。");
        tips->setWordWrap(true);right->addWidget(tips);
        auto *actions=new QHBoxLayout;
        actions->addWidget(&stream);actions->addWidget(&snap,1);actions->addWidget(&reset);
        right->addLayout(actions);
        snap.setObjectName("dualSnap");stream.setObjectName("dualStream");
        snap.setAutoDefault(false);
        count.setStyleSheet("font-weight:600;color:#136780");
        right->addWidget(&count);
        list.setColumnCount(5);
        list.setHorizontalHeaderLabels({"采用","组号","板中心 Z","起点 / 跟踪","角点误差"});
        list.setSelectionBehavior(QAbstractItemView::SelectRows);
        list.setEditTriggers(QAbstractItemView::NoEditTriggers);
        list.setSelectionMode(QAbstractItemView::SingleSelection);
        list.setAlternatingRowColors(true);
        list.verticalHeader()->hide();
        list.horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
        list.horizontalHeader()->setStretchLastSection(true);
        list.setObjectName("dualGroups");
        right->addWidget(&list,1);
        right->addWidget(new QLabel("Z 用 mm，条纹列为有效点数，角点误差用 px。"));
        auto *line=new QHBoxLayout;
        line->addWidget(&solve);line->addWidget(&closeButton);
        right->addLayout(line);
        solve.setObjectName("dualSolve");load.setObjectName("dualOpen");
        message.setTextFormat(Qt::PlainText);message.setWordWrap(true);
        message.setMinimumHeight(54);message.setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Preferred);
        root->addWidget(&message);
        for(auto *b:findChildren<QPushButton*>())b->setAutoDefault(false);
        connect(&stream,&QPushButton::clicked,this,[this]{
            if(running){cancel=true;pending=0;sync();return;}
            start();
        });
        connect(&snap,&QPushButton::clicked,this,[this]{
            pending=2;note("等待切换后的新画面…");sync();
        });
        connect(&reset,&QPushButton::clicked,this,[this]{clearPartial();note("本组已重置，请双灯关重新开始。");});
        connect(&browse,&QPushButton::clicked,this,[this]{QDesktopServices::openUrl(QUrl::fromLocalFile(folder));});
        connect(&load,&QPushButton::clicked,this,[this]{
            auto dir=QFileDialog::getExistingDirectory(this,"打开标定采集目录",settings.outputRoot);
            if(!dir.isEmpty())openSession(dir);
        });
        connect(&list,&QTableWidget::itemChanged,this,[this]{sync();});
        connect(&list,&QTableWidget::currentCellChanged,this,[this](int r,int,int,int){review(r);});
        connect(&list,&QTableWidget::cellClicked,this,[this](int r,int){review(r);});
        connect(&solve,&QPushButton::clicked,this,[this]{compute();});
        connect(&closeButton,&QPushButton::clicked,this,&QDialog::reject);
        connect(&live,&QFutureWatcher<ExperimentSummary>::finished,this,[this]{
            running=false;pending=0;ready=false;
            const auto status=live.result();
            if(!busy)clearPartial();
            if(!streamError.isEmpty())note(streamError,true);
            else note(status.message,status.outcome==ExperimentSummary::Failure);
            sync();
            if(streamError.isEmpty()&&status.outcome!=ExperimentSummary::Failure&&!samples.empty()){
                list.selectRow(int(samples.size())-1);review(list.currentRow());
            }
        });
        connect(&analysis,&QFutureWatcher<Sample>::finished,this,[this]{finishShot();});
        connect(&reader,&QFutureWatcher<Batch>::finished,this,[this]{
            busy=false;
            auto result=reader.result();
            if(!result.error.isEmpty()){note(result.error,true);sync();return;}
            folder=loading;appendAllowed=loadingAllowed;
            nx.setValue(loadingSpec.size.width);ny.setValue(loadingSpec.size.height);pitch.setValue(loadingSpec.pitch);
            samples.clear();list.setRowCount(0);
            for(auto &s:result.samples)append(std::move(s));
            list.selectRow(0);review(0);sync();
            note("复查蓝色起点线和橙色跟踪线。异常组已禁用，点击该行查看原因。");
        });
        auto *idle=new QTimer(this);
        connect(idle,&QTimer::timeout,this,[this]{
            if(running && ready && lastFrame.elapsed()>1800){
                ready=false;pending=0;sync();note("预览超时，已禁止拍照，请检查相机。",true);
            }
        });
        idle->start(300);
        note("先确认方格实际边长。使用配套小棋盘时为 8 mm，原大棋盘为 20 mm。");
        sync();
    }
    ~DualDialog()override{
        cancel=true;live.waitForFinished();analysis.waitForFinished();reader.waitForFinished();
    }
    DualResult resultPlanes;
    QString resultFile;
private:
    CameraCalibration cam;
    ExperimentSettings settings;
    RunLog *log;
    ImagePreview view;
    QLabel info,message,count;
    QPushButton stream{"开始预览"},snap,reset{"本组重拍"},solve{"求解双光平面"},closeButton{"关闭"},
        load{"打开标定目录"},browse{"查看文件"};
    QSpinBox nx,ny;
    QDoubleSpinBox pitch;
    QTableWidget list;
    QFutureWatcher<ExperimentSummary> live;
    QFutureWatcher<Sample> analysis;
    QFutureWatcher<Batch> reader;
    std::atomic_bool cancel{false},unused{false};
    bool busy=false,running=false,ready=false;
    int step=0,pending=0;
    QElapsedTimer lastFrame;
    std::array<QImage,3> raw;
    Sample partial;
    std::vector<Sample> samples;
    QString folder,loading;
    BoardSpec loadingSpec;
    bool appendAllowed=true,loadingAllowed=true;
    QString streamError;
    BoardSpec spec()const{return {{nx.value(),ny.value()},pitch.value()};}
    void note(const QString &s,bool warn=false){
        message.setText(s);
        message.setStyleSheet(warn?"background:#fff0e7;color:#923d13;padding:8px":"background:#e7f3f7;color:#174b61;padding:8px");
        if(warn)log->add("系统标定",s,Severity::Warning);
    }
    bool chosen(int i)const{return list.item(i,0)&&list.item(i,0)->checkState()==Qt::Checked;}
    void sync(){
        bool editable=!busy&&!running&&samples.empty();
        nx.setEnabled(editable);ny.setEnabled(editable);pitch.setEnabled(editable);
        stream.setText(running?"停止预览":"开始预览");
        stream.setEnabled(!busy&&(!running||!cancel));
        snap.setText(steps[step]);
        snap.setEnabled(running&&ready&&!cancel&&!pending&&!busy);
        reset.setEnabled(!busy&&step>0&&!pending);
        load.setEnabled(!running&&!busy);
        browse.setEnabled(!folder.isEmpty());
        browse.setToolTip(folder);
        int n=0;
        for(int i=0;i<list.rowCount();i++)n+=chosen(i);
        count.setText(QString("已选 %1 / %2 组   ·   最少 4 组").arg(n).arg(list.rowCount()));
        solve.setEnabled(!busy&&!running&&n>=4);
        solve.setToolTip("停止预览后求解；至少 4 个不同位置。");
        list.setEnabled(!busy&&!running);
        info.setText(settings.serial!=cam.serial?"离线 · 实拍前先在设备调试选择对应相机":
            !settings.manualExposure?"实拍前请在设备调试勾选手动曝光和增益":
            QString("锁定设置  %1 µs   %2 dB   %3 fps").arg(settings.exposureUs).arg(settings.gainDb).arg(settings.fps));
    }
    void clearPartial(){step=0;pending=0;partial={};raw={};sync();}
    void start(){
        if(settings.serial!=cam.serial||!settings.manualExposure){note(info.text(),true);return;}
        if(settings.outputRoot.trimmed().isEmpty()){note("请先设置输出目录。",true);return;}
        if(!appendAllowed){note("当前曝光或增益与原目录不一致，不能续拍。可离线求解，或关闭后重新开始。",true);return;}
        streamError.clear();
        cancel=false;ready=false;running=true;clearPartial();view.showImage({});
        note("正在打开相机，请保持整幅棋盘和四周白边入镜。");
        live.setFuture(QtConcurrent::run([this]{
            return runLiveExperiment(settings,cancel,unused,[this](const ExperimentFrame &f){
                if(f.image.isNull()||cancel)return;
                QMetaObject::invokeMethod(this,[this,im=f.image,at=std::chrono::steady_clock::now()]{
                    if(!running||cancel||std::chrono::steady_clock::now()-at>std::chrono::seconds(1))return;
                    if(im.size()!=QSize(cam.width,cam.height)){cancel=true;streamError="图像尺寸与内参不一致，请核实相机设置。";note(streamError,true);return;}
                    lastFrame.restart();
                    if(!ready){ready=true;note("请双灯关。拍照前等预览画面稳定，三张之间不要动棋盘。");sync();}
                    view.showImage(im);
                    if(pending>0&&--pending==0)take(im);
                },Qt::QueuedConnection);
            });
        }));
    }
    void take(const QImage &im){
        raw[step]=im;busy=true;sync();note("正在检查 "+steps[step]+" …");
        analysis.setFuture(QtConcurrent::run([s=partial,k=step,off=raw[0],im,c=cam,b=spec()]()mutable{
            try{processImage(s,k,off,im,c,b);}
            catch(const std::exception &e){s.error=QString::fromUtf8(e.what());}
            return s;
        }));
    }
    void finishShot(){
        busy=false;
        auto s=analysis.result();
        if(!running||cancel){clearPartial();note("采集已中断，未完成的一组请重拍。",true);return;}
        if(!s.error.isEmpty()){note(s.error+" 保持棋盘不动可重试当前步，若已移动请本组重拍。",true);sync();return;}
        partial=std::move(s);
        if(step<2){
            ++step;sync();
            note(step==1?QString("棋盘通过 · 中心 Z 约 %1 mm。保持棋盘不动，只开起点线。").arg(partial.data.board.centerZ,0,'f',1):
                 "起点线通过。关闭起点线，只开跟踪线，棋盘不要动。");
            return;
        }
        try{
            saveGroup();
            append(std::move(partial));
            note(QString("第 %1 组已保存。关闭两灯，改变棋盘距离或倾角继续。拍完点停止预览。").arg(samples.size()));
        }catch(const std::exception &e){note(QString::fromUtf8(e.what()),true);}
        clearPartial();
    }
    QJsonObject metadata()const{
        auto o=calibrationOutputFields(cam);
        o["columns"]=nx.value();o["rows"]=ny.value();o["square_mm"]=pitch.value();
        o["exposure_us"]=settings.exposureUs;o["gain_db"]=settings.gainDb;
        return o;
    }
    void saveGroup(){
        if(folder.isEmpty()){
            auto path=QDir(settings.outputRoot).absoluteFilePath("光平面标定/"+stamp());
            if(!QDir().mkpath(path))throw std::runtime_error("无法创建标定采集目录。");
            storeJson(QDir(path).filePath("session.json"),metadata());
            folder=path;
            log->add("系统标定","保存标定原图 "+folder);
        }
        QDir d(folder);
        int num=int(samples.size());
        do{partial.id=QString("%1").arg(++num,4,10,QChar('0'));}
        while(d.exists(partial.id+suffixes[0])||d.exists(partial.id+suffixes[1])||d.exists(partial.id+suffixes[2]));
        // Commit the off image last. Only complete triples are discovered on reload.
        for(int i:{1,2,0}){
            QSaveFile f(d.filePath(partial.id+suffixes[i]));
            if(!f.open(QIODevice::WriteOnly)||!raw[i].save(&f,"PNG")||!f.commit())
                throw std::runtime_error("原图写入失败，检查磁盘和目录权限后重拍本组。");
        }
    }
    void append(Sample s){
        QSignalBlocker blocker(&list);
        samples.push_back(std::move(s));
        const auto &a=samples.back();
        int row=list.rowCount();
        list.insertRow(row);
        auto *choice=new QTableWidgetItem;
        choice->setCheckState(a.error.isEmpty()?Qt::Checked:Qt::Unchecked);
        if(!a.error.isEmpty())choice->setFlags(Qt::NoItemFlags);
        list.setItem(row,0,choice);
        list.setItem(row,1,new QTableWidgetItem(a.id));
        if(!a.error.isEmpty()){
            list.setSpan(row,2,1,3);
            auto *err=new QTableWidgetItem("未采用 · 点击查看");
            err->setToolTip(a.error);list.setItem(row,2,err);
        }else{
            list.setItem(row,2,new QTableWidgetItem(QString::number(a.data.board.centerZ,'f',1)));
            list.setItem(row,3,new QTableWidgetItem(QString("%1 / %2").arg(a.data.stripes[0].points.size()).arg(a.data.stripes[1].points.size())));
            list.setItem(row,4,new QTableWidgetItem(decimal(a.data.board.rms)));
        }
        list.scrollToBottom();
    }
    void review(int i){
        if(running||busy||i<0||i>=int(samples.size()))return;
        const auto &a=samples[i];
        QImage off(QDir(folder).filePath(a.id+suffixes[0]));
        view.showImage(overlay(off,a.data));
        note(a.error.isEmpty()?QString("第 %1 组 · 请核实蓝色为起点线、橙色为跟踪线。保持角色一致。").arg(a.id):a.id+"  "+a.error,!a.error.isEmpty());
    }
    void openSession(const QString &path){
        try{
            auto o=readCameraCalibrationFile(QDir(path).filePath("session.json"));
            auto saved=parseCameraCalibration(o);
            if(saved.serial!=cam.serial||saved.width!=cam.width||saved.height!=cam.height||
               cv::norm(saved.intrinsic-cam.intrinsic)>1e-7||saved.distortion!=cam.distortion)
                throw std::runtime_error("目录的相机、尺寸或内参与当前配置不同，请核对后重试。");
            loadingSpec={{o["columns"].toInt(),o["rows"].toInt()},o["square_mm"].toDouble()};
            if(loadingSpec.size.width<3||loadingSpec.size.width>40||loadingSpec.size.height<3||
               loadingSpec.size.height>40||loadingSpec.pitch<.01||loadingSpec.pitch>500)
                throw std::runtime_error("目录里的棋盘参数无效。");
            loadingAllowed=o["exposure_us"].toDouble(-1)==settings.exposureUs&&o["gain_db"].toDouble(-1)==settings.gainDb;
            loading=path;busy=true;sync();note("正在重新识别目录中的原图，请稍候…");
            reader.setFuture(QtConcurrent::run(readBatch,path,cam,loadingSpec));
        }catch(const std::exception &e){note(QString::fromUtf8(e.what()),true);}
    }
    void compute(){
        std::vector<DualPose> selected;
        QStringList ids;
        for(int i=0;i<list.rowCount();i++)if(chosen(i)){
            selected.push_back(samples[i].data);ids<<samples[i].id;
        }
        try{
            const auto r=solveDualPlanes(selected);
            auto fields=dualPlaneFields(cam,r);
            fields["columns"]=nx.value();fields["rows"]=ny.value();fields["square_mm"]=pitch.value();
            fields["coordinate_frame"]="camera_mm";
            fields["selected_groups"]=QJsonArray::fromStringList(ids);
            QString info=QString("采用 %1 组，最大棋盘重投影 RMS %2 px。\n").arg(ids.size()).arg(decimal(r[0].reprojectionMax));
            QString detail;
            bool depthWarning=false;
            for(int j=0;j<2;j++){
                const auto &v=r[j];
                const QString role=j?"跟踪线":"起点线";
                int worst=int(std::max_element(v.depthRms.begin(),v.depthRms.end())-v.depthRms.begin());
                depthWarning|=v.depthRms[worst]>1.;
                info+=QString("\n%1 · %2 点　拟合 RMS %3 mm\n逐组留出最大平面 RMS %4 mm，最大 Z RMS %5 mm（组 %6）\n")
                    .arg(role).arg(v.points).arg(decimal(v.rms),decimal(v.heldOutMax),decimal(v.depthRms[worst]),ids[worst]);
                QJsonArray checks;
                for(int i=0;i<ids.size();++i){
                    checks.append(QJsonObject{{"id",ids[i]},{"plane_rms_mm",v.omittedRms[i]},{"z_rms_mm",v.depthRms[i]},
                        {"board_z_mm",selected[i].board.centerZ},{"board_rms_px",selected[i].board.rms}});
                    detail+=QString("%1 组 %2    平面 %3    Z %4 mm\n").arg(role,ids[i],decimal(v.omittedRms[i]),decimal(v.depthRms[i]));
                }
                fields[j?"tracking_validation":"start_validation"]=QJsonObject{{"fit_rms_mm",v.rms},{"points",v.points},{"held_out",checks}};
            }
            if(depthWarning)info+="\n注意：留出深度偏差超过 1 mm，建议返回复查或补拍。\n";
            QMessageBox confirm(depthWarning?QMessageBox::Warning:QMessageBox::Question,"核对双光平面",info+"\n逐组留出＝轮流去掉一组，用其余组预测它。\n误差仅供台架复核，不能代表机器人定位精度。\n确认两条线未对调、格长正确，保存并同时替换两个光平面？",
                                QMessageBox::Yes|QMessageBox::No,this);
            confirm.setDetailedText(detail);
            confirm.setDefaultButton(QMessageBox::No);
            confirm.button(QMessageBox::Yes)->setText("保存并应用");
            confirm.button(QMessageBox::No)->setText("返回检查");
            if(confirm.exec()!=QMessageBox::Yes)return;
            resultFile=QDir(folder).filePath("dual_laser_"+stamp()+".json");
            storeJson(resultFile,fields);
            resultPlanes=r;
            accept();
        }catch(const std::exception &e){note(QString::fromUtf8(e.what()),true);}
    }
};
}

bool calibrateDual(QWidget *parent,const CameraCalibration &cam,const ExperimentSettings &settings,
                   RunLog *log,std::array<std::optional<cv::Vec4d>,2> &planes)
{
    DualDialog dialog(parent,cam,settings,log);
    if(dialog.exec()!=QDialog::Accepted||dialog.resultFile.isEmpty())return false;
    planes={dialog.resultPlanes[0].plane,dialog.resultPlanes[1].plane};
    log->add("系统标定","已保存并应用两个光平面，结果及验证数据 "+dialog.resultFile);
    return true;
}
