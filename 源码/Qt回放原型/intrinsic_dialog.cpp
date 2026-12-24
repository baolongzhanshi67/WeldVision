#include "intrinsic_dialog.h"
#include "intrinsic_fit.h"
#include "board_fields.h"
#include "image_preview.h"
#include <QtConcurrentRun>
#include <chrono>
#include <cmath>

namespace {
QString stamp(){
    return QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss_zzz_")+QUuid::createUuid().toString(QUuid::Id128).left(6);
}
QString number(double v){return QString::number(v,'f',3);}
void writeJson(const QString &path,const QJsonObject &obj){
    const auto bytes=QJsonDocument(obj).toJson();
    QSaveFile file(path);
    if(!file.open(QIODevice::WriteOnly)||file.write(bytes)!=bytes.size()||!file.commit())
        throw std::runtime_error("写入标定文件失败，请检查输出目录和剩余空间。");
}

struct Shot {
    QString path,reason;
    QSize size;
    intrinsics::Corners points;
};
struct Outcome {
    CalibrationReview review;
    intrinsics::Result result;
    QString error;
};

class IntrinsicDialog final : public QDialog {
public:
    IntrinsicDialog(QWidget *parent,const ExperimentSettings &config,QJsonObject old,RunLog *logger)
        :QDialog(parent),cfg(config),previous(old),log(logger)
    {
        setWindowTitle("相机内参标定 · 关闭两只激光");
        resize(1080,680);
        auto *root=new QVBoxLayout(this);
        auto *header=new QHBoxLayout;
        addBoardFields(*header,nx,ny,pitch);
        header->addStretch();header->addWidget(&browse);
        root->addLayout(header);
        auto *body=new QHBoxLayout;
        root->addLayout(body,1);
        auto *left=new QVBoxLayout;
        auto *right=new QVBoxLayout;
        body->addLayout(left,6);body->addLayout(right,5);
        left->addWidget(&view,1);left->addWidget(view.viewTools());
        left->addWidget(new QLabel("停止预览后点表格复查，绿点应对准黑白格交叉处。"));
        auto *identity=new QHBoxLayout;
        identity->addWidget(new QLabel("相机序列号"));
        identity->addWidget(&serial,1);
        serial.setText(cfg.serial);
        serial.setPlaceholderText("导入旧图时填拍摄相机的序列号");
        serial.setReadOnly(!cfg.serial.isEmpty());
        right->addLayout(identity);
        auto *tips=new QLabel("① 在工作距离对清楚，锁紧镜头，两只激光全程关闭。\n"
                              "② 每次拍一张。棋盘移到画面各处，向不同方向倾斜，保留整板及白边。建议 15–20 张。");
        tips->setWordWrap(true);
        right->addWidget(tips);
        auto *actions=new QHBoxLayout;
        actions->addWidget(&stream);actions->addWidget(&snap,1);actions->addWidget(&load);
        right->addLayout(actions);
        count.setStyleSheet("font-weight:600;color:#136780");
        right->addWidget(&count);
        list.setColumnCount(4);
        list.setHorizontalHeaderLabels({"采用","序号","角点 / 状态","误差 (px)"});
        list.setSelectionBehavior(QAbstractItemView::SelectRows);
        list.setSelectionMode(QAbstractItemView::SingleSelection);
        list.setEditTriggers(QAbstractItemView::NoEditTriggers);
        list.verticalHeader()->hide();
        list.horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
        list.horizontalHeader()->setStretchLastSection(true);
        list.setAlternatingRowColors(true);
        right->addWidget(&list,1);
        auto *line=new QHBoxLayout;
        line->addWidget(&compute,1);line->addWidget(&reset);line->addWidget(&exitButton);
        right->addLayout(line);
        note.setTextFormat(Qt::PlainText);note.setWordWrap(true);
        note.setMinimumHeight(56);note.setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Preferred);
        root->addWidget(&note);
        for(auto *b:findChildren<QPushButton*>())b->setAutoDefault(false);
        connect(&exitButton,&QPushButton::clicked,this,&QDialog::reject);
        connect(&browse,&QPushButton::clicked,this,[this]{QDesktopServices::openUrl(QUrl::fromLocalFile(folder));});
        connect(&load,&QPushButton::clicked,this,[this]{
            auto paths=QFileDialog::getOpenFileNames(this,"选择同一相机、同一对焦状态的关光原图（可多选）",
                                                    cfg.outputRoot,"棋盘原图 (*.bmp *.png)");
            if(!paths.isEmpty())import(paths);
        });
        connect(&stream,&QPushButton::clicked,this,[this]{
            if(running){stop=true;pending=0;sync();return;}
            preview();
        });
        connect(&snap,&QPushButton::clicked,this,[this]{
            pending=2;sync();message("请保持棋盘静止，正在等待新画面。");
        });
        connect(&reset,&QPushButton::clicked,this,[this]{
            if(QMessageBox::question(this,"重新开始","清空本次选择？已保存的原图和结果将保留。",QMessageBox::Yes|QMessageBox::No,QMessageBox::No)!=QMessageBox::Yes)return;
            shots.clear();list.setRowCount(0);folder.clear();size={};view.showImage({});
            knownSerial=false;serial.setText(cfg.serial);
            sync();message("已重置，可以重新设置棋盘参数。");
        });
        connect(&list,&QTableWidget::itemChanged,this,[this]{
            clearErrors();sync();message("勾选已改变，请重新计算内参。");
        });
        connect(&list,&QTableWidget::currentCellChanged,this,[this](int i,int,int,int){review(i);});
        connect(&list,&QTableWidget::cellClicked,this,[this](int i,int){review(i);});
        connect(&compute,&QPushButton::clicked,this,[this]{solve();});
        connect(&camera,&QFutureWatcher<ExperimentSummary>::finished,this,[this]{
            running=false;ready=false;pending=0;
            const auto result=camera.result();
            sync();
            if(!busy && !shots.empty())review(int(shots.size())-1);
            if(result.outcome==ExperimentSummary::Failure)message(result.message,true);
            else if(!busy)message("预览已停止。可点表格复查、取消勾选或继续补拍。");
        });
        connect(&reader,&QFutureWatcher<Shot>::finished,this,[this]{finishShot();});
        connect(&solver,&QFutureWatcher<Outcome>::finished,this,[this]{finishSolve();});
        auto *timer=new QTimer(this);
        connect(timer,&QTimer::timeout,this,[this]{
            if(running&&ready&&last.elapsed()>1800){ready=false;pending=0;sync();message("预览超时，请检查相机。",true);}
        });
        timer->start(300);
        sync();
        message(cfg.serial.isEmpty()?"离线模式。可导入原图。实拍请先在「设备调试」选相机、设置手动曝光并停止采集。":
                "请确认实际格长。当前板每格 5 mm，旧 PDF 每格 8 mm，旧大板每格 20 mm。");
    }
    ~IntrinsicDialog() override{
        stop=true;camera.waitForFinished();reader.waitForFinished();solver.waitForFinished();
    }
    std::optional<CameraCalibration> applied;
private:
    ExperimentSettings cfg;
    QJsonObject previous;
    RunLog *log;
    QSpinBox nx,ny;
    QDoubleSpinBox pitch;
    QLineEdit serial;
    ImagePreview view;
    QLabel note,count;
    QTableWidget list;
    QPushButton stream{"开始预览"},snap{"拍一张"},load{"导入原图"},compute{"计算内参"},
                reset{"重新开始"},browse{"查看文件"},exitButton{"关闭"};
    QFutureWatcher<ExperimentSummary> camera;
    QFutureWatcher<Shot> reader;
    QFutureWatcher<Outcome> solver;
    std::atomic_bool stop{false},unused{false};
    bool busy=false,running=false,ready=false,knownSerial=false;
    int pending=0;
    QElapsedTimer last;
    QString folder;
    QSize size;
    std::vector<Shot> shots;
    QStringList queue;
    cv::Size board()const{return {nx.value(),ny.value()};}
    void message(const QString& s,bool error=false){
        note.setText(s);
        note.setStyleSheet(error?"background:#fff0e7;color:#923d13;padding:8px":"background:#e7f3f7;color:#174b61;padding:8px");
    }
    bool chosen(int i)const{return list.item(i,0)->checkState()==Qt::Checked;}
    void sync(){
        const bool idle=!busy&&!running;
        const bool edit=idle&&shots.empty();
        nx.setEnabled(edit);ny.setEnabled(edit);pitch.setEnabled(edit);
        serial.setReadOnly(!cfg.serial.isEmpty() || knownSerial || !folder.isEmpty() || !idle);
        stream.setText(running?"停止预览":"开始预览");
        stream.setEnabled(!busy&&(!running||!stop));
        snap.setEnabled(running&&ready&&!pending&&!busy&&!stop);
        browse.setEnabled(!folder.isEmpty());browse.setToolTip(folder);
        list.setEnabled(idle);load.setEnabled(idle);reset.setEnabled(idle&&!shots.empty());
        int n=0;for(int i=0;i<list.rowCount();++i)n+=chosen(i);
        count.setText(QString("已选 %1 / %2 张   ·   试算至少 %3 张，建议 10 张以上").arg(n).arg(list.rowCount()).arg(intrinsics::trialViews));
        compute.setEnabled(idle&&n>=intrinsics::trialViews);
    }
    void clearErrors(){
        QSignalBlocker block(list);
        for(int i=0;i<list.rowCount();++i)list.item(i,3)->setText("—");
    }
    void preview(){
        if(cfg.serial.isEmpty()||!cfg.manualExposure||cfg.outputRoot.trimmed().isEmpty()){
            message("请在设备调试选择相机、勾选手动曝光和增益、设置输出目录，然后停止采集。",true);return;
        }
        stop=false;running=true;ready=false;pending=0;
        view.showImage({});sync();message("正在打开相机…");
        camera.setFuture(QtConcurrent::run([this]{
            return runLiveExperiment(cfg,stop,unused,[this](const ExperimentFrame &frame){
                if(frame.image.isNull()||stop)return;
                QMetaObject::invokeMethod(this,[this,im=frame.image,time=std::chrono::steady_clock::now()]{
                    if(!running||stop||std::chrono::steady_clock::now()-time>std::chrono::seconds(1))return;
                    last.restart();
                    if(!ready){ready=true;sync();message("两只激光保持关闭，棋盘放稳后点「拍一张」。");}
                    view.showImage(im);
                    if(pending>0&&--pending==0)read({},im);
                },Qt::QueuedConnection);
            });
        }));
    }
    QJsonObject metadata() const{
        return {{"format","WeldVision/intrinsics-1"},{"camera_serial",serial.text().trimmed()},
                {"columns",nx.value()},{"rows",ny.value()},{"square_mm",pitch.value()}};
    }
    void ensureFolder(){
        if(!folder.isEmpty())return;
        if(cfg.outputRoot.trimmed().isEmpty())throw std::runtime_error("请先在设备调试设置输出目录。");
        const auto path=QDir(cfg.outputRoot).absoluteFilePath("相机内参标定/"+stamp());
        if(!QDir().mkpath(path))throw std::runtime_error("无法建立内参标定目录。");
        auto o=metadata();
        o["image_width"]=size.width();o["image_height"]=size.height();
        writeJson(QDir(path).filePath("session.json"),o);
        folder=path;
        log->add("系统标定","内参标定目录 "+folder);
    }
    void import(const QStringList &paths){
        try{
            // A previous capture carries its own board geometry. Never reinterpret
            // an older 8 mm capture as the new default, or mix camera identities.
            QJsonObject spec;
            QString id=serial.text().trimmed();
            bool verified=false;
            QSet<QString> checked;
            for(const auto &path:paths){
                const QFileInfo f(path);
                const auto info=f.dir().filePath("session.json");
                if(checked.contains(info)||!QFileInfo::exists(info))continue;
                checked.insert(info);
                auto o=readCameraCalibrationFile(info);
                auto other=o["camera_serial"].toString().trimmed();
                if(!id.isEmpty()&&!other.isEmpty()&&id!=other)
                    throw std::runtime_error("原图目录与所选相机不同，不能混用。");
                if(!other.isEmpty()){id=other;verified=true;}
                if(!o.contains("square_mm"))continue;
                for(const auto key:{"columns","rows","square_mm"})
                    if((!shots.empty()&&metadata()[key]!=o[key])||(!spec.isEmpty()&&spec[key]!=o[key]))
                        throw std::runtime_error("不同棋盘规格不能混用，请重新开始。");
                spec=o;
            }
            if(!spec.isEmpty()){
                const int x=spec["columns"].toInt(),y=spec["rows"].toInt();
                const double mm=spec["square_mm"].toDouble();
                if(x<3||x>40||y<3||y>40||mm<.01||mm>500)throw std::runtime_error("原图目录棋盘信息不完整。");
                nx.setValue(x);ny.setValue(y);pitch.setValue(mm);
            }
            if(!id.isEmpty())serial.setText(id);
            knownSerial|=verified;
            queue=paths;
            read(queue.takeFirst(),{});
        }catch(const std::exception &e){message(QString::fromUtf8(e.what()),true);}
    }
    void read(QString path,QImage image){
        const bool capture=path.isEmpty();
        if(capture){
            if(size.isValid()&&image.size()!=size){message("分辨率改变，请重新开始。",true);return;}
            try{
                size=image.size();ensureFolder();
                path=QDir(folder).filePath("board_"+stamp()+".png");
            }catch(const std::exception &e){message(QString::fromUtf8(e.what()),true);sync();return;}
        }
        busy=true;sync();
        message(capture?"正在保存原图并识别棋盘…":QString("正在识别 %1，后续还有 %2 张。").arg(QFileInfo(path).fileName()).arg(queue.size()));
        reader.setFuture(QtConcurrent::run([capture,image,path,s=board(),expected=size]()mutable{
            Shot shot;shot.path=path;
            try{
                if(capture){
                    QSaveFile f(path);
                    if(!f.open(QIODevice::WriteOnly)||!image.save(&f,"PNG")||!f.commit())
                        throw std::runtime_error("保存原图失败，请检查磁盘。");
                }else image=QImage(path);
                if(image.isNull())throw std::runtime_error("无法打开原图。");
                if(expected.isValid()&&image.size()!=expected)throw std::runtime_error("原图分辨率不同，已排除。");
                shot.size=image.size();
                const auto gray=image.convertToFormat(QImage::Format_Grayscale8);
                cv::Mat m(gray.height(),gray.width(),CV_8UC1,const_cast<uchar*>(gray.constBits()),gray.bytesPerLine());
                shot.points=intrinsics::detect(m,s);
            }catch(const std::exception &e){shot.reason=QString::fromUtf8(e.what());}
            return shot;
        }));
    }
    void finishShot(){
        auto s=reader.result();
        const int row=int(shots.size());
        bool duplicate=false;
        if(s.reason.isEmpty()){
            size=s.size;
            for(int i=0;i<row;++i)if(chosen(i)&&intrinsics::similar(s.points,shots[i].points)){
                s.reason=QString("与第 %1 张近似重复，请移动或倾斜棋盘。").arg(i+1);duplicate=true;break;
            }
        }
        const bool ok=s.reason.isEmpty();
        {
            QSignalBlocker block(list);
            list.insertRow(row);
            QStringList labels{"",QString::number(row+1),ok?QString::number(s.points.size()):duplicate?"重复":"未采用","—"};
            for(int j=0;j<4;++j){
                auto *item=new QTableWidgetItem(labels[j]);
                item->setToolTip(s.path+"\n"+s.reason);list.setItem(row,j,item);
                if(!j){
                    item->setCheckState(ok?Qt::Checked:Qt::Unchecked);
                    if(s.points.empty())item->setFlags(Qt::NoItemFlags);
                }
            }
            shots.push_back(std::move(s));
            list.selectRow(row);
        }
        clearErrors();busy=false;sync();
        if(!running)review(row);
        if(!queue.isEmpty()){read(queue.takeFirst(),{});return;}
        if(!ok)message(QString("第 %1 张  ").arg(row+1)+shots.back().reason,true);
        else if(running)message(QString("第 %1 张已保存并识别。请移动或倾斜棋盘，再拍下一张。").arg(row+1));
        else message(compute.isEnabled()?"已完成识别。请检查勾选的照片，再点「计算内参」。":
                     "可用图不足 3 张，请补拍或继续导入不同视角的照片。");
    }
    void review(int i){
        if(i<0||i>=int(shots.size())||running)return;
        const auto &s=shots[i];
        auto im=QImage(s.path).convertToFormat(QImage::Format_RGB32);
        if(!im.isNull()){
            QPainter p(&im);
            p.setPen(QPen(QColor("#31df83"),std::max(2,im.width()/600)));
            for(auto c:s.points)p.drawEllipse(QPointF(c.x,c.y),6,6);
        }
        view.showImage(im);
        message(QFileInfo(s.path).fileName()+"   "+s.reason,!s.reason.isEmpty());
    }
    void solve(){
        if(serial.text().trimmed().isEmpty()){message("离线求解前请填写拍摄相机的序列号。",true);serial.setFocus();return;}
        std::vector<intrinsics::Corners> views;
        for(int i=0;i<list.rowCount();++i)if(chosen(i))views.push_back(shots[i].points);
        busy=true;sync();clearErrors();message("正在计算内参、镜头畸变与每张图的误差…");
        solver.setFuture(QtConcurrent::run([views=std::move(views),b=board(),mm=pitch.value(),sz=size,id=serial.text()]{
            Outcome out;
            try{out.result=intrinsics::solve(views,b,mm,{sz.width(),sz.height()},id,&out.review);}
            catch(const std::exception &e){out.error=QString::fromUtf8(e.what());}
            return out;
        }));
    }
    void finishSolve(){
        busy=false;sync();
        const auto out=solver.result();
        if(!out.error.isEmpty()){message(out.error,true);return;}
        const auto &r=out.result;
        auto fields=calibrationOutputFields(r.camera);
        std::vector<int> selected;
        for(int i=0;i<list.rowCount();++i)if(chosen(i))selected.push_back(i);
        const auto notes=out.review.report(selected,fields);
        fields["columns"]=nx.value();fields["rows"]=ny.value();fields["square_mm"]=pitch.value();
        fields["rms_px"]=r.rms;fields["coverage_fraction"]=r.coverage;
        fields["warning"]=r.warning;
        int worst=-1;
        QJsonArray rows;
        {
            QSignalBlocker block(list);
            for(auto it=out.review.skipped.cbegin();it!=out.review.skipped.cend();++it){
                int i=selected.at(it.key());
                list.item(i,0)->setCheckState(Qt::Unchecked);
                list.item(i,3)->setText("排除");
                list.item(i,3)->setToolTip(it.value());
            }
            double maxError=-1;
            for(int i=0;i<list.rowCount();++i)if(chosen(i)){
                double err=r.errors[rows.size()];
                auto *cell=list.item(i,3);cell->setText(number(err));
                if(err>maxError){maxError=err;worst=i;}
                rows.append(QJsonObject{{"index",i+1},{"image",QFileInfo(shots[i].path).fileName()},{"rms_px",err}});
            }
        }
        fields["views"]=rows;
        const auto &k=r.camera.intrinsic;
        auto summary=QString("采用 %1 张，方格 %2 mm，角点覆盖 %3%。\n整体重投影 RMS %4 px，误差最大为第 %5 张（%6 px）。")
            .arg(rows.size()).arg(pitch.value()).arg(qRound(r.coverage*100)).arg(number(r.rms)).arg(worst+1).arg(list.item(worst,3)->text());
        sync();summary+=notes;
        message(summary,!r.warning.isEmpty());
        if(r.rms>1.)list.selectRow(worst);
        QString info=summary+QString("\n焦距 fx %1   fy %2 px\n主点 cx %3   cy %4 px\n请核实相机 %5 及全部照片的对焦状态。像素误差不代表三维精度。")
            .arg(number(k(0,0)),number(k(1,1)),number(k(0,2)),number(k(1,2)),r.camera.serial);
        if(!previous.isEmpty())info+="\n应用前会备份当前标定。两路光平面和手眼均保留，内参有变化时请复核。";
        QMessageBox confirm(r.warning.isEmpty()?QMessageBox::Question:QMessageBox::Warning,
                            "核对相机内参",info,QMessageBox::NoButton,this);
        auto *apply=confirm.addButton("保存并应用",QMessageBox::AcceptRole);
        auto *save=confirm.addButton("仅保存",QMessageBox::ActionRole);
        auto *back=confirm.addButton("返回检查",QMessageBox::RejectRole);
        confirm.setDefaultButton(back);confirm.exec();
        const bool use=confirm.clickedButton()==apply;
        if(!use&&confirm.clickedButton()!=save)return;
        try{
            ensureFolder();sync();
            const auto id=stamp();
            const auto path=QDir(folder).filePath("intrinsics_"+id+".json");
            if(use&&!previous.isEmpty()){
                const auto idOld=previous["camera_serial"].toString();
                const auto w=previous["image_width"].toInt(),h=previous["image_height"].toInt();
                if((!idOld.isEmpty()&&idOld!=r.camera.serial)||(w&&w!=r.camera.width)||(h&&h!=r.camera.height))
                    throw std::runtime_error("相机或分辨率与已有标定不一致。请仅保存，或先备份并清除旧标定。");
            }
            if(use&&!previous.isEmpty())writeJson(QDir(folder).filePath("before_"+id+".json"),previous);
            writeJson(path,fields);
            auto saved=parseCameraCalibration(readCameraCalibrationFile(path));
            const auto text=(use?"已保存并应用内参  ":"已保存内参，未更改工作台  ")+path;
            log->add("系统标定",text);
            message(text);
            if(use){applied=saved;accept();}
        }catch(const std::exception &e){message(QString::fromUtf8(e.what()),true);}
    }
};
}

std::optional<CameraCalibration> calibrateIntrinsics(QWidget *parent,const ExperimentSettings &cfg,
                                                     const QJsonObject &previous,RunLog *log){
    IntrinsicDialog dialog(parent,cfg,previous,log);
    dialog.exec();
    return dialog.applied;
}

