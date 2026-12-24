#include "calibration_parts.h"
#include "split_dialog.h"
#include "split_plane.h"
#include "board_fields.h"
#include "image_preview.h"
#include <QtConcurrentRun>
#include <chrono>
#include <algorithm>
#include <cmath>

namespace {
using namespace splitplane;
using Clock=std::chrono::steady_clock;
QString stamp(){return QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss_zzz_")+QUuid::createUuid().toString(QUuid::Id128).left(6);}
QString num(double v,int n=2){return QString::number(v,'f',n);}
void writeFile(const QString& path,const QJsonObject &data){
    QSaveFile f(path);auto bytes=QJsonDocument(data).toJson();
    if(!f.open(QIODevice::WriteOnly)||f.write(bytes)!=bytes.size()||!f.commit())
        throw std::runtime_error("无法写入标定记录，请检查磁盘空间和目录权限。");
}
void saveImage(const QString &path,const QImage& image){
    QSaveFile f(path);
    if(!f.open(QIODevice::WriteOnly)||!image.save(&f,"PNG")||!f.commit())
        throw std::runtime_error("原图写入失败，请检查磁盘后重拍。");
}
struct Row {Sample s;bool selected=false;QString depth;};
struct Batch {std::vector<Sample> data;QString note,error;};
struct SplitDialog final:QDialog {
    CameraCalibration cam;
    ExperimentSettings config;
    RunLog* log;
    LaserPlanes planes;
    bool changed=false,running=false,busy=false,restart=false;
    int ready=0,mode=0;
    quint64 generation=0;
    std::atomic_bool stop{false},unused{false};
    Clock::time_point request{},last{};
    std::atomic_bool cancel{false};
    QFutureWatcher<ExperimentSummary> camera;
    QFutureWatcher<Batch> work;
    std::array<std::vector<Row>,2> rows;
    std::array<QString,2> folders;
    QString partial;
    QSpinBox nx,ny,exp[2];
    QDoubleSpinBox pitch,gain[2];
    QComboBox role;
    bool fixedRole=false;
    ImagePreview view;
    QTableWidget table;
    QLabel status,step,total;
    QPushButton preview{"开始预览"},toggle{"试看激光曝光"},snap{"① 拍棋盘"},redo{"本组重拍"},
        open{"导入目录"},manual{"手选两张"},folder{"查看文件"},reset{"清空列表"},solveButton{"求解并复核"},
        showOff{"看棋盘"},showOn{"看光条"},leave{"关闭"};
    int side()const{return role.currentIndex();}
    cv::Size grid()const{return {nx.value(),ny.value()};}
    std::vector<Row>& current(){return rows[side()];}
    bool waiting()const{return request!=Clock::time_point{};}
    SplitDialog(QWidget* parent,const CameraCalibration& c,const ExperimentSettings& cfg,RunLog* l,const LaserPlanes& old,int target)
        :QDialog(parent),cam(c),config(cfg),log(l),planes(old){
        setWindowTitle("光平面标定 · 每只激光独立采集，每组两张");
        resize(1140,720);
        auto root=new QVBoxLayout(this);
        auto top=new QHBoxLayout;
        role.addItems({"起点激光","跟踪激光"});
        fixedRole=target>=0;
        if(fixedRole)role.setCurrentIndex(target);
        top->addWidget(new QLabel("标定对象"));top->addWidget(&role);top->addSpacing(12);
        addBoardFields(*top,nx,ny,pitch);
        top->addStretch();top->addWidget(&folder);
        root->addLayout(top);
        auto main=new QHBoxLayout;
        auto left=new QVBoxLayout;auto right=new QVBoxLayout;
        root->addLayout(main,1);main->addLayout(left,6);main->addLayout(right,5);
        left->addWidget(&view,1);left->addWidget(view.viewTools());
        auto review=new QHBoxLayout;
        review->addWidget(new QLabel("停预览后选组复查 · 绿色角点 / 蓝色光条"));
        review->addStretch();review->addWidget(&showOff);review->addWidget(&showOn);
        left->addLayout(review);
        auto params=new QGridLayout;
        params->addWidget(new QLabel("手动设置"),0,0);
        params->addWidget(new QLabel("曝光（µs）"),0,1);
        params->addWidget(new QLabel("增益（dB）"),0,2);
        for(int j=0;j<2;j++){
            exp[j].setRange(1,1000000);exp[j].setMinimumWidth(126);
            gain[j].setRange(0,24);gain[j].setDecimals(1);gain[j].setMinimumWidth(104);
            params->addWidget(new QLabel(j?"② 仅本路激光":"① 双灯关"),1+j,0);
            params->addWidget(&exp[j],1+j,1);params->addWidget(&gain[j],1+j,2);
        }
        readSettings();
        right->addLayout(params);
        auto buttons=[&](std::initializer_list<QPushButton*> items){
            auto bar=new QHBoxLayout;for(auto b:items){bar->addWidget(b);b->setAutoDefault(false);}
            right->addLayout(bar);
        };
        buttons({&preview,&toggle,&redo});
        step.setWordWrap(true);step.setMinimumHeight(44);
        step.setStyleSheet("background:#e3f1f4;color:#11455e;padding:6px");
        right->addWidget(&step);
        snap.setStyleSheet("QPushButton:enabled {background:#12687a;color:white;font-weight:bold;padding:6px;}");
        right->addWidget(&snap);
        buttons({&open,&manual,&reset});
        total.setStyleSheet("font-weight:bold;color:#14677b");right->addWidget(&total);
        table.setColumnCount(6);table.setHorizontalHeaderLabels({"用","组","Z mm","角点 px","光条 / 状态","复核 mm"});
        table.verticalHeader()->hide();
        table.horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
        table.horizontalHeader()->setStretchLastSection(true);
        table.setSelectionMode(QAbstractItemView::SingleSelection);table.setSelectionBehavior(QAbstractItemView::SelectRows);
        table.setEditTriggers(QAbstractItemView::NoEditTriggers);table.setAlternatingRowColors(true);
        right->addWidget(&table,1);
        buttons({&solveButton,&leave});
        status.setWordWrap(true);status.setTextFormat(Qt::PlainText);status.setMinimumHeight(56);
        status.setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Preferred);
        root->addWidget(&status);
        for(auto b:findChildren<QPushButton*>())b->setAutoDefault(false);
        connect(&leave,&QPushButton::clicked,this,&QDialog::reject);
        connect(&role,&QComboBox::currentIndexChanged,this,[this]{readSettings();mode=0;rebuild();intro();});
        connect(&preview,&QPushButton::clicked,this,[this]{
            if(running){restart=false;stop=true;request={};sync();return;}
            mode=0;begin();
        });
        connect(&toggle,&QPushButton::clicked,this,[this]{switchTo(1-mode);});
        connect(&redo,&QPushButton::clicked,this,[this]{partial.clear();switchTo(0);});
        connect(&snap,&QPushButton::clicked,this,[this]{request=Clock::now();sync();note("请保持静止，等待新帧。");});
        connect(&camera,&QFutureWatcher<ExperimentSummary>::finished,this,[this]{
            running=false;ready=0;request={};
            auto r=camera.result();
            if(restart&&r.outcome!=ExperimentSummary::Failure){restart=false;begin();return;}
            restart=false;mode=0;
            bool incomplete=!partial.isEmpty();partial.clear();sync();
            if(r.outcome==ExperimentSummary::Failure)note(r.message,true);
            else if(incomplete)note("已停止。未完成组的棋盘原图已保留，下次重新拍该组。",true);
            else if(!busy&&!current().empty())inspect(true);
        });
        connect(&work,&QFutureWatcher<Batch>::finished,this,[this]{finish();});
        connect(&table,&QTableWidget::currentCellChanged,this,[this]{inspect(true);});
        connect(&table,&QTableWidget::itemChanged,this,[this](QTableWidgetItem* item){
            if(item->column()!=0)return;
            current()[item->row()].selected=item->checkState()==Qt::Checked;
            clearDepth();sync();
        });
        connect(&showOff,&QPushButton::clicked,this,[this]{inspect(false);});
        connect(&showOn,&QPushButton::clicked,this,[this]{inspect(true);});
        connect(&open,&QPushButton::clicked,this,[this]{
            auto dir=QFileDialog::getExistingDirectory(this,"选择本路采集目录或含 experiment.json 的现场实验父目录",config.outputRoot);
            if(!dir.isEmpty())analyzeBatch({},dir);
        });
        connect(&manual,&QPushButton::clicked,this,[this]{
            auto file=[this](QString text,QString dir){return QFileDialog::getOpenFileName(this,text,dir,"原图 (*.bmp *.png)");};
            auto a=file("① 选择双灯关的棋盘原图",config.outputRoot);
            if(a.isEmpty())return;
            auto b=file("② 选择同位置、只开"+role.currentText()+"的低曝光图",QFileInfo(a).absolutePath());
            if(!b.isEmpty())analyzeBatch({{a,b,false}},{});
        });
        connect(&reset,&QPushButton::clicked,this,[this]{
            if(QMessageBox::question(this,"清空当前列表","仅清空"+role.currentText()+"列表，磁盘原图和标定结果会保留。",QMessageBox::Yes|QMessageBox::No,QMessageBox::No)==QMessageBox::Yes){
                current().clear();folders[side()].clear();rebuild();intro();
            }
        });
        connect(&solveButton,&QPushButton::clicked,this,[this]{compute();});
        connect(&folder,&QPushButton::clicked,this,[this]{QDesktopServices::openUrl(QUrl::fromLocalFile(folders[side()]));});
        auto timer=new QTimer(this);
        connect(timer,&QTimer::timeout,this,[this]{
            if(running&&!stop&&Clock::now()-last>std::chrono::seconds(5)){
                ready=0;request={};sync();note("等待相机超时，请停止预览并检查连接。",true);
            }
        });
        timer->start(500);
        sync();intro();
    }
    ~SplitDialog()override{cancel=true;stop=true;camera.waitForFinished();work.waitForFinished();}
    void note(QString text,bool warn=false){
        status.setText(text);status.setToolTip(text);
        status.setStyleSheet(warn?"background:#fff0e1;color:#914811;padding:8px":"background:#e5f2f7;color:#204d68;padding:8px");
    }
    void intro(){
        note("两张之间保持相机和棋盘不动。切换曝光由软件完成，激光开关由你操作。导入散图后请核实角色并手动勾选。");
    }
    QString settingsKey()const{return QString("split/%1/%2/").arg(cam.serial).arg(side());}
    void readSettings(){
        QSettings prefs("WeldVision","SplitCalibration");
        for(int i=0;i<2;i++){
            auto prefix=settingsKey()+QString::number(i);
            exp[i].setValue(prefs.value(prefix+"us",i?10000:100000).toInt());
            gain[i].setValue(prefs.value(prefix+"db",i?0:10).toDouble());
        }
    }
    void sync(){
        bool idle=!running&&!busy,free=running&&!stop&&!waiting()&&!busy;
        bool empty=rows[0].empty()&&rows[1].empty()&&folders[0].isEmpty()&&folders[1].isEmpty();
        nx.setEnabled(idle&&empty);ny.setEnabled(idle&&empty);pitch.setEnabled(idle&&empty);
        role.setEnabled(idle&&!fixedRole);open.setEnabled(idle);manual.setEnabled(idle);
        for(int i=0;i<2;++i){exp[i].setEnabled(idle);gain[i].setEnabled(idle);}
        preview.setText(running?"停止预览":"开始预览");preview.setEnabled(!busy&&(!running||!stop));
        toggle.setText(mode?"返回棋盘曝光":"试看激光曝光");
        toggle.setEnabled(free&&partial.isEmpty());redo.setEnabled(free&&!partial.isEmpty());
        folder.setEnabled(!folders[side()].isEmpty());folder.setToolTip(folders[side()]);
        snap.setEnabled(free&&ready>=3&&(!mode||!partial.isEmpty()));
        snap.setText(!mode?"① 双灯关 · 拍棋盘":partial.isEmpty()?"试看中 · 先返回棋盘曝光":"② 只开"+role.currentText()+" · 拍光条");
        step.setText(!running?"先设置两档参数，再开始预览。可试看激光曝光，停止后调整。每组拍两张，换组再移动。":
            stop?"正在关闭上一次预览…":QString("%1   %2 µs / %3 dB　%4\n%5")
              .arg(mode?"激光":"棋盘").arg(exp[mode].value()).arg(gain[mode].value()).arg(ready<3?"等待稳定":"预览中")
              .arg(mode?"只开"+role.currentText()+"，保持不动。":"关两只激光，棋盘完整入镜，放稳后拍。"));
        int n=0;for(auto& row:current())n+=row.selected;
        total.setText(QString("%1 · 已选 %2 / %3 组　试算至少 2 组，建议 6–10 组").arg(role.currentText()).arg(n).arg(current().size()));
        table.setEnabled(idle);solveButton.setEnabled(idle&&n>=2);
        reset.setEnabled(idle&&(!current().empty()||!folders[side()].isEmpty()));
        showOn.setEnabled(idle&&!current().empty());showOff.setEnabled(showOn.isEnabled());
    }
    void begin(){
        if(config.serial.isEmpty()||config.serial!=cam.serial){note("实拍请先在设备调试选择与内参匹配的相机。可离线导入原图。",true);return;}
        if(config.outputRoot.trimmed().isEmpty()){note("请先设置输出目录。",true);return;}
        auto settings=config;settings.mode=ExperimentMode::Preview;settings.manualExposure=true;
        settings.exposureUs=exp[mode].value();settings.gainDb=gain[mode].value();
        settings.fps=std::min(config.fps,950000./std::max(exp[0].value(),exp[1].value()));
        QSettings prefs("WeldVision","SplitCalibration");
        for(int i=0;i<2;++i){
            auto prefix=settingsKey()+QString::number(i);
            prefs.setValue(prefix+"us",exp[i].value());prefs.setValue(prefix+"db",gain[i].value());
        }
        stop=false;running=true;ready=0;request={};last=Clock::now();
        auto id=++generation;
        view.showImage({});sync();
        camera.setFuture(QtConcurrent::run([this,settings,id]{
            return runLiveExperiment(settings,stop,unused,[this,id](const ExperimentFrame& f){
                if(stop||f.image.isNull())return;
                QMetaObject::invokeMethod(this,[this,id,im=f.image,time=Clock::now()]{
                    if(!running||id!=generation||stop||Clock::now()-time>std::chrono::seconds(1))return;
                    last=Clock::now();view.showImage(im);
                    if(im.size()!=QSize(cam.width,cam.height)){
                        ready=0;request={};sync();note("相机分辨率与内参不一致。",true);return;
                    }
                    if(ready<3){++ready;sync();return;}
                    if(waiting()&&time>request){request={};capture(im);}
                },Qt::QueuedConnection);
            });
        }));
    }
    void switchTo(int target){
        mode=target;restart=true;ready=0;request={};stop=true;sync();
    }
    QJsonObject settingsFields()const{
        return {{"board_exposure_us",exp[0].value()},{"board_gain_db",gain[0].value()},
            {"stripe_exposure_us",exp[1].value()},{"stripe_gain_db",gain[1].value()},
            {"role",side()},{"columns",nx.value()},{"rows",ny.value()},{"square_mm",pitch.value()}};
    }
    QString ensureFolder(){
        auto &dir=folders[side()];
        if(!dir.isEmpty())return dir;
        if(config.outputRoot.trimmed().isEmpty())throw std::runtime_error("请先设置输出目录。");
        auto dest=QDir(config.outputRoot).absoluteFilePath("独立光平面标定/"+role.currentText()+"/"+stamp());
        if(!QDir().mkpath(dest))throw std::runtime_error("无法建立标定目录。");
        auto meta=settingsFields();
        meta["camera_serial"]=cam.serial;meta["format"]="WeldVision/split-1";
        writeFile(dest+"/session.json",meta);
        dir=dest;log->add("系统标定","独立光平面目录 "+dir);
        return dir;
    }
    void capture(const QImage& im){
        try{
            if(mode==0){
                auto prefix=ensureFolder()+"/"+stamp();
                writeFile(prefix+"_settings.json",settingsFields());
                saveImage(prefix+"_off.png",im);partial=prefix;
                note("棋盘原图已保存。保持棋盘与相机不动，只开"+role.currentText()+"，检查预览再拍。");
                switchTo(1);
            }else if(!partial.isEmpty()){
                Photos p{partial+"_off.png",partial+"_on.png"};
                saveImage(p.on,im);
                partial.clear();
                analyzeBatch({p},{});
                switchTo(0);
            }
        }catch(const std::exception &e){sync();note(QString::fromUtf8(e.what()),true);}
    }
    void analyzeBatch(std::vector<Photos> files,QString dir){
        busy=true;sync();note("原图保留在原处，正在识别棋盘和光条…");
        work.setFuture(QtConcurrent::run([this,files=std::move(files),dir,c=cam,g=grid(),mm=pitch.value(),r=side()]()mutable{
            Batch batch;
            try{
                if(!dir.isEmpty()){
                    auto result=discover(dir,c,r,g,mm);
                    files=std::move(result.pairs);batch.note=result.summary;
                }
                for(auto& p:files){
                    if(cancel)break;
                    batch.data.push_back(analyze(p,c,g,mm));
                }
            }catch(const std::exception& e){batch.error=QString::fromUtf8(e.what());}
            return batch;
        }));
    }
    QString detail(const Sample& s){
        QString msg=s.error.isEmpty()?QString("光条跨度约 %1 mm · %2 点").arg(num(s.span,1)).arg(s.stripe.points.size()):s.error;
        if(!s.warnings.empty())msg+="　"+s.warnings.join("，");
        if(s.files.unassigned)msg+="　请核对开关身份后手动勾选。";
        return msg;
    }
    void finish(){
        auto b=work.result();busy=false;
        if(!b.error.isEmpty()){sync();note(b.error,true);return;}
        int added=0;
        for(auto &s:b.data){
            auto same=[&](const Row& r){return r.s.files.off==s.files.off&&r.s.files.on==s.files.on;};
            if(std::any_of(current().begin(),current().end(),same))continue;
            bool select=s.usable()&&!s.files.unassigned;
            current().push_back({std::move(s),select,{}});++added;
        }
        if(!added){sync();note(b.note+" 未新增配对。可用「手选两张」补充。",true);return;}
        clearDepth();rebuild();
        auto &s=current().back().s;
        QString desc=b.note.isEmpty()?detail(s):b.note+" 请逐行复查。";
        if(running)desc=(s.usable()?"本组已保存，关两灯再换位置。":"本组已保存但未采用，请重拍或换组。")+desc;
        note(desc,!s.usable()||!s.warnings.empty());
    }
    void clearDepth(){
        QSignalBlocker block(table);
        for(auto& r:current())r.depth.clear();
        for(int i=0;i<table.rowCount();++i)table.item(i,5)->setText("—");
    }
    void rebuild(){
        QSignalBlocker block(table);
        table.setRowCount(0);
        for(auto& r:current()){
            auto &s=r.s;int i=table.rowCount();
            table.insertRow(i);
            QString line=s.usable()?QString("%1  %2%3").arg(s.stripe.points.size()).arg(s.angle<0?"／":"＼",s.warnings.empty()?"":" !"):"未采用";
            QStringList values{"",QString::number(i+1),s.board.centerZ>0?num(s.board.centerZ,1):"—",
                s.board.centerZ>0?num(s.board.rms,3):"—",line,r.depth.isEmpty()?"—":r.depth};
            for(int col=0;col<values.size();++col){
                auto cell=new QTableWidgetItem(values[col]);
                if(!col){
                    cell->setCheckState(r.selected?Qt::Checked:Qt::Unchecked);
                    if(!s.usable())cell->setFlags(Qt::NoItemFlags);
                }
                cell->setToolTip(s.files.off+"\n"+s.files.on+"\n"+detail(s));
                if(col==4&&(!s.warnings.empty()||!s.usable()))cell->setForeground(QColor("#9d4d15"));
                table.setItem(i,col,cell);
            }
        }
        if(table.rowCount())table.selectRow(table.rowCount()-1);
        if(!running){
            if(current().empty())view.showImage({});else inspect(true);
        }
        sync();
    }
    void inspect(bool laser){
        int row=table.currentRow();
        if(running||busy||row<0||row>=int(current().size()))return;
        auto& s=current()[row].s;
        QString path=laser?s.files.on:s.files.off;
        auto im=QImage(path).convertToFormat(QImage::Format_RGB32);
        if(im.isNull()){view.showImage({});note("无法打开原图 "+path,true);return;}
        {
            QPainter p(&im);
            p.setPen(QPen(QColor("#35e792"),std::max(2,im.width()/700)));
            if(!laser)for(auto pt:s.board.corners)p.drawEllipse(QPointF(pt.x,pt.y),6,6);
            p.setPen(QPen(QColor("#00cafa"),std::max(3,im.width()/480)));
            if(laser)for(auto pt:s.stripe.pixels)p.drawPoint(QPointF(pt.x,pt.y));
        }
        view.showImage(im);
        auto info=QFileInfo(path);
        note(info.dir().dirName()+"/"+info.fileName()+"　"+detail(s),!s.usable()||!s.warnings.empty());
    }
    QJsonObject fields(const LaserPlanes& data){
        auto o=calibrationOutputFields(cam);o.remove("laser_plane");
        for(int i=0;i<2;i++)if(data[i]){
            auto p=*data[i];
            o[i?"tracking_laser_plane":"start_laser_plane"]=QJsonArray{p[0],p[1],p[2],p[3]};
        }
        return o;
    }
    void compute(){
        try{
            std::vector<const Sample*> chosen;int warnings=0;
            auto &other=rows[1-side()];
            for(auto& row:current())if(row.selected){
                for(auto& alt:other)if(alt.selected&&alt.s.files.on==row.s.files.on)
                    throw std::runtime_error("同一张激光图被两路勾选，请核对两路列表。");
                chosen.push_back(&row.s);
            }
            CalibrationReview review;
            auto r=splitplane::solveReviewed(chosen,planes[1-side()],review);
            std::vector<int> source;
            for(int i=0;i<int(current().size());++i)if(current()[i].selected)source.push_back(i);
            QJsonObject audit;
            const auto notes=review.report(source,audit);
            for(auto it=review.skipped.cbegin();it!=review.skipped.cend();++it){
                auto &row=current()[source.at(it.key())];
                row.selected=false;row.depth="排除";
                row.s.warnings.append(it.value());
                row.s.warnings.removeDuplicates();
            }
            warnings=0;
            QJsonArray samples;
            int worst=-1,k=0;double maxDepth=-1;
            for(int i=0;i<int(current().size());++i){
                auto &row=current()[i];if(!row.selected)continue;
                auto& s=row.s;
                if(!s.warnings.isEmpty())++warnings;
                row.depth=r.depthRms[k]<0?QString("未复核"):num(r.depthRms[k],3);
                if(r.depthRms[k]>maxDepth){maxDepth=r.depthRms[k];worst=i;}
                auto reference=[](const QString& file){
                    QFileInfo f(file);return f.dir().dirName()+"/"+f.fileName();
                };
                samples.append(QJsonObject{{"index",i+1},{"board",reference(s.files.off)},
                    {"laser",reference(s.files.on)},{"center_z_mm",s.board.centerZ},
                    {"board_rms_px",s.board.rms},{"stripe_points",int(s.stripe.points.size())},
                    {"span_mm",s.span},{"clipped_fraction",s.clipped},{"matched_corners",s.registeredCorners},
                    {"shift_px",s.registeredCorners?QJsonValue(s.shiftPx):QJsonValue(QJsonValue::Null)},
                    {"warnings",QJsonArray::fromStringList(s.warnings)},
                    {"depth_rms_mm",r.depthRms[k]<0?QJsonValue(QJsonValue::Null):QJsonValue(r.depthRms[k])},
                    {"plane_rms_mm",r.omittedRms[k]<0?QJsonValue(QJsonValue::Null):QJsonValue(r.omittedRms[k])}});
                ++k;
            }
            rebuild();if(worst>=0)table.selectRow(worst);
            auto summary=QString("%1 · %2 组，%3 组有提示。平面残差 %4 mm。\n逐组留出复核，最大深度 RMS %5 mm（第 %6 组）。请核对角色，复核值不代表焊缝精度。")
                .arg(role.currentText()).arg(k).arg(warnings).arg(num(r.rms,3)).arg(num(maxDepth,3)).arg(worst+1);
            if(worst<0)summary=QString("%1 · 采用 %2 组，平面残差 %3 mm。无独立深度复核。").arg(role.currentText()).arg(k).arg(num(r.rms,3));
            summary+=notes;
            QStringList details;
            for(auto value:samples){
                const auto entry=value.toObject();
                QStringList warnings;
                for(auto w:entry["warnings"].toArray())warnings<<w.toString();
                if(!warnings.empty())details<<QString("第 %1 组 · ").arg(entry["index"].toInt())+warnings.join("，");
            }
            auto question=summary+"\n仅保存不替换当前参数。应用时只更新本路光平面。";
            if(planes[1-side()])question+="\n请确认另一路仍对应当前安装关系。";
            QMessageBox confirm(!notes.isEmpty()||warnings?QMessageBox::Warning:QMessageBox::Question,
                                "核对光平面标定",question,QMessageBox::NoButton,this);
            if(!details.empty())confirm.setDetailedText(details.join("\n"));
            auto *apply=confirm.addButton("保存并应用",QMessageBox::AcceptRole);
            auto *save=confirm.addButton("仅保存",QMessageBox::ActionRole);
            auto *back=confirm.addButton("返回检查",QMessageBox::RejectRole);
            confirm.setDefaultButton(back);confirm.exec();
            const bool use=confirm.clickedButton()==apply;
            if(!use&&confirm.clickedButton()!=save){note(summary,!notes.isEmpty());return;}
            auto dir=ensureFolder();sync();
            auto updated=planes;updated[side()]=r.plane;
            auto o=fields(updated);
            auto refs=cam.intrinsicRefs;
            refs.remove(side()?"tracking_laser_plane":"start_laser_plane");
            o["intrinsic_refs"]=refs;
            auto merged=CalibrationParts{}.merged(o,CalibrationParts::All,cam.serial);
            merged.solved(side()?CalibrationParts::Tracking:CalibrationParts::Start);
            o=merged.fields();refs=o["intrinsic_refs"].toObject();
            o["plane_review"]=audit;
            o["columns"]=nx.value();o["rows"]=ny.value();o["square_mm"]=pitch.value();
            o["max_depth_rms_mm"]=maxDepth<0?QJsonValue(QJsonValue::Null):QJsonValue(maxDepth);
            o["solved_role"]=side();o["checked_pairs"]=samples;o["plane_rms_mm"]=r.rms;
            auto token=stamp();
            auto dest=dir+"/plane_"+token+".json";
            if(use)writeFile(dir+"/before_"+token+".json",fields(planes));
            writeFile(dest,o);
            auto read=readCameraCalibrationFile(dest);parseCameraCalibration(read);
            if(!parseLaserPlane(read[side()?"tracking_laser_plane":"start_laser_plane"]))
                throw std::runtime_error("未能复核标定文件。");
            if(!use){
                log->add("系统标定","仅保存 "+summary+" "+dest);
                note("已保存，工作台未更改。文件 "+dest);return;
            }
            cam.intrinsicRefs=refs;
            planes=updated;changed=true;
            log->add("系统标定",summary+" "+dest);
            note("已应用 "+role.currentText()+"。文件 "+dest);
        }catch(const std::exception& e){note(QString::fromUtf8(e.what()),true);}
    }
};
}
bool calibrateSeparate(QWidget *parent,const CameraCalibration &cam,const ExperimentSettings &cfg,RunLog *log,LaserPlanes &planes,int target){
    SplitDialog dialog(parent,cam,cfg,log,planes,target);
    dialog.exec();
    if(dialog.changed)planes=dialog.planes;
    return dialog.changed;
}
