#include "cloud_panel.h"
#include <QtConcurrentRun>
#include <opencv2/imgproc.hpp>

class CloudView final:public QWidget{
    QPoint last;
    double yaw=.78,tilt=.26,zoom=1;
    vertical::Point center{};
    double extent=1;
    QImage image;
    QPointF screen(vertical::Point p)const{
        auto q=p-center;
        double u=q[0]*cos(yaw)-q[1]*sin(yaw);
        double v=q[2]*cos(tilt)+(q[0]*sin(yaw)+q[1]*cos(yaw))*sin(tilt);
        double scale=zoom*.84*std::min(width(),height())/extent;
        return {width()*.5+u*scale,height()*.5-v*scale};
    }
public:
    vertical::Result data;
    void reset(){zoom=1;yaw=.78;tilt=.26;update();}
    void setImage(QImage img){data={};image=img;update();}
    void display(vertical::Result next){
        image={};data=std::move(next);
        if(!data.points.empty()){
            auto lo=data.points.front(),hi=lo;
            for(auto p:data.points)for(int i=0;i<3;++i){
                lo[i]=std::min(lo[i],p[i]);hi[i]=std::max(hi[i],p[i]);
            }
            center=(lo+hi)*.5;extent=std::max(1.,cv::norm(hi-lo));
            if(data.count){
                auto first=std::find_if(data.rows.begin(),data.rows.end(),[](auto &r){return r.segment;});
                auto end=std::find_if(data.rows.rbegin(),data.rows.rend(),[](auto &r){return r.segment;});
                center=(first->point+end->point)*.5;extent=std::max(55.,cv::norm(first->point-end->point));
            }
        }
        reset();
    }
    void mousePressEvent(QMouseEvent *e)override{last=e->pos();}
    void mouseMoveEvent(QMouseEvent *e)override{
        auto d=e->pos()-last;last=e->pos();
        if(e->buttons()&Qt::LeftButton){yaw+=d.x()*.012;tilt=std::clamp(tilt+d.y()*.012,-1.57,1.57);update();}
    }
    void mouseDoubleClickEvent(QMouseEvent*)override{reset();}
    void wheelEvent(QWheelEvent *e)override{zoom=std::clamp(zoom*std::pow(1.15,e->angleDelta().y()/120.),.08,20.);update();}
    void paintEvent(QPaintEvent*)override{
        QPainter p(this);p.fillRect(rect(),QColor("#112430"));p.setPen(QColor("#deedf3"));
        if(!image.isNull()){
            auto size=image.size().scaled(this->size(),Qt::KeepAspectRatio);
            p.drawImage(QRect((width()-size.width())/2,(height()-size.height())/2,size.width(),size.height()),image);return;
        }
        if(data.points.empty()){
            const auto box=rect().adjusted(24,12,-24,-12);
            if(data.error.isEmpty())p.drawText(box,Qt::AlignCenter|Qt::TextWordWrap,"现场点「采集立缝」记录一层，离线可打开采集目录");
            else{
                p.setPen(QColor("#ffcb81"));
                p.drawText(box,Qt::AlignCenter|Qt::TextWordWrap,data.error);
            }
            return;
        }
        QPolygonF buckets[3];
        size_t stride=std::max<size_t>(1,data.points.size()/90000);
        for(size_t i=0;i<data.points.size();i+=stride)
            buckets[data.face.empty()?0:data.face[i]]<<screen(data.points[i]);
        const QColor colors[]{QColor("#536d7b"),QColor("#36b3ed"),QColor("#63dfba")};
        for(int k=0;k<3;++k){p.setPen(QPen(colors[k],k?1.6:1));p.drawPoints(buckets[k]);}
        p.setRenderHint(QPainter::Antialiasing);
        for(auto &line:vertical::tracks(data,false)){
            QPolygonF poly;for(auto q:line)poly<<screen(q);
            p.setPen(QPen(QColor("#ffac46"),2));p.drawPolyline(poly);
        }
        p.setPen(Qt::NoPen);p.setBrush(QColor("#ffac46"));
        for(const auto &s:data.rows)if(s.segment)p.drawEllipse(screen(s.point),3,3);
        if(data.notch){
            auto mark=screen(*data.notch);
            p.setPen(QPen(QColor("#ff7591"),2));
            QPolygonF rim;rim<<mark;for(auto q:data.edge)rim<<screen(q);p.drawPolyline(rim);
            p.setBrush(QColor("#ff7591"));p.drawEllipse(mark,5,5);
            auto anchor=mark+QPointF(-43,-22);p.drawLine(mark,anchor);
            p.fillRect(QRectF(anchor.x()-90,anchor.y()-13,90,26),QColor("#112430"));
            p.setPen(Qt::white);
            p.drawText(QRectF(anchor.x()-90,anchor.y()-13,88,26),Qt::AlignCenter,"孔口候选");
            if(width()>=510&&height()>=280&&zoom<=1.01){
                // Magnify the actual edge samples with the same projection.
                const QRectF inset(width()-171,height()-137,158,124);
                p.save();p.setPen(QColor("#52717e"));p.setBrush(QColor("#183343"));
                p.drawRoundedRect(inset,6,6);
                p.setPen(Qt::white);p.drawText(inset.adjusted(10,6,0,0),Qt::AlignTop,"孔边放大");
                auto src=rim.boundingRect();
                const double ratio=std::min(127./std::max(1.,src.width()),62./std::max(1.,src.height()));
                QPolygonF detail;
                for(auto q:rim)detail<<inset.center()+QPointF(0,14)+(q-src.center())*ratio;
                p.setPen(QPen(QColor("#ff8aa3"),2));p.drawPolyline(detail);
                p.setBrush(QColor("#ff8aa3"));p.drawEllipse(detail.first(),4,4);p.restore();
            }
        }
        p.setPen(Qt::white);p.drawText(14,23,data.source);
    }
};

CloudPanel::CloudPanel(std::function<void()> start,std::function<QString()> root):output(root){
    auto *page=new QVBoxLayout(this);
    auto *top=new QHBoxLayout;
    page->addLayout(top);
    auto *title=new QLabel("立焊 · 分层横扫");
    title->setStyleSheet("font-size:19px;font-weight:bold");top->addWidget(title);top->addStretch();
    auto button=[&](QBoxLayout *bar,QString name,auto fn){
        auto *btn=new QPushButton(name);bar->addWidget(btn);connect(btn,&QPushButton::clicked,this,fn);return btn;
    };
    button(top,"合成示例",[this]{if(!busy&&!loading)run({});})->setObjectName("cloudDemo");
    button(top,"导入 XYZ / TXT",[this]{
        if(busy||loading)return;
        auto path=QFileDialog::getOpenFileNames(this,"可多选同一坐标系的局部点云 · 毫米，Z 向上，每行前三列 XYZ",{},"点云 (*.xyz *.txt)");
        if(!path.isEmpty())add(QStringList{path});
    });
    button(top,"打开采集目录",[this]{
        if(busy||loading)return;
        auto path=QFileDialog::getExistingDirectory(this,"选择含 profile_poses.jsonl 的立焊原图目录",output());
        if(!path.isEmpty())add(QStringList{path});
    });
    save.setText("保存结果");top->addWidget(&save);
    connect(&save,&QPushButton::clicked,this,[this]{
        try{
            QString folder;
            vertical::save(view->data,output(),lastThreshold,lastDirection,folder);
            message.setText("已保存 · "+QDir::toNativeSeparators(folder));
            QDesktopServices::openUrl(QUrl::fromLocalFile(folder));
        }catch(const std::exception &e){message.setText(QString::fromUtf8(e.what()));}
    });
    auto *body=new QHBoxLayout;page->addLayout(body,1);
    auto *left=new QVBoxLayout;body->addLayout(left,3);
    view=new CloudView;view->setMinimumSize(280,200);left->addWidget(view,1);
    left->addWidget(new QLabel("蓝绿  两块立板　橙  交线　粉  孔边候选　·　拖动旋转，滚轮缩放"));
    controls=new QWidget;
    body->addWidget(controls,2);
    auto *right=new QVBoxLayout(controls);right->setContentsMargins(5,0,0,0);
    auto text=[&](QString line){auto *l=new QLabel(line);l->setWordWrap(true);right->addWidget(l);};
    text("① 查光条 · 只开跟踪激光，竖线选「逐行找光条」。");
    auto *params=new QHBoxLayout;right->addLayout(params);
    threshold.setRange(10,250);threshold.setValue(80);threshold.setMinimumWidth(102);
    direction.addItems({"自动判向","逐行找光条","逐列找光条"});
    direction.setCurrentIndex(1);
    direction.setToolTip("按图像中的方向选择。竖线逐行，横线逐列，方向不确定可用自动判向。");
    params->addWidget(new QLabel("灰度阈值"));params->addWidget(&threshold);params->addWidget(&direction);
    button(params,"单图查光条",[this]{
        auto path=QFileDialog::getOpenFileName(this,"选工业相机单线原图",output(),"原图 (*.bmp *.png *.jpg)");
        if(path.isEmpty())return;
        QImage img(path);
        if(img.isNull()){message.setText("无法读取图片。");return;}
        still=img.convertToFormat(QImage::Format_Grayscale8);showStripe(still);
    });
    auto changed=[this]{
        if(!still.isNull())showStripe(still);
        else if(view->data.poses.total>0){
            message.setText("光条参数已修改，点击「重新分析」更新结果。");
            refresh();
        }
    };
    connect(&threshold,&QSpinBox::valueChanged,this,changed);
    connect(&direction,&QComboBox::currentIndexChanged,this,changed);
    text("② 采一层 · 横扫两块立板，最下层带上孔口和底板。");
    auto *group=new QHBoxLayout;right->addLayout(group);
    reference.setRange(-1,128);reference.setSpecialValueText("基座系");reference.setPrefix("用户系 ");reference.setValue(-1);
    reference.setToolTip("选择本次采集的坐标系，Z 轴向上。导入目录沿用原记录。");
    group->addWidget(&reference);
    append.setText("追加下一层");append.setToolTip("勾选后，下一次采集或导入合并到当前组。新焊缝请取消。");
    group->addWidget(&append);group->addWidget(&layerInfo);group->addStretch();
    remove.setText("撤回一层");group->addWidget(&remove);
    connect(&remove,&QPushButton::clicked,this,[this]{
        auto paths=layers;if(paths.size()>1){paths.removeLast();run(paths);}
    });
    single.setText("已确认仅开启跟踪激光，关闭起点激光");right->addWidget(&single);
    auto *bar=new QHBoxLayout;right->addLayout(bar);
    limit.setRange(5,1000);limit.setValue(100);limit.setMinimumWidth(116);
    bar->addWidget(new QLabel("采集帧数"));bar->addWidget(&limit);
    record.setText("采集立缝");record.setObjectName("cloudCapture");
    record.setStyleSheet("QPushButton:enabled {background:#12687a;color:white;font-weight:bold;}");
    bar->addWidget(&record,1);
    connect(&single,&QCheckBox::toggled,this,[this]{refresh();});
    connect(&record,&QPushButton::clicked,this,[start]{start();});
    reopen.setText("重新分析");bar->addWidget(&reopen);
    connect(&reopen,&QPushButton::clicked,this,[this]{run(layers.isEmpty()?pending:layers);});
    auto *send=new QHBoxLayout;right->addLayout(send);
    send->addWidget(new QLabel("③ 分段预览"));order.addItems({"从上往下","从下往上"});
    send->addWidget(&order);plan.setText("查看轨迹");plan.setObjectName("cloudPlan");send->addWidget(&plan,1);
    plan.setStyleSheet("QPushButton:enabled {background:#12687a;color:white;font-weight:bold;}");
    connect(&plan,&QPushButton::clicked,this,[this]{if(preview)preview(view->data,order.currentIndex()==0);});
    summary.setWordWrap(true);summary.setStyleSheet("font-weight:bold;color:#11627b;");
    right->addWidget(&summary);
    sections.setColumnCount(4);sections.setHorizontalHeaderLabels({"段号","下界 mm","上界 mm","截面数"});
    sections.horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    sections.verticalHeader()->hide();sections.setMinimumHeight(75);
    sections.setEditTriggers(QAbstractItemView::NoEditTriggers);right->addWidget(&sections,1);
    message.setTextFormat(Qt::PlainText);
    message.setStyleSheet("background:#e5f2f6;padding:7px");message.setWordWrap(true);
    page->addWidget(&message);
    message.setText("先连接相机与机器人只读位姿。采集只记录数据，横移由现场安排。下一层勾选「追加下一层」，同系上下留重叠。");
    connect(&job,&QFutureWatcher<vertical::Result>::finished,this,[this]{
        loading=false;
        auto result=job.result();
        if(!result.points.empty()){
            layers=pending;
            if(layers.isEmpty())append.setChecked(false);
        }
        view->display(std::move(result));
        const auto &r=view->data;
        if(r.points.empty())summary.setText(r.poses.total?r.poses.summary()+" · 未生成点云":"无可用点云");
        else summary.setText(QString("%1 点  ·  %2 个有效截面  ·  %3 段").arg(r.points.size()).arg(r.count).arg(r.segments)
          +(r.count?QString("  ·  倾斜 %1°").arg(r.tilt,0,'f',1):QString()));
        QString hint;
        if(r.poses.total&&!r.points.empty()){
            hint=r.poses.summary()+QString("，有效轮廓 %1 帧。").arg(r.used);
            if(r.missingImages)hint+=QString("缺原图 %1 帧。").arg(r.missingImages);
            if(r.shortProfiles)hint+=QString("光条有效点不足 %1 帧。").arg(r.shortProfiles);
        }
        const auto text=hint+(!r.error.isEmpty()?r.error:r.review+" 上下界为观测范围，缺测不跨段。仅预览。");
        if(r.points.empty()&&!layers.isEmpty())
            message.setText("本次合并失败，原有各层已保留。点「重新分析」可恢复原组。");
        else if(r.points.empty()&&r.poses.total)
            message.setText("可在原采集目录查看 profile_poses.jsonl 和 time_match.csv。没有匹配位姿的帧不能用于重建。");
        else message.setText(text);
        message.setToolTip(text+(r.poses.total?"\n"+r.poses.advice():QString()));

        for(size_t i=0;i<r.rows.size();){
            if(!r.rows[i].segment){++i;continue;}
            size_t j=i+1;
            while(j<r.rows.size()&&r.rows[j].segment==r.rows[i].segment)++j;
            int row=sections.rowCount();sections.insertRow(row);
            double lo=r.rows[i].point[2],hi=lo;
            if(row==0&&r.notch&&cv::norm(*r.notch-r.rows[i].point)<=4.5)lo=(*r.notch)[2];
            for(size_t k=i+1;k<j;++k){lo=std::min(lo,r.rows[k].point[2]);hi=std::max(hi,r.rows[k].point[2]);}
            QStringList items{QString::number(r.rows[i].segment),QString::number(lo,'f',2),
                QString::number(hi,'f',2),QString::number(j-i)};
            for(int k=0;k<4;++k)sections.setItem(row,k,new QTableWidgetItem(items[k]));
            i=j;
        }
        refresh();
    });
    refresh();
}


void CloudPanel::refresh(){
    controls->setEnabled(!busy&&!loading);
    record.setEnabled(single.isChecked()&&!busy&&!loading);
    const bool current=!busy&&!loading&&!view->data.points.empty()&&
        (layers.isEmpty()||!QFileInfo(layers.first()).isDir()||
         (lastThreshold==threshold.value()&&lastDirection==direction.currentIndex()));
    save.setEnabled(current);
    plan.setEnabled(current&&view->data.error.isEmpty()&&!vertical::tracks(view->data,false).empty());
    reopen.setEnabled(!layers.isEmpty()||(!pending.isEmpty()&&view->data.poses.total>0));remove.setEnabled(layers.size()>1);
    append.setEnabled(!layers.isEmpty());
    layerInfo.setText(layers.isEmpty()?"":QString("%1 组").arg(layers.size()));
    layerInfo.setToolTip(layers.join("\n"));
}
void CloudPanel::setCapturing(bool active){busy=active;refresh();}
void CloudPanel::add(QStringList paths){
    if(loading||busy||paths.isEmpty())return;
    if(append.isChecked()&&!layers.isEmpty())paths=layers+paths;
    else layers.clear(); // A failed first layer must not reuse a different seam.
    run(paths);
}
void CloudPanel::run(QStringList paths){
    if(loading||busy)return;
    pending=paths;message.setToolTip({});
    loading=true;still={};sections.setRowCount(0);view->display({});
    summary.setText("分析中…");message.setText("正在合并同系点云，复核板面和底部孔口…");
    lastThreshold=threshold.value();lastDirection=direction.currentIndex();
    refresh();
    job.setFuture(QtConcurrent::run([paths,t=lastThreshold,d=lastDirection]{return vertical::combine(paths,t,d);}));
}
void CloudPanel::showStripe(const QImage &img){
    cv::Mat gray(img.height(),img.width(),CV_8UC1,const_cast<uchar*>(img.constBits()),size_t(img.bytesPerLine()));
    auto line=vertical::stripe(gray,threshold.value(),direction.currentIndex());
    QImage overlay=img.convertToFormat(QImage::Format_RGB32);
    QPainter painter(&overlay);painter.setPen(QPen(QColor("#00edb4"),std::max(2,img.width()/520)));
    for(auto p:line)painter.drawPoint(QPointF(p.x,p.y));
    painter.end();message.setToolTip({});view->setImage(overlay);sections.setRowCount(0);refresh();
    summary.setText(QString("单图 · %1 个候选像素").arg(line.size()));
    message.setText("绿色应贴合本帧竖向激光。检查孔边是否被反光淹没。单图只检查光条。");
}
void CloudPanel::started(){
    single.setChecked(false);
    if(!append.isChecked())layers.clear();
    stats={};matches.clear();still={};message.setToolTip({});
    view->display({});sections.setRowCount(0);summary.setText("等待首帧");
    message.setText("采集中 · 顶部「停止采集」只停止记录，不控制机械臂。");
}
void CloudPanel::progress(const ExperimentFrame &f){
    if(!f.image.isNull())view->setImage(f.image);
    summary.setText(QString("采集 %1 帧 · ").arg(f.index)+stats.summary());
}
void CloudPanel::matched(const alignment::Output &o){
    const QString status=o.status=="ok"&&!o.pose?QString("no_matrix"):o.status;
    stats.add(status);
    if(stats.total==1||stats.total%5==0){
        summary.setText(stats.summary());
        if(!stats.matched)message.setText(stats.advice());
        else message.setText("已收到同步位姿。结束后自动分析本层，软件不控制机械臂。");
    }
    QJsonObject fields{{"index",o.input.index},{"frame_id",QString::number(o.input.deviceId)},
        {"ticks",QString::number(o.input.time.ticks)},{"status",status}};
    if(o.pose&&o.status=="ok"){
        fields[o.userIndex<0?"base_from_tool":"user_from_tool"]=eye::rows(*o.pose);
        if(o.userIndex>=0)fields["user_index"]=o.userIndex;
    }
    matches+=QJsonDocument(fields).toJson(QJsonDocument::Compact)+'\n';
}
void CloudPanel::saveMatches(ExperimentSummary &r){
    if(r.folder.isEmpty())return;
    QSaveFile file(QDir(r.folder).filePath("profile_poses.jsonl"));
    if(!file.open(QIODevice::WriteOnly)||file.write(matches)!=matches.size()||!file.commit()){
        r.message+=" 逐帧位姿保存失败。";r.outcome=ExperimentSummary::Failure;return;
    }
    r.message+=" "+stats.summary()+"。"+stats.advice();
    if((stats.matched<stats.total||!stats.matched)&&r.outcome==ExperimentSummary::Success)
        r.outcome=ExperimentSummary::Notice;
}
void CloudPanel::finished(QString dir,QString msg,bool success){
    message.setText(msg);
    if(success&&!dir.isEmpty())add({dir});
    else summary.setText(stats.total?stats.summary()+" · 采集中断":"采集中断，请查看运行日志。");
}
