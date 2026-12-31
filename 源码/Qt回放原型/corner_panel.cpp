#include "corner_panel.h"
#include "corner_end.h"
#include <QtWidgets>
#include <QtConcurrentRun>
#include <cmath>
#include <algorithm>

namespace corner {
namespace {
class View final:public QWidget{
    QPoint cursor;
    double az=.53,el=-.42,scale=1.;
public:
    const Scan *scan=nullptr;
    Result result;
    Continuation check;
    int count=0;
    View(){setMinimumSize(300,230);setCursor(Qt::OpenHandCursor);}
    void reset(){az=.53;el=-.42;scale=1;update();}
    void mousePressEvent(QMouseEvent *e)override{cursor=e->pos();setCursor(Qt::ClosedHandCursor);}
    void mouseReleaseEvent(QMouseEvent *)override{setCursor(Qt::OpenHandCursor);}
    void mouseMoveEvent(QMouseEvent *e)override{
        auto d=e->pos()-cursor;cursor=e->pos();az+=d.x()*.012;el=std::clamp(el+d.y()*.01,-1.45,1.45);update();
    }
    void wheelEvent(QWheelEvent *e)override{scale=std::clamp(scale*std::pow(1.12,e->angleDelta().y()/120.),.3,8.);update();}
    void paintEvent(QPaintEvent*)override{
        QPainter g(this);g.fillRect(rect(),QColor("#102838"));
        g.setRenderHint(QPainter::Antialiasing);
        if(!scan||count<1||!scan->error.isEmpty()){
            g.setPen(Qt::white);g.drawText(rect().adjusted(20,20,-20,-20),Qt::AlignCenter|Qt::TextWordWrap,
                scan&&!scan->error.isEmpty()?scan->error:"等待轮廓");return;
        }
        const auto &r=result;
        const int shown=check.shown?check.shown:r.evidenceCount?r.evidenceCount:count;
        const int begin=std::max(0,shown-160);
        P origin{};
        if(r.wall)origin=*r.wall;
        else if(r.last)origin=*r.last;
        else for(int i=begin;i<shown;i++)if(!scan->frames[i].points.empty()){origin=scan->frames[i].points.front();break;}
        const bool basis=cv::norm(r.along)>.9;
        auto view=[&](P p){
            p-=origin;
            if(basis)p=P(p.dot(r.along),p.dot(r.lateral),p.dot(r.up));
            return QPointF(p[0]*std::cos(az)+p[1]*std::sin(az),
                (p[0]*std::sin(az)-p[1]*std::cos(az))*std::sin(el)-p[2]*std::cos(el));
        };
        double xmin=0,xmax=0,ymin=0,ymax=0;
        int points=0;
        for(int i=begin;i<shown;i++)for(auto p:scan->frames[i].points){
            if(cv::norm(p-origin)>65)continue;
            auto a=view(p);++points;
            xmin=std::min(xmin,a.x());xmax=std::max(xmax,a.x());
            ymin=std::min(ymin,a.y());ymax=std::max(ymax,a.y());
        }
        const double k=scale*std::min((width()-56)/std::max(15.,xmax-xmin),(height()-95)/std::max(15.,ymax-ymin));
        auto screen=[&](P p){return QPointF(width()/2.,height()/2.)+(view(p)-QPointF((xmin+xmax)/2,(ymin+ymax)/2))*k;};
        auto poly=[&](std::initializer_list<P> path,QColor color){
            QPolygonF pp;for(auto a:path)pp<<screen(a);
            g.setBrush(color);g.setPen(QPen(color.lighter(190),1));g.drawPolygon(pp);
        };
        if(r.wall){
            auto side=r.lateral-r.along*(r.normal.dot(r.lateral)/r.normal.dot(r.along));
            auto up=r.up-r.along*(r.normal.dot(r.up)/r.normal.dot(r.along));
            int sign=0;
            for(int i=begin;i<shown;++i)for(auto p:scan->frames[i].points)sign+=(p-origin).dot(side)>1?1:(p-origin).dot(side)<-1?-1:0;
            side*=sign<0?-16.:16.;up*=16;
            poly({origin,origin+side,origin+side+up,origin+up},QColor(47,174,160,35));
        }
        g.setBrush(Qt::NoBrush);
        QPolygonF regular,face,current;
        for(int i=begin;i<shown;i++){
            auto &frame=scan->frames[i];
            for(auto p:frame.points){
                if(cv::norm(p-origin)>65)continue;
                if(i==shown-1)current<<screen(p);
                else if(r.wall&&std::abs((p-origin).dot(r.normal))<.45)face<<screen(p);
                else regular<<screen(p);
            }
        }
        auto plot=[&](const QPolygonF &pts,QColor c,double w){g.setPen(QPen(c,w,Qt::SolidLine,Qt::RoundCap));g.drawPoints(pts);};
        plot(regular,QColor(152,198,229,150),1.8);plot(face,QColor("#54d9c1"),2.1);
        plot(current,QColor("#f4e16c"),2.8);
        if(r.wall&&r.last){
            g.setPen(QPen(QColor("#ecf6fa"),1.5,Qt::DashLine));g.drawLine(screen(*r.last),screen(*r.wall));
        }
        for(int i=begin;i<shown;i++)if(scan->frames[i].joint){
            g.setPen(QPen(scan->mode==SeamLine?QColor("#83909f"):QColor("#eef9ff"),4,Qt::SolidLine,Qt::RoundCap));g.drawPoint(screen(*scan->frames[i].joint));
        }
        for(const auto &pick:r.selected){
            g.setPen(QPen(pick.recovered?QColor("#78f2b3"):Qt::white,5,Qt::SolidLine,Qt::RoundCap));
            g.drawPoint(screen(pick.point));
        }
        QPolygonF rim;for(auto p:r.rim)rim<<screen(p);
        g.setPen(QPen(QColor("#ffad60"),3.5));g.drawPolyline(rim);
        auto marker=[&](const std::optional<P> &p,QColor c,double radius){
            if(!p)return;
            auto pos=screen(*p);g.setPen(QPen(c,2.5));g.drawEllipse(pos,radius,radius);
        };
        marker(r.last,!r.selected.empty()&&r.selected.back().recovered?QColor("#78f2b3"):Qt::white,5);
        marker(r.wall,QColor("#54d9c1"),8);
        if(check.through){
            marker(check.start,QColor("#48e2ec"),6);marker(check.finish,QColor("#48e2ec"),6);
            const auto pos=screen(*r.end);
            g.setPen(QPen(QColor("#ff9669"),2.5));
            g.drawLine(pos+QPointF(-8,-8),pos+QPointF(8,8));
            g.drawLine(pos+QPointF(-8,8),pos+QPointF(8,-8));
        }else marker(r.end,check.floorAt?QColor("#ffca54"):QColor("#ff8967"),12);
        g.setPen(QColor("#c6dce5"));
        const auto caption=check.through?QString("后续复核 · 第 %1 至 %2 帧沿原焊缝前进").arg(check.first).arg(check.through):
            r.evidenceCount?QString("判定依据 · 截至第 %1 帧 · %2 点").arg(r.confirmationIndex).arg(points):
            QString("近端 %1 帧   /   %2 点   ·   拖动旋转，滚轮缩放").arg(shown-begin).arg(points);
        g.drawText(16,26,points?caption:"无有效三维轮廓");
        g.drawText(16,height()-16,check.through?"橙叉 原交点   青圈 后续复核首末点   白 选中":
            check.floorAt?"黄圈 待复核交点   白 选中   绿 轮廓补选":
            scan->mode==SeamLine?"灰 原折点   白 选中   绿 轮廓补选   橙 孔边   红 候选":
            width()<530?"白 折点   黄 光条   青 端板   橙 孔边   红 终点候选":
            "白色  折点   ·   黄色  当前光条   ·   青色  端板   ·   橙色  孔边   ·   红圈  终点候选");
    }
};
}
void review(QWidget *parent,const QString &folder){
    QDialog dialog(parent);
    dialog.setWindowTitle("平焊终点分析");
    dialog.setObjectName("cornerDialog");
    if(parent&&parent->testAttribute(Qt::WA_DontShowOnScreen))dialog.setAttribute(Qt::WA_DontShowOnScreen);
    dialog.setWindowFlag(Qt::WindowMaximizeButtonHint);
    dialog.resize(QSize(1110,720).boundedTo(dialog.screen()->availableGeometry().size()-QSize(35,75)));
    dialog.setStyleSheet("QDialog{background:#f3f7fa;} QLabel{color:#193b50;} QComboBox,QPushButton,QDoubleSpinBox{min-height:25px;padding:2px 6px;} QGroupBox{font-weight:bold;}");
    auto *root=new QVBoxLayout(&dialog);
    root->setContentsMargins(16,12,16,12);root->setSpacing(10);
    QWidget controls;
    QComboBox model,mode;
    model.setObjectName("endShape");mode.setObjectName("analysisMode");
    model.addItems({"无孔墙角","当前立板开孔","后方端板开孔","自由端","下缘遮挡","扫描不足",
                    "孔边后出现低点","短时反光后继续","交点后焊缝延续","底板单侧延伸"});
    model.setCurrentIndex(1);
    mode.addItems({"自动识别","板面相接 · 仅求交","板面相接＋查孔","T 型 · 焊缝直线＋孔边（试验）"});
    const auto chosenMode=[&]{return mode.currentIndex()==3?SeamLine:mode.currentIndex()==1?Wall:mode.currentIndex()==2?Inspect:Auto;};
    QLabel title,notice;
    title.setStyleSheet("font-size:19px;font-weight:bold;");
    QPushButton open("打开跟踪目录"),demo("模拟扫描"),reset("复位视角"),save("导出分析 JSON"),close("关闭");
    auto *top=new QHBoxLayout;
    top->addWidget(&title,1);top->addWidget(&demo);top->addWidget(&open);top->addWidget(&mode);
    root->addLayout(top);
    auto *settings=new QHBoxLayout(&controls);settings->setContentsMargins(0,0,0,0);
    QDoubleSpinBox width,height,step;QCheckBox noise("加噪声与散点");
    noise.setChecked(true);
    settings->addWidget(&model);
    auto field=[&](QString name,QDoubleSpinBox &w,double low,double high,double value){
        w.setRange(low,high);w.setValue(value);w.setMinimumWidth(98);w.setSingleStep(.5);w.setDecimals(2);w.setKeyboardTracking(false);
        settings->addWidget(new QLabel(name));settings->addWidget(&w);
    };
    field("孔宽",width,5,15,10);field("孔高",height,2.5,8,5);field("间距",step,.25,2,.5);step.setSingleStep(.25);
    settings->addWidget(new QLabel("mm"));settings->addSpacing(8);settings->addWidget(&noise);settings->addStretch();root->addWidget(&controls);
    Scan scan;View view;view.setObjectName("cornerView");
    auto *body=new QHBoxLayout;
    body->addWidget(&view,1);
    auto *group=new QWidget;group->setFixedWidth(340);group->setStyleSheet("background:white;border-radius:6px;");
    auto *side=new QVBoxLayout(group);side->setSpacing(6);side->setContentsMargins(13,10,13,10);
    QLabel message,values,stats,frameName;
    stats.setObjectName("cornerEvidence");
    values.setStyleSheet("font-size:14px;");stats.setStyleSheet("font-size:13px;");
    message.setObjectName("cornerMessage");values.setObjectName("cornerValues");
    message.setWordWrap(true);stats.setWordWrap(true);values.setTextInteractionFlags(Qt::TextSelectableByMouse);
    frameName.setStyleSheet("font-weight:bold;");
    side->addWidget(&message);side->addWidget(&frameName);
    side->addWidget(&values);side->addWidget(&stats);side->addStretch();
    body->addWidget(group);root->addLayout(body,1);
    QPushButton play("播放"),compare("原判定帧");QSlider slider(Qt::Horizontal);QLabel pos;
    compare.setObjectName("cornerCompare");
    slider.setObjectName("endFrame");play.setObjectName("playEnd");pos.setMinimumWidth(126);
    auto *bar=new QHBoxLayout;
    bar->addWidget(&play);bar->addWidget(&slider,1);bar->addWidget(&pos);bar->addWidget(&compare);bar->addWidget(&reset);
    root->addLayout(bar);
    auto *footer=new QHBoxLayout;
    notice.setWordWrap(true);notice.setStyleSheet("color:#456377;");
    footer->addWidget(&notice,1);footer->addWidget(&save);footer->addWidget(&close);
    root->addLayout(footer);
    QTimer timer;timer.setInterval(85);
    auto pause=[&]{timer.stop();play.setText("播放");};
    auto refresh=[&]{
        scan.mode=chosenMode();
        int n=std::min(slider.value(),int(scan.frames.size()));
        view.scan=&scan;view.count=n;view.result=analyze(scan,n);
        const auto &r=view.result;
        view.check=reviewContinuation(scan,r,n?scan.frames[n-1].index:0);view.update();
        const auto &check=view.check;
        const bool canCompare=n&&scan.mode==SeamLine&&r.kind=="line_corner"&&r.confirmationIndex>0&&
                              r.confirmationIndex<scan.frames.back().index;
        compare.setVisible(canCompare);
        if(canCompare)compare.setText(scan.frames[n-1].index==r.confirmationIndex?"复核后续":"原判定帧");
        message.setStyleSheet(check.through||check.floorAt?
            "font-size:16px;font-weight:bold;background:#fff0d7;color:#914311;padding:8px;":
            "font-size:16px;font-weight:bold;background:#e0f1ef;color:#106257;padding:8px;");
        message.setText(check.through?"交点后仍见同线折点，已隔离 B 候选":
                        check.floorAt?"B 候选待复核 · 底板光条单侧延伸":r.message);
        pos.setText(n?QString("第 %1 / %2 帧").arg(scan.frames[n-1].index).arg(scan.frames.back().index):"无数据");
        frameName.setText(scan.frame+"  ·  X    Y    Z  (mm)");
        auto row=[](QString label,QString s){return "<span style='color:#637987'>"+label+"</span><br><b>"+s.toHtmlEscaped().replace(" ","&nbsp;")+"</b><br>";};
        const bool recovered=!r.selected.empty()&&r.selected.back().recovered;
        QString label=recovered?"末个选点（轮廓补选）":"末个稳定点";
        if(!r.end&&r.gapBlockedAt)label="末个选点（仅供复核）";
        if(r.last)label+=QString(" · 第 %1 帧").arg(r.lastIndex);
        QString text=row(label,xyz(r.last));
        if(scan.mode==SeamLine){
            text+=row(check.through?"原几何判定帧":"候选判定帧",r.confirmationIndex?QString::number(r.confirmationIndex):"—");
        }else text+=row("端板与焊缝延长线交点",xyz(r.wall));
        text+=row(check.through?"原交点（已隔离）":check.floorAt?"几何交点（待复核）":"几何终点候选",xyz(r.end));
        if(scan.mode==SeamLine)text+=row("端点依据",r.kind=="side_hole"?
            (r.usedMidpoint?"A · 末选点与首个缺口投影间取中点":"A · 沿用末选点的沿缝位置"):
            check.through?"后续折点与交点矛盾，复核导出不列候选":
            r.kind=="line_corner"?"B · 横向折线交点":"等待证据");
        else text+=row("过焊孔估算",r.width>0?QString("宽 %1 mm　高 %2 mm").arg(r.width,0,'f',2).arg(r.height,0,'f',2):
            r.kind=="solid"?"未见孔口":r.kind=="wall"?"未检查":r.kind=="free"?"自由端":"待确认");
        if(scan.demo)text+=row("模拟真值",xyz(scan.truth));
        values.setText(text);
        QString diag=QString("有效轮廓 %1 帧　端板支持 %2 帧").arg(r.matched).arg(r.wallFrames);
        if(scan.mode==SeamLine)diag=QString("有效轮廓 %1 帧　选中 %2 点\n其中轮廓补选 %3 点").arg(r.matched).arg(r.accepted)
            .arg(std::count_if(r.selected.begin(),r.selected.end(),[](const auto &p){return p.recovered;}));
        if(r.firstRimAt)diag+=QString("\n孔边始于第 %1 帧 · 连续 %2 点\n首个缺口投影相对末选点 %3 mm")
            .arg(r.firstRimAt).arg(r.rim.size()).arg(r.firstGapOffset,0,'f',2);
        if(r.gapBlockedAt)diag+=QString("\n第 %1 帧拦截 B · 孔边后支撑不足").arg(r.gapBlockedAt);
        if(r.throughBlockedAt)diag+=QString("\n第 %1 帧拦截 B · 两侧光条延伸").arg(r.throughBlockedAt);
        if(check.through){
            diag+=QString("\n第 %1 至 %2 帧 · 连续 %3 个双侧折点\n沿缝相对交点 %4 至 %5 mm")
                .arg(check.first).arg(check.through).arg(check.observations)
                .arg(check.firstMm,0,'f',2).arg(check.throughMm,0,'f',2);
        }else if(check.floorAt){
            diag+=QString("\n第 %1 帧起底板单侧延伸 %2 帧\n请排查后方孔口、反光或视场裁切。")
                .arg(check.floorAt).arg(check.floorFrames);
        }else if(r.oneThroughAt)diag+=QString("\n第 %1 帧两侧延伸，单帧需复核").arg(r.oneThroughAt);
        if(r.wall)diag+=QString("\n端板沿缝拟合 RMS %1 mm").arg(r.rms,0,'f',3);
        if(r.estimated)diag+=QString("\n其中 %1 帧按收帧时刻估算").arg(r.estimated);
        if(n&&!scan.frames[n-1].issue.isEmpty())diag+="\n当前帧 · "+scan.frames[n-1].issue;
        if(r.end&&scan.truth)diag+=QString("\n与模拟真值相差 %1 mm").arg(cv::norm(*r.end-*scan.truth),0,'f',3);
        if(check.through)diag+=QString("\n复核依据截至第 %1 帧").arg(check.through);
        else if(r.evidenceCount)diag+=QString("\n播放第 %1 帧 · 左图为历史判定依据").arg(scan.frames[n-1].index);
        stats.setText(diag);
    };
    auto display=[&](Scan input){
        pause();scan=std::move(input);
        mode.setEnabled(!scan.demo||model.currentIndex()<6);
        title.setText(scan.source.isEmpty()?"墙角与过焊孔分析":scan.source);
        controls.setVisible(scan.demo);
        view.reset();
        {QSignalBlocker guard(&mode);mode.setCurrentIndex(scan.mode==SeamLine?3:scan.mode==Wall?1:scan.mode==Inspect?2:0);}
        bool valid=scan.error.isEmpty()&&!scan.frames.empty();
        if(!valid)scan.frames.clear();
        {
            QSignalBlocker guard(&slider);
            slider.setRange(valid?1:0,int(scan.frames.size()));
            int initial=slider.maximum();
            if(scan.reviewIndex>0)for(int i=0;i<slider.maximum();++i)
                if(scan.frames[i].index==scan.reviewIndex){initial=i+1;break;}
            if(initial&&initial<slider.maximum()&&scan.mode==SeamLine){
                auto check=reviewContinuation(scan,analyze(scan),scan.frames.back().index);
                if(check.through)initial=check.shown;
            }
            slider.setValue(initial);
        }
        play.setEnabled(valid);slider.setEnabled(valid);save.setEnabled(valid);
        notice.setText(scan.demo?"合成三维轮廓 · 未模拟全部光学反射。候选仅用于算法试验，未连接机器人。":
            "仅作离线复核 · 默认 Z 轴向上，使用原跟踪选区或已存轮廓。候选不发送，不写入轨迹。");
        refresh();
    };
    auto generate=[&]{
        const bool conflict=model.currentIndex()>=6;
        step.setEnabled(!conflict);
        bool hole=model.currentIndex()==1||model.currentIndex()==2;
        width.setEnabled(hole);height.setEnabled(hole);
        if(model.currentIndex()>=8){
            display(simulateContinuation(model.currentIndex()==8,noise.isChecked()));
            notice.setText(model.currentIndex()==8?
                "合成反例 · 固定步距 1 mm。点「原判定帧」与「复核后续」对照，橙叉为原先的几何交点。":
                "合成反例 · 固定步距 0.5 mm。只有底板延伸时仍可能存在后方端板，请复核孔口和视场。");
            return;
        }
        if(conflict){
            display(simulateConflict(model.currentIndex()==7,noise.isChecked()));
            notice.setText("固定合成反例 · 忽略灰色参数。证据冲突时应拦截 B，不强判 A。仅供离线复核，不发送。");
            return;
        }
        auto data=simulate(Shape(model.currentIndex()),width.value(),height.value(),step.value(),noise.isChecked());
        data.mode=scan.demo?chosenMode():SeamLine;
        display(std::move(data));
    };
    QFutureWatcher<Scan> worker;
    auto load=[&](const QString &dir){
        pause();dialog.setEnabled(false);title.setText("正在读取跟踪数据…");
        worker.setFuture(QtConcurrent::run([dir]{return loadAnalysis(dir);}));
    };
    QObject::connect(&worker,&QFutureWatcher<Scan>::finished,&dialog,[&]{
        dialog.setEnabled(true);
        try{display(worker.result());}
        catch(...){Scan s;s.error="分析失败，请检查轮廓或原图。";display(s);}
    });
    QObject::connect(&slider,&QSlider::valueChanged,&dialog,refresh);
    QObject::connect(&slider,&QSlider::sliderPressed,&dialog,pause);
    QObject::connect(&compare,&QPushButton::clicked,&dialog,[&]{
        pause();
        const int index=view.result.confirmationIndex;
        if(view.count<1||index<=0)return;
        if(scan.frames[view.count-1].index==index){slider.setValue(slider.maximum());return;}
        auto it=std::lower_bound(scan.frames.begin(),scan.frames.end(),index,
                                 [](const Slice &s,int k){return s.index<k;});
        if(it!=scan.frames.end()&&it->index==index)slider.setValue(int(it-scan.frames.begin())+1);
    });
    QObject::connect(&mode,&QComboBox::currentIndexChanged,&dialog,refresh);
    QObject::connect(&model,&QComboBox::currentIndexChanged,&dialog,generate);
    for(auto w:{&width,&height,&step})QObject::connect(w,&QDoubleSpinBox::valueChanged,&dialog,generate);
    QObject::connect(&noise,&QCheckBox::toggled,&dialog,generate);
    QObject::connect(&demo,&QPushButton::clicked,&dialog,generate);
    QObject::connect(&reset,&QPushButton::clicked,&dialog,[&]{view.reset();});
    QObject::connect(&timer,&QTimer::timeout,&dialog,[&]{
        slider.setValue(slider.value()+1);if(slider.value()==slider.maximum())pause();
    });
    QObject::connect(&play,&QPushButton::clicked,&dialog,[&]{
        if(timer.isActive()){pause();return;}
        if(slider.value()==slider.maximum())slider.setValue(1);
        timer.start();play.setText("暂停");
    });
    QObject::connect(&open,&QPushButton::clicked,&dialog,[&]{
        pause();
        auto dir=QFileDialog::getExistingDirectory(&dialog,"选择跟踪实验目录",folder);
        if(!dir.isEmpty())load(dir);
    });
    QObject::connect(&save,&QPushButton::clicked,&dialog,[&]{
        pause();
        if(view.count<1)return;
        auto name=QFileDialog::getSaveFileName(&dialog,"导出本帧分析",scan.demo?"模拟终点.json":"墙角复核.json","JSON (*.json)");
        if(name.isEmpty())return;
        auto data=QJsonDocument(reviewReport(scan,scan.frames[view.count-1].index)).toJson();
        QSaveFile file(name);
        if(!file.open(QIODevice::WriteOnly)||file.write(data)!=data.size()||!file.commit())
            QMessageBox::warning(&dialog,"导出失败","请检查目标目录。");
        else notice.setText("已导出 · "+QDir::toNativeSeparators(name));
    });
    QObject::connect(&close,&QPushButton::clicked,&dialog,&QDialog::reject);
    if(folder.isEmpty())generate();else load(folder);
    dialog.exec();timer.stop();worker.waitForFinished();
    view.scan=nullptr;
}
}
