#include "plan_panel.h"
#include "welding_path.h"
#include <algorithm>
#include <cmath>

using namespace planning;
namespace {
QString num(double v,int n=1){return QString::number(std::abs(v)<1e-9?0:v,'f',n);}
QString triple(V v,int n=1){return num(v[0],n)+"  /  "+num(v[1],n)+"  /  "+num(v[2],n);}
V vectorOf(QJsonValue a){
    auto v=a.toArray();return {v.at(0).toDouble(),v.at(1).toDouble(),v.at(2).toDouble()};
}
Input rough(const QJsonObject &row){
    int id=row["seam_id"].toInt();
    int kind=row["weld_position"].toArray().at(0).toInt();
    QString name=id?QString("%1 号 · %2").arg(id).arg(QStringList{"平焊","立焊","圆弧焊"}[kind]):"手动粗点";
    Input in{{},name+" · 粗点",id?"user":"base",id};
    if(kind==2)in.note="圆弧仅有起终点，无法确定弧线。请导入含中间点的跟踪 CSV。";
    else{
        in.raw={vectorOf(row["start_point"]),vectorOf(row["end_point"])};
        in.note="仅按粗起点 → 粗终点预览直线。枪姿由右侧参数生成。";
        if(kind==1)in.note+=QString(" 文件朝向角 %1°，未套作枪姿。").arg(num(row["angle_deg"].toArray().at(0).toDouble()));
    }
    return in;
}
QString coord(QString frame){
    if(frame=="file")return "外部文件坐标系";
    if(frame=="base")return "基座系";
    if(frame=="user")return "用户系 · 编号未定";
    if(frame.startsWith("user_"))return "用户系 "+frame.mid(5);
    return "示例坐标系";
}
const QColor cyan("#44e2c1"),gold("#ffbf63"),muted("#abc6d6"),deep("#102737");
const QColor axesColor[]={QColor("#ff8179"),QColor("#9ad969"),QColor("#69b9ff")};
void stroke(QPainter &p,QPointF a,QPointF b,QColor c,double w){
    p.setPen(QPen(c,w,Qt::SolidLine,Qt::RoundCap));p.drawLine(a,b);
}
void dot(QPainter &p,QPointF a,QColor c,double r){
    p.setPen(Qt::NoPen);p.setBrush(c);p.drawEllipse(a,r,r);
}
void arrow(QPainter &p,QPointF a,QPointF b,QColor color,double w=2){
    stroke(p,a,b,color,w);
    QLineF l(a,b);
    if(l.length()<7)return;
    auto v=(b-a)/l.length();QPointF n(-v.y(),v.x());
    p.setPen(Qt::NoPen);p.setBrush(color);
    p.drawPolygon(QPolygonF{b,b-8*v+3.5*n,b-8*v-3.5*n});
}
class SpeedPlot:public QWidget {
public:
    const Plan *plan=nullptr;
    double time=0;
    std::function<void(double)> seek;
    SpeedPlot(){setMinimumHeight(76);setMaximumHeight(105);setCursor(Qt::PointingHandCursor);}
    void paintEvent(QPaintEvent*)override{
        QPainter p(this);p.setRenderHint(QPainter::Antialiasing);
        p.fillRect(rect(),Qt::white);
        if(plan->nodes.empty())return;
        const double end=plan->nodes.back().time;
        auto xy=[&](double t,double v){return QPointF(86+(width()-106)*t/end,height()-22-(height()-36)*v/plan->peak);};
        p.setPen(QColor("#355366"));
        p.drawText(9,18,"mm/s");
        p.drawText(9,height()-23,num(plan->peak,2));
        p.drawText(83,height()-5,"0 s");
        p.drawText(QRect(140,height()-21,width()-155,20),Qt::AlignRight|Qt::AlignVCenter,num(end,2)+" s");
        QPainterPath path;path.moveTo(xy(0,0));
        for(auto &n:plan->nodes)path.lineTo(xy(n.time,n.speed));
        p.fillPath(path,QColor("#d4f3ee"));
        p.setPen(QPen(QColor("#11867c"),2));p.drawPath(path);
        stroke(p,xy(0,0),xy(end,0),QColor("#b3c8d0"),1);
        stroke(p,xy(time,0),xy(time,plan->peak),QColor("#cc762d"),1.5);
        dot(p,xy(time,plan->at(time).speed),QColor("#dc7620"),4);
    }
    void mousePressEvent(QMouseEvent *e)override{
        if(!plan->nodes.empty())seek(std::clamp((e->position().x()-86)/(width()-106),0.,1.)*plan->nodes.back().time);
    }
    void mouseMoveEvent(QMouseEvent *e)override{if(e->buttons()&Qt::LeftButton)mousePressEvent(e);}
};
}

class PlanView:public QWidget {
public:
    const Plan *plan=nullptr;
    const Input *input=nullptr;
    Node current;
    double yaw=-.58,pitch=.53,zoom=1;
    QPointF pan,last;
    bool frames=true,raw=true,followTip=false;
    PlanView(){setMinimumSize(300,200);setCursor(Qt::OpenHandCursor);}
    void reset(int i=0){
        yaw=i==3?-CV_PI/2:i==0?-.58:0;
        pitch=i==1?CV_PI/2:i==0?.53:0;zoom=1;pan={};update();
    }
    void mousePressEvent(QMouseEvent *e)override{last=e->position();setCursor(Qt::ClosedHandCursor);}
    void mouseReleaseEvent(QMouseEvent*)override{setCursor(Qt::OpenHandCursor);}
    void mouseDoubleClickEvent(QMouseEvent*)override{reset();}
    void mouseMoveEvent(QMouseEvent *e)override{
        QPointF d=e->position()-last;last=e->position();
        if(e->buttons()&Qt::LeftButton){yaw+=d.x()*.008;pitch=std::clamp(pitch+d.y()*.008,-CV_PI/2,CV_PI/2);}
        if(e->buttons()&Qt::RightButton)pan+=d;
        update();
    }
    void wheelEvent(QWheelEvent *e)override{
        const double prev=zoom;
        zoom=std::clamp(zoom*std::pow(1.15,e->angleDelta().y()/120.),.18,40.);
        QPointF center=e->position()-QPointF(width()/2.,height()/2.);
        pan=center+(pan-center)*(zoom/prev);
        update();e->accept();
    }
    void paintEvent(QPaintEvent*)override{
        QPainter p(this);p.setRenderHint(QPainter::Antialiasing);
        QLinearGradient bg(0,0,0,height());bg.setColorAt(0,deep);bg.setColorAt(1,QColor("#183849"));
        p.fillRect(rect(),bg);p.setPen(muted);
        if(plan->nodes.empty()){
            p.drawText(rect().adjusted(38,22,-38,-22),Qt::AlignCenter|Qt::TextWordWrap,plan->error);
            return;
        }
        auto &a=plan->nodes;
        const V right(std::cos(yaw),std::sin(yaw),0);
        const V up(std::sin(yaw)*std::sin(pitch),-std::cos(yaw)*std::sin(pitch),std::cos(pitch));
        auto project=[&](V v){return QPointF(right.dot(v),-up.dot(v));};
        V low=a.front().p,high=low;
        for(auto &n:a)for(int k=0;k<3;++k){
            low[k]=std::min(low[k],n.p[k]); high[k]=std::max(high[k],n.p[k]);
        }
        V center=(low+high)*.5;
        double span=std::max(.001,cv::norm(high-low));
        double size=.24*span;
        double scale=std::min((width()-104.)/span,(height()-95.)/(span*.47));
        double x=0,y=0;
        for(auto &n:a){
            QPointF q=project(n.p-center);
            x=std::max(x,std::abs(q.x()));y=std::max(y,std::abs(q.y()));
        }
        size=std::min(size,(height()-85.)*.48/scale);
        scale=zoom*std::min({scale,(width()-58.)/(2*x+size*1.5),(height()-63.)/(2*y+size*1.4)});
        if(followTip){
            center=current.p;
            scale=zoom*std::min(width(),height())*.42/size;
        }
        auto screen=[&](V v){return QPointF(width()*.5,height()*.5)+pan+project(v-center)*scale;};
        const double unit=std::pow(10.,std::floor(std::log10(span/3.)));
        const double grid=span/unit>12?5*unit:span/unit>6?2*unit:unit;
        const int count=int(std::ceil(.6*span/grid));
        const double ground=low[2]-.055*span;
        auto base=[&](double i,double j){return V(center[0]+grid*i,center[1]+grid*j,ground);};
        for(int i=-count;i<=count;++i){
            QColor c=i==0?QColor("#34576b"):QColor("#25485b");
            stroke(p,screen(base(i,-count)),screen(base(i,count)),c,1);
            stroke(p,screen(base(-count,i)),screen(base(count,i)),c,1);
        }
        QPolygonF route,done,shadow;
        for(auto &n:a){
            route<<screen(n.p);
            shadow<<screen({n.p[0],n.p[1],ground});
            if(n.time<=current.time)done<<screen(n.p);
        }
        done<<screen(current.p);
        p.setPen(QPen(QColor("#678698"),1,Qt::DashLine));p.drawPolyline(shadow);
        p.setPen(QPen(QColor("#58a6cc"),3));p.drawPolyline(route);
        p.setPen(QPen(cyan,3.5));p.drawPolyline(done);
        if(raw){
            size_t stride=std::max<size_t>(1,input->raw.size()/1200);
            for(size_t i=0;i<input->raw.size();i+=stride)dot(p,screen(input->raw[i]),QColor(235,248,255,172),1.65);
        }
        if(frames)for(int i=0;i<=6;++i){
            auto &n=a[(a.size()-1)*i/6];
            auto end=screen(n.p+n.axes*V(0,0,-size*.32));
            stroke(p,screen(n.p),end,QColor(250,194,115,150),1.8);
            dot(p,end,gold,2);
        }
        for(int i:{-1,1}){
            QPointF q=i<0?route.first():route.last();
            dot(p,q,deep,7);dot(p,q,i<0?cyan:gold,4.5);
            p.setPen(i<0?cyan:gold);
            const bool vertical=std::abs(route.first().x()-route.last().x())<60;
            p.drawText(q+(vertical?QPointF(12,4):QPointF(-14,22)),i<0?"起点":"终点");
        }
        // Stylised bent torch. All parts move under the same rigid transform.
        auto tip=screen(current.p);
        auto gun=[&](double x,double z){return screen(current.p+current.axes*V(x*size,0,-z*size));};
        auto tube=[&](QPointF a,QPointF b,double w,QColor c){
            stroke(p,a,b,deep,w+2);stroke(p,a,b,c,w);
            stroke(p,a+QPointF(-1,-1),b+QPointF(-1,-1),c.lighter(142),w*.32);
        };
        double w=std::clamp(size*scale*.09,4.,18.);
        tube(gun(-.33,1),gun(-.3,.76),w*1.7,QColor("#3f7998"));
        tube(gun(-.3,.76),gun(-.052,.54),w*.8,QColor("#abbcc9"));
        tube(gun(-.052,.54),gun(0,.44),w*.8,QColor("#abbcc9"));
        tube(gun(0,.44),gun(0,.30),w*1.5,QColor("#cf763a"));
        tube(gun(0,.30),gun(0,.09),w*1.24,QColor("#d2dae0"));
        stroke(p,gun(0,.09),tip,gold,2);
        dot(p,tip,gold,5);dot(p,tip,Qt::white,2);
        for(int i=0;i<3;++i){
            V e(0,0,0);e[i]=1;
            QPointF origin(44,height()-45),axis=origin+project(e)*23;
            arrow(p,origin,axis,axesColor[i],1.8);
            p.setPen(axesColor[i]);p.drawText(axis+project(e)*9+QPointF(-4,5),QString("XYZ").mid(i,1));
            arrow(p,tip,tip+project(current.axes*e)*std::clamp(size*scale*.33,22.,48.),axesColor[i]);
        }
        p.setPen(muted);p.drawText(15,23,"3D    /    虚拟枪尖 · 枪身示意");
        p.drawText(rect().adjusted(4,5,-14,-4),Qt::AlignRight|Qt::AlignTop,"网格  "+num(grid,grid<1?3:0)+" mm");
        p.drawText(rect().adjusted(90,0,-14,-10),Qt::AlignRight|Qt::AlignBottom,"左拖旋转    右拖平移    滚轮缩放");
    }
};
PlanPanel::PlanPanel(std::function<QJsonObject()> selected):slider(Qt::Horizontal){
    auto *root=new QVBoxLayout(this);root->setContentsMargins(10,9,10,8);
    root->setSpacing(6);
    auto *top=new QHBoxLayout;
    auto button=[&](QHBoxLayout *row,QString label,auto action){
        auto *b=new QPushButton(label);
        connect(b,&QPushButton::clicked,this,action);row->addWidget(b);return b;
    };
    button(top,"看示例",[this]{demo();});
    button(top,"当前焊道",[this,selected]{setSources({rough(selected())});})
        ->setToolTip("读取「实时定位」当前选择或手动填写的粗起终点。");
    button(top,"导入 JSON / CSV",[this]{
        pause();
        auto file=QFileDialog::getOpenFileName(this,"导入粗焊道或跟踪记录",{},"焊道与跟踪记录 (*.json *.csv)");
        if(file.isEmpty())return;
        auto error=load(file);
        if(!error.isEmpty())QMessageBox::warning(this,"保留原预览",error);
    });
    follow.setText("跟踪缓冲");follow.setCheckable(true);
    follow.setToolTip("查看最近一次实时跟踪的用户系或基座系有效点。采集中自动刷新，停止后可播放。");
    follow.setStyleSheet("QPushButton:checked{color:white;background:#137a70;}");
    top->addWidget(&follow);
    source.setMinimumContentsLength(10);
    source.setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    top->addWidget(&source,1);
    save.setText("导出规划 JSON");top->addWidget(&save);
    root->addLayout(top);
    auto *body=new QHBoxLayout;root->addLayout(body,1);
    auto *left=new QVBoxLayout;left->setSpacing(5);
    body->addLayout(left,1);
    auto *bar=new QHBoxLayout;
    summary.setStyleSheet("font-weight:600;color:#105964");
    summary.setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Preferred);
    bar->addWidget(&summary,1);
    view=new PlanView;view->plan=&plan;view->input=&input;
    for(int i=0;i<4;++i)button(bar,QStringList{"复位","俯视","正视","侧视"}[i],[this,i]{view->reset(i);});
    auto *lock=new QCheckBox("跟随枪尖");
    lock->setToolTip("放大并保持枪尖居中，便于观察局部姿态。取消后回到全景。");
    connect(lock,&QCheckBox::toggled,this,[this](bool on){
        view->followTip=on;view->pan={};view->zoom=1;view->update();
    });
    bar->insertWidget(1,lock);
    left->addLayout(bar);
    left->addWidget(view,1);
    values.setStyleSheet("background:#e4eef2;padding:5px 8px;font-size:13px;color:#173e55;");
    values.setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Preferred);
    left->addWidget(&values);
    auto *plot=new SpeedPlot;graph=plot;plot->plan=&plan;
    plot->seek=[this](double t){pause();tick(t);};
    plot->setToolTip("横轴为规划时间，纵轴为枪尖速度。单击或拖动查看任意时刻。");
    left->addWidget(graph);
    auto *playBar=new QHBoxLayout;
    play.setText("播放");play.setMinimumWidth(74);
    play.setStyleSheet("QPushButton:enabled{background:#116b61;color:white;}");
    playBar->addWidget(&play);
    button(playBar,"回起点",[this]{pause();tick(0);});
    slider.setRange(0,100000);
    playBar->addWidget(&slider,1);
    for(double x:{.25,.5,1.,2.,5.,10.,20.})rate.addItem(QString::number(x)+" ×",x);
    rate.setCurrentIndex(2);rate.setMinimumWidth(78);
    playBar->addWidget(&rate);
    left->addLayout(playBar);
    auto *scroll=new QScrollArea;
    scroll->setFrameShape(QFrame::NoFrame);scroll->setWidgetResizable(true);
    scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    auto *panel=new QWidget;panel->setObjectName("planSettings");
    panel->setStyleSheet("#planSettings{background:white;}");
    scroll->setWidget(panel);body->addWidget(scroll);
    auto *settings=new QVBoxLayout(panel);settings->setSpacing(6);
    auto header=[&](QString label){
        auto *text=new QLabel(label);
        text->setStyleSheet("font-weight:bold;color:#116865;background:#e7f4f1;padding:4px 6px;");
        settings->addWidget(text);
    };
    auto wrap=[&](QLabel &l){
        l.setWordWrap(true);l.setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Preferred);
        l.setStyleSheet("font-size:13px;color:#385c70;");settings->addWidget(&l);
    };
    header("路径与速度");wrap(info);
    auto field=[&](QString label,QAbstractSpinBox &box,QString help){
        auto *row=new QHBoxLayout;
        auto *n=new QLabel(label);
        n->setToolTip(help);box.setToolTip(help);
        box.setMinimumWidth(116);box.setKeyboardTracking(false);
        row->addWidget(n);row->addStretch();row->addWidget(&box);
        settings->addLayout(row);
    };
    auto real=[&](QString label,QDoubleSpinBox &box,double lo,double hi,double value,double step,QString help){
        box.setDecimals(step<1?2:1);box.setRange(lo,hi);box.setValue(value);box.setSingleStep(step);
        field(label,box,help);
        connect(&box,&QDoubleSpinBox::valueChanged,this,[this]{rebuild();});
    };
    real("插值间距 mm",spacing,.1,100,options.spacing,.5,"沿平滑后的折线等距取样，保留明显转角和首尾。");
    smooth.setRange(0,20);smooth.setValue(options.smooth);
    field("平滑次数",smooth,"0 保留原折线。次数越多越平滑，也可能偏离真实位置。");
    connect(&smooth,&QSpinBox::valueChanged,this,[this]{rebuild();});
    real("目标速度 mm/s",speed,.1,1000,options.speed,.5,"枪尖沿路径的速度上限，首尾均为零速。");
    real("加减速 mm/s²",acceleration,.1,10000,options.acceleration,1,"沿路径的切向加速度上限，同时用于估算弯道限速。");
    real("角速度 °/s",angular,.1,360,options.angular,1,"枪姿变化快时自动降低行进速度。");
    header("虚拟枪姿");
    real("工作角 °",work,-180,180,options.work,1,"枪身从参考方向向横向倾斜。水平起步参考为上方，近竖直起步用立焊方位。");
    real("前倾角 °",lead,-80,80,options.lead,1,"正值使枪尖朝前进方向倾，负值反向。");
    real("枪轴旋转 °",roll,-180,180,options.roll,1,"绕焊丝方向旋转弯枪。");
    real("立焊方位 °",azimuth,-360,360,options.azimuth,1,"近竖直起步时，参考方向在 XY 平面内由 +X 向 +Y 旋转。");
    auto *display=new QHBoxLayout;
    auto *showRaw=new QCheckBox("原始点"),*showFrames=new QCheckBox("沿途枪轴");
    for(auto *c:{showRaw,showFrames}){c->setChecked(true);display->addWidget(c);}
    settings->addLayout(display);
    connect(showFrames,&QCheckBox::toggled,this,[this](bool on){view->frames=on;view->update();});
    connect(showRaw,&QCheckBox::toggled,this,[this](bool on){view->raw=on;view->update();});
    auto *explain=new QLabel("蓝线待走，绿线已走，黄线为枪轴。红、绿、蓝箭头为枪尖 X、Y、Z 轴。");
    explain->setWordWrap(true);explain->setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Preferred);
    explain->setStyleSheet("font-size:13px;color:#466779;");settings->addWidget(explain);
    header("跟踪缓冲");wrap(liveCount);settings->addStretch();
    scroll->setFixedWidth(std::max(300,panel->minimumSizeHint().width()+26));
    notice.setWordWrap(true);notice.setStyleSheet("color:#79511c;background:#fff3de;padding:4px 8px;font-size:13px;");
    root->addWidget(&notice);
    auto *defaults=button(playBar,"恢复参数",[this]{
        Options preset;
        QSignalBlocker a(spacing),b(smooth),c(speed),d(acceleration),e(angular),f(work),g(lead),h(roll),i(azimuth);
        spacing.setValue(preset.spacing);smooth.setValue(preset.smooth);speed.setValue(preset.speed);
        acceleration.setValue(preset.acceleration);angular.setValue(preset.angular);work.setValue(preset.work);
        lead.setValue(preset.lead);roll.setValue(preset.roll);azimuth.setValue(preset.azimuth);
        rebuild();
    });
    defaults->setToolTip("恢复右侧九项仿真参数，不更改标定。");
    connect(&follow,&QPushButton::toggled,this,[this](bool on){
        active=on;source.setEnabled(!on);pause();view->reset();time=0;
        if(on)updateWindow();
        else if(!sources.empty()){input=sources.at(source.currentIndex());rebuild();}
    });
    connect(&source,&QComboBox::currentIndexChanged,this,[this](int i){
        if(i<0||active)return;
        input=sources.at(i);view->reset();time=0;rebuild();
    });
    connect(&play,&QPushButton::clicked,this,[this]{
        if(timer.isActive()){pause();return;}
        if(plan.nodes.empty())return;
        if(time>=plan.nodes.back().time)tick(0);
        elapsed.start();timer.start(25);play.setText("暂停");
    });
    connect(&timer,&QTimer::timeout,this,[this]{
        if(!isVisible()||plan.nodes.empty()){pause();return;}
        tick(time+elapsed.restart()*.001*rate.currentData().toDouble());
        if(time>=plan.nodes.back().time)pause();
    });
    connect(&slider,&QSlider::valueChanged,this,[this](int v){
        pause();if(!plan.nodes.empty())tick(plan.nodes.back().time*double(v)/slider.maximum());
    });
    connect(&save,&QPushButton::clicked,this,[this]{
        pause();
        auto path=QFileDialog::getSaveFileName(this,"保存仿真结果", "fine_welding_path.json","JSON (*.json)");
        if(!path.isEmpty()&&!write(path))QMessageBox::warning(this,"未导出","请确认有有效规划，并选择可写的新文件。");
    });
    connect(&refresh,&QTimer::timeout,this,[this]{
        if(dirty&&(!active||isVisible()))updateWindow();
    });
    refresh.start(450);
    demo();updateWindow();
}

void PlanPanel::pause(){timer.stop();play.setText("播放");}

void PlanPanel::demo(){
    Input a{{},"示例 01 · 空间曲线","demo"},b{{},"示例 02 · 立焊","demo"},c{{},"示例 03 · 直线","demo"};
    for(int i=0;i<=100;++i){
        double u=i*.01;
        a.raw.emplace_back(180*u,40*std::sin(u*CV_PI*1.6),28*std::sin(u*CV_PI)+8*u);
        b.raw.emplace_back(3*std::sin(5*u),4*std::sin(CV_PI*u),140*u);
    }
    c.raw={{0,0,0},{150,0,0}};
    for(auto *in:{&a,&b,&c})in->note="合成示例。可拖动时间轴或调整右侧参数。";
    setSources({a,b,c});
}
void PlanPanel::setSources(std::vector<Input> items){
    if(items.empty())return;
    pause();active=false;
    QSignalBlocker block(source),toggle(follow);
    follow.setChecked(false);source.setEnabled(true);sources=std::move(items);
    source.clear();
    for(auto &s:sources)source.addItem(s.name);
    source.setCurrentIndex(0);input=sources.front();view->reset();time=0;rebuild();
}
QString PlanPanel::load(const QString &path){
    std::vector<Input> items;
    if(path.endsWith(".csv",Qt::CaseInsensitive)){
        auto error=readCSV(path,items);if(!error.isEmpty())return error;
    }else{
        QFile f(path);
        if(!f.open(QIODevice::ReadOnly)||f.size()>8000000)return "请选择粗焊道 JSON 文件。";
        QJsonArray rows;
        auto error=welding::parsePath(f.readAll(),rows);
        if(!error.isEmpty())return error;
        for(auto row:rows)items.push_back(rough(row.toObject()));
    }
    setSources(std::move(items));return {};
}
bool PlanPanel::write(const QString &path){
    if(plan.nodes.empty()||(active&&tracking))return false;
    auto data=QJsonDocument(serialize(input,options,plan)).toJson(QJsonDocument::Compact);
    QSaveFile f(path);
    return f.open(QIODevice::WriteOnly)&&f.write(data)==data.size()&&f.commit();
}
void PlanPanel::rebuild(){
    pause();
    const double fraction=plan.nodes.empty()?0:time/plan.nodes.back().time;
    options={spacing.value(),speed.value(),acceleration.value(),angular.value(),
             work.value(),lead.value(),roll.value(),azimuth.value(),smooth.value()};
    plan=build(input.raw,options);
    if(input.raw.empty())plan.error=input.note;
    bool upright=false;
    if(plan.nodes.size()>1){
        V diff=plan.nodes[1].p-plan.nodes.front().p;
        upright=std::abs(diff[2])>.9*cv::norm(diff);
    }
    azimuth.setEnabled(upright);
    bool ok=!plan.nodes.empty();
    bool streaming=active&&tracking;
    QString frame=coord(input.frame);
    if(input.seam)frame+=" · "+QString::number(input.seam)+" 号";
    if(input.tool>=0)frame+=" · 工具 "+QString::number(input.tool);
    info.setText(frame+QString("\n原始 %1 点   →   插值 %2 点").arg(input.raw.size()).arg(plan.nodes.size()));
    summary.setText(ok?QString("全长 %1 mm    /    用时 %2 s    /    峰值 %3 mm/s")
        .arg(num(plan.nodes.back().s,2),num(plan.nodes.back().time,2),num(plan.peak,2)):"等待有效路径");
    summary.setToolTip(summary.text());
    QFontMetrics fm(summary.font());
    if(summary.width()>1&&summary.isVisible()&&fm.horizontalAdvance(summary.text())>summary.width()&&ok)
        summary.setText(QString("%1 mm   /   %2 s").arg(num(plan.nodes.back().s),num(plan.nodes.back().time)));
    play.setEnabled(ok&&!streaming);slider.setEnabled(ok&&!streaming);save.setEnabled(ok&&!streaming);
    graph->setEnabled(ok&&!streaming);
    notice.setText("仅仿真 · 不发送运动指令    "+input.note);
    tick(ok?plan.nodes.back().time*(streaming?1.:fraction):0.);
}
void PlanPanel::tick(double t){
    bool ok=!plan.nodes.empty();
    time=ok?std::clamp(t,0.,plan.nodes.back().time):0.;
    const Node n=plan.at(time);
    values.setText(ok?QString("XYZ  mm     %1      |      RPY  °     %2\n时间  %3 s      路程  %4 mm      速度  %5 mm/s      加速度  %6 mm/s²")
        .arg(triple(n.p,2),triple(n.rpy),num(time,2),num(n.s,2),num(n.speed,2),num(n.acceleration,1)):"暂无预览数据");
    values.setToolTip(values.text());
    QSignalBlocker block(slider);
    slider.setValue(ok?qRound(slider.maximum()*time/plan.nodes.back().time):0);
    view->current=n;view->update();
    static_cast<SpeedPlot*>(graph)->time=time;graph->update();
}
void PlanPanel::begin(int user,int seam,int tool){
    buffer={};buffer.seam=seam;buffer.tool=tool;
    buffer.frame=user==-2?QString():user<0?QString("base"):QString("user_%1").arg(user);
    tracking=true;updateWindow();
}
void PlanPanel::append(const Sample &point){
    if(tracking&&!buffer.frame.isEmpty()){
        buffer.push(point);dirty=true;
    }
}
void PlanPanel::finish(){tracking=false;updateWindow();}
void PlanPanel::updateWindow(){
    dirty=false;
    liveCount.setText(buffer.frame.isEmpty()?"请在实时定位选择用户系或基座系输出，再启动跟踪。":
        QString("%1 · %2    %3 / %4 点\n断段 %5 次 · 滚动移出 %6 点").arg(tracking?"采集中":"已结束",coord(buffer.frame))
        .arg(buffer.samples.size()).arg(Window::capacity).arg(buffer.breaks).arg(buffer.discarded));
    if(!active)return;
    input={{},"跟踪缓冲",buffer.frame,buffer.seam,buffer.tool};
    for(auto &s:buffer.samples)input.raw.push_back(s.p);
    input.note=input.raw.empty()?liveCount.text():(tracking?"显示最新连续段，停止跟踪后可回放。":"最近一次跟踪的连续段。");
    if(!buffer.warning.isEmpty())input.note+=" "+buffer.warning;
    if(buffer.discarded)input.note+=" 已移出旧点，完整记录请读 CSV。";
    if(!tracking)time=0;
    rebuild();
}
