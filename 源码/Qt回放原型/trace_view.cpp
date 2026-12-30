#include "trace_view.h"
#include <QtWidgets>
#include <array>
#include <utility>

namespace {
using namespace trace;
const QColor ink("#102537"),textColor("#c2d7e3"),aqua("#47dfc4"),red("#ff7473"),gold("#ffc873"),focus("#f9fcff");
constexpr double halfPi=1.5707963267948966;
QString mm(double d){return QString::number(d,'f',2)+" mm";}
class Plot final:public QWidget{
    double az=.72,tilt=.56,zoom=1;
    QPointF pan,down,prev;
    bool dragging=false;
    std::vector<QPointF> xy;
    QRectF area()const{return QRectF(0,0,width(),height()-66);}
    QPointF project(Point p)const{
        const double x=p[0]*std::cos(az)+p[1]*std::sin(az);
        const double y=p[1]*std::cos(az)-p[0]*std::sin(az);
        return {x,-y*std::sin(tilt)-p[2]*std::cos(tilt)};
    }
    double xAt(int i)const{return 14.+i*(width()-28.)/std::max(1,int(s.marks.size())-1);}
    int pick(QPointF pos)const{
        if(s.marks.empty())return -1;
        if(pos.y()>=area().bottom())
            return std::clamp(qRound((pos.x()-14)*(int(s.marks.size())-1)/(width()-28)),0,int(s.marks.size())-1);
        if(xy.size()!=s.marks.size())return -1;
        double dist=12;int match=-1;
        for(int i=0;i<int(xy.size());++i)if(s.marks[i].point){
            double r=QLineF(pos,xy[i]).length();
            if(r<dist){match=i;dist=r;}
        }
        return match;
    }
public:
    std::vector<Sample> rows;
    Series s;
    std::function<void(int)> seek;
    int active=-1,system=Base;
    Plot(){
        setObjectName("tracePlot");setMinimumSize(300,210);
        setSizePolicy(QSizePolicy::Expanding,QSizePolicy::Expanding);
        setMouseTracking(true);setCursor(Qt::CrossCursor);
    }
    void orient(int mode){
        az=mode==0?.72:mode==3?halfPi:0;
        tilt=mode==0?.56:mode==1?halfPi:0;
        zoom=1;pan={};update();
    }
    void fit(){zoom=1;pan={};update();}
    QString describe(int i)const{
        if(i<0||i>=int(s.marks.size()))return "请选择一帧";
        const auto &m=s.marks[i];const auto &r=rows[i];
        QString label=QString("第 %1 帧").arg(r.frame);
        if(m.frameGap)label+=r.frame-rows[i-1].frame!=1?" · 记录序号中断":" · 相机帧号中断";
        if(m.gap==Gap::Time){
            const double dt=*r.arrival-*rows[i-1].arrival;
            label+=dt>0 ? QString(" · 收帧间隔 %1 ms，未连线").arg(dt*1000,0,'f',2)
                        : QString(" · 收帧时刻异常，未连线");
        }
        if(!m.point){
            if(m.filtered)return label+" · 预览已隐藏";
            label+=!r.hasPixel?" · 未检出折点":" · 此坐标系缺少三维坐标";
            if(m.runEnd>i)label+=QString("，连续 %1 帧至第 %2 帧").arg(m.runEnd-i+1).arg(rows[m.runEnd].frame);
            if(r.hasPixel && system>=0 && r.measure.user && r.measure.userIndex!=system)
                label+=" · 用户系不同";
            return label;
        }
        if(r.tracking)label+=r.preview?" · 预览点":" · 稳定点";
        if(m.jump)label+=m.spike?" · 疑似单帧跳点":" · 点距突变";
        else if(!r.tracking)label+=" · 折点";
        if(m.step>=0)label+="　距前帧 "+mm(m.step);
        if(m.spike)label+="　回落 "+mm(s.marks[i+1].step);
        return label;
    }
protected:
    void paintEvent(QPaintEvent *)override{
        QPainter g(this);g.setRenderHint(QPainter::Antialiasing);
        g.fillRect(rect(),ink);
        QFont font=g.font();font.setPixelSize(12);g.setFont(font);
        auto a=area();g.save();g.setClipRect(a);
        auto center=a.center()+pan;
        xy.resize(s.marks.size());
        double scale=1;
        if(s.valid){
            double l=1e100,r=-1e100,t=l,b=r;
            for(int i=0;i<int(xy.size());++i)if(s.marks[i].point){
                QPointF q=project(*s.marks[i].point);
                xy[i]=q;
                l=std::min(l,q.x());r=std::max(r,q.x());t=std::min(t,q.y());b=std::max(b,q.y());
            }
            scale=zoom*std::min((width()-100.)/std::max(.5,r-l),(a.height()-98.)/std::max(.5,b-t));
            QPointF mid((l+r)/2,(t+b)/2);
            for(int i=0;i<int(xy.size());++i)if(s.marks[i].point)
                xy[i]=(xy[i]-mid)*scale+center;
            double step=std::pow(10.,std::floor(std::log10(85/scale)));
            if(step*scale<17)step*=5;
            else if(step*scale<42)step*=2;
            const double spacing=step*scale;
            g.setPen(QPen(QColor("#1c3548"),1));
            for(double x=std::fmod(center.x(),spacing);x<width();x+=spacing)g.drawLine(QPointF(x,0),QPointF(x,a.height()));
            for(double y=std::fmod(center.y(),spacing);y<a.height();y+=spacing)g.drawLine(QPointF(0,y),QPointF(width(),y));
            g.setPen(textColor);
            int x=width()-16,y=int(a.bottom())-14;
            g.drawLine(x-int(spacing),y,x,y);g.drawLine(x,y-4,x,y+3);g.drawLine(x-int(spacing),y-4,x-int(spacing),y+3);
            g.drawText(QRect(x-120,y-24,120,19),Qt::AlignRight,QString::number(step,'g',3)+" mm");
            for(int i=1;i<int(xy.size());++i)if(s.marks[i].step>=0){
                const bool warning=s.marks[i].jump||s.marks[i-1].spike;
                const bool preview=rows[i].preview||rows[i-1].preview;
                g.setPen(QPen(warning?red:preview?gold:QColor("#398985"),warning?1.7:1.4,warning||preview?Qt::DashLine:Qt::SolidLine));
                g.drawLine(xy[i-1],xy[i]);
            }
            for(int i=0;i<int(xy.size());++i)if(s.marks[i].point){
                auto p=xy[i];
                const QColor color=rows[i].preview?gold:aqua;
                g.setPen(QPen(color,1.4));g.setBrush(rows[i].preview?ink:color);
                g.drawEllipse(p,2.7,2.7);
            }
            g.setBrush(red);g.setPen(Qt::NoPen);
            for(int i:s.jumps)g.drawEllipse(xy[i],5.,5.);
            int shown=0;
            for(int i:s.jumps){
                if(!a.contains(xy[i])||shown++>=5)continue;
                QString name=(rows[i].preview?QString("预览 #"):QString("#"))+QString::number(rows[i].frame);
                double w=g.fontMetrics().horizontalAdvance(name)+12;
                QRectF tag(std::clamp(xy[i].x()+8,4.,width()-w-4),std::clamp(xy[i].y()-25,23.,a.height()-25),w,20);
                g.setPen(Qt::NoPen);g.setBrush(QColor("#6f3240"));g.drawRoundedRect(tag,4,4);
                g.setPen(focus);g.drawText(tag,Qt::AlignCenter,name);
            }
            if(active>=0&&active<int(xy.size())&&s.marks[active].point){
                g.setBrush(Qt::NoBrush);g.setPen(QPen(focus,2.1));g.drawEllipse(xy[active],8.,8.);
            }
            QPointF o(45,a.height()-40);
            for(int k=0;k<3;++k){
                Point dir{};dir[k]=1;
                auto v=project(dir);
                if(std::hypot(v.x(),v.y())<.1)continue;
                g.setPen(QPen(std::array<QColor,3>{QColor("#ff9393"),aqua,QColor("#84baff")}[k],1.5));
                g.drawLine(o,o+v*25);
                g.drawText(QRectF(o+v*35-QPointF(7,8),QSizeF(14,16)),Qt::AlignCenter,QString(QChar::fromLatin1("XYZ"[k])));
            }
            g.setPen(textColor);
            g.drawText(12,19,system==Camera?"相机系随相机移动，仅供观察折点变化":"拖动旋转  ·  滚轮缩放  ·  右键平移  ·  点击查帧");
        }else{
            g.setPen(textColor);
            g.drawText(a.adjusted(15,5,-15,-5),Qt::AlignCenter|Qt::TextWordWrap,
              "没有可显示的三维折点\n请检查坐标系、光面标定或位姿记录");
        }
        g.restore();
        const int top=height()-66;
        g.fillRect(0,top,width(),66,QColor("#0a1c2a"));
        double peak=0;
        for(const auto &m:s.marks)peak=std::max(peak,m.step);
        g.setPen(textColor);
        g.drawText(12,top+17,peak>0?"相邻点距   最大 "+mm(peak):"相邻点距");
        g.drawText(QRect(width()-170,top+3,156,18),Qt::AlignRight,"按帧排列  ·  点击跳转");
        const double base=height()-8;
        for(int i=0;i<int(s.marks.size());++i){
            const auto &m=s.marks[i];
            if(m.step<0)continue;
            g.setPen(QPen(m.jump||s.marks[i-1].spike?red:rows[i].preview?gold:aqua,2.2));
            g.drawLine(QPointF(xAt(i),base),QPointF(xAt(i),base-std::max(2.,32*m.step/std::max(peak,1e-9))));
        }
        for(int i:s.breaks){
            g.setPen(QPen(gold,1.5,Qt::DashLine));
            g.drawLine(QPointF(xAt(i),top+23),QPointF(xAt(i),base));
        }
        if(active>=0&&active<int(s.marks.size())){
            g.setPen(QPen(focus,1.5));g.drawLine(QPointF(xAt(active),top+21),QPointF(xAt(active),base+4));
        }
    }
    void mousePressEvent(QMouseEvent *e)override{prev=down=e->position();dragging=false;}
    void mouseMoveEvent(QMouseEvent *e)override{
        QPointF p=e->position();
        if(e->buttons()){
            if(!dragging&&QLineF(p,down).length()<4)return;
            dragging=true;
            if(e->buttons()&Qt::RightButton)pan+=p-prev;
            else{az+=(p.x()-prev.x())*.01;tilt=std::clamp(tilt+(p.y()-prev.y())*.01,-halfPi,halfPi);}
            prev=p;update();return;
        }
        int i=pick(p);
        if(i<0){QToolTip::hideText();return;}
        auto info=describe(i);
        if(auto q=s.marks[i].point)info+=QString("\nXYZ  %1, %2, %3 mm").arg((*q)[0],0,'f',3).arg((*q)[1],0,'f',3).arg((*q)[2],0,'f',3);
        QToolTip::showText(e->globalPosition().toPoint(),info,this);
    }
    void mouseReleaseEvent(QMouseEvent *e)override{
        if(!dragging&&e->button()==Qt::LeftButton&&seek){
            int i=pick(e->position());if(i>=0)seek(i);
        }
    }
    void wheelEvent(QWheelEvent *e)override{
        auto z=std::clamp(zoom*std::pow(1.2,e->angleDelta().y()/120.),.2,300.);
        auto offset=e->position()-area().center();
        pan=offset-(offset-pan)*(z/zoom);zoom=z;update();e->accept();
    }
};
}
struct TraceView::Data {
    Plot plot;
    QComboBox system,views;
    QCheckBox stable;
    QDoubleSpinBox limit;
    QLabel status,detail,legend;
    QPushButton jump,gap;
};

TraceView::~TraceView()=default;

TraceView::TraceView(QWidget *parent):QWidget(parent),d(std::make_unique<Data>()){
    auto *box=new QVBoxLayout(this);
    box->setContentsMargins(0,0,0,0);box->setSpacing(5);
    auto *bar=new QHBoxLayout;
    d->system.setObjectName("traceSystem");
    d->views.addItems({"三维视角","XY 俯视","XZ 正视","YZ 侧视"});
    bar->addWidget(&d->system,1);bar->addWidget(&d->views);
    auto reset=new QPushButton("复位");
    bar->addWidget(reset);
    d->stable.setText("仅稳定点");d->stable.setObjectName("traceStable");
    bar->addWidget(&d->stable);box->addLayout(bar);
    d->status.setObjectName("traceSummary");
    d->status.setWordWrap(true);
    d->status.setStyleSheet("color:#284e65;background:#e6eff3;padding:5px;font-size:13px;");
    box->addWidget(&d->status);box->addWidget(&d->plot,1);
    d->legend.setStyleSheet("font-size:12px;");
    box->addWidget(&d->legend);
    d->detail.setObjectName("traceSelection");
    d->detail.setWordWrap(true);d->detail.setTextInteractionFlags(Qt::TextSelectableByMouse);
    box->addWidget(&d->detail);
    auto nav=new QHBoxLayout;
    nav->addWidget(new QLabel("跳点阈值"));
    d->limit.setObjectName("traceLimit");d->limit.setRange(0,10000);d->limit.setDecimals(2);
    d->limit.setSuffix(" mm");d->limit.setSingleStep(.5);d->limit.setSpecialValueText("自动");
    d->limit.setKeyboardTracking(false);
    d->limit.setToolTip("0 为自动。参考前后各 6 段点距，取两侧中位数较大值的 3 倍，最低 1 mm。样本不足时为 5 mm。手动值为相邻帧距离上限，仅作复核。");
    nav->addWidget(&d->limit,1);
    d->jump.setText("下一跳点");d->gap.setText("下一断点");
    d->jump.setObjectName("traceNextJump");d->gap.setObjectName("traceNextGap");
    d->gap.setToolTip("定位帧号中断、收帧时刻异常或缺点段首帧。收帧间隔超过 350 ms 或未递增时不连线。未检出折点不代表采集丢帧。");
    nav->addWidget(&d->jump);nav->addWidget(&d->gap);
    box->addLayout(nav);
    d->plot.seek=[this](int i){if(seek)seek(i);};
    auto next=[this](const std::vector<int>& list){
        if(!seek||list.empty())return;
        auto i=std::upper_bound(list.begin(),list.end(),d->plot.active);
        d->plot.fit();seek(i==list.end()?list.front():*i);
    };
    connect(&d->jump,&QPushButton::clicked,this,[this,next]{next(d->plot.s.jumps);});
    connect(&d->gap,&QPushButton::clicked,this,[this,next]{next(d->plot.s.breaks);});
    connect(&d->system,&QComboBox::currentIndexChanged,this,[this]{rebuild(true);});
    connect(&d->stable,&QCheckBox::toggled,this,[this]{rebuild(true);});
    connect(&d->limit,&QDoubleSpinBox::valueChanged,this,[this]{rebuild(false);});
    connect(&d->views,&QComboBox::activated,this,[this](int k){d->plot.orient(k);});
    connect(reset,&QPushButton::clicked,this,[this]{d->views.setCurrentIndex(0);d->plot.orient(0);});
}

void TraceView::load(const QJsonArray &rows,const ReplayCoordinates &coords,int choice){
    auto &v=d->plot;
    int old=d->system.currentData().toInt();
    bool remember=!v.rows.empty();
    v.rows.clear();v.active=-1;
    QMap<int,int> count;
    bool tracking=false;
    for(const auto &item:rows){
        const auto row=item.toObject();
        auto src=choice?row:coords.originalFor(row);
        trace::Sample sample;
        sample.frame=row["pair"].toInt();sample.id=row["device_id"].toInteger();
        if(row["arrival_s"].isDouble())sample.arrival=row["arrival_s"].toDouble();
        sample.tracking=src.contains("track_stable")||src["reason"]=="track_stable"||src["reason"]=="track_pending";
        tracking|=sample.tracking;
        sample.hasPixel=src["u"].isDouble()&&src["v"].isDouble();
        sample.preview=sample.tracking&&sample.hasPixel&&!src["track_stable"].toBool(src["reason"]=="track_stable");
        sample.measure=coords.at(row,choice);
        const auto &m=sample.measure;
        if(m.camera)++count[Camera];
        if(m.base)++count[Base];
        if(m.user&&m.userIndex>=0)++count[m.userIndex];
        v.rows.push_back(std::move(sample));
    }
    QSignalBlocker block(d->system);
    d->system.clear();
    int best=-1;
    for(auto it=count.cbegin();it!=count.cend();++it)if(it.key()>=0){
        d->system.addItem(QString("用户系 %1").arg(it.key()),it.key());
        if(best<0||it.value()>count.value(best))best=it.key();
    }
    if(count.contains(Base))d->system.addItem("基座系",Base);
    if(count.contains(Camera))d->system.addItem("相机系",Camera);
    if(count.isEmpty())d->system.addItem("无可用坐标",Base);
    int k=d->system.findData(remember&&count.contains(old)?old:best);
    d->system.setCurrentIndex(std::max(k,0));
    d->stable.setVisible(tracking);
    if(!tracking||!remember){QSignalBlocker guard(d->stable);d->stable.setChecked(false);}
    d->legend.setText(QString("<span style='color:#087860'>● %1</span>&nbsp;&nbsp; %2<span style='color:#bd3348'>● 疑似跳点</span>&nbsp;&nbsp; ◎ 当前帧")
        .arg(tracking?"稳定点":"折点",tracking?"<span style='color:#996117'>○ 预览点</span>&nbsp;&nbsp; ":""));
    rebuild(true);
}
void TraceView::rebuild(bool reset){
    auto &v=d->plot;
    v.system=d->system.currentData().toInt();
    v.s=trace::analyze(v.rows,v.system,d->stable.isChecked(),d->limit.value());
    const auto &s=v.s;
    QStringList causes;
    if(s.frameBreaks)causes<<QString("帧号 %1").arg(s.frameBreaks);
    if(s.timeBreaks)causes<<QString("收帧时刻 %1").arg(s.timeBreaks);
    if(s.pixelBreaks)causes<<QString("缺折点 %1").arg(s.pixelBreaks);
    if(s.coordinateBreaks)causes<<QString("缺坐标 %1").arg(s.coordinateBreaks);
    QString status=QString("显示 %1 点 / %2 帧　疑似跳点 %3　断点 %4").arg(s.valid).arg(v.rows.size()).arg(s.jumps.size()).arg(s.breaks.size());
    if(!causes.isEmpty())status+="（"+causes.join("，")+"）";
    d->status.setText(status);
    d->jump.setEnabled(!s.jumps.empty());d->gap.setEnabled(!s.breaks.empty());
    v.setProperty("jumpCount",int(s.jumps.size()));v.setProperty("validCount",s.valid);
    v.setProperty("gapCount",int(s.breaks.size()));
    v.setProperty("firstJump",s.jumps.empty()?0:v.rows[s.jumps.front()].frame);
    if(reset)v.orient(d->views.currentIndex());
    select(v.active);
}
void TraceView::select(int index){
    auto &v=d->plot;
    v.active=index;
    bool warn=index>=0&&index<int(v.s.marks.size())&&v.s.marks[index].jump;
    d->detail.setText(v.describe(index));
    d->detail.setStyleSheet(warn?"color:#b22d40;background:#ffe9e7;padding:5px;font-size:13px;":"color:#22455c;background:#edf3f6;padding:5px;font-size:13px;");
    v.update();
}
