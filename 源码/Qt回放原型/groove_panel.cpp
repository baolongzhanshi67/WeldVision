#include "groove_panel.h"
#include "groove.h"
#include <QtWidgets>
#include <QtConcurrentRun>
#include <algorithm>
#include <cmath>

namespace groove {
namespace {
QString mm(std::optional<double> v,int decimals=2){
    return v?QString::number(*v,'f',decimals):QString("—");
}
QString coords(Point p){
    return QString("%1   %2   %3").arg(mm(p[0],3),mm(p[1],3),mm(p[2],3));
}
class Plot final:public QWidget {
public:
    const Section *base=nullptr,*previous=nullptr,*current=nullptr;
    Plot(){setMinimumSize(280,176);setObjectName("groovePlot");}
    void paintEvent(QPaintEvent*)override{
        QPainter g(this);g.fillRect(rect(),QColor("#102a3d"));
        g.setRenderHint(QPainter::Antialiasing);
        g.setPen(QColor("#d8ecf4"));
        if(!current||!base){
            g.drawText(rect().adjusted(26,15,-26,-15),Qt::AlignCenter|Qt::TextWordWrap,
                       "先选「合成示例」查看平焊或立焊。\n\n分析自己的工件时，点「焊前精扫」导入单条 V 形坡口的局部点云。两侧须保留平坦板面。");
            return;
        }
        const bool filled=current!=base;
        double lo=1e9,hi=-1e9,low=1e9,high=-1e9;
        for(auto row:{base,previous,current})if(row)for(auto p:row->profile){
            lo=std::min(lo,p.x);hi=std::max(hi,p.x);
            low=std::min(low,p.y);high=std::max(high,p.y);
        }
        if(hi<lo){
            g.drawText(rect(),Qt::AlignCenter,"该截面没有可显示的轮廓");
            return;
        }
        QRectF box=QRectF(rect()).adjusted(18,36,-18,-36);
        double scale=std::min(box.width()/std::max(hi-lo,5.),box.height()/std::max(high-low,4.));
        auto pos=[&](double u,double h){return box.center()+QPointF((u-(hi+lo)*.5)*scale,((high+low)*.5-h)*scale);};
        g.setPen(QPen(QColor("#23475c"),1));
        const double grid=std::pow(10.,std::ceil(std::log10(23./scale)));
        for(double k=std::ceil(lo/grid)*grid;k<=hi;k+=grid)
            g.drawLine(QPointF(pos(k,0).x(),box.top()),QPointF(pos(k,0).x(),box.bottom()));
        for(double k=std::ceil(low/grid)*grid;k<=high;k+=grid)
            g.drawLine(QPointF(box.left(),pos(0,k).y()),QPointF(box.right(),pos(0,k).y()));
        auto line=[&](const Section *row,QColor color,double width){
            if(!row)return;
            g.setPen(QPen(color,width,Qt::SolidLine,Qt::RoundCap));
            std::optional<UV> last;
            for(auto p:row->profile){
                if(last&&p.x-last->x<=.45)g.drawLine(pos(last->x,last->y),pos(p.x,p.y));
                else g.drawPoint(pos(p.x,p.y));
                last=p;
            }
        };
        if(filled)line(base,QColor("#829cb1"),1.8);
        if(previous&&previous!=base)line(previous,QColor("#8d8ae2"),1.8);
        line(current,current->valid()?QColor("#53d7cf"):QColor("#e4b776"),2.3);
        if(base->valid()){
            auto &l=base->left,&r=base->right;
            g.setPen(QPen(QColor("#a1b3c0"),1,Qt::DashLine));
            g.drawLine(pos(l.mouth,l.top),pos(r.mouth,r.top));
            g.drawLine(pos(base->center->x,low),pos(base->center->x,high));
            if(!filled){
                for(const auto &lip:{l,r}){
                    g.setPen(QPen(QColor("#ffffff"),1.4,Qt::DashLine));
                    g.drawLine(pos(lip.mouth,lip.top),pos(lip.root,lip.bottom));
                    g.setBrush(QColor("#102a3d"));
                    g.setPen(QPen(QColor("#c4e8ee"),1.5));
                    g.drawEllipse(pos(lip.root,lip.bottom),3,3);
                    g.drawEllipse(pos(lip.mouth,lip.top),3,3);
                }
                g.setPen(QPen(QColor("#ffba64"),2));
                g.drawLine(pos(l.root,l.bottom),pos(r.root,r.bottom));
            }
        }
        if(current->valid()){
            auto c=*current->center;
            g.setPen(QPen(Qt::white,1.5));g.setBrush(QColor("#ff8258"));
            g.drawEllipse(pos(c.x,c.y),5,5);
        }
        auto label=[&](QString text,int y){
            g.setPen(QColor("#d8ecf4"));
            g.drawText(14,y,g.fontMetrics().elidedText(text,Qt::ElideRight,width()-26));
        };
        label(QString("截面 s = %1 mm　·　网格 %2 mm").arg(mm(current->s)).arg(grid),21);
        label(!current->valid()?"橙线  待复核　·　该格不输出中心坐标":
            filled?"青  当前表面　 灰  焊前　 紫  上一道　 橙点  中心表面":
                   "青  截面　 白虚线  坡面拟合　 橙点  根部中心",height()-12);
    }
};
// Compare the same stations across scans. Only accepted segments are drawn.
// This view uses measured world XYZ and never constructs a motion path.
class Centers final:public QWidget {
    struct Node { Point p;int row,segment; };
    struct Line { std::vector<Node> points;QColor color; };
    std::vector<Line> lines;
    Point center{};
    double yaw=0,elevation=0,zoom=1,initial=0;
    QPointF down,prior,shift;
    bool dragging=false;
    std::vector<std::pair<QPointF,int>> hits;
    QPointF project(Point q)const{
        const double a=std::cos(yaw),b=std::sin(yaw);
        return {a*q[0]+b*q[1],-(std::cos(elevation)*q[2]+std::sin(elevation)*(b*q[0]-a*q[1]))};
    }
    void reset(){yaw=initial;elevation=.38;zoom=1;shift={};hits.clear();update();}
public:
    int index=0;
    std::function<void(int)> jump;
    Centers(){setObjectName("groove3D");setMinimumSize(280,176);setCursor(Qt::OpenHandCursor);}
    void load(const Job &job,int stage){
        lines.clear();hits.clear();
        Point lo(1e9,1e9,1e9),hi=-lo;
        auto add=[&](int k,QColor color){
            const auto &s=*job[k];
            const auto axesNow=axes(s.cfg);
            lines.push_back({{},color});
            int row=0;
            for(const auto &r:s.rows){
                if(r.valid()){
                    auto p=axesNow.world(r.s,r.center->x,r.center->y);
                    lines.back().points.push_back({p,row,r.segment});
                    for(int j=0;j<3;++j){lo[j]=std::min(lo[j],p[j]);hi[j]=std::max(hi[j],p[j]);}
                }
                ++row;
            }
        };
        if(stage)add(0,QColor("#8ba7bb"));
        if(stage>1)add(stage-1,QColor("#b2a2ff"));
        add(stage,QColor("#58dacc"));
        center=(lo+hi)*.5;
        const auto &cfg=job[stage]->cfg;
        initial=cfg.yaw*CV_PI/180.+(cfg.vertical?.45:-.33);
        reset();
    }
    void mousePressEvent(QMouseEvent *e)override{
        prior=down=e->position();dragging=false;
        setCursor(Qt::ClosedHandCursor);
    }
    void mouseMoveEvent(QMouseEvent *e)override{
        auto p=e->position();if((p-down).manhattanLength()>4)dragging=true;
        if(!dragging)return;
        auto d=p-prior;prior=p;
        if(e->buttons()&Qt::RightButton)shift+=d;
        else if(e->buttons()&Qt::LeftButton){
            yaw+=d.x()*.012;elevation=std::clamp(elevation+d.y()*.012,-1.56,1.56);
        }
        update();
    }
    void mouseReleaseEvent(QMouseEvent *e)override{
        setCursor(Qt::OpenHandCursor);
        if(!jump||dragging||e->button()!=Qt::LeftButton)return;
        double best=13;int row=-1;
        for(auto &item:hits){
            double d=QLineF(item.first,e->position()).length();
            if(d<best){best=d;row=item.second;}
        }
        if(row>=0)jump(row);
    }
    void mouseDoubleClickEvent(QMouseEvent*)override{reset();}
    void wheelEvent(QWheelEvent *e)override{
        const double next=std::clamp(zoom*std::pow(1.15,e->angleDelta().y()/120.),.25,90.);
        const QPointF focus=e->position()-QPointF(width()*.5,height()*.5);
        shift=focus-(focus-shift)*(next/zoom);zoom=next;update();
    }
    void paintEvent(QPaintEvent*)override{
        QPainter g(this);g.fillRect(rect(),QColor("#102a3d"));
        g.setRenderHint(QPainter::Antialiasing);
        hits.clear();double ex=.25,ey=.25;bool any=false;
        for(const auto &line:lines)for(const auto &v:line.points){
            auto p=project(v.p-center);any=true;
            ex=std::max(ex,std::abs(p.x()));ey=std::max(ey,std::abs(p.y()));
        }
        g.setPen(QColor("#d8ecf4"));
        if(!any){g.drawText(rect(),Qt::AlignCenter,"没有可显示的连续中心段");return;}
        const double k=std::min((width()-76)/(2*ex),(height()-104)/(2*ey))*zoom;
        g.save();g.setClipRect(rect().adjusted(6,30,-6,-30));
        bool selected=false;
        for(auto &line:lines){
            std::optional<QPointF> last;int segment=0;bool current=&line==&lines.back();
            for(const auto &v:line.points){
                auto p=QPointF(width()*.5,height()*.5)+shift+project(v.p-center)*k;
                if(last&&v.segment==segment){
                    g.setPen(QPen(line.color,current?2.:1.2));g.drawLine(*last,p);
                }
                g.setPen(QPen(line.color,current?5.:3.,Qt::SolidLine,Qt::RoundCap));g.drawPoint(p);
                if(current)hits.emplace_back(p,v.row);
                if(v.row==index){
                    if(current)selected=true;
                    g.setBrush(current?QColor("#ff8258"):line.color);
                    g.setPen(QPen(Qt::white,1.4));double radius=current?5.5:4.;
                    g.drawEllipse(p,radius,radius);
                }
                last=p;segment=v.segment;
            }
        }
        g.restore();
        const QPointF o(43,height()-66);
        for(int i=0;i<3;++i){
            Point a{};a[i]=1;
            auto v=project(a);g.setPen(QPen(QColor(i==0?"#ffb78b":i==1?"#8dd4b7":"#92bdff"),1.4));
            g.drawLine(o,o+21*v);g.drawText(o+27*v+QPointF(-4,4),QString("XYZ").mid(i,1));
        }
        auto label=[&](QString text,int y){
            g.setPen(QColor("#d8ecf4"));
            g.drawText(14,y,g.fontMetrics().elidedText(text,Qt::ElideRight,width()-25));
        };
        label(selected?"三维中心 · 青 当前　灰 焊前　紫 上一道　橙 当前截面":"当前截面无有效中心 · 断开显示",21);
        label("点青色点定位　左拖旋转　右拖平移　滚轮缩放　双击复位",height()-11);
    }
};
class Trend final:public QWidget {
public:
    std::shared_ptr<const Scan> scan;
    int index=0;
    std::function<void(int)> jump;
    Trend(){setFixedHeight(88);setObjectName("grooveTrend");setCursor(Qt::PointingHandCursor);}
    void mousePressEvent(QMouseEvent *e)override{
        if(!scan||scan->rows.empty()||!jump)return;
        double t=std::clamp((e->position().x()-16.)/std::max(1,width()-32),0.,1.);
        jump(int(std::round(t*(scan->rows.size()-1))));
    }
    void paintEvent(QPaintEvent*)override{
        QPainter g(this);g.fillRect(rect(),QColor("#edf4f8"));
        if(!scan||scan->rows.empty())return;
        const auto &rows=scan->rows;
        auto value=[&](int i){return (scan->layer?rows[i].rise:rows[i].gap).value_or(0.);};
        double lo=1e9,hi=-1e9;int n=int(rows.size());
        for(int i=0;i<n;++i)if(rows[i].valid()){lo=std::min(lo,value(i));hi=std::max(hi,value(i));}
        auto x=[&](int i){return 16.+double(i)*(width()-32)/std::max(1,n-1);};
        auto p=[&](int i){return QPointF(x(i),51.-(value(i)-(lo+hi)*.5)/std::max(.2,hi-lo)*33);};
        g.setPen(QColor("#24465a"));
        QString range=hi>=lo?mm(lo)+" ～ "+mm(hi)+" mm":"无连续段";
        g.drawText(14,19,QString("%1　%2　·　橙色为缺测或跳变，点击定位")
            .arg(scan->layer?"中心抬升":"根部间隙",range));
        g.setRenderHint(QPainter::Antialiasing);
        g.setPen(QPen(QColor("#0c8886"),2.));
        for(int i=1;i<n;++i)if(rows[i].valid()&&rows[i-1].segment==rows[i].segment)g.drawLine(p(i-1),p(i));
        for(int i=0;i<n;++i)if(!rows[i].valid()||!rows[i].breakBefore.isEmpty())
            g.fillRect(QRectF(x(i)-1.5,33,3,39),QColor("#db8d48"));
        g.setPen(QPen(QColor("#1d537f"),1.4));
        g.drawLine(QPointF(x(index),26),QPointF(x(index),81));
        if(index>=0&&index<n&&rows[index].valid()){
            g.setBrush(QColor("#1d537f"));g.drawEllipse(p(index),4.,4.);
        }
    }
};
struct Request {
    QString path;
    Settings cfg;
    int layer=0,pass=0;
};
std::optional<Request> selectScan(QWidget *parent,const Job &job,QString root,bool isFolder){
    Request req;
    const bool append=!job.empty();
    req.path=isFolder?QFileDialog::getExistingDirectory(parent,"选择本软件的逐帧位姿精扫目录",root):
        QFileDialog::getOpenFileName(parent,"选择单条坡口的毫米点云",root,"点云 (*.xyz *.txt)");
    if(req.path.isEmpty())return {};
    QDialog d(parent);d.setWindowTitle(append?"追加道次复扫":"焊前精扫设置");d.setMinimumWidth(465);
    auto layout=new QVBoxLayout(&d);
    auto note=new QLabel(isFolder?"按采集标定和逐帧位姿读取。全图扫描需确认只有一条跟踪光条。":
        "每行前三列为 X Y Z，单位 mm。仅导入一条直坡口及两侧板面。");
    note->setWordWrap(true);layout->addWidget(note);
    auto file=new QLabel(QFileInfo(req.path).fileName());file->setTextFormat(Qt::PlainText);
    file->setWordWrap(true);layout->addWidget(file);
    auto form=new QFormLayout;layout->addLayout(form);
    QComboBox type,direction,order;QCheckBox reverse("沿缝反向"),confirm("已核对同一工件、同一坐标系和方向");
    type.addItems({"平焊 · 板外向 +Z","立焊 · 沿缝向 +Z"});
    direction.addItems({"自动","逐行","逐列","行列联合 · 需原跟踪选区"});
    QDoubleSpinBox angle,pitch,depth;QSpinBox threshold;
    angle.setRange(-360,360);angle.setSuffix(" °");angle.setSingleStep(15);
    pitch.setRange(.5,5.);pitch.setSuffix(" mm");pitch.setValue(2.);pitch.setSingleStep(.5);
    depth.setRange(0,50);depth.setSuffix(" mm");depth.setSpecialValueText("只用实测钝边");
    threshold.setRange(1,254);threshold.setValue(35);
    if(append){
        const auto &last=*job.back();req.cfg=last.cfg;
        if(last.layer)order.addItem(QString("第 %1 层 · 第 %2 道后").arg(last.layer).arg(last.pass+1),last.layer);
        order.addItem(QString("第 %1 层 · 第 1 道后").arg(last.layer+1),last.layer+1);
        form->addRow("扫描顺序",&order);
        auto axesText=new QLabel(describe(req.cfg));axesText->setWordWrap(true);layout->addWidget(axesText);
        layout->addWidget(&confirm);
    }else{
        auto axisLabel=new QLabel("沿缝方向角");
        form->addRow("工件",&type);form->addRow(axisLabel,&angle);
        form->addRow("",&reverse);form->addRow("截面间距",&pitch);
        form->addRow("已知坡深（可选）",&depth);
        if(isFolder){form->addRow("提取方向",&direction);form->addRow("亮度阈值",&threshold);}
        auto help=new QLabel("角度从 +X 转向 +Y，0° 为 +X，90° 为 +Y。立焊设置板面朝向。\n坡深指板面到钝边上端的高度。没有可靠尺寸时请保持默认。");
        help->setWordWrap(true);layout->addWidget(help);
        QObject::connect(&type,&QComboBox::currentIndexChanged,&d,[&]{
            axisLabel->setText(type.currentIndex()?"板外方向角":"沿缝方向角");
        });
    }
    QDialogButtonBox buttons(QDialogButtonBox::Ok|QDialogButtonBox::Cancel);
    buttons.button(QDialogButtonBox::Ok)->setText("开始复核");
    buttons.button(QDialogButtonBox::Cancel)->setText("取消");
    if(append){
        buttons.button(QDialogButtonBox::Ok)->setEnabled(false);
        QObject::connect(&confirm,&QCheckBox::toggled,buttons.button(QDialogButtonBox::Ok),&QWidget::setEnabled);
    }
    layout->addWidget(&buttons);
    QObject::connect(&buttons,&QDialogButtonBox::accepted,&d,&QDialog::accept);
    QObject::connect(&buttons,&QDialogButtonBox::rejected,&d,&QDialog::reject);
    if(!d.exec())return {};
    if(append){
        req.layer=order.currentData().toInt();
        req.pass=req.layer==job.back()->layer?job.back()->pass+1:1;
    }else{
        req.cfg.vertical=type.currentIndex()==1;req.cfg.reverse=reverse.isChecked();
        req.cfg.yaw=angle.value();req.cfg.pitch=pitch.value();req.cfg.designDepth=depth.value();
        req.cfg.threshold=threshold.value();req.cfg.direction=direction.currentIndex();
    }
    return req;
}
std::optional<QStringList> chooseSources(QWidget *parent,const QString &file,const Review &info){
    if(info.demo)return QStringList{};
    QDialog d(parent);d.setObjectName("grooveRelink");d.setWindowTitle("核对原始精扫");d.resize(715,405);
    auto layout=new QVBoxLayout(&d);
    auto note=new QLabel(info.folders?
        "选择存放各次采集目录的上一级目录。采集目录分散或改名时，请逐项重选。":
        "选择存放各次 XYZ 的目录。点云分散或改名时，请逐项重选。");
    note->setWordWrap(true);layout->addWidget(note);
    auto batch=new QPushButton("整组匹配…");batch->setObjectName("grooveBatch");
    layout->addWidget(batch,0,Qt::AlignLeft);
    auto table=new QTableWidget(int(info.stages.size()),3);
    table->setHorizontalHeaderLabels({"焊前 / 道次","原始精扫",""});
    table->setObjectName("grooveSources");table->verticalHeader()->hide();
    table->setColumnWidth(0,130);table->setColumnWidth(2,80);
    table->horizontalHeader()->setSectionResizeMode(1,QHeaderView::Stretch);
    table->setTextElideMode(Qt::ElideMiddle);table->setEditTriggers(QAbstractItemView::NoEditTriggers);
    table->setSelectionMode(QAbstractItemView::NoSelection);
    table->verticalHeader()->setDefaultSectionSize(35);
    layout->addWidget(table);
    auto prompt=new QLabel;prompt->setWordWrap(true);prompt->setTextFormat(Qt::PlainText);layout->addWidget(prompt);
    QDialogButtonBox buttons(QDialogButtonBox::Ok|QDialogButtonBox::Cancel);
    auto ok=buttons.button(QDialogButtonBox::Ok);ok->setText("复算并打开");
    buttons.button(QDialogButtonBox::Cancel)->setText("取消");layout->addWidget(&buttons);
    QStringList paths;QString dir=QFileInfo(file).absolutePath();
    auto refresh=[&]{
        int missing=0;
        QSet<QString> seen;
        for(int i=0;i<paths.size();++i){
            auto &path=paths[i];auto item=table->item(i,1);
            bool duplicate=!path.isEmpty()&&seen.contains(path.toCaseFolded());
            seen.insert(path.toCaseFolded());
            item->setText(path.isEmpty()?"请选择原始扫描":duplicate?"重复选择，请重选":QDir::toNativeSeparators(path));
            item->setToolTip(QDir::toNativeSeparators(path));
            missing+=path.isEmpty()||duplicate;
        }
        ok->setEnabled(!missing);
        prompt->setText(missing?QString("还需核对 %1 项。整组匹配只查当前目录内同名的文件或目录。").arg(missing):
            "请核对层号、道次和来源。复算会比对坐标系、点云和原截面表。验证失败会保留当前结果。");
    };
    for(int i=0;i<info.stages.size();++i){
        paths.append(QString());table->setItem(i,0,new QTableWidgetItem(info.stages.at(i)));
        table->setItem(i,1,new QTableWidgetItem);
        auto button=new QPushButton("重选…");table->setCellWidget(i,2,button);
        QObject::connect(button,&QPushButton::clicked,&d,[&,i]{
            auto path=info.folders?QFileDialog::getExistingDirectory(&d,info.stages[i],dir):
                QFileDialog::getOpenFileName(&d,info.stages[i],dir,"点云 (*.xyz *.txt)");
            if(path.isEmpty())return;
            paths[i]=path;dir=QFileInfo(path).absolutePath();refresh();
        });
    }
    QObject::connect(batch,&QPushButton::clicked,&d,[&]{
        auto chosen=QFileDialog::getExistingDirectory(&d,"选择原始精扫所在目录",dir);
        if(chosen.isEmpty())return;
        dir=chosen;
        try{
            auto possible=matchReview(file,dir);
            if(possible.size()!=paths.size()){prompt->setText("复核说明发生变化，请取消后重新打开。");return;}
            for(int i=0;i<possible.size();++i)if(!possible[i].isEmpty())paths[i]=possible[i];
            refresh();
        }catch(const std::exception &e){prompt->setText(QString::fromUtf8(e.what()));}
    });
    QObject::connect(&buttons,&QDialogButtonBox::accepted,&d,&QDialog::accept);
    QObject::connect(&buttons,&QDialogButtonBox::rejected,&d,&QDialog::reject);
    refresh();if(!d.exec())return {};
    return paths;
}
struct Outcome { Job scans;QString error;bool reopened=false; };
class Window final:public QDialog {
    Job job;
    QString root,reviewRoot;
    bool saved=false;
    QFutureWatcher<Outcome> reader;
    Plot *plot=new Plot;
    Centers *centers=new Centers;
    QStackedWidget *view=new QStackedWidget;
    QPushButton *toggle=new QPushButton("三维中心");
    Trend *trend=new Trend;
    QTableWidget *table=new QTableWidget;
    QComboBox *which=new QComboBox;
    QPushButton *demo=new QPushButton("合成示例"),*openButton=new QPushButton("打开复核"),*start=new QPushButton("焊前精扫"),
        *append=new QPushButton("追加道次"),*exportButton=new QPushButton("导出复核"),
        *undo=new QPushButton("移除末次"),*next=new QPushButton("下一处异常");
    QLabel *count=new QLabel,*summary=new QLabel,*value=new QLabel,*details=new QLabel,*notice=new QLabel;
    bool exportCurrent(){
        auto dir=QFileDialog::getExistingDirectory(this,"选择复核结果保存位置");
        if(dir.isEmpty())return false;
        try{
            auto out=save(job,dir);saved=true;reviewRoot=out;
            notice->setText("已保存　"+QDir::toNativeSeparators(out)+"　重新打开请选择 groove_review.json，并保留截面表和原始精扫。");
            return true;
        }catch(const std::exception &e){notice->setText("保存未完成 · "+QString::fromUtf8(e.what()));return false;}
    }
    bool replace(){
        if(job.empty()||saved||job.front()->demo)return true;
        QMessageBox box(QMessageBox::Question,"有未导出的复核",
            "当前道次有未导出的变化。是否先导出？原始扫描和已导出的结果不受影响。",QMessageBox::NoButton,this);
        auto keep=box.addButton("先导出",QMessageBox::AcceptRole);
        auto discard=box.addButton("放弃更改",QMessageBox::DestructiveRole);
        auto back=box.addButton("返回",QMessageBox::RejectRole);
        box.setDefaultButton(back);box.setEscapeButton(back);box.exec();
        return box.clickedButton()==discard||(box.clickedButton()==keep&&exportCurrent());
    }
    void openReview(){
        auto file=QFileDialog::getOpenFileName(this,"打开已导出的坡口复核",reviewRoot.isEmpty()?root:reviewRoot,
                                                "复核说明 (*.json)");
        if(file.isEmpty())return;
        try{
            const auto info=inspectReview(file);
            auto selected=chooseSources(this,file,info);
            if(!selected||!replace())return;
            reviewRoot=QFileInfo(file).absolutePath();
            if(!selected->isEmpty())root=QFileInfo(selected->last()).absolutePath();
            notice->setText("正在按原设置逐道复算并核对截面表…");
            auto progress=new QProgressDialog("逐道复算。取消后将在当前扫描结束时停止。","取消复算",
                                              0,int(info.stages.size())+1,this);
            progress->setObjectName("grooveProgress");progress->setWindowTitle("核对复核记录");
            progress->setWindowModality(Qt::WindowModal);progress->setMinimumDuration(500);
            progress->setAutoClose(false);progress->setAutoReset(false);
            connect(progress,&QProgressDialog::canceled,&reader,&QFutureWatcher<Outcome>::cancel);
            connect(&reader,&QFutureWatcher<Outcome>::progressValueChanged,progress,&QProgressDialog::setValue);
            connect(&reader,&QFutureWatcher<Outcome>::finished,progress,&QProgressDialog::deleteLater);
            for(auto b:{demo,start,append,exportButton,undo,openButton})b->setEnabled(false);
            reader.setFuture(QtConcurrent::run([file,paths=*selected](QPromise<Outcome> &promise){
                Outcome r;r.reopened=true;
                try{
                    r.scans=reopen(file,paths,[&](int i,int n){
                        if(!i)promise.setProgressRange(0,n+1);
                        promise.setProgressValue(i);
                        return !promise.isCanceled();
                    });
                }
                catch(const std::exception &e){r.error=QString::fromUtf8(e.what());}
                catch(...){r.error="复算未完成，请检查原始数据。";}
                if(!promise.isCanceled())promise.addResult(std::move(r));
            }));
        }catch(const std::exception &e){notice->setText("未打开 · "+QString::fromUtf8(e.what()));}
    }
    void showRow(int row){
        int k=which->currentIndex();
        if(k<0||k>=int(job.size()))return;
        const auto &s=*job[k];
        if(row<0||row>=int(s.rows.size()))return;
        const auto &r=s.rows[row];
        plot->base=job.front()->find(r.key);plot->current=&r;
        plot->previous=k>0?job[k-1]->find(r.key):nullptr;plot->update();
        centers->index=row;centers->update();
        trend->index=row;trend->update();
        const auto p=s.position(r);
        value->setText(p?QString("%1 XYZ　%2 mm").arg(s.layer?"中心表面":"根部中心",coords(*p)):
                              "该截面不输出中心坐标");
        value->setStyleSheet(p?"font-weight:bold;color:#0b6e69;":"font-weight:bold;color:#a05a20;");
        QString line;
        if(!r.valid()){
            line=r.issue;
            if(r.visible)line+=QString("　可见下口 %1 mm，不能直接当作根部间隙。").arg(mm(r.visible));
        }else if(!s.layer){
            line=QString("%1　间隙 %2 mm　夹角 %3°　上口宽 %4 mm\n左右坡深 %5 / %6 mm　可见下口 %7 mm")
                .arg(r.nominal?"按给定坡深推算":"按两侧钝边观测",mm(r.gap),mm(r.angle,1),mm(r.mouth),
                     mm(r.left.top-r.left.bottom),mm(r.right.top-r.right.bottom),mm(r.visible));
        }else{
            line=QString("相对焊前中心抬升 %1 mm　剩余截面积 %2 mm²\n较上一道减少 %3 mm²　新增截面横向偏心 %4 mm")
                .arg(mm(r.rise),mm(r.area),mm(r.areaChange),mm(r.addedOffset));
            if(!r.areaChange)line+="　无相邻可比表面";
        }
        if(!r.breakBefore.isEmpty())line=r.breakBefore+"，已另起一段。 "+line;
        details->setText(line);
    }
    void select(int k){
        if(k<0||k>=int(job.size()))return;
        int row=std::max(0,table->currentRow());
        auto &s=*job[k];
        centers->load(job,k);
        trend->scan=job[k];
        count->setText(QString("%1 / %2 有效　%3 段").arg(s.count).arg(s.rows.size()).arg(s.segments));
        summary->setText(s.source+"　|　"+describe(s.cfg));
        auto titles=s.layer?QStringList{"沿缝 s","段","抬升","余面积","偏心","复核"}:
                            QStringList{"沿缝 s","段","间隙","夹角 °","上口宽","复核"};
        {
            QSignalBlocker block(table);table->setUpdatesEnabled(false);
            table->clearContents();table->setHorizontalHeaderLabels(titles);
            table->setRowCount(int(s.rows.size()));
            for(int i=0;i<int(s.rows.size());++i){
                auto &r=s.rows[i];
                auto status=r.valid()?(r.nominal?QString("坡深推算"):QString("有效")):r.issue;
                if(!r.breakBefore.isEmpty())status=r.breakBefore;
                QStringList vals{mm(r.s),r.valid()?QString::number(r.segment):QString("—"),
                    r.valid()?mm(s.layer?r.rise:r.gap):"—",s.layer?(r.valid()?mm(r.area):"—"):mm(r.angle,1),
                    s.layer?(r.valid()?mm(r.addedOffset):"—"):mm(r.mouth),status};
                for(int c=0;c<vals.size();++c){
                    auto item=new QTableWidgetItem(vals[c]);
                    item->setTextAlignment(c==5?Qt::AlignVCenter|Qt::AlignLeft:Qt::AlignCenter);
                    if(!r.valid()||!r.breakBefore.isEmpty())item->setForeground(QColor("#ae6020"));
                    if(c==5)item->setToolTip(status);
                    table->setItem(i,c,item);
                }
            }
            table->setUpdatesEnabled(true);
        }
        row=std::min(row,int(s.rows.size())-1);
        table->setCurrentCell(row,0);showRow(row);
        next->setEnabled(s.count<int(s.rows.size())||s.segments>1);
    }
    void enableActions(){
        const bool has=!job.empty(),sim=has&&job.front()->demo;
        demo->setEnabled(true);start->setEnabled(true);
        openButton->setEnabled(true);
        append->setEnabled(has&&!sim&&job.back()->count>0&&job.size()<64);
        undo->setEnabled(has&&!sim&&job.size()>1);
        exportButton->setEnabled(has);
    }
    void showJob(Job incoming,int active){
        plot->base=plot->current=plot->previous=nullptr;
        trend->scan.reset();
        job=std::move(incoming);
        saved=false;
        {
            QSignalBlocker block(which);which->clear();
            for(const auto &s:job)which->addItem(s->title());
            which->setCurrentIndex(active);
        }
        const bool has=!job.empty(),sim=has&&job.front()->demo;
        which->setEnabled(has);
        toggle->setEnabled(has);
        enableActions();
        next->setEnabled(false);
        if(!has){
            summary->setText("平焊或立焊 · 直线 V 形对接缝 · 先扫后焊");
            count->setText("等待导入");value->setText("先查看焊前间隙、坡口夹角和根部中心。");
            details->setText("完成一道后，用同一工件坐标系复扫。点「打开复核」可核对已导出的道次并接续。");
            notice->setText("仅离线测量，不连接设备、不生成执行轨迹。长度单位 mm，面积单位 mm²。");
        }else{
            select(active);
            if(sim)notice->setText("合成演示　|　切换道次对照截面。示例含缺测，橙色处不会补点。所有数值仅作软件试算。");
            else if(!job.back()->count)notice->setText("本次没有连续有效段。请核对沿缝方向、板外方向、光条和两侧坡面覆盖。");
            else notice->setText("仅离线复核　|　单位 mm、mm²。给定坡深推算须另行验证。导出只含测量和诊断。");
        }
    }
    void read(bool add,bool folder){
        auto request=selectScan(this,add?job:Job{},root,folder);
        if(!request||(!add&&!replace()))return;
        root=QFileInfo(request->path).absolutePath();
        auto src=add?job:Job{};
        notice->setText("正从文件读取精扫数据并逐截面复核…");
        setEnabled(false);
        reader.setFuture(QtConcurrent::run([src,req=*request]{
            Outcome result;
            try{
                auto data=load(req.path,req.cfg);
                auto scan=measure(std::move(data),req.cfg,src,req.layer,req.pass);
                result.scans=src;result.scans.push_back(std::move(scan));
            }catch(const std::exception &e){result.error=QString::fromUtf8(e.what());}
            catch(...){result.error="精扫分析失败，请检查输入。";}
            return result;
        }));
    }
public:
    Window(QWidget *parent,QString folder):QDialog(parent),root(folder){
        setWindowTitle("多层多道 · 对接坡口复核（离线试验）");setObjectName("grooveDialog");
        if(parent&&parent->testAttribute(Qt::WA_DontShowOnScreen))setAttribute(Qt::WA_DontShowOnScreen);
        setWindowFlag(Qt::WindowMaximizeButtonHint);
        resize(QSize(1240,800).boundedTo(screen()->availableGeometry().size()-QSize(32,68)));
        setStyleSheet("QDialog#grooveDialog{background:#f5f8fa;} QLabel{color:#203e52;}"
                      "QPushButton,QComboBox{min-height:25px;padding:2px 8px;}"
                      "QTableWidget{background:white;alternate-background-color:#f1f6f9;selection-background-color:#bde8e5;selection-color:#143443;}"
                      "QPushButton#startGroove{background:#0b7472;color:white;border:1px solid #085f60;border-radius:4px;}");
        auto layout=new QVBoxLayout(this);layout->setContentsMargins(16,12,16,12);layout->setSpacing(9);
        auto head=new QHBoxLayout;
        auto title=new QLabel("对接坡口与道间复核");title->setStyleSheet("font-size:19px;font-weight:bold;");
        head->addWidget(title);head->addStretch();
        auto closeButton=new QPushButton("关闭");
        auto help=new QPushButton("说明");
        openButton->setObjectName("grooveOpen");
        connect(openButton,&QPushButton::clicked,this,&Window::openReview);
        for(auto b:{demo,openButton,start,append,exportButton,help,closeButton})head->addWidget(b);
        connect(help,&QPushButton::clicked,this,[this]{
            QMessageBox::information(this,"对接坡口复核说明",
                "1. 焊前精扫\n导入单条直线 V 形坡口的毫米 XYZ 文件，或本软件「立焊点云」带逐帧位姿的采集目录。两侧各保留至少 3 mm 平坦板面。按实际坐标系选择方向。\n\n"
                "2. 根部间隙\n默认用两侧坡面与钝边交界处测量。只见断光不量间隙。已独立测得坡深时可以填写，结果会标注推算。可见下口小于约 0.45 mm、贴合口和非 V 形坡口不适用。\n\n"
                "3. 追加道次\n同一工件不要换坐标系。每次导入最新一道之后的扫描。灰色轮廓为焊前，紫色为上一道，青色为当前道。中心表面取焊前根部中心正上方。偏心正值沿截面向右。坡面基准被盖住时停止比较。\n\n"
                "4. 复核结果\n点击橙色标记检查断光或跳变。导出保留分段和无效格，未确认的中心坐标留空。结果供测量复核，不生成焊接指令。\n\n"
                "5. 接续道次\n导出后保留 JSON、原截面表和所有原始精扫。选「打开复核」读取 groove_review.json，点「整组匹配」选择原始数据所在目录。文件改名后可逐行重选。仅在逐道复算与原表一致时恢复。合成示例不能追加实拍。");
        });
        demo->setObjectName("grooveDemo");start->setObjectName("startGroove");append->setObjectName("appendGroove");
        exportButton->setObjectName("grooveSave");which->setObjectName("grooveStages");next->setObjectName("grooveNext");
        undo->setObjectName("grooveUndo");
        auto menu=new QMenu(demo);
        for(bool vertical:{false,true})menu->addAction(vertical?"立焊 · 两层三道":"平焊 · 两层三道",this,[this,vertical]{
            if(!replace())return;
            Settings cfg;cfg.vertical=vertical;
            try{showJob(demonstration(cfg),0);}
            catch(const std::exception &e){notice->setText(QString::fromUtf8(e.what()));}
        })->setObjectName(vertical?"demoVertical":"demoFlat");
        demo->setMenu(menu);
        for(auto button:{start,append}){
            auto inputs=new QMenu(button);bool add=button==append;
            inputs->addAction("导入毫米 XYZ 点云…",this,[this,add]{read(add,false);})
                ->setObjectName(add?"grooveMoreXYZ":"grooveBaseXYZ");
            inputs->addAction("读取带位姿的精扫目录…",this,[this,add]{read(add,true);})
                ->setObjectName(add?"grooveMoreFolder":"grooveBaseFolder");
            button->setMenu(inputs);
        }
        layout->addLayout(head);
        summary->setWordWrap(true);summary->setTextFormat(Qt::PlainText);
        summary->setObjectName("grooveSummary");layout->addWidget(summary);
        auto mid=new QHBoxLayout;mid->addWidget(new QLabel("查看道次"));which->setMinimumWidth(158);
        count->setMinimumWidth(170);count->setObjectName("grooveCount");
        mid->addWidget(which);mid->addWidget(count);mid->addStretch();
        toggle->setCheckable(true);toggle->setObjectName("grooveView");
        connect(toggle,&QPushButton::toggled,this,[this](bool on){
            view->setCurrentIndex(on?1:0);toggle->setText(on?"返回截面":"三维中心");
        });
        mid->addWidget(toggle);mid->addWidget(next);mid->addWidget(undo);layout->addLayout(mid);
        auto split=new QSplitter(Qt::Horizontal);
        table->setObjectName("grooveSections");table->setColumnCount(6);table->setMinimumWidth(438);
        table->setWordWrap(false);table->setHorizontalScrollMode(QAbstractItemView::ScrollPerPixel);
        table->verticalHeader()->hide();table->verticalHeader()->setDefaultSectionSize(27);
        table->setEditTriggers(QAbstractItemView::NoEditTriggers);
        table->setSelectionBehavior(QAbstractItemView::SelectRows);
        table->setSelectionMode(QAbstractItemView::SingleSelection);
        table->setAlternatingRowColors(true);table->setShowGrid(false);
        table->horizontalHeader()->setMinimumSectionSize(32);
        table->horizontalHeader()->setStretchLastSection(true);
        table->setColumnWidth(0,86);table->setColumnWidth(1,38);
        for(int i=2;i<=4;++i)table->setColumnWidth(i,66);
        table->setHorizontalHeaderLabels({"沿缝 s","段","间隙","夹角 °","上口宽","复核"});
        split->addWidget(table);
        auto graph=new QWidget;auto right=new QVBoxLayout(graph);right->setContentsMargins(0,0,0,0);
        view->addWidget(plot);view->addWidget(centers);right->addWidget(view,1);
        for(auto label:{value,details}){
            label->setWordWrap(true);label->setTextInteractionFlags(Qt::TextSelectableByMouse);
            label->setTextFormat(Qt::PlainText);right->addWidget(label);
        }
        value->setObjectName("grooveCenter");details->setObjectName("grooveValues");
        details->setMinimumHeight(40);
        split->addWidget(graph);split->setChildrenCollapsible(false);split->setSizes({465,700});
        layout->addWidget(split,1);layout->addWidget(trend);
        notice->setObjectName("grooveNotice");notice->setTextFormat(Qt::PlainText);
        notice->setTextInteractionFlags(Qt::TextSelectableByMouse);notice->setWordWrap(true);
        notice->setStyleSheet("background:#e6f2f1;color:#125c5c;padding:7px;");layout->addWidget(notice);
        connect(which,&QComboBox::currentIndexChanged,this,[this](int index){select(index);});
        connect(table,&QTableWidget::currentCellChanged,this,[this](int row,int,int,int){showRow(row);});
        centers->jump=trend->jump=[this](int i){table->setCurrentCell(i,0);};
        connect(next,&QPushButton::clicked,this,[this]{
            int k=which->currentIndex();if(k<0)return;
            const auto &rows=job[k]->rows;int n=int(rows.size());
            for(int i=1;i<=n;++i){
                int j=(std::max(0,table->currentRow())+i)%n;
                if(!rows[j].valid()||!rows[j].breakBefore.isEmpty()){table->setCurrentCell(j,0);return;}
            }
        });
        connect(&reader,&QFutureWatcher<Outcome>::finished,this,[this]{
            setEnabled(true);enableActions();
            if(reader.isCanceled()){notice->setText("已取消复算，保留原结果。");return;}
            try{
                auto done=reader.result();
                if(!done.error.isEmpty()){notice->setText("保留原结果 · "+done.error);return;}
                int last=int(done.scans.size())-1;
                showJob(std::move(done.scans),last);
                if(done.reopened){
                    saved=true;
                    const QString prefix=job.front()->demo?"已复核合成示例，仅供演示。":
                        job.back()->count?QString("已复算并核对 %1 次扫描。追加道次时请确认同一工件和坐标系。").arg(job.size()):
                        QString("已复算并核对原记录。末次无有效连续段，请核查覆盖范围。");
                    notice->setText(prefix);
                }
            }catch(...){notice->setText("精扫复核未完成，保留原结果。");}
        });
        undo->setToolTip("只移出本次列表，不删除点云、原图或已保存结果");
        connect(undo,&QPushButton::clicked,this,[this]{
            if(job.size()<=1)return;
            auto left=job;left.pop_back();
            showJob(std::move(left),int(job.size())-2);
        });
        connect(exportButton,&QPushButton::clicked,this,[this]{exportCurrent();});
        connect(closeButton,&QPushButton::clicked,this,&QDialog::reject);
        showJob({},-1);
    }
    ~Window()override{reader.waitForFinished();}
    void reject()override{
        if(!reader.isRunning()&&replace())QDialog::reject();
    }
};
}
void review(QWidget *parent,const QString &folder){
    Window dlg(parent,folder);dlg.exec();
}
}
