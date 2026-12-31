#include "groove.h"
#include "vertical_cloud.h"
#include <QCryptographicHash>
#include <QDir>
#include <QDateTime>
#include <QFile>
#include <QFileInfo>
#include <QHash>
#include <QJsonArray>
#include <QJsonDocument>
#include <QSaveFile>
#include <QTextStream>
#include <QUuid>
#include <algorithm>
#include <cmath>
#include <map>
#include <numeric>
#include <stdexcept>

namespace groove {
namespace {
constexpr double radians=CV_PI/180.;
void require(bool ok,QString message){
    if(!ok)throw std::runtime_error(message.toStdString());
}
double median(std::vector<double> a){
    std::sort(a.begin(),a.end());
    return (a[(a.size()-1)/2]+a[a.size()/2])*.5;
}
using Profile=std::vector<UV>;
// Use local differences even when the measured coordinates are metres from zero.
struct Line {
    double u,h,m;
    double at(double x)const{return h+(x-u)*m;}
};
std::optional<Line> fit(const Profile &p,int first,int last,double span){
    int n=last-first;
    if(n<7||p[last-1].x-p[first].x<span)return {};
    double u=0,h=0;
    for(int i=first;i<last;++i){u+=p[i].x;h+=p[i].y;}
    u/=n;h/=n;
    double xx=0,xy=0,yy=0;
    for(int i=first;i<last;++i){
        const double dx=p[i].x-u,dy=p[i].y-h;
        xx+=dx*dx;xy+=dx*dy;yy+=dy*dy;
    }
    if(xx<1e-7)return {};
    // Point error affects both transverse position and height. Use the
    // principal direction of the section rather than assuming noiseless u.
    const double phi=.5*std::atan2(2*xy,xx-yy);
    if(std::abs(std::cos(phi))<.05)return {};
    Line l{u,h,std::tan(phi)};
    double rms=0;
    for(int i=first;i<last;++i){
        double e=(p[i].y-l.at(p[i].x))/std::hypot(1.,l.m);
        if(std::abs(e)>.23)return {};
        rms+=e*e;
    }
    if(rms>n*.10*.10)return {};
    return l;
}
std::optional<double> sample(const Profile &p,double u){
    auto it=std::lower_bound(p.begin(),p.end(),u,[](UV a,double x){return a.x<x;});
    if(it!=p.end()&&std::abs(it->x-u)<1e-7)return it->y;
    if(it==p.begin()||it==p.end())return {};
    auto left=it-1;
    double span=it->x-left->x;
    if(span>.45||span<=0)return {};
    return left->y+(it->y-left->y)*(u-left->x)/span;
}
// Raw rows are (u, height, travel). Equal lateral bins get one vote even
// when more than one laser exposure passes through that part of the scan.
void collapse(Section &r,const Points &raw){
    if(raw.empty()){r.issue="本截面无采样";return;}
    r.s=std::accumulate(raw.begin(),raw.end(),0.,[](double s,Point p){return s+p[2];})/raw.size();
    if(raw.back()[0]-raw.front()[0]>240){r.issue="横向范围过大，请裁剪至单个坡口";return;}
    for(size_t i=0,j;i<raw.size();i=j){
        j=i+1;auto bin=std::llround(raw[i][0]*10);
        std::vector<double> heights{raw[i][1]};
        while(j<raw.size()&&std::llround(raw[j][0]*10)==bin)heights.push_back(raw[j++][1]);
        r.profile.emplace_back((raw[i][0]+raw[j-1][0])*.5,median(std::move(heights)));
    }
    if(r.profile.size()<30)r.issue="横向独立采样不足";
}
std::optional<double> land(const Points &raw,const Line &face,double u){
    std::vector<double> lateral,depth;
    for(auto p:raw)if(std::abs(p[0]-u)<.15){
        const double below=face.at(p[0])-p[1];
        if(below>.18&&below<8){lateral.push_back(p[0]);depth.push_back(below);}
    }
    if(depth.size()<4)return {};
    std::sort(depth.begin(),depth.end());
    if(depth.front()>.55||depth.back()-depth.front()<.32)return {};
    int distinct=1;
    for(size_t i=1;i<depth.size();++i){
        if(depth[i]-depth[i-1]>.35)return {};
        if(depth[i]-depth[i-1]>.025)++distinct;
    }
    if(distinct<4)return {};
    return median(std::move(lateral));
}
Line refineFace(const Line &line,const Line &plate,const Profile &p,int first,int last,double root,
                const Points &raw){
    // Recover support close to the shoulders only after the interior fit.
    // Exclude the mixed terminal bin where the bevel meets the vertical land.
    Profile support;
    for(int i=first;i<last;++i){
        auto q=p[i];
        if(plate.at(q.x)-q.y<.12||std::abs(q.x-root)<.08)continue;
        if(std::abs(line.at(q.x)-q.y)/std::hypot(1.,line.m)<.13)support.push_back(q);
    }
    // The upper sample of a visible root face can support the bevel, but
    // the median of a vertical column would bias it downwards. Give that
    // column at most one vote and require agreement with the interior.
    std::optional<UV> upper;
    for(auto q:raw)if(std::abs(q[0]-root)<.065&&(!upper||q[1]>upper->y))upper=UV(q[0],q[1]);
    if(upper&&std::abs(line.at(upper->x)-upper->y)/std::hypot(1.,line.m)<.10){
        if(line.m<0)support.push_back(*upper);
        else support.insert(support.begin(),*upper);
    }
    auto refined=fit(support,0,int(support.size()),.75);
    if(refined&&refined->m*line.m>0&&std::abs(refined->m)>=.35&&std::abs(refined->m)<=5.7)return *refined;
    return line;
}
void preWeld(Section &r,const Points &raw,const Settings &cfg){
    const auto &p=r.profile;const int n=int(p.size());
    int a=0,b=n;
    while(a<n&&p[a].x-p.front().x<=2.5)++a;
    while(b>0&&p.back().x-p[b-1].x<=2.5)--b;
    auto l=fit(p,0,a,1.9),h=fit(p,b,n,1.9);
    if(a>=b||!l||!h||std::abs(l->m)>.15||std::abs(h->m)>.15){
        r.issue="需同时看到两侧平坦板面";return;
    }
    const double middle=(p.front().x+p.back().x)*.5;
    if(std::abs(l->at(middle)-h->at(middle))>.65||std::abs(l->m-h->m)>.10){
        r.issue="两侧板面高度或方向不一致";return;
    }
    int hole=-1;
    for(int i=1;i<n;++i){
        if(p[i].x-p[i-1].x<=.45)continue;
        if(hole>=0||i<=a||i>=b){r.issue="存在多处缺测或外侧断光";return;}
        hole=i;
    }
    if(hole<0){r.issue="未分出可见下口，贴合、填满或无坡口";return;}
    int first=a,last=b;
    while(first<hole&&std::abs(p[first].y-l->at(p[first].x))<=.28)++first;
    while(last>hole&&std::abs(p[last-1].y-h->at(p[last-1].x))<=.28)--last;
    // Leave the terminal bins out of the bevel fit. Vertical root faces
    // can have many different measured heights at almost the same u.
    int leftEnd=hole,rightBegin=hole;
    while(leftEnd>first&&p[hole-1].x-p[leftEnd-1].x<.2)--leftEnd;
    while(rightBegin<last&&p[rightBegin].x-p[hole].x<.2)++rightBegin;
    auto lf=fit(p,first,leftEnd,.75),rf=fit(p,rightBegin,last,.75);
    if(!lf||!rf||lf->m>-.35||rf->m<.35||lf->m< -5.7||rf->m>5.7){
        r.issue="两侧坡面过短、方向不符或非直线";return;
    }
    *lf=refineFace(*lf,*l,p,a,hole,p[hole-1].x,raw);
    *rf=refineFace(*rf,*h,p,hole,b,p[hole].x,raw);
    auto lip=[](const Line &plate,const Line &face){
        Lip t;
        t.mouth=face.u+(plate.at(face.u)-face.h)/(face.m-plate.m);
        t.top=plate.at(t.mouth);t.faceSlope=face.m;t.plateSlope=plate.m;
        return t;
    };
    auto &left=r.left,&right=r.right;
    left=lip(*l,*lf);right=lip(*h,*rf);
    if(left.mouth<p.front().x+2.2||right.mouth>p.back().x-2.2||
       left.mouth>=p[hole-1].x||right.mouth<=p[hole].x||
       std::abs(left.mouth-p[first].x)>1.25||std::abs(right.mouth-p[last-1].x)>1.25){
        r.issue="坡口上沿缺少直接支撑";return;
    }
    const double angle=180.+(std::atan(lf->m)-std::atan(rf->m))/radians;
    if(angle<20||angle>130){r.issue="不在 V 形坡口试算角度内";return;}
    r.mouth=right.mouth-left.mouth;r.angle=angle;r.visible=p[hole].x-p[hole-1].x;
    auto x=land(raw,*lf,p[hole-1].x),y=land(raw,*rf,p[hole].x);
    if(!x||!y){
        if(cfg.designDepth<=0){
            r.issue="未见双侧钝边，仅列可见下口";return;
        }
        // A known bevel depth is an explicit alternative datum. Do not
        // extrapolate across an occluded bevel or call it a measured land.
        x=left.mouth-cfg.designDepth/left.faceSlope;
        y=right.mouth-cfg.designDepth/right.faceSlope;
        if(std::abs(*x-p[hole-1].x)>.35||std::abs(*y-p[hole].x)>.35){
            r.issue="给定坡深与实测下缘不符";return;
        }
        r.nominal=true;
    }
    left.root=*x;left.bottom=lf->at(*x);right.root=*y;right.bottom=rf->at(*y);
    if(!r.nominal&&cfg.designDepth>0&&
       (std::abs(left.top-left.bottom-cfg.designDepth)>.5||
        std::abs(right.top-right.bottom-cfg.designDepth)>.5)){
        r.issue="实测钝边与给定坡深冲突";return;
    }
    if(*y-*x<=.45||*y-*x>30||left.top-left.bottom<1.35||right.top-right.bottom<1.35||
       std::abs(left.bottom-right.bottom)>.60||*x<=left.mouth||*y>=right.mouth){
        r.issue="根部间隙、深度或高差不符";return;
    }
    r.gap=*y-*x;
    r.center=UV((*x+*y)*.5,(left.bottom+right.bottom)*.5);
}
bool anchor(const Profile &p,const Lip &lip,int side){
    // Only the shoulders and visible upper bevel are independent of fill.
    // A covered reference is a reason to stop, never to self-register on the bead.
    int shoulder=0,face=0;
    double extent=0,span=0;
    for(auto q:p){
        double u=(q.x-lip.mouth)*side;
        if(u>=.25&&u<3.1){
            if(std::abs(q.y-lip.plate(q.x))>.25)return false;
            ++shoulder;extent=std::max(extent,u);
        }
        if(u<-.14&&u>-.85*std::abs(lip.root-lip.mouth)){
            if(std::abs(q.y-lip.face(q.x))/std::hypot(1.,lip.faceSlope)>.20)continue;
            ++face;span=std::max(span,-u);
        }
    }
    return shoulder>=7&&extent>=1.9&&face>=5&&span>=.6;
}
void afterWeld(Section &r,const Section &base,const Section *prior,double pitch){
    const auto &p=r.profile;
    if(std::abs(base.s-r.s)>.5*pitch){r.issue="道次与焊前的纵向采样错开";return;}
    if(!anchor(p,base.left,-1)||!anchor(p,base.right,1)){
        r.issue="板面或坡面基准不符，检查错位、遮挡或盖面";return;
    }
    const double left=base.left.mouth,right=base.right.mouth,u=base.center->x;
    for(size_t i=1;i<p.size();++i)if(p[i].x>=left&&p[i-1].x<=right&&p[i].x-p[i-1].x>.45){
        r.issue="填充面断光，不能跨空区量高";return;
    }
    auto z=sample(p,u);
    if(!z||*z<base.center->y-.5||*z>std::max(base.left.top,base.right.top)+2){
        r.issue="没有可信的中心表面";return;
    }
    double area=0,gain=0,moment=0;
    const bool paired=prior&&prior->valid()&&prior->area&&std::abs(prior->s-r.s)<=.5*pitch;
    const int n=std::max(32,int(std::ceil((right-left)*10)));
    const double du=(right-left)/n;
    for(int i=0;i<=n;++i){
        double x=left+i*du,w=(i==0||i==n)?.5*du:du;
        auto v=sample(p,x);
        if(!v){r.issue="表面覆盖不连续";return;}
        double top=base.left.top+(base.right.top-base.left.top)*(x-left)/(right-left);
        if(*v<base.center->y-.65||*v>top+2.){r.issue="填充轮廓有异常高低点";return;}
        area+=std::max(0.,top-*v)*w;
        if(paired)if(auto before=sample(prior->profile,x)){
            double delta=std::max(0.,*v-*before);
            if(delta>.08){gain+=w*delta;moment+=w*delta*(x-u);}
        }
    }
    r.left=base.left;r.right=base.right;r.nominal=base.nominal;
    if(!base.breakBefore.isEmpty())r.breakBefore="焊前"+base.breakBefore;
    r.center=UV(u,*z);r.rise=*z-base.center->y;r.area=area;
    if(paired){
        r.areaChange=*prior->area-area;
        if(gain>.25)r.addedOffset=moment/gain;
    }
}
QString splitReason(const Section &a,const Section &b,double pitch){
    if(!b.breakBefore.isEmpty())return b.breakBefore;
    const double ds=b.s-a.s;
    if(ds<=.10||ds>pitch*1.6)return "采样间距异常";
    if(std::abs(a.center->x-b.center->x)>.65)return "中心横向跳变";
    if(std::abs(a.center->y-b.center->y)>.65)return "中心高度跳变";
    if(a.gap&&b.gap&&std::abs(*a.gap-*b.gap)>.65)return "间隙跳变";
    if(a.angle&&b.angle&&std::abs(*a.angle-*b.angle)>8.)return "夹角跳变";
    return {};
}
void segments(Scan &s){
    // A visually plausible but isolated measurement must never join two runs.
    auto &v=s.rows;const int n=int(v.size());
    for(int i=0;i<n;){
        if(!v[i].center){++i;continue;}
        int j=i+1;
        for(;j<n&&v[j].center;++j)
            if(!splitReason(v[j-1],v[j],s.cfg.pitch).isEmpty())break;
        if(j-i>=3){
            if(i&&v[i-1].valid())v[i].breakBefore=splitReason(v[i-1],v[i],s.cfg.pitch);
            ++s.segments;
            for(int k=i;k<j;++k){v[k].segment=s.segments;++s.count;}
        }else for(int k=i;k<j;++k)v[k].issue="连续支持少于 3 格或相邻截面跳变";
        i=j;
    }
}
QString num(double x){return QString::number(x,'f',4);}
QString num(std::optional<double> x){return x?num(*x):QString();}
bool same(const Settings &a,const Settings &b){
    return a.vertical==b.vertical&&a.reverse==b.reverse&&a.yaw==b.yaw&&
        a.pitch==b.pitch&&a.designDepth==b.designDepth&&a.threshold==b.threshold&&a.direction==b.direction;
}
}
Axes axes(const Settings &cfg){
    require(std::isfinite(cfg.yaw)&&std::abs(cfg.yaw)<=360&&cfg.pitch>=.5&&cfg.pitch<=5&&
            cfg.designDepth>=0&&cfg.designDepth<=50,"请检查方向、截面间距和坡深。");
    const Point horizontal(std::cos(cfg.yaw*radians),std::sin(cfg.yaw*radians),0),up(0,0,1);
    Point d=cfg.vertical?up:horizontal,n=cfg.vertical?horizontal:up;
    if(cfg.reverse)d=-d;
    return {d,n.cross(d),n};
}
QString describe(const Settings &cfg){
    const auto a=axes(cfg);
    auto vec=[](Point p){return QString("(%1, %2, %3)").arg(p[0],0,'f',2).arg(p[1],0,'f',2).arg(p[2],0,'f',2);};
    return QString("%1 · 沿缝 %2 · 板外 %3 · 截面间距 %4 mm")
        .arg(cfg.vertical?"立焊":"平焊",vec(a.along),vec(a.normal)).arg(cfg.pitch,0,'f',2);
}
QString Scan::title()const{
    return layer?QString("%1 层 %2 道后").arg(layer).arg(pass):QString("焊前精扫");
}
const Section *Scan::find(int key)const{
    if(rows.empty())return nullptr;
    int i=key-rows.front().key;
    return i>=0&&i<int(rows.size())?&rows[i]:nullptr;
}
std::optional<Point> Scan::position(const Section &r)const{
    if(!r.valid())return {};
    return axes(cfg).world(r.s,r.center->x,r.center->y);
}
Data load(const QString &path,const Settings &cfg){
    Data data;
    auto entry=vertical::measurementCloud(path,cfg.threshold,cfg.direction,data.identity);
    data.path=QFileInfo(path).canonicalFilePath();
    data.frame=entry.frame;
    data.source=entry.source;
    if(entry.poses.total)
        data.source+=QString(" · 有效轮廓 %1 帧 · %2").arg(entry.used)
            .arg(entry.regionNotes.join(" ").contains("全图")?"全图，须核对单条激光":"原跟踪选区");
    data.points=std::move(entry.points);
    return data;
}
std::shared_ptr<const Scan> measure(Data data,const Settings &cfg,const Job &job,int layer,int pass){
    const auto a=axes(cfg);
    require(!data.frame.isEmpty()&&!data.identity.isEmpty(),"缺少坐标系说明。");
    require(data.points.size()>=120&&data.points.size()<=3000000,"请导入局部扫描点云，点数应在 120 到 300 万之间。");
    require(job.size()<64,"本组扫描数量已达上限，请先导出。");
    if(job.empty())require(!layer&&!pass,"请先导入焊前精扫。");
    else{
        const auto &base=*job.front(),&last=*job.back();
        require(base.count&&last.count,"上一次扫描无连续有效段，不能追加。");
        require(data.demo==base.demo&&data.frame==base.frame&&data.identity==base.identity,
                "输入来源、坐标系或标定不一致，禁止混用。");
        require(same(base.cfg,cfg),"同一组精扫应沿用焊前方向、间距和参数。");
        require((last.layer>0&&layer==last.layer&&pass==last.pass+1)||
                (layer==last.layer+1&&pass==1),"请按层和道次依次追加。");
        for(const auto &other:job)require(data.path.isEmpty()||other->path.compare(data.path,Qt::CaseInsensitive)!=0,
                "该扫描已导入，请选择新道次。");
    }
    auto scan=std::make_shared<Scan>();auto &s=*scan;
    s.cfg=cfg;s.frame=data.frame;s.source=data.source;s.identity=data.identity;
    s.path=data.path;s.demo=data.demo;s.layer=layer;s.pass=pass;
    std::map<int,Points> grid;
    for(Point p:data.points){
        for(double x:p.val)require(std::isfinite(x)&&std::abs(x)<1e6,"点云坐标越界或非有限值。");
        const double t=p.dot(a.along);
        int key=int(std::floor(t/cfg.pitch+.5+1e-9));
        grid[key].emplace_back(p.dot(a.across),p.dot(a.normal),t);
        require(grid.rbegin()->first-grid.begin()->first<12000,"沿缝范围过大，核对单位、方向或分段导入。");
    }
    QCryptographicHash hash(QCryptographicHash::Sha256);
    for(auto &it:grid){
        auto &v=it.second;
        std::sort(v.begin(),v.end(),[](Point p,Point q){
            return p[0]!=q[0]?p[0]<q[0]:p[1]!=q[1]?p[1]<q[1]:p[2]<q[2];
        });
        v.erase(std::unique(v.begin(),v.end()),v.end());
        for(const auto &p:v)hash.addData(QByteArrayView(reinterpret_cast<const char*>(p.val),sizeof(p.val)));
    }
    s.fingerprint=hash.result();
    for(const auto &prev:job)require(prev->fingerprint!=s.fingerprint,"点云与已导入的道次重复。");
    const int first=job.empty()?grid.begin()->first:job.front()->rows.front().key;
    const int last=job.empty()?grid.rbegin()->first:job.front()->rows.back().key;
    size_t stored=0;
    for(int k=first;k<=last;++k){
        s.rows.emplace_back();auto &r=s.rows.back();
        r.key=k;r.s=k*cfg.pitch;
        auto &section=grid[k];
        collapse(r,section);
        stored+=r.profile.size();
        require(stored<=1200000,"有效轮廓点过多，请缩短该段。");
        if(!r.issue.isEmpty())continue;
        if(job.empty())preWeld(r,section,cfg);
        else{
            const auto *ref=job.front()->find(k);
            if(!ref||!ref->valid()){r.issue="焊前同格缺少可靠根部";continue;}
            afterWeld(r,*ref,job.back()->find(k),cfg.pitch);
        }
    }
    segments(s);
    return scan;
}

Data example(const Settings &cfg,int stage){
    require(stage>=0&&stage<=3,"未知示例。");
    auto a=axes(cfg);
    Data d;d.frame="simulation";d.source="合成演示 · V 形坡口";d.demo=true;
    d.identity={{"frame",d.frame}};
    for(int k=0;k<=30;++k){
        if(k==11)continue; // no illumination; keep a real break in the table
        const double s=(60+k)*cfg.pitch,c=-72+.14*std::sin(k*.22),z=40+.08*std::cos(k*.15);
        const double slope=std::sqrt(3.),root=-3.*slope;
        auto put=[&](double u,double h){
            double wave=.011*std::sin(k*.43+3.7*u+stage);
            d.points.push_back(a.world(s,c+u,z+h+wave));
        };
        if(!stage){
            for(int sign:{-1,1}){
                for(int i=0;i<=100;++i){
                    double u=1.2+.08*i;
                    put(sign*u,std::min(0.,slope*(u-4.2)));
                }
                for(int j=1;j<=12;++j)put(sign*1.2,root-.08*j);
            }
        }else for(int i=-115;i<=115;++i){
            double u=.08*i;
            if(stage==2&&k==21&&std::abs(u)<.9)continue;
            double h=std::max(slope*(std::abs(u)-4.2),-4.15-.11*u*u);
            if(stage>=2)h=std::max(h,-2.90-.6*(u+1.15)*(u+1.15));
            if(stage>=3)h=std::max(h,-2.74-.6*(u-1.05)*(u-1.05));
            put(u,std::min(0.,h));
        }
    }
    return d;
}
Job demonstration(Settings cfg){
    cfg.designDepth=0;
    Job job;
    for(int i=0;i<4;++i)job.push_back(measure(example(cfg,i),cfg,job,std::min(i,2),i==3?2:i?1:0));
    return job;
}
namespace {
void writeTable(const Job &job,QIODevice &table){
    QTextStream out(&table);
    out<<QChar(0xfeff)<<"review_only,simulated,frame,layer,pass,station,section_s_mm,segment,status,reference,"
         "visible_opening_mm,gap_mm,included_deg,mouth_mm,x_mm,y_mm,z_mm,center_rise_mm,"
         "remaining_area_mm2,area_reduction_mm2,added_center_offset_mm\n";
    for(const auto &scan:job){
        const auto &s=*scan;
        for(const auto &r:s.rows){
            out<<"1,"<<int(s.demo)<<','<<s.frame<<','<<s.layer<<','<<s.pass<<','<<r.key<<','<<num(r.s)<<','
               <<r.segment<<','<<(r.valid()?(r.breakBefore.isEmpty()?QString("有效"):r.breakBefore+"另起段"):r.issue)<<',';
            if(r.valid())out<<(r.nominal?"给定坡深推算":"钝边观测");
            out<<','<<num(r.visible)<<','<<(r.valid()?num(r.gap):QString())<<','<<num(r.angle)<<','<<num(r.mouth)<<',';
            if(auto p=s.position(r))out<<num((*p)[0])<<','<<num((*p)[1])<<','<<num((*p)[2])<<','
                <<num(r.rise)<<','<<num(r.area)<<','<<num(r.areaChange)<<','<<num(r.addedOffset);
            else out<<",,,,,,";
            out<<'\n';
        }
    }
    out.flush();require(out.status()==QTextStream::Ok,"截面表写入失败。");
}
// Recompute exactly the exported columns without writing a second copy
// or allocating a buffer large enough for a full multi-pass table.
class TableDigest final:public QIODevice {
public:
    QCryptographicHash hash{QCryptographicHash::Sha256};
    TableDigest(){open(QIODevice::WriteOnly);}
    bool isSequential()const override{return true;}
    qint64 readData(char*,qint64)override{return -1;}
    qint64 writeData(const char *p,qint64 n)override{hash.addData(QByteArrayView(p,n));return n;}
};
QString digest(const QByteArray &bytes){
    return QString::fromLatin1(QCryptographicHash::hash(bytes,QCryptographicHash::Sha256).toHex());
}
QString nameHint(const QString &path){
    // Hints are used only for matching names in the directory chosen by
    // the user. The actual measurement and reference are verified separately.
    return digest(QFileInfo(path).fileName().normalized(QString::NormalizationForm_C).toCaseFolded().toUtf8());
}
QString summaryDigest(const QJsonObject &meta){
    return digest(QJsonDocument(meta).toJson(QJsonDocument::Compact));
}
QString tableDigest(const QDir &dir){
    QFile table(dir.filePath("groove_sections.csv"));
    QCryptographicHash hash(QCryptographicHash::Sha256);
    require(table.open(QIODevice::ReadOnly)&&table.size()>0&&table.size()<=256LL*1024*1024&&
            hash.addData(&table)&&table.error()==QFile::NoError,"请保留原始 groove_sections.csv 和复核说明在同一目录。");
    return QString::fromLatin1(hash.result().toHex());
}
QJsonObject stageInfo(const Scan &s){
    return {{"layer",s.layer},{"pass",s.pass},{"valid",s.count},{"total",int(s.rows.size())},
            {"segments",s.segments},{"points_sha256",QString::fromLatin1(s.fingerprint.toHex())}};
}
QJsonObject metadata(const Job &job,const QString &tableHash){
    const auto &base=*job.front();
    const auto a=axes(base.cfg);
    auto array=[](Point p){return QJsonArray{p[0],p[1],p[2]};};
    QJsonArray scans;
    for(const auto &s:job){
        auto row=stageInfo(*s);
        if(!s->demo)row["name_hint"]=nameHint(s->path);
        scans.append(row);
    }
    QJsonObject meta{{"schema","groove_review_2"},{"review_only",true},{"motion_control",false},
        {"vertical",base.cfg.vertical},{"reverse",base.cfg.reverse},{"yaw_deg",base.cfg.yaw},
        {"table_sha256",tableHash},{"reference_sha256",summaryDigest(base.identity)},
        {"simulated",base.demo},{"frame",base.frame},{"along",array(a.along)},{"across",array(a.across)},
        {"outward",array(a.normal)},{"pitch_mm",base.cfg.pitch},{"given_depth_mm",base.cfg.designDepth},
        {"stripe_threshold",base.cfg.threshold},{"stripe_direction",base.cfg.direction},{"scans",scans},
        {"说明","毫米。同一截面仅在连续段内给出中心。焊前取两侧坡面下缘中点，道后为该横向位置的实测表面。可见下口仅为光条中断宽度。给定坡深结果是估算。剩余面积按两侧上沿连线以下计算，新增偏心为相邻两次有效道后表面升高部分的横向重心相对根部中心的偏移。无测量不补点，不含焊接指令。"}};
    return meta;
}
QJsonObject readReview(const QString &path,Review &info){
    QFile file(path);
    require(file.open(QIODevice::ReadOnly)&&file.size()>0&&file.size()<=256*1024,"无法读取复核说明或文件大小不符。");
    auto meta=QJsonDocument::fromJson(file.read(256*1024+1)).object();
    require(meta.value("schema")!="groove_review_1","旧版结果缺少点云核对信息，请从焊前精扫重新导入。原截面表仍可查阅。");
    require(meta.value("schema")=="groove_review_2"&&meta.value("review_only")==QJsonValue(true)&&
            meta.value("motion_control")==QJsonValue(false),"请选择本软件导出的 groove_review.json。");
    const auto check=meta.take("review_sha256").toString();
    require(check==summaryDigest(meta),"复核说明有改动或缺损，请使用原始导出文件。");
    require(meta.value("simulated").isBool()&&meta.value("vertical").isBool()&&meta.value("reverse").isBool()&&
            !meta.value("frame").toString().isEmpty(),"缺少复核类型或坐标系说明。");
    info.demo=meta.value("simulated").toBool();
    info.folders=!info.demo&&meta.value("frame")!="file";
    auto &c=info.cfg;
    c.vertical=meta.value("vertical").toBool();c.reverse=meta.value("reverse").toBool();
    c.yaw=meta.value("yaw_deg").toDouble(999);c.pitch=meta.value("pitch_mm").toDouble(-1);
    c.designDepth=meta.value("given_depth_mm").toDouble(-1);
    c.direction=meta.value("stripe_direction").toInt(-1);c.threshold=meta.value("stripe_threshold").toInt(-1);
    axes(c);
    require(c.threshold>=1&&c.threshold<=254&&c.direction>=0&&c.direction<=3,"复核光条参数不符。");
    const auto scans=meta.value("scans").toArray();
    require(!scans.isEmpty()&&scans.size()<=64&&(!info.demo||scans.size()==4),"复核道次数量不符。");
    int previous=0,pass=0;
    for(int i=0;i<scans.size();++i){
        auto row=scans.at(i).toObject();
        int l=row.value("layer").toInt(-1),p=row.value("pass").toInt(-1);
        require(i==0?l==0&&p==0:((previous&&l==previous&&p==pass+1)||(l==previous+1&&p==1)),
                "焊前或道次顺序不符，不能继续复核。");
        require(row.value("points_sha256").toString().size()==64&&
                (info.demo||row.value("name_hint").toString().size()==64),"缺少原始点云核对信息。");
        info.stages.append(i?QString("%1 层 %2 道后").arg(l).arg(p):QString("焊前精扫"));
        previous=l;pass=p;
    }
    return meta;
}
}
Review inspectReview(const QString &file){
    Review info;
    readReview(file,info);
    return info;
}
QStringList matchReview(const QString &file,const QString &parent){
    Review info;
    auto scans=readReview(file,info).value("scans").toArray();
    require(!info.demo&&!parent.isEmpty()&&QFileInfo(parent).isDir(),"请选择原始精扫所在的目录。");
    QDir root(parent);
    const auto filters=(info.folders?QDir::Dirs:QDir::Files)|QDir::NoDotAndDotDot|QDir::NoSymLinks;
    const auto names=info.folders?QStringList{"*"}:QStringList{"*.txt","*.xyz"};
    QHash<QString,QString> found;
    for(auto &entry:root.entryInfoList(names,filters,QDir::NoSort)){
        auto key=nameHint(entry.fileName());
        found[key]=found.contains(key)?QString():entry.absoluteFilePath();
    }
    QStringList paths;
    QHash<QString,int> counts;
    for(auto item:scans)++counts[item.toObject().value("name_hint").toString()];
    for(auto item:scans){
        auto hint=item.toObject().value("name_hint").toString();
        paths.append(counts.value(hint)==1?found.value(hint):QString());
    }
    return paths;
}
Job reopen(const QString &file,const QStringList &sources,const std::function<bool(int,int)> &progress){
    Review info;
    auto meta=readReview(file,info);
    const auto rows=meta.value("scans").toArray();
    require(sources.size()==(info.demo?0:rows.size()),"请按原顺序提供每一道的精扫数据。");
    const auto csv=tableDigest(QFileInfo(file).dir());
    require(csv==meta.value("table_sha256").toString(),"截面表已变化或与说明不配套，请选择原始导出。");
    Job job;
    for(int i=0;i<rows.size();++i){
        if(progress)require(progress(i,int(rows.size())),"已取消复算。");
        auto item=rows.at(i).toObject();
        try{
            if(!info.demo)require(!sources[i].isEmpty()&&QFileInfo(sources[i]).isDir()==info.folders,
                                  "原始精扫类型不符。");
            auto data=info.demo?example(info.cfg,i):load(sources[i],info.cfg);
            require(summaryDigest(data.identity)==meta.value("reference_sha256").toString(),
                    "坐标系或标定已变化。");
            auto scan=measure(std::move(data),info.cfg,job,item.value("layer").toInt(),item.value("pass").toInt());
            item.remove("name_hint");
            require(stageInfo(*scan)==item,"点云或结果与导出时不一致，请核对道次、文件及版本。");
            job.push_back(std::move(scan));
        }catch(const std::exception &e){
            throw std::runtime_error((info.stages[i]+" · "+QString::fromUtf8(e.what())).toStdString());
        }
    }
    if(progress)require(progress(int(rows.size()),int(rows.size())),"已取消复算。");
    TableDigest check;writeTable(job,check);
    require(QString::fromLatin1(check.hash.result().toHex())==csv,"复算结果有变化，不能接续旧版。请另建复核。");
    auto actual=metadata(job,csv);
    // A renamed or moved input is fine after verifying all measurements.
    actual["scans"]=rows;
    actual.remove("说明");meta.remove("说明");
    require(actual==meta,"复核方向、来源或版本不一致。");
    return job;
}
QString save(const Job &job,const QString &parent){
    require(!job.empty()&&!parent.trimmed().isEmpty(),"请选择输出目录。");
    QDir folder(QDir(parent).filePath("坡口复核/"+QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss_zzz_")+
                                      QUuid::createUuid().toString(QUuid::Id128)));
    require(!folder.exists()&&folder.mkpath("."),"无法创建复核目录。");
    QSaveFile table(folder.filePath("groove_sections.csv"));
    require(table.open(QIODevice::WriteOnly),"无法写入截面表。");
    writeTable(job,table);require(table.commit(),"截面表保存失败。");
    auto meta=metadata(job,tableDigest(folder));
    meta["review_sha256"]=summaryDigest(meta);
    QSaveFile file(folder.filePath("groove_review.json"));auto bytes=QJsonDocument(meta).toJson();
    require(file.open(QIODevice::WriteOnly)&&file.write(bytes)==bytes.size()&&file.commit(),"复核说明未保存，请检查目录空间。");
    return folder.path();
}
}
