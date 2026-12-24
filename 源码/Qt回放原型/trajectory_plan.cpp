#include "trajectory_plan.h"
#include <opencv2/calib3d.hpp>
#include <QFile>
#include <QFileInfo>
#include <QJsonDocument>
#include <QJsonArray>
#include <QRegularExpression>
#include <cmath>
#include <algorithm>

namespace planning {
namespace {
constexpr double deg=CV_PI/180.;
double len(V p){return std::sqrt(p.dot(p));}
V unit(V p){return p*(1./len(p));}
bool valid(V p){return std::isfinite(len(p))&&len(p)<1e6;}
bool gap(const Sample &a,const Sample &b){
    return (qint64)b.index!=qint64(a.index)+1 ||
        (b.frame!=a.frame+1&&!(a.frame==65535&&b.frame==1))||
        b.stamp<=a.stamp||b.stamp-a.stamp>350000000||len(b.p-a.p)>15;
}
V logarithm(const R &m){
    V v; cv::Rodrigues(m,v);return v;
}
R rotation(V v){
    R m;cv::Rodrigues(v,m);return m;
}
// ZYX Euler preview in degrees. Rotations, not angle triples, drive interpolation.
V angles(const R &m){
    double c=std::hypot(m(0,0),m(1,0));
    return V(c<1e-8?0:std::atan2(m(2,1),m(2,2)),std::atan2(-m(2,0),c),
        c<1e-8?std::atan2(-m(0,1),m(1,1)):std::atan2(m(1,0),m(0,0)))*(1./deg);
}
R orient(V tangent,V ref,const Options &o){
    const V side=unit(ref.cross(tangent));
    const V radial=ref*std::cos(o.work*deg)+side*std::sin(o.work*deg);
    const V z=unit(-radial*std::cos(o.lead*deg)+tangent*std::sin(o.lead*deg));
    const V y=unit(z.cross(tangent)), x=y.cross(z);
    return R(x[0],y[0],z[0],x[1],y[1],z[1],x[2],y[2],z[2])*rotation({0,0,o.roll*deg});
}
QJsonArray vec(const V &v){return {v[0],v[1],v[2]};}
}

void Window::push(const Sample &s){
    if(!valid(s.p)||s.stamp<=0||s.index<1){
        samples.clear();warning="无效点，等待下一段";++breaks;return;
    }
    if(!samples.empty()&&gap(samples.back(),s)){
        samples.clear();warning="检测到断点，仅显示最新连续段";++breaks;
    }
    if(samples.size()==capacity){samples.pop_front();++discarded;}
    samples.push_back(s);
}

Plan build(const std::vector<V> &points,const Options &o){
    auto fail=[](QString s){Plan out;out.error=s;return out;};
    if(!(o.spacing>=.1&&o.spacing<=100&&o.speed>0&&o.speed<=1000&&o.acceleration>0&&
         o.acceleration<=10000&&o.angular>0&&o.angular<=360&&std::abs(o.lead)<=80&&
         std::abs(o.work)<=180&&std::abs(o.roll)<=180&&std::abs(o.azimuth)<=360&&
         o.smooth>=0&&o.smooth<=20))return fail("请检查插值、速度及角度参数。");
    std::vector<V> path;
    for(V p:points){
        if(!valid(p))return fail("轨迹包含无效位置。");
        if(path.empty()||len(path.back()-p)>1e-7)path.push_back(p);
    }
    if(path.size()<2)return fail("需要至少两个不同位置的点。");
    // Repeated binomial smoothing in acquisition order. Never move either endpoint.
    for(int pass=0;pass<o.smooth;++pass){
        auto temp=path;
        for(size_t i=1;i+1<path.size();++i)
            temp[i]=(path[i-1]+2.*path[i]+path[i+1])*.25;
        path.swap(temp);
    }
    std::vector<V> line{path.front()};
    std::vector<double> distance{0};
    for(size_t i=1;i<path.size();++i){
        double d=len(path[i]-line.back());
        if(d<=1e-7)continue;
        line.push_back(path[i]);distance.push_back(distance.back()+d);
    }
    if(distance.back()<.01)return fail("有效路径太短，请检查跟踪点。");
    if(distance.back()/o.spacing>50000)return fail("插值点过多，请增大点距或分段预览。");
    int n=std::max(2,int(std::ceil(distance.back()/o.spacing)));
    std::vector<double> steps;
    for(int i=0;i<=n;++i)steps.push_back(distance.back()*(double(i)/n));
    // Retain sharp vertices even if a regular arc-length sample would skip them.
    double turn=0;
    for(size_t i=1;i+1<line.size();++i){
        const double dot=unit(line[i]-line[i-1]).dot(unit(line[i+1]-line[i]));
        if(dot<-.95)return fail("出现接近折返的路径，请分段检查。");
        turn+=std::acos(std::clamp(dot,-1.,1.));
        if(dot<std::cos(8*deg)||(turn>12*deg&&distance[i+1]-distance[i-1]<o.spacing)){
            steps.push_back(distance[i]);turn=0;
        }
    }
    if(steps.size()>60000)return fail("转折过多，请分段预览。");
    std::sort(steps.begin(),steps.end());
    Plan plan;
    auto &a=plan.nodes;
    size_t j=1;
    for(double s:steps){
        while(j+1<line.size()&&distance[j]<s)++j;
        Node p;
        p.p=s==distance.back()?line.back():line[j-1]+(line[j]-line[j-1])*((s-distance[j-1])/(distance[j]-distance[j-1]));
        if(!a.empty()){
            double ds=len(p.p-a.back().p);
            if(ds<1e-8)continue;
            p.s=a.back().s+ds;
        }
        a.push_back(p);
    }
    if(a.size()<3)return fail("有效点不够，请减小点距。");
    std::vector<double> cap(a.size(),o.speed);
    V last{},ref{};
    for(size_t i=0;i<a.size();++i){
        const V before=i?unit(a[i].p-a[i-1].p):unit(a[1].p-a[0].p);
        const V after=i+1<a.size()?unit(a[i+1].p-a[i].p):before;
        if(before.dot(after)<-.95)return fail("轨迹回折，请减小间距或分段检查。");
        V t=unit(before+after);
        if(i==0){
            ref=std::abs(t[2])>.9?V(std::cos(o.azimuth*deg),std::sin(o.azimuth*deg),0):V(0,0,1);
        }else{
            // Parallel transport avoids flips at vertical tangents and inflections.
            const V axis=last.cross(t);
            if(last.dot(t)<-.99999)return fail("姿态变化过大，请检查输入。");
            ref+=axis.cross(ref)+axis.cross(axis.cross(ref))*(1./(1.+last.dot(t)));
        }
        ref=unit(ref-t*t.dot(ref));last=t;
        a[i].axes=orient(t,ref,o);
        a[i].rpy=angles(a[i].axes);
        if(i){
            const double ds=a[i].s-a[i-1].s;
            double rad=len(logarithm(a[i-1].axes.t()*a[i].axes));
            if(rad>1e-10){
                const double v=o.angular*deg*ds/rad;
                cap[i]=std::min(cap[i],v);cap[i-1]=std::min(cap[i-1],v);
            }
            if(i+1<a.size()){
                const double curvature=2*len(before-after)/(a[i+1].s-a[i-1].s);
                if(curvature>1e-8)cap[i]=std::min(cap[i],std::sqrt(o.acceleration/curvature));
            }
        }
    }
    // Two passes enforce both acceleration and deceleration distances.
    cap.front()=cap.back()=0;
    for(size_t i=1;i<a.size();++i)
        cap[i]=std::min(cap[i],std::sqrt(cap[i-1]*cap[i-1]+2*o.acceleration*(a[i].s-a[i-1].s)));
    for(size_t i=a.size()-1;i>0;--i)
        cap[i-1]=std::min(cap[i-1],std::sqrt(cap[i]*cap[i]+2*o.acceleration*(a[i].s-a[i-1].s)));
    for(size_t i=1;i<a.size();++i){
        double dt=2*(a[i].s-a[i-1].s)/(cap[i]+cap[i-1]);
        a[i].time=a[i-1].time+dt;a[i].speed=cap[i];
        a[i-1].acceleration=(cap[i]-cap[i-1])/dt;
        plan.peak=std::max(plan.peak,cap[i]);
    }
    return plan;
}

Node Plan::at(double seconds)const{
    if(nodes.empty())return {};
    if(!(seconds>0))return nodes.front();
    if(seconds>=nodes.back().time)return nodes.back();
    auto b=std::upper_bound(nodes.begin(),nodes.end(),seconds,[](double t,const Node &n){return t<n.time;});
    Node a=*(b-1);
    const double dt=seconds-a.time, ds=dt*(a.speed+.5*a.acceleration*dt);
    double k=std::clamp(ds/(b->s-a.s),0.,1.);
    a.time=seconds;a.speed+=a.acceleration*dt;a.s+=ds;
    a.p+=(b->p-a.p)*k;
    a.axes=a.axes*rotation(logarithm(a.axes.t()*b->axes)*k);
    a.rpy=angles(a.axes);
    return a;
}

QString readCSV(const QString &path,std::vector<Input> &out){
    QFile f(path);
    if(!f.open(QIODevice::ReadOnly)||f.size()>32000000)return "文件不可读或大于 32 MB。";
    auto head=QString::fromUtf8(f.readLine()).trimmed().split(',');
    const QStringList keys={"index","frame_id","target_ns","x_mm","y_mm","z_mm","coordinate_frame"};
    QList<int> col;
    for(auto &k:keys){
        if(head.count(k)!=1)return "请选择跟踪导出的 user_points.csv 或 base_points.csv。";
        col<<head.indexOf(k);
    }
    const QRegularExpression user("^user_(0|[1-9][0-9]{0,2})$");
    std::vector<Input> parts;
    Sample prev;
    QString frame;
    int num=1;
    while(!f.atEnd()){
        auto row=QString::fromUtf8(f.readLine()).trimmed();++num;
        if(row.isEmpty())continue;
        auto r=row.split(',');
        auto bad=QString("第 %1 行格式或坐标异常。").arg(num);
        if(r.size()!=head.size())return bad;
        bool ok=false;
        Sample s;
        s.index=r[col[0]].toInt(&ok);if(!ok||s.index<1)return bad;
        s.frame=r[col[1]].toULongLong(&ok);if(!ok)return bad;
        s.stamp=r[col[2]].toLongLong(&ok);if(!ok||s.stamp<=0)return bad;
        for(int i=0;i<3;++i){s.p[i]=r[col[i+3]].toDouble(&ok);if(!ok)return bad;}
        if(!valid(s.p))return bad;
        const QString name=r[col[6]];
        if(name!="base"&&(!user.match(name).hasMatch()||name.mid(5).toInt()>128))
            return "仅接收基座系或带编号的用户系坐标。";
        if(!frame.isEmpty()&&frame!=name)return "文件包含不同坐标系，无法合并。";
        frame=name;
        if(parts.empty()||gap(prev,s)){
            if(parts.size()>=5000)return "断点过多，请检查文件。";
            parts.push_back({{},QString("跟踪记录 · 第 %1 段").arg(parts.size()+1),frame});
        }
        parts.back().raw.push_back(s.p);
        prev=s;
    }
    if(parts.empty()||f.error()!=QFileDevice::NoError)return "没有读到完整的跟踪记录。";
    const QFileInfo file(path);
    QFile meta(file.absolutePath()+"/experiment.json");
    if(file.fileName()==(frame=="base"?"base_points.csv":"user_points.csv")&&
       meta.open(QIODevice::ReadOnly)&&meta.size()<2000000){
        auto d=QJsonDocument::fromJson(meta.readAll()).object();
        auto details=d[frame=="base"?"base_output":"user_output"].toObject();
        if(frame!="base"&&details.contains("user_index")&&details["user_index"].toInt(-1)!=frame.mid(5).toInt())
            return "实验记录与 CSV 的用户系号不一致。";
        for(auto &part:parts){
            part.seam=d["seam_id"].toInt();
            part.tool=details["calibration"].toObject()["hand_eye"].toObject()["tool"].toInt(-1);
        }
    }
    for(auto &p:parts)p.note=QString("共 %1 段，缺帧、时差超 350 ms 或间距超 15 mm 时分段。").arg(parts.size());
    out.swap(parts);
    return {};
}

QJsonObject serialize(const Input &input,const Options &o,const Plan &plan){
    QJsonArray list;
    int id=0;
    for(const auto &n:plan.nodes){
        QJsonArray axes;
        for(int i=0;i<3;++i)axes.append(QJsonArray{n.axes(i,0),n.axes(i,1),n.axes(i,2)});
        list.append(QJsonObject{{"point_id",++id},{"position_mm",vec(n.p)},{"rpy_deg",vec(n.rpy)},
           {"rotation_matrix",axes},{"distance_mm",n.s},{"planned_time_s",n.time},
           {"speed_mm_s",n.speed},{"outgoing_acc_mm_s2",n.acceleration}});
    }
    return {{"format","weldvision.preview/1"},{"preview_only",true},{"source",input.name},
        {"source_note",input.note},{"source_count",int(input.raw.size())},
        {"seam_id",input.seam?QJsonValue(input.seam):QJsonValue::Null},
        {"tool_no",input.tool>=0?QJsonValue(input.tool):QJsonValue::Null},
        {"coordinate_frame",input.frame},{"orientation","Rz*Ry*Rx, tool +Z toward seam, virtual TCP on seam"},
        {"parameters",QJsonObject{{"spacing_mm",o.spacing},{"smooth_passes",o.smooth},
          {"work_deg",o.work},{"lead_deg",o.lead},{"roll_deg",o.roll},{"vertical_azimuth_deg",o.azimuth},
          {"max_speed_mm_s",o.speed},{"tangential_acc_mm_s2",o.acceleration},{"max_angular_deg_s",o.angular}}},
        {"trajectory",list}};
}
}
