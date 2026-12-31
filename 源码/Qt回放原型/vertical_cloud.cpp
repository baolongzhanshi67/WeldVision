#include "vertical_cloud.h"
#include "base_sync.h"
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>
#include <QDir>
#include <QJsonDocument>
#include <QJsonObject>
#include <QSaveFile>
#include <QTextStream>
#include <QUuid>
#include <QDateTime>
#include <random>
#include <algorithm>
#include <cmath>
#include <map>
#include <array>
#include <QSet>
#include <QFileInfo>
#include <numeric>
#include <stdexcept>

namespace vertical {
void PoseStats::add(const QString &code){
    ++total;
    if(code=="ok")++matched;
    else ++failures[code.isEmpty()?"unknown":code];
}
QString PoseStats::summary()const{
    return QString("位姿匹配 %1 / %2 帧").arg(matched).arg(total);
}
QString PoseStats::advice()const{
    if(failures.isEmpty())return {};
    auto codes=failures.keys();
    std::stable_sort(codes.begin(),codes.end(),[&](const QString &a,const QString &b){
        return failures.value(a)>failures.value(b);
    });
    QStringList reasons;
    for(auto code:codes.mid(0,3)){
        QString reason=alignment::explanation(code);
        if(code=="state")reason="机器人状态异常（暂停、急停或无状态）";
        if(code=="frame_identity")reason="用户系、当前工具或位姿读取异常";
        if(code=="unknown")reason="无匹配状态";
        reasons<<QString("%1（%2）%3 帧").arg(reason,code).arg(failures.value(code));
    }
    const auto first=codes.first();
    QString action;
    if(first=="late_pose"||first=="gap"||first=="timeout"||first=="before")
        action="检查「机器人通信」是否持续刷新，读取间隔建议 250 ms。";
    else if(first=="no_clock"||first.startsWith("clock_"))
        action="检查相机时钟和帧时间，详见 time_match.csv。";
    else if(first=="identity"||first=="frame_identity")
        action="核对手眼工具号、示教器当前工具、坐标系和只读连接。";
    else if(first=="state")action="请现场人员核对控制器状态。";
    else if(first=="write")action="检查输出目录和剩余空间。";
    else action="查看「机器人通信」和「展开日志」中的时间匹配记录。";
    return reasons.join("，")+"。"+action;
}
namespace {
void require(bool ok,QString why){if(!ok)throw std::runtime_error(why.toStdString());}
constexpr size_t maxPoints=3000000;
constexpr double bin=3.0;
struct Plane {
    Point n; double d=0;
    double distance(Point p)const{return std::abs(n.dot(p)+d);}
};
Plane refine(const Points &pool,Plane plane){
    Point sum{};cv::Matx33d scatter=cv::Matx33d::zeros();int k=0;
    for(auto p:pool)if(plane.distance(p)<.85){
        const auto u=p-sum/(k?k:1);
        sum+=p;++k;
        scatter+=u*(p-sum/k).t();
    }
    if(k<30)return plane;
    cv::Matx33d vectors;Point values;
    cv::eigen(scatter,values,vectors);
    Point n(vectors(2,0),vectors(2,1),vectors(2,2));
    return {n,-n.dot(sum/k)};
}
// Only consider walls roughly parallel to base Z. A floor may dominate the scan.
std::vector<Plane> walls(const Points &cloud){
    std::mt19937 rng(2212);
    Points pool;
    const size_t n=std::min<size_t>(24000,cloud.size());
    for(size_t i=0;i<n;++i)pool.push_back(cloud[i*cloud.size()/n]);
    std::vector<Plane> found;
    for(int pass=0;pass<5&&pool.size()>=120;++pass){
        Plane best{};int votes=0;
        for(int i=0;i<650;++i){
            const Point a=pool[rng()%pool.size()],b=pool[rng()%pool.size()],c=pool[rng()%pool.size()];
            Point normal=(b-a).cross(c-a);
            if(cv::norm(normal)<10)continue;
            normal/=cv::norm(normal);
            if(std::abs(normal[2])>.36)continue;
            Plane candidate{normal,-normal.dot(a)};
            int hits=0;
            for(auto p:pool)hits+=candidate.distance(p)<.8;
            if(hits>votes){votes=hits;best=candidate;}
        }
        if(votes<90)break;
        for(int i=0;i<3;++i)best=refine(pool,best);
        if(std::abs(best.n[2])<=.36)found.push_back(best);
        pool.erase(std::remove_if(pool.begin(),pool.end(),[&](auto p){return best.distance(p)<1.1;}),pool.end());
    }
    return found;
}
struct Strip {
    int n=0;
    unsigned mask=0;
    double sx=0,sy=0,sxx=0,sxy=0,syy=0;
    double nearHeight=1e9;
    double minS=1e9,maxS=-1e9;
    void add(double x,double y,double s){
        if(std::abs(x)<3.5)nearHeight=std::min(nearHeight,std::abs(s-bin*(std::floor(s/bin)+.5)));
        if(std::abs(x)<4||std::abs(x)>32)return;
        minS=std::min(minS,s);maxS=std::max(maxS,s);
        mask|=1u<<int(std::abs(x)/2);
        ++n;sx+=x;sy+=y;sxx+=x*x;sxy+=x*y;syy+=y*y;
    }
    bool fit(double &m,double &c)const{
        int coverage=0;
        for(unsigned x=mask;x;x&=x-1)++coverage;
        double var=n*sxx-sx*sx;
        if(n<10||coverage<5||var<6.*n*n||maxS-minS<.65)return false;
        m=(n*sxy-sx*sy)/var;c=(sy-m*sx)/n;
        // At the foot of a wall the floor can fill the whole inlier band.
        // Discard broad mixed sections instead of extending through them.
        const double residual=(syy-m*sxy-c*sy)/n;
        return std::abs(m)<.18&&std::abs(c)<2&&residual<.35*.35;
    }
};
struct Slice {Strip sides[2];};
struct Coverage {
    bool angleOk=false,axisOk=false;
    int bins=0,fit=0,missingCorner=0,single=0,longest=0;
};
struct Candidate {
    Plane a,b;Point axis,origin;double angle=0;
    Coverage coverage;
    std::vector<Section> rows;
    int valid=0,segments=0,firstBin=0;
};
Candidate sections(const Points &points,Plane a,Plane b){
    Candidate out{};
    const double cosine=a.n.dot(b.n);
    if(std::abs(cosine)>.423)return out; // 65..115 degrees
    out.coverage.angleOk=true;
    Point axis=a.n.cross(b.n);axis/=cv::norm(axis);
    if(axis[2]<0)axis=-axis;
    if(axis[2]<.94)return out;
    out.coverage.axisOk=true;
    const Point u=a.n,v=axis.cross(u);
    const double bu=b.n.dot(u),bv=b.n.dot(v);
    const Point origin=-a.d*u+((a.d*bu-b.d)/bv)*v;
    const Point sideB=axis.cross(b.n);
    std::map<int,Slice> bins;
    for(auto p:points){
        Point q=p-origin;
        const double s=q.dot(axis);
        if(cv::norm(q-s*axis)>33)continue;
        double da=q.dot(a.n),db=q.dot(b.n);
        if(std::min(std::abs(da),std::abs(db))>1.2)continue;
        auto &slice=bins[int(std::floor(s/bin))];
        if(std::abs(da)<=std::abs(db))slice.sides[0].add(q.dot(v),da,s);
        else slice.sides[1].add(q.dot(sideB),db,s);
    }
    if(bins.empty()||bins.rbegin()->first-bins.begin()->first>5000)return out;
    out.firstBin=bins.begin()->first;
    for(int i=bins.begin()->first;i<=bins.rbegin()->first;++i){
        const auto &slice=bins[i];
        const auto &x=slice.sides[0],&y=slice.sides[1];
        Section row{origin+((i+.5)*bin)*axis,x.n,y.n};
        double ma,ca,mb,cb;
        if(!x.fit(ma,ca)||!y.fit(mb,cb))row.issue="两侧板面覆盖不足";
        else if(x.nearHeight>1.0||y.nearHeight>1.0){
            ++out.coverage.fit;++out.coverage.missingCorner;
            row.issue="角部缺测，复核孔洞或遮挡";
        }
        else{
            ++out.coverage.fit;
            // Fit two local lines in the cross-section normal to the seam.
            const Point normalB=b.n-mb*sideB;
            double du=normalB.dot(u),dv=normalB.dot(v);
            double t=(cb-du*ca)/(dv+du*ma);
            Point delta=(ma*t+ca)*u+t*v;
            if(!std::isfinite(t)||cv::norm(delta)>2)row.issue="交点偏离主体";
            else{
                const double lo=std::max(x.minS,y.minS),hi=std::min(x.maxS,y.maxS);
                if(lo>hi)row.issue="两侧板面高度未重叠";
                else{
                    const double center=(i+.5)*bin;
                    row.point+=delta+(std::clamp(center,lo,hi)-center)*axis;
                }
            }
        }
        out.rows.push_back(row);
    }
    out.coverage.bins=int(out.rows.size());
    for(size_t i=0;i<out.rows.size();){
        if(!out.rows[i].issue.isEmpty()){++i;continue;}
        size_t end=i+1;
        while(end<out.rows.size()&&out.rows[end].issue.isEmpty())++end;
        out.coverage.single+=int(end-i);
        out.coverage.longest=std::max(out.coverage.longest,int(end-i));
        if(end-i>=4){
            ++out.segments;
            for(;i<end;++i){out.rows[i].segment=out.segments;++out.valid;}
        }else for(;i<end;++i)out.rows[i].issue="连续支持不足";
    }
    out.origin=origin;out.a=a;out.b=b;out.axis=axis;
    out.angle=std::acos(std::abs(cosine))*180/CV_PI;
    return out;
}

// Find a transverse base plate near the lowest supported corner.
std::optional<Plane> floorPlane(const Result &r,const Candidate &c){
    Points sample;
    const auto step=std::max<size_t>(1,r.points.size()/50000);
    const auto low=std::find_if(r.rows.begin(),r.rows.end(),[](const auto &s){return s.segment;});
    for(size_t i=0;i<r.points.size();i+=step){
        auto p=r.points[i];
        if(c.a.distance(p)<1.5||c.b.distance(p)<1.5||cv::norm(p-low->point)>45)continue;
        auto h=(p-low->point).dot(c.axis);
        if(h>=-24&&h<1.5)sample.push_back(p);
    }
    if(sample.size()<24)return {};
    std::mt19937 rng(1224);
    Plane best{};int votes=0;
    for(int i=0;i<250;++i){
        auto a=sample[rng()%sample.size()],b=sample[rng()%sample.size()],d=sample[rng()%sample.size()];
        Point n=(b-a).cross(d-a);
        if(cv::norm(n)<8)continue;
        n/=cv::norm(n);
        if(std::abs(n.dot(c.axis))<.94)continue;
        Plane plane{n,-n.dot(a)};
        int hits=0;
        for(auto p:sample)hits+=plane.distance(p)<.45;
        if(hits>votes){best=plane;votes=hits;}
    }
    if(votes<24||votes<sample.size()*.25)return {};
    best=refine(sample,best);
    if(best.n.dot(c.axis)<0){best.n=-best.n;best.d=-best.d;}
    if(best.n.dot(c.axis)<.94)return {};
    return best;
}
double median(std::vector<double> v){
    auto mid=v.begin()+v.size()/2;
    std::nth_element(v.begin(),mid,v.end());return *mid;
}
struct Rim {Points points;double height=0,width=0;};
Rim boundary(const Result &r,Plane wall,Plane other,Point foot,Point axis,Plane floor){
    // Project the lower envelope of each plate onto its local face.
    Point u=axis.cross(wall.n);
    double vote=0;
    for(auto p:r.points)if(wall.distance(p)<.75&&other.distance(p)>2&&cv::norm(p-foot)<35)
        vote+=((p-foot).dot(u)>0?1:-1);
    if(vote<0)u=-u;
    std::array<std::vector<double>,44> bins;
    const double scale=floor.n.dot(axis);
    for(auto p:r.points){
        double x=(p-foot).dot(u),h=(p.dot(floor.n)+floor.d)/scale;
        if(x<.65||x>=22||h<.55||h>20||wall.distance(p)>.7||wall.distance(p)>=other.distance(p))continue;
        bins[int(x*2)].push_back(h);
    }
    std::vector<double> inside,outside;
    Rim rim;
    double prev=0,last=0;
    int rising=0,steps=0;
    for(int i=1;i<int(bins.size());++i){
        auto &v=bins[i];
        if(v.size()<4)continue;
        std::sort(v.begin(),v.end());
        double x=(i+.5)*.5,y=v[std::min<size_t>(2,v.size()/10)];
        if(v.back()-y<2)continue;
        if(x<3)inside.push_back(y);
        if(x>=13)outside.push_back(y);
        if(x<14){
            if(x-prev>2.6)return {};
            if(prev&&y>last+.85)++rising;
            if(prev&&y<last-.18)++steps;
            prev=x;last=y;
            if(y>1.45)rim.width=x;
            rim.points.push_back(foot+x*u+(y-x*floor.n.dot(u)/scale)*axis);
        }
    }
    if(inside.size()<2||outside.size()<3||rim.points.size()<8||rising>1||steps<2)return {};
    rim.height=median(inside);
    // Broad trial ranges around a 5 x 10 mm scallop, not hard-coded endpoints.
    if(rim.height<2.4||rim.height>8.5||median(outside)>1.45||rim.width<4||rim.width>13)return {};
    return rim;
}
void reviewFoot(Result &r,const Candidate &c){
    auto floor=floorPlane(r,c);
    if(!floor){r.review="底板覆盖不足，未判定孔口。下层需拍到孔边和底板。";return;}
    r.floorFound=true;
    auto foot=c.origin-c.axis*((c.origin.dot(floor->n)+floor->d)/c.axis.dot(floor->n));
    auto a=boundary(r,c.a,c.b,foot,c.axis,*floor);
    auto b=boundary(r,c.b,c.a,foot,c.axis,*floor);
    if(a.points.empty()==b.points.empty()){
        r.review="已找到底板，未见唯一的底部曲线缺口。请检查孔边和遮挡。";return;
    }
    auto &rim=a.points.empty()?b:a;
    const auto &other=a.points.empty()?c.a:c.b;
    int support=0;
    for(auto p:r.points){
        auto q=p-foot;
        auto h=q.dot(c.axis);
        if(other.distance(p)<.6&&h>.8&&h<rim.height-.4&&cv::norm(q-h*c.axis)<10)++support;
    }
    if(support<8){r.review="另一侧板面下部缺测，暂不判断孔口。";return;}
    r.height=rim.height;r.width=rim.width;r.edge=std::move(rim.points);
    r.notch=foot+c.axis*r.height;
    r.review=QString("底部过焊孔候选 · 高约 %1 mm，边缘跨度约 %2 mm。").arg(r.height,0,'f',1).arg(r.width,0,'f',1);
    for(auto &s:r.rows)if(s.segment&&(s.point-*r.notch).dot(c.axis)<0){
        s.segment=0;--r.count;s.issue="低于孔口候选";
    }
    int previous=0;r.segments=0;
    for(auto &s:r.rows)if(s.segment){
        if(previous!=s.segment){++r.segments;previous=s.segment;}
        s.segment=r.segments;
    }
}

// Work in the same axial bins for every pass. A run can only continue across
// a change of pass when both passes independently see two consecutive corners.
void reviewLayers(Result &r,const Candidate &c,const std::vector<size_t> &ends){
    if(ends.size()<2)return;
    std::vector<int> reach(r.rows.size(),-1),seen(r.rows.size());
    std::vector<Points> measured(r.rows.size());
    double worst=0;
    int useful=0;
    size_t begin=0;
    for(size_t end:ends){
        auto pass=sections(Points(r.points.begin()+begin,r.points.begin()+end),c.a,c.b);
        begin=end;
        bool used=false;
        int first=-1;
        for(int i=0;i<int(pass.rows.size());++i){
            const int k=pass.firstBin+i-c.firstBin;
            const auto &row=pass.rows[i];
            if(k<0||k>=int(r.rows.size())||!row.segment){first=-1;continue;}
            // A mismatch can invalidate the merged bin itself. Check independent
            // observations before discarding that bin from the continuous run.
            for(const auto &p:measured[k])worst=std::max(worst,cv::norm((row.point-p).cross(c.axis)));
            measured[k].push_back(row.point);
            if(!r.rows[k].segment){first=-1;continue;}
            used=true;
            ++seen[k];
            if(first<0)first=k;
            reach[first]=std::max(reach[first],k);
        }
        useful+=used;
    }
    int through=-1,common=0,run=0,firstGap=-1;
    for(int k=0;k<int(r.rows.size());++k){
        if(!r.rows[k].segment){through=-1;run=0;continue;}
        run=seen[k]>=2?run+1:0;
        common=std::max(common,run);
        // Each consecutive triple must be supported by at least one pass.
        through=std::max(through,reach[k]);
        int need=k;
        while(need<k+2&&need+1<int(r.rows.size())&&r.rows[need+1].segment==r.rows[k].segment)++need;
        if(through<need&&firstGap<0)firstGap=k;
    }
    r.layerReview=QString("分层复核 · %1/%2 层支持交线，最长连续重叠 %3 格。")
        .arg(useful).arg(ends.size()).arg(common);
    if(common||worst>.65)r.layerReview+=QString("各层同格最大横向差 %1 mm。").arg(worst,0,'f',2);
    if(worst>.65)r.layerReview+="重叠位置不符，请检查工件和坐标系。";
    else if(firstGap>=0)r.layerReview+=QString("Z 约 %1 mm 附近缺少独立支持，换层至少重叠 2 个连续有效格。")
        .arg(r.rows[firstGap].point[2],0,'f',1);
    else if(useful<int(ends.size()))r.layerReview+="部分层未独立成段，请复核。";
    else if(r.segments>1)r.layerReview+="缺测处分段，不跨空隙连接。";
    else r.layerReview+="重叠检查通过，仍需核对同一工件。";
    r.joinBlocked=firstGap>=0||worst>.65||useful<int(ends.size());
    if(r.joinBlocked)r.layerReview+="已暂停合并轨迹预览。";
}

// Compare the upper envelopes within a single acquisition. A flat cutoff on
// both faces gives no evidence of which plate ends first.
std::optional<double> observedTop(const Points &points,size_t begin,size_t end,
                                  const Candidate &c,const Point &last){
    struct Band {double hi=-1e9,second=-1e9,low=1e9;unsigned coverage=0;};
    std::array<std::array<Band,8>,2> bands{};
    for(size_t i=begin;i<end;++i){
        const Point &p=points[i];
        const double da=c.a.distance(p),db=c.b.distance(p);
        if(std::min(da,db)>.6)continue;
        const Point q=p-last;
        const double x=cv::norm(q.cross(c.axis)),h=q.dot(c.axis);
        if(x<2||x>=18||h< -12)continue;
        auto &v=bands[da<=db?0:1][int((x-2)/2)];
        v.low=std::min(v.low,h);
        if(h>=0&&h<12)v.coverage|=1u<<int(h/2);
        if(h>v.hi){v.second=v.hi;v.hi=h;}
        else v.second=std::max(v.second,h);
    }
    for(int side:{0,1}){
        std::vector<double> heights;
        for(auto v:bands[side])if(v.low< -3&&v.hi-v.second<.6)heights.push_back(v.hi);
        if(heights.size()<6)continue;
        const double top=median(heights);
        if(top<0||top>4.5)continue;
        // Do not use a disconnected patch above an occlusion as a taller plate.
        const unsigned required=(1u<<int((top+6)/2))-1;
        int supported=0;
        for(int j=0;j<8;++j){
            auto a=bands[side][j],b=bands[1-side][j];
            if(a.second>top+.65){supported=0;break;}
            const bool valid=a.low< -3&&std::abs(a.hi-top)<=.6&&a.hi-a.second<.6
                &&b.low< -3&&b.second>=top+6&&(b.coverage&required)==required;
            if(j<2&&!valid){supported=0;break;}
            supported+=valid;
        }
        if(supported>=6)return top;
    }
    return {};
}
void reviewLimits(Result &r,const Candidate &c,const std::vector<size_t> &ends){
    if(r.joinBlocked||!r.count)return;
    auto first=std::find_if(r.rows.begin(),r.rows.end(),[](const auto &s){return s.segment;});
    auto last=std::find_if(r.rows.rbegin(),r.rows.rend(),[](const auto &s){return s.segment;});
    if(r.notch&&cv::norm(*r.notch-first->point)<=4.5){
        r.raisedStart=r.notch;
        r.limitReview=QString("向上焊 · 孔顶起点候选 Z %1 mm。").arg((*r.notch)[2],0,'f',2);
    }else if(r.notch)r.limitReview="孔边与首段不相邻，不连接。";
    std::vector<double> tops;
    size_t begin=0;
    for(auto end:ends){
        auto h=observedTop(r.points,begin,end,c,last->point);
        if(h)tops.push_back(*h);
        begin=end;
    }
    if(!tops.empty()){
        auto limits=std::minmax_element(tops.begin(),tops.end());
        if(*limits.second-*limits.first<=.65)r.lowerTop=last->point+c.axis*median(tops);
    }
    if(r.lowerTop)r.limitReview+=QString("较低板顶候选 Z %1 mm，须排除视场裁切和遮挡。").arg((*r.lowerTop)[2],0,'f',2);
    else r.limitReview+="未确认较低板顶，需拍到短板上沿和另一板延伸段。";
}
}
std::vector<Points> tracks(const Result &r,bool descending){
    if(r.joinBlocked)return {};
    std::vector<Points> out(r.segments);
    for(auto &s:r.rows)if(s.segment)out.at(s.segment-1).push_back(s.point);
    if(!out.empty()&&r.notch){
        auto &p=out.front();
        double d=cv::norm(p.front()-*r.notch);
        if(d<.4)p.front()=*r.notch;
        else if(d<=4.5)p.insert(p.begin(),*r.notch);
    }
    out.erase(std::remove_if(out.begin(),out.end(),[](const auto &p){return p.size()<2;}),out.end());
    if(descending){
        for(auto &p:out)std::reverse(p.begin(),p.end());
        std::reverse(out.begin(),out.end());
    }
    return out;
}
static void extractPasses(Result &r,const std::vector<size_t> &ends){
    r.joinBlocked=false;r.layerReview.clear();r.limitReview.clear();
    r.raisedStart.reset();r.lowerTop.reset();
    r.sectionReview.clear();r.orderReview.clear();
    r.notch.reset();r.edge.clear();r.height=r.width=0;r.floorFound=false;r.review.clear();
    r.rows.clear();r.face.clear();r.count=r.segments=0;r.angle=r.tilt=0;r.error.clear();
    require(r.points.size()>=300&&r.points.size()<=maxPoints,"点数不足或超过 300 万，请检查扫描范围。");
    for(auto p:r.points)for(auto x:p.val)require(std::isfinite(x)&&std::abs(x)<1e6,"点云坐标无效，请核对毫米单位。");
    auto planes=walls(r.points);
    Candidate best{};int second=0;
    Coverage fallback;
    int angles=0,axes=0;
    for(size_t i=0;i<planes.size();++i)for(size_t j=0;j<i;++j){
        auto c=sections(r.points,planes[i],planes[j]);
        const auto &d=c.coverage;
        angles+=d.angleOk;axes+=d.axisOk;
        // Keep only counts for a failed pair. Never promote isolated bins to a segment.
        if(d.single>fallback.single||(d.single==fallback.single && d.fit>fallback.fit)
           ||(!fallback.bins&&d.bins))fallback=d;
        if(c.valid>best.valid){second=best.valid;best=std::move(c);}
        else second=std::max(second,c.valid);
    }
    const auto &d=best.valid?best.coverage:fallback;
    if(planes.size()<2)r.sectionReview="候选竖板面不足两个。";
    else if(!angles)r.sectionReview=QString("%1 个候选板面，无一对符合夹角要求。").arg(planes.size());
    else if(!axes)r.sectionReview="有板面符合夹角要求，但交线偏离竖直方向。";
    else if(!d.bins)r.sectionReview="交线附近无可用截面范围。";
    else{
        r.sectionReview=QString("初筛候选共 %1 格，两侧拟合通过 %2 格，其中角部缺测 %3 格。单格通过 %4，最长连续 %5，成段合计 %6。")
            .arg(d.bins).arg(d.fit).arg(d.missingCorner).arg(d.single).arg(d.longest).arg(best.valid);
        if(best.valid<6)r.sectionReview+="连续至少 4 格成段，各段合计至少 6 格。";
        else if(second>=best.valid*.8)r.sectionReview+=QString("另一候选也有 %1 格成段。").arg(second);
    }
    require(best.valid>=6,"未找到足够连续的竖向内角。检查 Z 方向、扫描高度、两侧板面和角部光条。");
    require(second<best.valid*.8,"存在多条接近的立缝，请只保留目标内角附近的点云再分析。");
    r.rows=std::move(best.rows);r.count=best.valid;r.segments=best.segments;
    r.angle=best.angle;r.tilt=std::acos(std::min(1.,best.axis[2]))*180/CV_PI;
    reviewFoot(r,best);
    reviewLayers(r,best,ends);
    reviewLimits(r,best,ends);
    r.face.reserve(r.points.size());
    for(auto p:r.points){
        double a=best.a.distance(p),b=best.b.distance(p);
        r.face.push_back(std::min(a,b)>1.2?0:a<=b?1:2);
    }
}
void extract(Result &r){extractPasses(r,{r.points.size()});}
Points example(){
    Points p;
    std::mt19937 rng(1222);std::normal_distribution<double> noise(0,.065);
    for(int h=0;h<150;++h)for(int i=0;i<110;++i){
        double x=.4+i*.35;
        p.emplace_back(x,noise(rng),h+noise(rng));
        if(h<54||h>74||x>13)p.emplace_back(noise(rng),x,h+noise(rng));
        p.emplace_back(x,h*.26,noise(rng));
    }
    return p;
}

// Each horizontal step contributes a vertical profile. The three fields overlap.
Points sweep(double low,double high,bool hole){
    Points p;
    std::mt19937 rng(1200+int(low));
    std::normal_distribution<double> noise(0,.04);
    for(int i=1;i<=112;++i){
        double x=.25*i;
        double rim=hole&&x<10?5*std::sqrt(1-x*x/100):0;
        for(double z=low;z<=high;z+=.2){
            if(z>=rim)p.emplace_back(x+noise(rng),noise(rng),z+noise(rng));
            p.emplace_back(noise(rng),x+noise(rng),z+noise(rng));
        }
        if(low==0)for(int j=1;j<75;++j)p.emplace_back(x,j*.3,noise(rng));
    }
    return p;
}
// One independently calibrated laser only. Reject competing bright peaks per scan line.
std::vector<cv::Point2d> stripe(const cv::Mat &gray,int threshold,int direction,QRect box){
    require(gray.type()==CV_8UC1&&!gray.empty(),"需要灰度图像。");
    const QRect full(0,0,gray.cols,gray.rows);
    if(box==QRect())box=full;
    require(box.isValid()&&full.contains(box),"跟踪激光选区超出原图，请重新框选。");
    const auto crop=gray(cv::Rect(box.x(),box.y(),box.width(),box.height()));
    auto scan=[&](bool transpose){
        cv::Mat image;
        if(transpose)cv::transpose(crop,image);
        else image=crop;
        // Changing the box must not change the allowed physical stripe width.
        const int maxWidth=std::clamp((transpose?gray.rows:gray.cols)/20,12,112);
        std::vector<cv::Point2d> pixels;
        for(int y=0;y<image.rows;++y){
            auto *p=image.ptr<uchar>(y);
            // Keep the bright core of wide stripes. A fixed narrow width rejects
            // most of the 2448 px bench images, while glare can join two peaks.
            int peak=*std::max_element(p,p+image.cols);
            if(peak<threshold)continue;
            int cut=std::max(threshold,peak*3/5);
            double first=0,second=0,center=0;
            for(int x=0;x<image.cols;){
                if(p[x]<cut){++x;continue;}
                int begin=x;double sum=0,sx=0;
                while(x<image.cols&&p[x]>=cut){double w=p[x]-cut+1;sum+=w;sx+=x*w;++x;}
                if(begin==0||x==image.cols||x-begin>maxWidth||sum<20)continue;
                if(sum>first){second=first;first=sum;center=sx/sum;}
                else second=std::max(second,sum);
            }
            // Return sensor coordinates before undistortion and triangulation.
            if(first>0&&second<first*.48)
                pixels.emplace_back(center+(transpose?box.y():box.x()),y+(transpose?box.x():box.y()));
        }
        std::vector<cv::Point2d> valid;
        for(size_t i=1;i+1<pixels.size();++i){
            auto p=pixels[i];
            if(cv::norm(p-pixels[i-1])>5||cv::norm(p-pixels[i+1])>5)continue;
            valid.push_back(transpose?cv::Point2d(p.y,p.x):p);
        }
        return valid;
    };
    if(direction==JointScan){
        // Keep the row estimate where both axes describe the same stripe.
        // Only search the original, y-sorted row samples for duplicates.
        auto rows=scan(false);
        auto merged=rows;
        for(auto p:scan(true)){
            auto first=std::lower_bound(rows.begin(),rows.end(),p.y-2,
                [](auto r,double y){return r.y<y;});
            bool duplicate=false;
            for(;first!=rows.end()&&first->y<=p.y+2;++first)
                if(cv::norm(*first-p)<2){duplicate=true;break;}
            if(!duplicate)merged.push_back(p);
        }
        return merged;
    }
    if(direction)return scan(direction==2);
    auto a=scan(false),b=scan(true);
    return a.size()>=b.size()?a:b;
}
Points project(const std::vector<cv::Point2d> &pixels,const CameraCalibration &cam,const eye::Pose &pose){
    require(cam.eye&&cam.plane,"缺少手眼或跟踪光平面标定。");
    if(pixels.empty())return {};
    eye::check(pose);
    std::vector<cv::Point2d> rays;
    cv::undistortPoints(pixels,rays,cam.intrinsic,cam.distortion);
    const auto transform=pose*cam.eye->toolFromCamera;
    auto pl=*cam.plane;
    Points out;
    for(auto ray:rays){
        Point v(ray.x,ray.y,1);
        double denom=v.dot(Point(pl[0],pl[1],pl[2]));
        if(std::abs(denom)<1e-8)continue;
        double z=-pl[3]/denom;
        if(z<50||z>2000||!std::isfinite(z))continue;
        auto h=transform*cv::Vec4d(v[0]*z,v[1]*z,z,1);
        out.emplace_back(h[0],h[1],h[2]);
    }
    return out;
}


namespace {
void readSession(Result &r,QString dir,int threshold,int direction,QJsonObject &identity,
                 const std::optional<TrackingRegion> &manual,bool allowRecordedJoint=false){
    QDir d(dir);
    auto obj=readCameraCalibrationFile(d.filePath("experiment.json"));
    const bool user=obj.contains("user_output");
    require(user!=obj.contains("base_output"),"采集目录必须且只能包含一种坐标系。");
    auto setup=obj[user?"user_output":"base_output"].toObject();
    const int number=setup["user_index"].toInt(-1);
    require(!user||(number>=0&&number<=128),"用户系号无效。");
    QString frame=user?QString("user_%1").arg(number):"base";
    QJsonObject key{{"frame",frame},{"calibration",setup["calibration"]}};
    require(identity.isEmpty()||identity==key,"各层的坐标系、工具或标定不一致，请分开分析。");
    identity=key;r.frame=frame;
    const bool boxed=obj["mode"]=="vertical_tracking_roi";
    require(direction!=JointScan||manual.has_value()||(allowRecordedJoint&&boxed),
            allowRecordedJoint?"行列联合需要采集时记录的单光条选区，请切换提取方向或导入已按框复算的 XYZ。":
            "行列联合只供离线复核，请先框选同一条跟踪激光，再点「按框复算」。");
    require((boxed||obj["mode"]=="vertical_tracking_laser")&&setup["frame_clock"]=="timestamp_latch",
            "请选择新版「立焊点云」采集目录。普通原图缺少逐帧同步位姿。");
    auto cal=parseCameraCalibration(setup["calibration"].toObject());
    require(cal.eye&&cal.plane&&cal.serial==obj["camera_serial"].toString(),"采集标定信息不完整或相机不符。");
    QRect box;
    if(manual||boxed){
        const QSize size(cal.width,cal.height);
        if(manual){
            require(manual->image==size && (manual->camera.isEmpty()||manual->camera==cal.serial),
                    "选区来源相机或分辨率与采集目录不一致。");
            box=manual->box;
        }else{
            require(obj["roi_image_width"].toInt()==size.width()&&obj["roi_image_height"].toInt()==size.height(),
                    "采集选区与标定分辨率不一致，请核对原图。");
            const int x=obj["roi_first_column"].toInt(-1),y=obj["roi_first_row"].toInt(-1);
            const int endX=obj["roi_end_column"].toInt(-1),endY=obj["roi_end_row"].toInt(-1);
            require(x>=0&&y>=0&&endX>x&&endY>y&&endX<=cal.width&&endY<=cal.height,
                    "跟踪激光选区记录无效，已停止分析。");
            box=QRect(x,y,endX-x,endY-y);
        }
        require(box.isValid() && QRect(QPoint(),size).contains(box),"跟踪激光选区无效，请重新框选。");
    }
    r.regionNotes<<QString("第 %1 层 · ").arg(r.passes+1)+(box.isEmpty()?QString("全图，请核对是否只有跟踪光条"):
        QString("%1跟踪选区 (%2, %3)  %4 × %5 px").arg(manual?"手动":"采集时").arg(box.x()).arg(box.y())
            .arg(box.width()).arg(box.height()));
    r.tool=cal.eye->tool;
    int before=r.used;
    PoseStats layer;
    QFile frames(d.filePath("frames.csv")),poses(d.filePath("profile_poses.jsonl"));
    require(frames.open(QIODevice::ReadOnly)&&poses.open(QIODevice::ReadOnly),"缺少原图索引或逐帧位姿。");
    frames.readLine();
    int index=0;
    while(!frames.atEnd()){
        auto f=frames.readLine().trimmed().split(',');
        auto pose=QJsonDocument::fromJson(poses.readLine()).object();
        ++index;
        QString name=QString("frame_%1.bmp").arg(index,6,10,QChar('0'));
        require(f.size()>=5&&f[0].toInt()==index&&f[1]==name.toUtf8()&&pose["index"].toInt()==index
            &&pose["frame_id"].toString()==QString::fromLatin1(f[2])&&pose["ticks"].toString()==QString::fromLatin1(f[3]),
            "原图与位姿编号或时间戳不符，已停止。请保留整组原始文件。");
        auto code=pose["status"].toString();
        layer.add(code);r.poses.add(code);
        if(code!="ok"){++r.skipped;continue;}
        require(!user||pose["user_index"].toInt(-1)==number,"逐帧用户系号不一致。");
        auto m=eye::matrix(pose[user?"user_from_tool":"base_from_tool"]);
        QFile bmp(d.filePath(name));
        if(!bmp.open(QIODevice::ReadOnly)){++r.skipped;++r.missingImages;continue;}
        auto bytes=bmp.readAll();
        cv::Mat gray=cv::imdecode(cv::Mat(1,int(bytes.size()),CV_8U,bytes.data()),cv::IMREAD_GRAYSCALE);
        require(gray.cols==cal.width&&gray.rows==cal.height,"原图与标定分辨率不一致。");
        auto xyz=project(stripe(gray,threshold,direction,box),cal,m);
        if(xyz.size()<30){++r.skipped;++r.shortProfiles;continue;}
        require(r.points.size()+xyz.size()<=maxPoints,"点数超出 300 万，请缩短采集。");
        r.points.insert(r.points.end(),xyz.begin(),xyz.end());++r.used;
    }
    require(poses.atEnd(),"位姿与原图记录长度不匹配。");
    const auto label=QString("第 %1 层 · ").arg(r.passes+1)+layer.summary()+"。";
    require(layer.total>0,"采集目录没有帧记录。");
    require(layer.matched>=4,label+"可用位姿不足 4 帧。"+layer.advice());
    require(r.used-before>=4,label+QString("仅 %1 帧形成有效轮廓，请检查原图、激光方向与阈值。").arg(r.used-before));
}
void readText(Result &r,QString path){
    QFile file(path);require(file.open(QIODevice::ReadOnly),"点云文件无法打开。");
    while(!file.atEnd()){
        auto line=file.readLine().trimmed();
        if(line.isEmpty()||line.startsWith('#'))continue;
        auto v=line.replace(',',' ').simplified().split(' ');
        require(v.size()>=3,"每行至少需要 X Y Z 三个数。");
        Point p;
        for(int i=0;i<3;++i){
            bool ok=false;p[i]=v[i].toDouble(&ok);
            require(ok&&std::isfinite(p[i])&&std::abs(p[i])<1e6,"请导入无表头的毫米 XYZ 点云，每行前三列为坐标。");
        }
        require(r.points.size()<maxPoints,"请裁剪至目标内角附近，最多 300 万点。");
        r.points.push_back(p);
    }
}
}
Result measurementCloud(const QString &path,int threshold,int direction,QJsonObject &identity){
    Result r;
    QFileInfo f(path);
    require(f.exists()&&!path.isEmpty(),"请选择有效的精扫目录或毫米 XYZ 文件。");
    if(f.isDir()){
        require(threshold>0&&threshold<255&&direction>=0&&direction<=JointScan,"无效光条参数。");
        readSession(r,path,threshold,direction,identity,{},true);
        r.source=(r.frame=="base"?QString("基座系"):"用户系 "+r.frame.mid(5))+" · "+r.poses.summary();
    }else{
        readText(r,path);
        require(!r.points.empty(),"点云为空。");
        r.frame="file";r.source="外部 XYZ · 坐标系由导入者核对";
        identity=QJsonObject{{"frame",r.frame}};
    }
    return r;
}
// Compare the same validated XYZ offline. No reordered points or sections leave this function.
static QString compareOrders(const Result &original){
    Result test;
    test.points=original.points;
    QStringList counts;
    bool changed=false;
    for(int axis=0;axis<3;++axis){
        std::sort(test.points.begin(),test.points.end(),[axis](const Point &a,const Point &b){
            for(int k=0;k<3;++k){
                const int j=(axis+k)%3;
                if(a[j]!=b[j])return a[j]<b[j];
            }
            return false;
        });
        try{extract(test);}
        catch(const std::runtime_error &){
            if(test.sectionReview.isEmpty()||!test.rows.empty())throw;
        }
        counts<<QString::number(test.count);
        changed|=test.count!=original.count;
    }
    return QString("有效截面数 · 原序 %1，按 X/Y/Z 排序 %2。").arg(original.count).arg(counts.join("/"))
        +(changed?"截面数随点序变化，仅保留原序结果。":"本次计数相同，未验证坐标精度。");
}
Result process(QString file,int threshold,int direction){
    return combine(file.isEmpty()?QStringList{}:QStringList{file},threshold,direction);
}
Result combine(QStringList paths,int threshold,int direction,std::optional<TrackingRegion> manual){
    Result r;
    std::vector<size_t> ends;
    try{
        if(paths.isEmpty()){
            r.source="合成示例 · 竖线横扫 · 三层重叠";r.frame="demo";r.passes=3;
            for(double low:{0.,32.,64.}){
                auto layer=sweep(low,low+42);
                r.points.insert(r.points.end(),layer.begin(),layer.end());
                ends.push_back(r.points.size());
            }
        }else{
            QSet<QString> seen;
            QJsonObject identity;
            bool sessions=QFileInfo(paths.first()).isDir();
            for(auto path:paths){
                QFileInfo f(path);
                auto key=f.canonicalFilePath().toCaseFolded();
                require(!key.isEmpty()&&!seen.contains(key),"文件或目录不存在，或已追加过该层。");
                seen.insert(key);
                require(sessions==f.isDir(),"请分别处理采集目录和外部 XYZ 文件。");
                if(sessions)readSession(r,path,threshold,direction,identity,manual);
                else{
                    auto n=r.points.size();readText(r,path);
                    require(r.points.size()>n,"有一层为空，请检查输入文件。");r.frame="file";
                }
                ++r.passes;
                ends.push_back(r.points.size());
            }
            r.source=QString("%1 组 · ").arg(r.passes)+(sessions?
                (r.frame=="base"?QString("基座系"):"用户系 "+r.frame.mid(5)):"外部 XYZ · 同系待核");
        }
        try{extractPasses(r,ends);}catch(const std::exception &e){r.error=QString::fromUtf8(e.what());}
        if(direction==JointScan&&manual&&r.poses.total&&!r.sectionReview.isEmpty()){
            try{r.orderReview=compareOrders(r);}
            catch(const std::exception &){r.orderReview="点序复核未完成，仅保留原序结果。";}
        }
    }catch(const std::exception &e){r.points.clear();r.error=QString::fromUtf8(e.what());}
    return r;
}
void save(const Result &r,const QString &root,int threshold,int direction,QString &folder){
    require(!root.trimmed().isEmpty()&&!r.points.empty(),"缺少输出目录或点云。");
    QDir d(QDir(root).filePath("立焊点云/"+QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss_zzz_")
        +QUuid::createUuid().toString(QUuid::Id128).left(6)));
    require(d.mkpath("."),"无法创建结果目录。");
    auto write=[&](QString name,auto fill){
        QSaveFile f(d.filePath(name));require(f.open(QIODevice::WriteOnly),"无法写入 "+name);
        QTextStream s(&f);s.setRealNumberNotation(QTextStream::FixedNotation);s.setRealNumberPrecision(5);
        fill(s);s.flush();require(s.status()==QTextStream::Ok&&f.commit(),"保存失败 "+name);
    };
    write("cloud.xyz",[&](QTextStream &s){for(auto p:r.points)s<<p[0]<<' '<<p[1]<<' '<<p[2]<<'\n';});
    write("sections.csv",[&](QTextStream &s){
        s<<QChar(0xfeff)<<"section,segment,x_mm,y_mm,z_mm,face_a,face_b,review\n";
        int index=0;
        for(auto &v:r.rows){
            s<<++index<<','<<v.segment<<',';
            if(v.segment)s<<v.point[0]<<','<<v.point[1]<<','<<v.point[2];
            else s<<",,";
            s<<','<<v.a<<','<<v.b<<','<<v.issue<<'\n';
        }
    });
    write("vertical_preview.csv",[&](QTextStream &s){
        s<<"preview_only,frame,segment,point,x_mm,y_mm,z_mm\n";
        int id=0;
        for(auto &path:tracks(r,false)){
            ++id;int i=0;
            for(auto p:path)s<<"true,"<<r.frame<<','<<id<<','<<++i<<','<<p[0]<<','<<p[1]<<','<<p[2]<<'\n';
        }
    });
    if(r.notch)write("bottom_edge.csv",[&](QTextStream &s){
        s<<"kind,x_mm,y_mm,z_mm\n";
        auto p=*r.notch;s<<"candidate,"<<p[0]<<','<<p[1]<<','<<p[2]<<'\n';
        for(auto v:r.edge)s<<"edge,"<<v[0]<<','<<v[1]<<','<<v[2]<<'\n';
    });
    if(r.raisedStart||r.lowerTop)write("vertical_candidates.csv",[&](QTextStream &s){
        s<<"preview_only,frame,kind,segment,x_mm,y_mm,z_mm\n";
        auto point=[&](QString kind,int segment,const Point &p){
            s<<"true,"<<r.frame<<','<<kind<<','<<segment<<','<<p[0]<<','<<p[1]<<','<<p[2]<<'\n';
        };
        if(r.raisedStart)point("hole_top",1,*r.raisedStart);
        if(r.lowerTop)point("lower_plate_top",r.segments,*r.lowerTop);
    });
    write("复核说明.txt",[&](QTextStream &s){
        if(!r.layerReview.isEmpty())s<<r.layerReview<<'\n';
        if(!r.limitReview.isEmpty())s<<r.limitReview<<'\n';
        if(r.raisedStart||r.lowerTop)
            s<<"vertical_candidates.csv 仅作向上焊复核。hole_top 为孔顶起点候选，lower_plate_top 为较低板顶终点候选。不得跨段或直接用于控制。\n";
        if(!r.sectionReview.isEmpty())s<<r.sectionReview<<'\n';
        if(!r.orderReview.isEmpty())s<<r.orderReview<<'\n';
        for(const auto &note:r.regionNotes)s<<note<<'\n';
        if(r.poses.total)s<<r.poses.summary()<<"  "<<r.poses.advice()<<'\n';
        s<<r.source<<"\n毫米，假定 Z 轴竖直。截面间隔 3 mm。segment=0 表示无有效交点，禁止跨段连接。\n"
         <<"点数 "<<r.points.size()<<"，有效截面 "<<r.count<<"，分段 "<<r.segments
         <<"，有效帧 "<<r.used<<"，跳过帧 "<<r.skipped<<"\n光条阈值 "<<threshold<<"，方向模式 "<<direction
         <<"（0 自动，1 逐行，2 逐列，3 行列联合离线复核，仅采集目录生效）\n"<<r.error
         <<"\n分层数 "<<r.passes<<"，按输入坐标合并。"<<r.review<<"\nvertical_preview.csv 按 Z 从低到高分段，仅供复核。上下界为观测范围，孔边为候选。未确认物理起终点或定位精度。禁止用作运动指令。\n";
    });
    folder=d.absolutePath();
}
}
