#include "corner_end.h"
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>

namespace corner {
namespace {
// All distances below are trial thresholds in mm in the fixed reference frame.
// The camera may turn during the scan. No image-row or camera-Z trend is assumed.
struct Basis {
    P center,along,side,up;
    P local(P p) const {
        p-=center;
        return {p.dot(along),p.dot(side),p.dot(up)};
    }
    P world(P p) const {return center+p[0]*along+p[1]*side+p[2]*up;}
    P onLine(double x) const {return center+x*along;}
};

bool adjacent(const Slice &a,const Slice &b){
    return b.index==a.index+1 && (b.id==a.id+1||(a.id==65535&&b.id==1));
}

// Establish direction BEFORE a bend or a rising rim. Do not let a long
// run on a different seam rotate the reference at the corner.
std::optional<Basis> seed(const Scan &s,int &first,int end,int &ready){
    Points a;
    std::vector<int> indices;
    for(int i=first;i<end;++i){
        const auto &f=s.frames[i];
        if(!f.joint||f.points.empty()){a.clear();indices.clear();continue;}
        if(!a.empty()&&cv::norm(*f.joint-a.back())<.15)continue;
        a.push_back(*f.joint);
        indices.push_back(i);
        while(a.size()>=6&&cv::norm(a.back()-a.front())>=6){
            cv::Vec6d line;
            cv::fitLine(a,line,cv::DIST_HUBER,0,.01,.01);
            P d(line[0],line[1],line[2]),c(line[3],line[4],line[5]);
            if(d.dot(a.back()-a.front())<0)d=-d;
            bool good=std::abs(d[2])<=.26;
            for(size_t k=0;good&&k<a.size();++k)
                good=cv::norm((a[k]-c).cross(d))<.45&&
                    (!k||((a[k]-a[k-1]).dot(d)>-.35&&cv::norm(a[k]-a[k-1])<6));
            if(good){
                P y=P(0,0,1).cross(d);y*=1./cv::norm(y);
                ready=i;first=indices.front();
                return Basis{c,d,y,d.cross(y)};
            }
            a.erase(a.begin());
            indices.erase(indices.begin());
        }
    }
    return {};
}

// A light sheet crossing a straight fillet gives two rays. In local
// coordinates their axial positions are linear in height / lateral distance.
// Split disconnected fragments before fitting so a gap cannot invent a bend.
struct Ray {
    double intercept,lo,hi;
    P start,tip;
};
std::vector<Ray> rays(Points pts,int axis){
    auto offset=[axis](P p){return std::abs(p[axis]);};
    std::sort(pts.begin(),pts.end(),[&](P a,P b){return offset(a)<offset(b);});
    std::vector<Ray> result;
    for(size_t i=0,j;i<pts.size();i=j){
        j=i+1;
        while(j<pts.size()&&offset(pts[j])-offset(pts[j-1])<.95)++j;
        const double n=double(j-i);
        if(n<5||offset(pts[j-1])-offset(pts[i])<1.25)continue;
        double x=0,y=0,xx=0,xy=0;
        for(size_t k=i;k<j;++k){
            double u=offset(pts[k]),v=pts[k][0];
            x+=u;y+=v;xx+=u*u;xy+=u*v;
        }
        double det=n*xx-x*x;
        if(det<1e-6)continue;
        double m=(n*xy-x*y)/det,b=(y-m*x)/n,err=0;
        for(size_t k=i;k<j;++k){
            double e=pts[k][0]-b-m*offset(pts[k]);err+=e*e;
        }
        if(err/n>.09||std::abs(m)>4)continue;
        result.push_back({b,offset(pts[i]),offset(pts[j-1]),pts[i],pts[j-1]});
    }
    return result;
}

struct Profile {
    Points local;
    std::vector<Ray> vertical,floor;
    explicit Profile(const Slice &s,const Basis &basis){
        Points side,left,right;
        for(auto p:s.points){
            P q=basis.local(p);
            if(std::abs(q[1])>22||q[2]<-1||q[2]>22)continue;
            local.push_back(q);
            if(std::abs(q[1])<.32&&q[2]>.38)side.push_back(q);
            if(std::abs(q[2])<.32&&std::abs(q[1])>.38)
                (q[1]<0?left:right).push_back(q);
        }
        vertical=rays(std::move(side),2);
        floor=rays(std::move(left),1);
        auto other=rays(std::move(right),1);
        floor.insert(floor.end(),other.begin(),other.end());
    }
    // A cropped stripe end alone is not a turn. Require a visible branch
    // beyond the tip, departing from the floor or the upright in this slice.
    bool turns(const Ray &r,int axis)const{
        int count=0;
        for(auto p:local){
            double off=axis==1?p[2]:std::abs(p[1]);
            if(off>.48&&off<3&&std::abs(p[0]-r.tip[0])<.55&&
               std::abs(p[axis]-r.tip[axis])<3.5&&++count>=3)return true;
        }
        return false;
    }
};

// Cross-seam turns on successive slices should lie on one transverse
// line. Intersect that line with the seam; no third plane is fitted.
struct Turns {
    std::vector<cv::Point2d> observations;
    void add(double offset,double x){
        if(!observations.empty()&&std::abs(observations.back().x-offset)<.12)return;
        observations.emplace_back(offset,x);
        if(observations.size()>12)observations.erase(observations.begin());
    }
    std::optional<double> crossing()const{
        if(observations.size()<3)return {};
        double lo=1e9,hi=-1e9;
        cv::Vec4d l;
        cv::fitLine(observations,l,cv::DIST_L2,0,.01,.01);
        if(std::abs(l[0])<.94)return {};
        const double m=l[1]/l[0],b=l[3]-m*l[2];
        for(auto p:observations){
            if(std::abs(p.y-m*p.x-b)>.45)return {};
            lo=std::min(lo,p.x);hi=std::max(hi,p.x);
        }
        if(hi-lo<1.5||lo>6||hi<-6)return {};
        return b;
    }
};
}

Result analyzeSeamLine(const Scan &scan,int begin,int end){
    Result r;
    auto pending=[&](QString text){r.message=std::move(text);return r;};
    for(int i=begin;i<end;++i){
        const Slice &f=scan.frames[i];
        if(i>begin&&!adjacent(scan.frames[i-1],f))begin=i;
        if(!f.issue.isEmpty()||f.points.empty())begin=i+1;
        else {++r.matched;r.estimated+=f.arrival;}
    }
    if(begin==end)return pending("轮廓或位姿中断，等待重新建立直线");
    int ready=0;
    auto basis=seed(scan,begin,end,ready);
    if(!basis)return pending("T 型 · 等待至少 6 个连续稳定折点，直线段需覆盖 6 mm");
    const Basis &b=*basis;
    r.along=b.along;r.lateral=b.side;r.up=b.up;
    Turns floorTurns,sideTurns,branch;
    int last=-1;
    double back=0,step=0,firstGap=0;
    for(int i=begin;i<end;++i){
        const Slice &f=scan.frames[i];
        Profile profile(f,b);
        const auto joint=f.joint?std::optional<P>(b.local(*f.joint)):std::nullopt;
        std::optional<P> best;
        double score=1e9;
        bool recovered=false;
        auto offer=[&](P p,bool alt){
            const double distance=std::hypot(p[1],p[2]);
            double dx=last<0?0:p[0]-back;
            if(distance>.65||dx<-.6||dx>6)return;
            double cost=distance+.15*std::abs(dx-step)+(alt?.18:0.);
            if(cost<score){score=cost;best=p;recovered=alt;}
        };
        if(joint)offer(*joint,false);
        if(i>ready){
            // Recover a fork rejected by the 2D detector only when two
            // supported arms meet AND a measured stripe sample is present.
            for(const auto &v:profile.vertical)for(const auto &h:profile.floor){
                if(v.lo>.85||h.lo>.85||std::abs(v.intercept-h.intercept)>.55)continue;
                double x=(v.intercept+h.intercept)*.5;
                for(auto p:profile.local)
                    if(std::abs(p[0]-x)<.42&&std::hypot(p[1],p[2])<.38)offer(p,true);
            }
        }
        if(best){
            if(last>=0&&(*best)[0]-back>.1)step=(*best)[0]-back;
            back=(*best)[0];last=i;
            r.last=b.world(*best);r.lastIndex=f.index;
            r.selected.push_back({f.index,*r.last,recovered});++r.accepted;
            r.rim.clear();branch.observations.clear();
        }
        if(i<ready||last<0)continue;
        if(scan.target&&cv::norm(*r.last-*scan.target)>50)continue;
        auto finish=[&](double x,bool hole){
            P candidate=b.onLine(x);
            if(scan.target&&cv::norm(candidate-*scan.target)>25)return false;
            r.end=candidate;r.confirmationIndex=f.index;
            r.kind=hole?"side_hole":"line_corner";
            r.message=hole?"A 点候选 · 当前立板下缘连续抬升":"B 点候选 · 焊缝与横向折线求交";
            return true;
        };
        for(auto &v:profile.vertical)if(v.hi<15&&profile.turns(v,2)){
            sideTurns.add(v.hi,v.tip[0]);break;
        }
        for(auto &h:profile.floor)if(h.hi<15&&profile.turns(h,1)){
            floorTurns.add(h.tip[1],h.tip[0]);break;
        }
        if(!best){
            if(joint&&std::abs((*joint)[2])<.45&&std::abs((*joint)[1])>.65&&
                std::abs((*joint)[0]-back)<3)branch.add((*joint)[1],(*joint)[0]);
            else branch.observations.clear();
            // A visible floor plus the lower end of a rising upright.
            // A detached patch or a single high bend is insufficient.
            std::optional<P> edge;
            double floorX=0;
            for(auto &v:profile.vertical){
                if(v.lo<.85||v.lo>10||v.start[0]<back-.5||v.start[0]>back+17)continue;
                for(auto &h:profile.floor){
                    if(h.lo>.9||h.intercept<back-.5||h.intercept>back+18||
                       std::abs(h.intercept-v.intercept)>1.)continue;
                    if(!edge||v.lo<(*edge)[2]){edge=v.start;floorX=h.intercept;}
                }
            }
            // A rising optical bend may remain visible on a very short rim
            // even when the rest of the upper arm is too short to fit.
            if(!edge&&joint&&std::abs((*joint)[1])<.45&&(*joint)[2]>.85&&(*joint)[2]<10&&
               (*joint)[0]>=back-.5&&(*joint)[0]<back+17){
                for(const auto &h:profile.floor){
                    if(h.lo>.9||h.intercept<back-.5||h.intercept>back+18)continue;
                    int support=0;
                    for(auto p:profile.local)if(cv::norm(p-*joint)<.8)++support;
                    if(support>=3){edge=joint;floorX=h.intercept;break;}
                }
            }
            if(edge){
                if(!r.rim.empty()){
                    P prev=b.local(r.rim.back());
                    if((*edge)[2]<prev[2]-.4||(*edge)[0]<prev[0]-.5||
                       cv::norm(*edge-prev)>4)r.rim.clear();
                }
                if(r.rim.empty())firstGap=floorX;
                if(r.rim.empty()||cv::norm(*edge-b.local(r.rim.back()))>.12)
                    r.rim.push_back(b.world(*edge));
                if(r.rim.size()>=3&&(*edge)[2]>=1.8&&
                   (*edge)[2]-b.local(r.rim.front())[2]>.45&&
                   (*edge)[0]-b.local(r.rim.front())[0]>.5&&i-last<=16){
                    // Bracket the transition only when the first observed
                    // gap is close. Otherwise keep the last contact estimate.
                    double a=firstGap>back&&firstGap-back<=2?(firstGap+back)*.5:back;
                    if(finish(a,true))return r;
                }
            }else r.rim.clear();
        }
        if(r.rim.empty()&&i-last<=5){
            auto floor=floorTurns.crossing(),side=sideTurns.crossing(),turn=branch.crossing();
            if((floor&&side&&std::abs(*floor-*side)>.85)||
               (turn&&side&&std::abs(*turn-*side)>.85)||
               (turn&&floor&&std::abs(*turn-*floor)>.85))continue;
            auto x=turn?turn:floor?floor:side;
            if(x&&*x>=back-.55&&*x<=back+std::clamp(step*1.6,.85,2.2)&&finish(*x,false))return r;
        }
    }
    if(!r.rim.empty())return pending("疑似孔边 · 等待连续抬升和底板支持");
    if(scan.target&&r.last&&cv::norm(*r.last-*scan.target)>50)return pending("尚未进入粗终点 50 mm 范围");
    return pending(QString("直线筛选 %1 点 · 横向转折或孔边证据不足").arg(r.accepted));
}
}
