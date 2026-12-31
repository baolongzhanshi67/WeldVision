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

// Establish the initial direction before a bend or a rising rim.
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
            // OpenCV's 3D fit uses floats. Centre first to avoid subtracting
            // metre-scale second moments on a millimetre-scale seed.
            Points relative;
            for(P p:a)relative.push_back(p-a.front());
            cv::fitLine(relative,line,cv::DIST_HUBER,0,.01,.01);
            P d(line[0],line[1],line[2]),c=a.front()+P(line[3],line[4],line[5]);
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

// Incremental linear regression against travel along the initial axis.
// Only independent, gated measurements may refine it. A recovered point
// must never steer the line that was used to recover that point.
struct Trend {
    P origin,axis,sum{},moment{},previous{};
    double tSum=0,t2=0;
    int n=0;
    void add(P p,Basis &b,bool update){
        if(n&&(p-previous).dot(axis)<.15)return;
        previous=p;
        P q=p-origin;
        double t=q.dot(axis);
        sum+=q;moment+=q*t;tSum+=t;t2+=t*t;++n;
        if(!update||n<6||n*t2-tSum*tSum<1e-6)return;
        P d=moment*n-sum*tSum;
        d*=1./cv::norm(d);
        if(d.dot(axis)<.99||std::abs(d[2])>.26)return;
        P side=P(0,0,1).cross(d);side*=1./cv::norm(side);
        b={origin+sum*(1./n),d,side,d.cross(side)};
    }
};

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
        size_t first=i,last=j-1;
        if(err/n>.09&&n>=10){
            // One isolated bright sample must not discard an otherwise
            // continuous arm. Remove at most one outlier and refit.
            size_t worst=i;
            double peak=0;
            for(size_t k=i;k<j;++k){
                double e=std::abs(pts[k][0]-b-m*offset(pts[k]));
                if(e>peak){worst=k;peak=e;}
            }
            bool connected=worst==i||worst==j-1||offset(pts[worst+1])-offset(pts[worst-1])<.95;
            if(connected&&peak*peak>err*.65){
                first+=worst==i;last-=worst==j-1;
                if(offset(pts[last])-offset(pts[first])<1.25)continue;
                double u=offset(pts[worst]),v=pts[worst][0];
                x-=u;y-=v;xx-=u*u;xy-=u*v;
                det=(n-1)*xx-x*x;
                if(det<1e-6)continue;
                m=((n-1)*xy-x*y)/det;b=(y-m*x)/(n-1);
                err=0;
                for(size_t k=i;k<j;++k)if(k!=worst){
                    double e=pts[k][0]-b-m*offset(pts[k]);err+=e*e;
                }
                err*=n/(n-1);
            }
        }
        if(err/n>.09||std::abs(m)>4)continue;
        result.push_back({b,offset(pts[first]),offset(pts[last]),pts[first],pts[last]});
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
            // The other arm of the original joint is not an outgoing stripe.
            if(std::abs(p[1])>.48&&p[2]>.48&&off<3&&std::abs(p[0]-r.tip[0])<.55&&
               std::abs(p[axis]-r.tip[axis])<3.5&&++count>=3)return true;
        }
        return false;
    }
    // A transient transverse reflection can leave an excellent old crossing
    // fit. Both connected arms extending well through it contradict a wall.
    // A long return on the floor alone is possible even at a real wall.
    bool continues(double x,const P &contact)const{
        for(const auto &v:vertical)for(const auto &h:floor){
            if(v.lo>.85||h.lo>.85||std::abs(v.intercept-h.intercept)>.55||
               std::abs((v.intercept+h.intercept)*.5-contact[0])>=.42||
               v.tip[0]<x+1.25||h.tip[0]<x+1.25)continue;
            int sideCount=0,floorCount=0;
            for(P p:local){
                if(p[0]<=x+.55)continue;
                if(std::abs(p[1])<.32&&p[2]>=v.lo&&p[2]<=v.hi)++sideCount;
                if(std::abs(p[2])<.32&&h.tip[1]*p[1]>0&&
                   std::abs(p[1])>=h.lo&&std::abs(p[1])<=h.hi)++floorCount;
            }
            if(sideCount>=3&&floorCount>=3)return true;
        }
        return false;
    }
};

// Cross-seam turns on successive slices should lie on one transverse
// line. Intersect that line with the seam; no third plane is fitted.
struct Turns {
    int axis;
    Points observations;
    void add(P p,const Basis &b){
        if(!observations.empty()&&std::abs(b.local(observations.back())[axis]-p[axis])<.12)return;
        observations.push_back(b.world(p));
        if(observations.size()>20)observations.erase(observations.begin());
    }
    std::optional<double> crossing(const Basis &basis,bool stripe=false)const{
        if(observations.size()<3)return {};
        std::vector<cv::Point2d> local;
        for(P p:observations){
            P q=basis.local(p);
            local.emplace_back(q[axis],q[0]);
        }
        double lo=1e9,hi=-1e9;
        cv::Vec4d l;
        cv::fitLine(local,l,cv::DIST_L2,0,.01,.01);
        if(local.size()>=8){
            auto residual=[&](cv::Point2d p){return std::abs((p.y-l[3])*l[0]-(p.x-l[2])*l[1]);};
            auto worst=std::max_element(local.begin(),local.end(),[&](auto a,auto b){return residual(a)<residual(b);});
            if(residual(*worst)>.45){
                local.erase(worst);
                cv::fitLine(local,l,cv::DIST_L2,0,.01,.01);
            }
        }
        if(std::abs(l[0])<.94)return {};
        const double m=l[1]/l[0],b=l[3]-m*l[2];
        for(auto p:local){
            if(std::abs(p.y-m*p.x-b)>.45)return {};
            lo=std::min(lo,p.x);hi=std::max(hi,p.x);
        }
        const double span=hi-lo;
        if(stripe){
            // The final transverse segment must sweep monotonically, with
            // enough height coverage to constrain extrapolation to z=0.
            if(span<6||lo>span*.5||std::abs(m)>.15)return {};
            double sign=local.back().x-local.front().x;
            for(size_t i=1;i<local.size();++i)
                if((local[i].x-local[i-1].x)*sign<=0)return {};
        }else if(span<1.5||lo>6||hi<-6){
            // A rear-plate opening can hide the lowest part of the turn.
            // Extrapolate only a long, nearly transverse upper segment.
            if(axis!=2||span<4||lo>9||std::abs(m)>.08)return {};
        }
        return b;
    }
};

// At a grazing view the tip on the upright can disappear before the
// transverse stripe does. Follow its intersection with a narrow strip
// parallel to the upright. A single reflection or cropped ray is not
// evidence: require a dense cluster with a span across the strip.
std::optional<P> transverseSample(const Slice &f,const Basis &b,double back){
    Points points;
    for(P world:f.points){
        P q=b.local(world);
        if(std::abs(q[1])>=4&&std::abs(q[1])<=7&&q[2]>1.2&&q[2]<32&&
           std::abs(q[0]-back)<5)points.push_back(q);
    }
    if(points.size()<6)return {};
    auto mid=points.begin()+points.size()/2;
    std::nth_element(points.begin(),mid,points.end(),[](P a,P b){return a[0]<b[0];});
    double lo=7,hi=4;
    P sum{};
    int count=0;
    for(P q:points){
        if(std::abs(q[0]-(*mid)[0])>.32||std::abs(q[1]-(*mid)[1])>3||
           std::abs(q[2]-(*mid)[2])>6)continue;
        lo=std::min(lo,std::abs(q[1]));hi=std::max(hi,std::abs(q[1]));
        sum+=q;++count;
    }
    if(count<6||count*2<int(points.size())||hi-lo<1)return {};
    return sum*(1./count);
}
}

static Result analyzeSegment(const Scan &scan,int begin,int end){
    Result r;
    auto pending=[&](QString text){r.message=std::move(text);return r;};
    if(begin==end)return pending("轮廓或位姿中断，等待重新建立直线");
    int ready=0;
    auto basis=seed(scan,begin,end,ready);
    if(!basis)return pending("T 型 · 等待至少 6 个连续稳定折点，直线段需覆盖 6 mm");
    Basis &b=*basis;
    Trend trend{b.center,b.along};
    r.along=b.along;r.lateral=b.side;r.up=b.up;
    Turns floorTurns{1},sideTurns{2},branch{1},trace{2};
    int last=-1;
    // Keep the break even if its edge goes out of view. It blocks only B.
    // Do not interrupt tracking, or prevent a confirmed rim from yielding A.
    bool openGap=false;
    int firstRim=0;
    double back=0,step=0,firstGap=0;
    for(int i=begin;i<end;++i){
        const Slice &f=scan.frames[i];
        ++r.matched;r.estimated+=f.arrival;
        if(f.joint){
            const P q=b.local(*f.joint);
            if(i<=ready||(last==i-1&&std::hypot(q[1],q[2])<.45&&q[0]-back<=6&&q[0]-back>=-.6)){
                trend.add(*f.joint,b,i>ready);
                r.along=b.along;r.lateral=b.side;r.up=b.up;
                if(r.last)back=b.local(*r.last)[0];
            }
        }
        Profile profile(f,b);
        const auto joint=f.joint?std::optional<P>(b.local(*f.joint)):std::nullopt;
        std::optional<P> best;
        double score=1e9;
        bool recovered=false;
        bool jointSupported=false;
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
                    if(std::abs(p[0]-x)<.42&&std::hypot(p[1],p[2])<.38){
                        if(joint&&std::abs((*joint)[0]-x)<.42)jointSupported=true;
                        offer(p,true);
                    }
            }
        }
        if(best){
            if(recovered||jointSupported)openGap=false;
            if(last>=0&&(*best)[0]-back>.1){
                double travel=((*best)[0]-back)/(i-last);
                step=step>0?.65*step+.35*travel:travel;
            }
            back=(*best)[0];last=i;
            r.last=b.world(*best);r.lastIndex=f.index;
            r.selected.push_back({f.index,*r.last,recovered});++r.accepted;
            r.rim.clear();branch.observations.clear();
        }
        if(i<ready||last<0)continue;
        if(scan.target&&cv::norm(*r.last-*scan.target)>50)continue;
        if(auto p=transverseSample(f,b,back)){
            if(!trace.observations.empty()){
                auto prev=b.local(trace.observations.back());
                if(prev[1]*(*p)[1]<0||std::abs(prev[0]-(*p)[0])>1.)
                    trace.observations.clear();
            }
            trace.add(*p,b);
            if(trace.observations.size()>4)trace.observations.erase(trace.observations.begin());
        }else trace.observations.clear();
        auto finish=[&](double x,bool hole){
            P candidate=b.onLine(x);
            if(scan.target&&cv::norm(candidate-*scan.target)>25)return false;
            if(!hole&&openGap){
                if(!r.gapBlockedAt)r.gapBlockedAt=f.index;
                return false;
            }
            // A single double reflection is not a reliable contradiction.
            if(!hole&&best&&(recovered||jointSupported)&&i>begin&&r.selected.size()>=2&&
               profile.continues(x,*best)){
                const auto &prev=r.selected[r.selected.size()-2];
                if(prev.index==f.index-1&&Profile(scan.frames[i-1],b).continues(x,b.local(prev.point))){
                    if(!r.throughBlockedAt)r.throughBlockedAt=f.index;
                    floorTurns.observations.clear();
                    sideTurns.observations.clear();
                    branch.observations.clear();
                    trace.observations.clear();
                    return false;
                }
                r.oneThroughAt=f.index;
            }
            r.end=candidate;r.confirmationIndex=f.index;
            r.kind=hole?"side_hole":"line_corner";
            r.message=hole?"A 点候选 · 当前立板下缘连续抬升":"B 点候选 · 焊缝与横向折线求交";
            if(r.oneThroughAt)r.message+=" · 单帧穿过交点，需复核";
            return true;
        };
        for(auto &v:profile.vertical)if(v.hi<15&&profile.turns(v,2)){
            sideTurns.add(v.tip,b);break;
        }
        for(auto &h:profile.floor)if(h.hi<15&&profile.turns(h,1)){
            floorTurns.add(h.tip,b);break;
        }
        if(!best){
            if(joint&&std::abs((*joint)[2])<.45&&std::abs((*joint)[1])>.65&&
                std::abs((*joint)[0]-back)<3)branch.add(*joint,b);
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
                openGap=true;
                if(!r.rim.empty()){
                    P prev=b.local(r.rim.back());
                    if((*edge)[2]<prev[2]-.4||(*edge)[0]<prev[0]-.5||
                       cv::norm(*edge-prev)>4)r.rim.clear();
                }
                if(r.rim.empty()){firstGap=floorX;firstRim=f.index;}
                if(r.rim.empty()||cv::norm(*edge-b.local(r.rim.back()))>.12)
                    r.rim.push_back(b.world(*edge));
                if(r.rim.size()>=3&&(*edge)[2]>=1.8&&
                   (*edge)[2]-b.local(r.rim.front())[2]>.45&&
                   (*edge)[0]-b.local(r.rim.front())[0]>.5&&i-last<=16){
                    // Bracket the transition only when the first observed
                    // gap is close. Otherwise keep the last contact estimate.
                    const bool bracket=firstGap>back&&firstGap-back<=2;
                    if(finish(bracket?(firstGap+back)*.5:back,true)){
                        r.firstRimAt=firstRim;
                        r.firstGapOffset=firstGap-back;
                        r.usedMidpoint=bracket;
                        return r;
                    }
                }
            }else r.rim.clear();
        }
        if(r.rim.empty()&&i-last<=5){
            auto floor=floorTurns.crossing(b),side=sideTurns.crossing(b),turn=branch.crossing(b);
            if((floor&&side&&std::abs(*floor-*side)>.85)||
               (turn&&side&&std::abs(*turn-*side)>.85)||
               (turn&&floor&&std::abs(*turn-*floor)>.85))continue;
            auto x=turn?turn:floor?floor:side;
            // Past the last supported joint allow one more sampling interval
            // for a short arm that could not be reconstructed.
            double ahead=std::clamp(step*(best?1.6:2.5),.85,2.2);
            if(x&&*x>=back-.55&&*x<=back+ahead&&finish(*x,false))return r;
            if(!best&&i-last>=2){
                auto t=trace.crossing(b,true);
                if(t&&*t>=back-.55&&*t<=back+ahead&&finish(*t,false)){
                    r.message="B 点候选 · 端板光条横向轨迹与焊缝求交";
                    return r;
                }
            }
        }
    }
    if(r.gapBlockedAt&&openGap)
        return pending("疑似孔边后缺少两侧光条支撑，暂不判定 A 或 B");
    if(openGap)return pending("疑似孔边 · 等待连续抬升或两侧光条恢复");
    if(r.throughBlockedAt)return pending("两侧光条连续穿过交点，已排除旧 B 候选");
    if(scan.target&&r.last&&cv::norm(*r.last-*scan.target)>50)return pending("尚未进入粗终点 50 mm 范围");
    return pending(QString("直线筛选 %1 点 · 横向转折或孔边证据不足").arg(r.accepted));
}

Result analyzeSeamLine(const Scan &scan,int begin,int end){
    // Process in acquisition order, just like Monitor. Never bridge a
    // missing pose or let empty frames after hand-stop erase a decision.
    for(int i=begin;i<end;++i){
        const auto &f=scan.frames[i];
        bool missing=!f.issue.isEmpty()||f.points.empty();
        if(!missing&&(i==begin||adjacent(scan.frames[i-1],f)))continue;
        if(i-begin>=6){
            auto r=analyzeSegment(scan,begin,i);
            if(r.end)return r;
        }
        begin=i+int(missing);
    }
    return analyzeSegment(scan,begin,end);
}

Continuation reviewContinuation(const Scan &scan,const Result &r,int throughIndex){
    Continuation out;
    if(scan.mode!=SeamLine||!r.end||r.kind!="line_corner"||r.confirmationIndex<=0||
       !scan.error.isEmpty()||cv::norm(r.along)<.9)return out;
    // Frame numbers can start anywhere in a recorded window.
    const auto stop=std::upper_bound(scan.frames.begin(),scan.frames.end(),throughIndex,
                                     [](int index,const Slice &s){return index<s.index;});
    const int n=int(stop-scan.frames.begin());
    auto it=std::lower_bound(scan.frames.begin(),stop,r.confirmationIndex,
                             [](const Slice &s,int index){return s.index<index;});
    if(it==stop||it->index!=r.confirmationIndex)return out;
    const int at=int(it-scan.frames.begin());
    const Basis b{*r.end,r.along,r.lateral,r.up};
    // The floor may continue through a real opening in the rear plate.
    // A long reflection on this arm is a review hint, never a rejection.
    for(int i=at;i>=std::max(0,at-8);--i){
        const auto &f=scan.frames[i];
        if(i<at&&!adjacent(f,scan.frames[i+1]))break;
        if(!f.issue.isEmpty()||f.points.empty())break;
        const auto selected=std::lower_bound(r.selected.begin(),r.selected.end(),f.index,
            [](const Result::Pick &pick,int index){return pick.index<index;});
        if(selected==r.selected.end()||selected->index!=f.index){
            if(out.floorAt||i<at-4)break;
            continue;
        }
        const auto p=b.local(selected->point);
        Profile a(f,b);
        if(a.continues(0,p))break;
        int transverse=0;
        for(auto q:a.local)if(std::abs(q[0])<.55&&std::abs(q[1])>.48&&q[2]>.48)++transverse;
        if(transverse>=3)break;
        bool crosses=false;
        for(auto &h:a.floor){
            if(h.lo>.85||h.tip[0]<1.25||std::abs(h.intercept-p[0])>.55)continue;
            int count=0;
            for(P q:a.local)if(q[0]>.55&&std::abs(q[2])<.32&&h.tip[1]*q[1]>0&&
                std::abs(q[1])>=h.lo&&std::abs(q[1])<=h.hi)++count;
            if(count>=3)crosses=true;
        }
        if(!crosses)break;
        out.floorAt=f.index;++out.floorFrames;
    }
    // A continued stripe tip is not a continued seam. Reconstruct a
    // contact only with two connected rays meeting at an observed point.
    // Keep the original seam fixed and never bridge a time or pose gap.
    // Require at least three moving contacts. The last must be past
    // the proposed intersection, not merely at the edge of its tolerance.
    int first=0,count=0;
    P start{},last{};
    double lastSide=0,lastFloor=0;
    for(int i=at;i<std::min(n,at+17);++i){
        const auto &f=scan.frames[i];
        if((i>at&&!adjacent(scan.frames[i-1],f))||!f.issue.isEmpty()||f.points.empty())break;
        Profile a(f,b);
        std::optional<P> contact;
        double score=1e9,sideX=0,floorX=0;
        for(const auto &v:a.vertical)for(const auto &h:a.floor){
            // Both tips must extend forward from their own intercepts.
            // A later, reversed stripe can lie wholly beyond the crossing.
            if(v.lo>.85||h.lo>.85||std::abs(v.intercept-h.intercept)>.55||
               v.tip[0]<1.25||h.tip[0]<1.25||v.tip[0]<=v.intercept||h.tip[0]<=h.intercept)continue;
            const double x=(v.intercept+h.intercept)*.5;
            if(x < -6||x>10)continue;
            for(auto p:a.local){
                const double radial=std::hypot(p[1],p[2]);
                if(p[0] < -6||p[0]>10||std::abs(p[0]-x)>=.42||radial>=.38)continue;
                const double error=radial+std::abs(p[0]-x);
                if(error<score){
                    score=error;contact=p;sideX=v.intercept;floorX=h.intercept;
                }
            }
        }
        if(!contact||!a.continues(0,*contact)){count=0;continue;}
        const P p=*contact;
        // A bright sample can jitter at a stationary joint. Both independently
        // fitted intercepts must advance with it by the seed sampling distance.
        const double dv=sideX-lastSide,dh=floorX-lastFloor;
        lastSide=sideX;lastFloor=floorX;
        if(!count||p[0]-last[0]<.10||p[0]-last[0]>6||dv<.15||dh<.15||dv>6||dh>6){
            // Do not start a new sequence farther away than a single
            // admissible tracking step from the proposed crossing.
            if(p[0]>6){count=0;continue;}
            first=f.index;count=1;start=last=p;continue;
        }
        last=p;++count;
        if(count<3||p[0]<.65||p[0]-start[0]<.65)continue;
        out.shown=i+1;out.first=first;out.through=f.index;out.observations=count;
        out.firstMm=start[0];out.throughMm=p[0];out.start=b.world(start);out.finish=b.world(p);
        break;
    }
    return out;
}
}
