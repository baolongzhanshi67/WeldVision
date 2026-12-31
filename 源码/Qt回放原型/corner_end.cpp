#include "corner_end.h"
#include "vertical_cloud.h"
#include <QDir>
#include <QJsonDocument>
#include <QSaveFile>
#include <opencv2/imgproc.hpp>
#include <random>
#include <set>
#include <algorithm>
#include <cmath>

namespace corner {
Mode selectMode(int choice,const QJsonObject &seam){
    if(choice>=Free&&choice<=SeamLine)return Mode(choice);
    if(seam["weld_position"].toArray().first().toInt(-1)==0&&seam["end_angle"].toArray().first().toInt()==1)return SeamLine;
    return Free;
}

// A fork can have several separate ridges on one row. Sample columns as well
// to recover the nearly horizontal portion on the end plate.
std::vector<cv::Point2d> ridges(const cv::Mat &gray,const weld::FitOptions &roi){
    std::vector<cv::Point2d> pixels;
    if(gray.type()!=CV_8UC1||gray.empty())return pixels;
    int l=std::max(0,roi.firstColumn),r=std::min(gray.cols,roi.endColumn);
    int t=std::max(0,roi.firstRow),b=std::min(gray.rows,roi.endRow);
    auto pass=[&](bool horizontal,int from,int to,int low,int high){
        for(int v=from;v<to;v+=3){
            auto value=[&](int u){return int(horizontal?gray.ptr<uchar>(v)[u]:gray.ptr<uchar>(u)[v]);};
            int count=0;
            for(int u=low;u<high;){
                if(value(u)<roi.minPeak){++u;continue;}
                int start=u,peak=0;
                while(u<high&&value(u)>=roi.minPeak){peak=std::max(peak,value(u));++u;}
                if(u-start<2||u-start>38||peak<roi.minPeak+4)continue;
                double weight=0,moment=0;
                for(int i=start;i<u;++i){
                    double w=std::max(0.,value(i)-.45*peak);weight+=w;moment+=i*w;
                }
                if(weight>0)pixels.emplace_back(horizontal?moment/weight:v,horizontal?v:moment/weight);
                if(++count>=4)break;
            }
        }
    };
    pass(true,t,b,l,r);pass(false,l,r,t,b);
    return pixels;
}

Scan simulate(Shape shape,double width,double height,double step,bool disturbed){
    Scan data;data.frame="模拟工件系";data.source="合成扫描 · 无实机";data.demo=true;
    data.mode=Auto;
    const P origin(120,-80,35),axis(.8,.6,0),side(-.6,.8,0),up(0,0,1);
    const bool free=shape==Open;
    if(shape!=Blind&&shape!=Incomplete)data.truth=shape==SideHole?origin-width*axis:origin;
    std::mt19937 rng(7230);std::normal_distribution<double> noise(0,disturbed?.035:0.00000001);
    auto curve=[&](double d){return d>=width?0.:height*std::sqrt(std::max(0.,1-d*d/(width*width)));};
    // Intersect three finite workpiece faces with a moving sheet s = travel + .8*(u+h).
    // s: seam direction, u: floor transverse, h: height. Truth is never an analyzer input.
    step=std::clamp(step,.25,2.);
    for(int k=0;k<=std::ceil((free?44.:36.)/step);++k){
        double travel=k*step-36;
        Slice slice;slice.index=k+1;slice.id=k+1;
        auto spot=[&](double s,double u,double h){
            return origin+axis*(s+noise(rng))+side*(u+noise(rng))+up*(h+noise(rng));
        };
        auto add=[&](double s,double u,double h){
            if(disturbed&&rng()%31==0)return;
            slice.points.push_back(spot(s,u,h));
        };
        bool contact=travel<0&&(shape!=SideHole||travel<-width);
        if(contact&&!(shape==Blind&&travel>-10)&&(free||travel<-.6))slice.joint=spot(travel,0,0);
        for(int i=0;i<=160;++i){
            double r=i*.1,s=travel+.8*r;
            if(s<=0||free)add(s,r,0);
            if(free&&travel>=0)add(travel-.8*r,-r,0);
            if(s<=0&&(shape!=SideHole||r>=curve(-s))&&!(shape==Blind&&travel>-10))add(s,0,r);
            double h=-travel/.8-r;
            if(!free&&h>=0&&h<=16&&(shape!=EndHole||h>=curve(r))&&
               !(shape==Blind&&r<4)&&!(shape==Incomplete&&travel>-10))add(0,r,h);
        }
        if(disturbed)for(int j=0;j<4;++j)add(travel+double(rng()%17),double(rng()%14),double(rng()%15));
        data.frames.push_back(std::move(slice));
        if(shape==Incomplete&&travel>=-22)break;
    }
    return data;
}

// Fixed, reproducible negative controls for the review dialog. No ground
// truth or model identifier is passed to the decision logic.
Scan simulateConflict(bool continuing,bool disturbed){
    Scan s=simulate(continuing?Plain:SideHole,continuing?10.:5.,continuing?5.:7.,.5,disturbed);
    s.mode=SeamLine;
    const P origin(120,-80,35),axis(.8,.6,0),side(-.6,.8,0),up(0,0,1);
    if(continuing){
        s.truth.reset();
        for(auto &f:s.frames){
            double travel=(f.index-1)*.5-36;
            if(travel<=-5.)continue;
            f.points.clear();f.joint=origin+axis*travel;
            for(int j=0;j<=160;++j){
                P q=*f.joint+axis*(.08*j);
                f.points.push_back(q+side*(j*.1));
                f.points.push_back(q+up*(j*.1));
            }
        }
    }else{
        for(auto &f:s.frames)if(!f.joint){
            double low=1e8;
            for(P p:f.points){
                P q=p-origin;
                if(std::abs(q.dot(side))<.12&&q[2]>.22&&q[2]<low){low=q[2];f.joint=p;}
            }
        }
    }
    return s;
}

Scan simulateContinuation(bool both,bool disturbed){
    const double step=both?1.:.5;
    auto s=simulate(Plain,10,5,step,disturbed);
    auto open=simulate(Open,10,5,step,disturbed);
    s.mode=SeamLine;s.truth.reset();
    const P origin(120,-80,35),axis(.8,.6,0),side(-.6,.8,0),up(0,0,1);
    // False early transverse return. Continue the two arms beyond the
    // apparent wall, or leave just the floor visible past the crossing.
    for(int i=0;i<int(open.frames.size());++i){
        const double t=i*step-36;
        if(t<(both?-1.:-4.))continue;
        Slice next=open.frames[i];
        if(both){
            next.points.clear();next.joint.reset();
            if(t<0)next.joint=origin+axis*t;
            for(int j=0;j<=155;++j){
                P q=origin+axis*(t+.08*j);
                next.points.push_back(q+side*(j*.1));
                next.points.push_back(q+up*(j*.1));
            }
        }
        if(i<int(s.frames.size()))s.frames[i]=std::move(next);
        else s.frames.push_back(std::move(next));
    }
    return s;
}

namespace {
double median(std::vector<double> v){
    if(v.empty())return 0;
    auto m=v.begin()+v.size()/2;std::nth_element(v.begin(),m,v.end());return *m;
}
struct Sample { P p; int frame; };
struct Face {
    P eq{}; // s = eq[0] + eq[1]*u + eq[2]*h
    int frames=0;
    double dev=0;
    double distance(P p)const{return p[0]-eq.dot(P(1,p[1],p[2]));}
};
std::optional<Face> fitWall(const std::vector<Sample> &all){
    std::vector<Sample> pts;
    for(auto &a:all){
        auto p=a.p;
        if(p[0]>-3&&p[0]<24&&std::abs(p[1])>1.15&&p[2]>1.1)pts.push_back(a);
    }
    if(pts.size()<35)return {};
    std::mt19937 g(27);
    std::vector<Sample> subset;
    if(pts.size()>1600){
        for(int i=0;i<1600;++i)subset.push_back(pts[g()%pts.size()]);
    }
    const auto &small=subset.empty()?pts:subset;
    int best=0;
    Face fit;
    for(int k=0;k<100;++k){
        P a=small[g()%small.size()].p,b=small[g()%small.size()].p,c=small[g()%small.size()].p;
        P n=(b-a).cross(c-a);
        if(std::abs(n[0])<1.||std::abs(n[0])<.84*cv::norm(n))continue;
        Face trial;trial.eq=P(a.dot(n),-n[1],-n[2])*(1./n[0]);
        if(trial.eq[0]<-2||trial.eq[0]>21)continue;
        int count=0;
        for(auto &v:small)count+=std::abs(trial.distance(v.p))<.4;
        if(count>best){best=count;fit=trial;}
    }
    if(best<25||best<.42*small.size())return {};
    for(int k=0;k<2;++k){
        cv::Matx33d M=cv::Matx33d::zeros();P rhs(0,0,0);
        for(auto &v:pts)if(std::abs(fit.distance(v.p))<.4){
            P row(1,v.p[1],v.p[2]);M+=row*row.t();rhs+=row*v.p[0];
        }
        if(!cv::solve(M,rhs,fit.eq,cv::DECOMP_CHOLESKY))return {};
    }
    if(fit.eq[0]<-1.5||fit.eq[0]>20||std::hypot(fit.eq[1],fit.eq[2])>.65)return {};
    std::map<int,int> counts;P avg(0,0,0);int n=0;double err=0;
    for(auto &v:pts)if(std::abs(fit.distance(v.p))<.4){
        ++counts[v.frame];avg+=v.p;++n;err+=std::pow(fit.distance(v.p),2);
    }
    for(auto &v:counts)fit.frames+=v.second>=5;
    if(n<35||fit.frames<3)return {};
    avg*=1./n;double uu=0,hh=0,uh=0;
    for(auto &v:pts)if(std::abs(fit.distance(v.p))<.4){
        P q=v.p-avg;uu+=q[1]*q[1];hh+=q[2]*q[2];uh+=q[1]*q[2];
    }
    // A single line, including repeated observations while stationary, cannot define a plate.
    if(uu<1.5*n||hh<1.5*n||uu*hh-uh*uh<1.0*n*n)return {};
    fit.dev=std::sqrt(err/n);return fit;
}

struct Edge {
    bool solid=false,hole=false;
    double width=0,height=0;
    Points line;
};
Edge boundary(const std::vector<Sample> &points,const Face &wall,bool end){
    // Distances run away from the corner. Floor returns and the opposite face
    // cannot be evidence for the lower edge of a plate.
    constexpr double ds=.8;
    std::array<std::vector<P>,25> bins;
    for(auto &a:points){
        const auto p=a.p;
        const double d=end?std::abs(p[1]):wall.eq[0]-p[0];
        if(d<.8||d>=20||p[2]<.48)continue;
        if(end?std::abs(wall.distance(p))>.44:std::abs(p[1])>.44||wall.distance(p)>-.6)continue;
        bins[int(d/ds)].push_back(p);
    }
    Edge edge;
    int low=0,high=0,outer=0;std::vector<cv::Point2d> contour;
    for(int i=1;i<int(bins.size());++i){
        auto &v=bins[i];
        if(v.size()<5)continue;
        std::sort(v.begin(),v.end(),[](P a,P b){return a[2]<b[2];});
        auto p=v[1];
        if(v.back()[2]-p[2]<1.35)continue;
        double d=end?std::abs(p[1]):wall.eq[0]-p[0];
        contour.emplace_back(d,p[2]);edge.line.push_back(p);
        if(i<=5){low+=p[2]<1.25;high+=p[2]>1.8;}
        if(i>=14&&p[2]<1.35)++outer;
    }
    edge.solid=low>=3&&high==0&&contour.size()>=7;
    if(high<3||outer<2||contour.size()<9||contour.front().x>2.6)return edge;
    // Fit a family of curved cutouts. Width is along this plate, not a vertical-weld height.
    double best=1e9;
    for(double w=4;w<=16.01;w+=.25){
        std::vector<double> heights;
        for(auto p:contour)if(p.x<.8*w)heights.push_back(p.y/std::sqrt(1-p.x*p.x/(w*w)));
        if(heights.size()<4)continue;
        const double h=median(heights);
        if(h<2||h>9)continue;
        double error=0;int n=0;double prev=0;
        bool covered=true;
        for(auto p:contour){
            if(p.x>w+3)continue;
            if(p.x-prev>2.6)covered=false;
            prev=p.x;
            double dy=p.y-std::max(.67,h*std::sqrt(std::max(0.,1-p.x*p.x/(w*w))));
            error+=std::min(dy*dy,4.);++n;
        }
        if(!covered||prev<w+.4||n<6)continue;
        error=std::sqrt(error/n);
        if(error<best){best=error;edge.width=w;edge.height=h;}
    }
    edge.hole=best<.72;
    return edge;
}
}

Result analyze(const Scan &scan,int through){
    Result r;
    auto finish=[&](QString msg){r.message=msg;return r;};
    if(!scan.error.isEmpty())return finish(scan.error);
    int end=through<0?int(scan.frames.size()):std::min(through,int(scan.frames.size()));
    int begin=std::max(0,end-160);
    if(end<=begin)return finish("等待扫描轮廓");
    if(scan.mode==SeamLine){
        // Monitor freezes its evidence window but continues writing profiles.
        // A saved index is only a hint: never reuse the stored XYZ. Recompute
        // the same 160-frame window, bounded by the current playback prefix.
        if(scan.reviewIndex>0&&scan.reviewIndex<scan.frames[end-1].index){
            const auto stop=scan.frames.begin()+end;
            const auto it=std::lower_bound(scan.frames.begin(),stop,scan.reviewIndex,
                [](const Slice &s,int index){return s.index<index;});
            if(it!=stop&&it->index==scan.reviewIndex){
                const int count=int(it-scan.frames.begin())+1;
                const int start=std::max(0,count-160);
                auto held=analyzeSeamLine(scan,start,count);
                if(held.end&&held.confirmationIndex==scan.reviewIndex){
                    held.evidenceCount=count;
                    held.message+=QString(" · 回看第 %1 帧判定").arg(scan.reviewIndex);
                    return held;
                }
            }
        }
        return analyzeSeamLine(scan,begin,end);
    }
    Points anchors;
    int last=-1;
    for(int i=begin;i<end;i++){
        const auto &s=scan.frames[i];
        if(!s.points.empty()){++r.matched;r.estimated+=s.arrival;}
        if(!s.joint)continue;
        if(!anchors.empty()&&cv::norm(*s.joint-anchors.back())<.18)continue;
        anchors.push_back(*s.joint);last=i;
    }
    if(!anchors.empty()){
        r.last=anchors.back();r.lastIndex=scan.frames[last].index;
    }
    if(anchors.size()<6)return finish("需要至少 6 个不同位置的稳定折点");
    r.last.reset();r.lastIndex=0;
    cv::Vec6d fit;
    cv::fitLine(anchors,fit,cv::DIST_HUBER,0,.01,.01);
    P axis(fit[0],fit[1],fit[2]),center(fit[3],fit[4],fit[5]);
    if(axis.dot(anchors.back()-anchors.front())<0)axis=-axis;
    if(std::abs(axis[2])>.26)return finish("焊缝倾斜过大，请核对坐标系 Z 轴和选区");
    P lateral=P(0,0,1).cross(axis);lateral*=1./cv::norm(lateral);
    P up=axis.cross(lateral);
    r.along=axis;r.up=up;r.lateral=lateral;
    double first=0,back=0;
    for(int i=begin;i<end;i++){
        const auto &s=scan.frames[i];
        if(!s.joint||cv::norm((*s.joint-center).cross(axis))>.75)continue;
        double t=(*s.joint-center).dot(axis);
        if(!r.last)first=t;
        if(r.last&&t<back-1.5)return finish("扫描反向或折点跳变，请分段复核");
        if(!r.last||t-back>.18)++r.accepted;
        back=t;r.last=s.joint;r.lastIndex=s.index;last=i;
    }
    if(!r.last||r.accepted<6||back-first<6)return finish("稳定直线段不足 6 mm");
    if(std::all_of(scan.frames.begin()+end-3,scan.frames.begin()+end,[](const Slice &s){return s.points.empty();}))
        return finish("连续缺少有效轮廓，终点待确认");
    const P origin=center+back*axis;
    if(scan.target&&cv::norm(origin-*scan.target)>50)return finish("尚未进入粗终点 50 mm 范围");
    std::vector<Sample> local;
    for(int i=begin;i<end;++i){
        for(P p:scan.frames[i].points){
            p-=origin;
            P q(p.dot(axis),p.dot(lateral),p.dot(up));
            if(q[0]>=-48&&q[0]<=26&&std::abs(q[1])<25&&q[2]>-1&&q[2]<24)
                local.push_back({q,i});
        }
    }
    const auto wall=fitWall(local);
    if(!wall){
        if(scan.mode==Auto||scan.mode==Free){
            int run=0;double advance=0;
            for(int i=last+1;i<end;i++){
                const auto &s=scan.frames[i];const auto &prev=scan.frames[i-1];
                if(s.index!=prev.index+1||!(s.id==prev.id+1||(prev.id==65535&&s.id==1))||s.joint||s.points.empty())break;
                int left=0,right=0,above=0;
                std::vector<double> dist;
                for(auto p:s.points){
                    p-=origin;
                    double l=p.dot(lateral),h=p.dot(up);
                    if(std::abs(h)<.45&&std::abs(l)<6){
                        left+=l<-.8;right+=l>.8;
                        if(std::abs(l)<1.)dist.push_back(p.dot(axis));
                    }else if(h>1&&h<14&&std::abs(l)<2)++above;
                }
                if(left<5||right<5||above>4||dist.empty())break;
                const auto step=median(dist);
                if(step<advance-.5)break;
                advance=step;++run;
            }
            if(run>=5&&last+1+run==end&&advance>=1&&(!scan.target||cv::norm(*scan.target-*r.last)<15)){
                r.kind="free";r.end=r.last;return finish("自由端候选 · 连续越过焊缝，仅取末个稳定点");
            }
        }
        return finish("未形成可靠端板面 · 需扫到端板上多条不同位置的光条");
    }
    if(scan.mode==Free)return finish("检测到端板，请切换板面相接模式");
    r.wall=origin+axis*wall->eq[0];r.wallFrames=wall->frames;r.rms=wall->dev;
    r.normal=axis-wall->eq[1]*lateral-wall->eq[2]*up;
    r.normal*=1./cv::norm(r.normal);
    if(scan.target&&cv::norm(*r.wall-*scan.target)>25)return finish("交点偏离粗终点超过 25 mm，请复核");
    if(scan.mode==Wall){
        r.kind="wall";r.end=r.wall;return finish("端板交点候选 · 未检查孔口");
    }
    std::set<int> floor;
    for(auto &p:local)
        if(std::abs(p.p[2])<.4&&std::abs(p.p[1])>1&&std::abs(p.p[1])<12&&
           std::abs(p.p[0]-wall->eq[0])<12)floor.insert(p.frame);
    if(floor.size()<4)return finish("已拟合端板，底板覆盖不足，孔口待确认");
    Edge side=boundary(local,*wall,false),cross=boundary(local,*wall,true);
    if(side.solid&&cross.solid){
        r.kind="solid";r.end=r.wall;return finish("无孔墙角候选 · 两侧下缘均接近底板");
    }
    if((side.hole&&cross.solid)||(cross.hole&&side.solid)){
        const Edge &edge=side.hole?side:cross;
        r.width=edge.width;r.height=edge.height;
        for(auto p:edge.line)r.rim.push_back(origin+p[0]*axis+p[1]*lateral+p[2]*up);
        if(side.hole){
            r.kind="side_hole";r.end=*r.wall-r.width*axis;
            return finish("立板过焊孔候选 · 取孔边与底板交点");
        }
        r.kind="end_hole";r.end=r.wall;
        return finish("端板过焊孔候选 · 保留几何交点，需复核");
    }
    return finish("已拟合端板 · 下缘遮挡或缺口证据不足，未确定终点");
}

QString xyz(const std::optional<P> &p){
    if(!p)return "—";
    return QString("%1    %2    %3").arg((*p)[0],0,'f',3).arg((*p)[1],0,'f',3).arg((*p)[2],0,'f',3);
}
static QJsonArray asJson(const std::optional<P> &p){
    if(!p)return {};
    return {(*p)[0],(*p)[1],(*p)[2]};
}
QJsonObject report(const Scan &s,const Result &r,int through){
    QJsonArray rim;
    for(auto p:r.rim)rim.append(asJson(p));
    QJsonArray selected;
    int stableIndex=r.selected.empty()?r.lastIndex:0;
    std::optional<P> stable=r.selected.empty()?r.last:std::nullopt;
    for(const auto &p:r.selected)if(!p.recovered){stableIndex=p.index;stable=p.point;}
    for(const auto &p:r.selected)selected.append(QJsonObject{{"index",p.index},{"xyz_mm",asJson(p.point)},
        {"source",p.recovered?"profile_bend":"stable_joint"}});
    QJsonObject o{{"source",s.source},{"simulated",s.demo},{"frame",s.frame},{"mode",int(s.mode)},
        {"line_picks",selected},{"confirmation_index",r.confirmationIndex?QJsonValue(r.confirmationIndex):QJsonValue()},
        {"status",r.kind},{"summary",r.message},{"analysis_only",true},{"motion_control",false},
        {"historical_review",r.evidenceCount>0},
        {"through_index",through},{"last_stable_index",stableIndex},{"last_stable_mm",asJson(stable)},
        {"last_selected_index",r.lastIndex},{"last_selected_mm",asJson(r.last)},
        {"wall_intersection_mm",asJson(r.wall)},{"candidate_mm",asJson(r.end)},
        {"normal",r.wall?asJson(r.normal):QJsonArray{}},{"wall_frames",r.wallFrames},
        {"wall_axial_rms_mm",r.rms},{"profiles",r.matched},{"arrival_estimates",r.estimated},
        {"hole_width_mm",r.width},{"hole_height_mm",r.height},{"rim_mm",rim},{"truth_mm",asJson(s.truth)}};
    if(r.gapBlockedAt)o["b_blocked_after_gap_index"]=r.gapBlockedAt;
    if(r.throughBlockedAt)o["b_blocked_by_continuation_index"]=r.throughBlockedAt;
    if(r.oneThroughAt)o["b_single_extension_review_index"]=r.oneThroughAt;
    if(r.firstRimAt){
        o["a_first_rim_index"]=r.firstRimAt;
        o["a_first_floor_offset_mm"]=r.firstGapOffset;
        o["a_estimate"]=r.usedMidpoint?"midpoint":"last_contact";
    }
    return o;
}

// Only the offline review can inspect profiles after the proposed endpoint.
// Keep the original monitor record immutable and preserve its provenance.
QJsonObject reviewReport(const Scan &s,int throughIndex){
    const auto stop=std::upper_bound(s.frames.begin(),s.frames.end(),throughIndex,
                                     [](int index,const Slice &frame){return index<frame.index;});
    const auto r=analyze(s,int(stop-s.frames.begin()));
    auto obj=report(s,r,throughIndex);
    const auto check=reviewContinuation(s,r,throughIndex);
    if(check.floorAt){
        obj["b_floor_extension_start"]=check.floorAt;
        obj["b_floor_extension_frames"]=check.floorFrames;
        obj["b_needs_review"]=true;
        obj["b_floor_review"]="底板单侧延伸，需排查后方孔口、反光或视场裁切。";
    }
    if(check.through){
        obj["status"]="b_continuation_conflict";
        obj["summary"]="原 B 交点后仍有沿缝前进的双侧折点，复核时隔离该候选。";
        obj["b_needs_review"]=true;
        obj["b_original_geometry_mm"]=asJson(r.end);
        obj["b_original_index"]=r.confirmationIndex;
        obj["b_continuation_first_index"]=check.first;
        obj["b_continuation_index"]=check.through;
        obj["b_continuation_count"]=check.observations;
        obj["b_continuation_first_mm"]=asJson(check.start);
        obj["b_continuation_last_mm"]=asJson(check.finish);
        obj["b_continuation_axial_mm"]=QJsonArray{check.firstMm,check.throughMm};
        obj["candidate_mm"]=QJsonArray{};
        obj["confirmation_index"]=QJsonValue(QJsonValue::Null);
    }
    return obj;
}

Monitor::Monitor(const CameraCalibration &cal,int user,Mode mode,std::optional<P> target,bool arrival)
    :camera(cal),estimated(arrival){
    scan.frame=user<0?"基座系":QString("用户系 %1").arg(user);
    scan.mode=mode;scan.target=target;scan.source="现场轮廓 · 只读分析";
}
void Monitor::add(const QString &dir,int index,const std::vector<cv::Point2d> &pixels){
    if(!file.isOpen()&&!failed){
        file.setFileName(QDir(dir).filePath("corner_profiles.jsonl"));
        if(dir.isEmpty()||!file.open(QIODevice::WriteOnly|QIODevice::NewOnly))failed=true;
        else{
            QJsonObject head{{"schema","corner_1"},{"mode",int(scan.mode)},{"frame",scan.frame},{"target",asJson(scan.target)}};
            const auto bytes=QJsonDocument(head).toJson(QJsonDocument::Compact)+'\n';
            failed=file.write(bytes)!=bytes.size();
        }
    }
    pending[index]=pixels;
}
void Monitor::store(const Slice &s){
    if(failed||!file.isOpen())return;
    QJsonArray pts;
    for(auto p:s.points)pts.append(asJson(p));
    QJsonObject row{{"index",s.index},{"id",s.id},{"points",pts},{"joint",asJson(s.joint)},{"issue",s.issue},{"arrival",s.arrival}};
    const auto bytes=QJsonDocument(row).toJson(QJsonDocument::Compact)+'\n';
    if(file.write(bytes)!=bytes.size()||!file.flush())failed=true;
}
void Monitor::matched(const alignment::Output &o){
    auto i=pending.find(o.input.index);
    if(i==pending.end())return;
    Slice s;s.index=o.input.index;s.id=qint64(o.input.deviceId);s.arrival=estimated;
    if(o.status=="ok"&&o.pose){
        if(o.point()&&!o.preview())s.joint=*o.point();
        try{s.points=vertical::project(i->second,camera,*o.pose);}
        catch(const std::exception &){s.issue="光条换算失败";}
        if(s.points.empty()&&s.issue.isEmpty())s.issue="未提取到光条";
    }else s.issue=alignment::explanation(o.status);
    pending.erase(i);store(s);++total;
    // Keep recording raw profiles after a decision; later hand-stop frames
    // (including a missing final pose) must not erase its evidence window.
    if(scan.mode==SeamLine&&result.end)return;
    if(scan.frames.size()>=160)scan.frames.erase(scan.frames.begin());
    scan.frames.push_back(std::move(s));
    if(scan.mode==SeamLine||total%3==0||result.end||!scan.frames.back().issue.isEmpty())result=analyze(scan);
}
QString Monitor::summary()const{
    QString title=QString("轮廓 %1 / %2 · ").arg(result.matched).arg(scan.frames.size());
    if(failed)title="记录失败 · "+title;
    if(!scan.frames.empty()&&!scan.frames.back().issue.isEmpty())return title+scan.frames.back().issue;
    if(scan.mode==SeamLine&&result.end)
        return result.message+QString(" · 第 %1 帧判定 · XYZ ").arg(result.confirmationIndex)+xyz(result.end)+
            (failed?" · 记录失败":"");
    if(scan.mode==SeamLine&&(result.gapBlockedAt||result.throughBlockedAt))return title+result.message;
    if(scan.mode==SeamLine&&!result.selected.empty()&&result.selected.back().index==scan.frames.back().index){
        const auto &pick=result.selected.back();
        return title+(pick.recovered?"轮廓补选":"直线筛选")+QString(" · XYZ ")+xyz(pick.point);
    }
    return title+(result.message.isEmpty()?QString("等待稳定点"):result.message)+
        (result.end?" · XYZ "+xyz(result.end):QString());
}
bool Monitor::save(const QString &dir){
    if(file.isOpen())file.close();
    result=analyze(scan);
    if(dir.isEmpty()||failed||!total)return false;
    QSaveFile out(QDir(dir).filePath("corner_result.json"));
    const auto bytes=QJsonDocument(report(scan,result,scan.frames.back().index)).toJson();
    return out.open(QIODevice::WriteOnly)&&out.write(bytes)==bytes.size()&&out.commit();
}
static std::optional<P> parse(const QJsonValue &v){
    auto a=v.toArray();
    if(a.size()!=3||!a[0].isDouble()||!a[1].isDouble()||!a[2].isDouble())return {};
    return P(a[0].toDouble(),a[1].toDouble(),a[2].toDouble());
}
Scan recorded(const QString &folder){
    Scan scan;
    QFile in(QDir(folder).filePath("corner_profiles.jsonl"));
    if(!in.open(QIODevice::ReadOnly)){scan.error="未找到墙角轮廓记录";return scan;}
    const auto header=QJsonDocument::fromJson(in.readLine()).object();
    int mode=header["mode"].toInt();
    if(header["schema"]!="corner_1"||mode<Wall||mode>SeamLine){scan.error="轮廓格式无效";return scan;}
    scan.frame=header["frame"].toString();scan.source="实拍轮廓回放";scan.mode=Mode(mode);
    scan.target=parse(header["target"]);
    while(!in.atEnd()){
        auto row=QJsonDocument::fromJson(in.readLine()).object();
        Slice s;s.index=row["index"].toInt();s.id=row["id"].toInteger();
        if(s.index<1||(!scan.frames.empty()&&s.index<=scan.frames.back().index)||!row["points"].isArray()){
            scan.error="轮廓记录不完整或帧序异常";break;
        }
        s.arrival=row["arrival"].toBool();s.joint=parse(row["joint"]);s.issue=row["issue"].toString();
        for(auto v:row["points"].toArray())if(auto p=parse(v))s.points.push_back(*p);
        scan.frames.push_back(std::move(s));
    }
    if(scan.frames.empty())scan.error="无轮廓记录";
    if(scan.mode==SeamLine){
        QFile summary(QDir(folder).filePath("corner_result.json"));
        if(summary.open(QIODevice::ReadOnly)){
            const auto o=QJsonDocument::fromJson(summary.readAll()).object();
            if(o["mode"].toInt()==SeamLine&&o["frame"].toString()==scan.frame)
                scan.reviewIndex=o["confirmation_index"].toInt();
        }
    }
    return scan;
}
}
