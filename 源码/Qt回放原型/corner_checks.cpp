#include "corner_end.h"
#include "vertical_cloud.h"
#include "laser_regions.h"
#include <opencv2/imgproc.hpp>
#include <QTemporaryDir>
#include <QTextStream>
#include <stdexcept>

namespace {
using namespace corner;
void check(bool ok,const char *message){if(!ok)throw std::runtime_error(message);}

// Pinhole view of a moving synthetic light sheet. No measured joints or
// surface labels from the model are passed to the image detector.
Scan imageScan(Shape shape){
    auto model=simulate(shape,10,5,.5,false);
    const P axis(.8,.6,0),u(-.6,.8,0),h(0,0,1),zero(120,-80,35);
    const auto f=(u+h)/std::sqrt(2.),v=(u-h)/std::sqrt(2.);
    const P cx=std::cos(.45)*axis-std::sin(.45)*f,cz=std::sin(.45)*axis+std::cos(.45)*f;
    const P x=std::cos(.25)*cx+std::sin(.25)*v,y=-std::sin(.25)*cx+std::cos(.25)*v;
    P normal=axis-.8*(u+h);
    CameraCalibration cal{"synthetic",900,780,cv::Matx33d(6700,0,360,0,6700,390,0,0,1),{0,0,0,0,0},
        cv::Vec4d(normal.dot(x),normal.dot(y),normal.dot(cz),-300*normal.dot(cz)),HandEye{}};
    weld::LaserTracker tracker;
    weld::FitOptions opt{0,780,0,30,0,900};
    for(auto &row:model.frames){
        const P center=zero+(-36+(row.index-1)*.5)*axis;
        const P eyePoint=center-300*cz;
        eye::Pose pose=eye::Pose::eye();
        for(int j=0;j<3;++j){
            pose(j,0)=x[j];pose(j,1)=y[j];pose(j,2)=cz[j];pose(j,3)=eyePoint[j];
        }
        cv::Mat image(780,900,CV_8U,cv::Scalar(0));
        for(auto p:row.points){
            p-=eyePoint;
            cv::circle(image,{cvRound(360+6700*p.dot(x)/p.dot(cz)),cvRound(390+6700*p.dot(y)/p.dot(cz))},2,cv::Scalar(230),-1);
        }
        row.joint.reset();row.points.clear();
        auto detected=tracker.push(image,opt,true,row.index*.1,false).primary;
        if(detected.stable&&detected.fit.point){
            auto point=projectLaserPixel(cal,*detected.fit.point);
            if(point)row.joint=eye::toReference(*cal.eye,pose,0,QString(),{point->x,point->y,point->z});
        }
        row.points=vertical::project(ridges(image,opt),cal,pose);
    }
    return model;
}
}
void checkCorners(){
    using namespace corner;
    QTextStream out(stdout);
    for(double step:{.25,.5,1.,1.5,2.})for(auto shape:{Plain,SideHole,EndHole,Open,Blind,Incomplete}){
        auto line=simulate(shape,10,5,step);
        line.mode=SeamLine;
        auto result=analyze(line);
        if(shape==Open||shape==Blind||shape==Incomplete){
            check(!result.end,"no T endpoint on free, occluded or incomplete run");
            continue;
        }
        check(result.kind==(shape==SideHole?"side_hole":"line_corner")&&result.end&&
              cv::norm(*result.end-*line.truth)<.1+step*.6,"T endpoint kind and position");
        int at=result.confirmationIndex;
        check(at>=result.lastIndex&&!analyze(line,at-1).end,"T endpoint must not use future frames");
        line.frames.push_back({});
        auto stopped=analyze(line);
        check(stopped.end&&stopped.confirmationIndex==at&&cv::norm(*stopped.end-*result.end)<1e-5,
              "T endpoint lost on hand stop");
    }
    // A short last arm, followed by transverse strips. The apparent
    // direction of the first six observations is biased by startup jitter.
    Scan grazing;grazing.mode=SeamLine;
    P origin(800,-3400,-2000),axis(0,1,0),side(-1,0,0),up(0,0,1);
    for(int n=0;n<=36;++n){
        Slice f;f.id=f.index=n+1;
        P p=origin+axis*(1.25*n);
        if(n<33)f.joint=p+side*std::max(0.,.24-.04*n);
        if(n<=33){
            for(int j=0;j<=40;++j){
                f.points.push_back(p+side*(.1*j));
                if(n<33||j<21)f.points.push_back(p+up*(.1*j));
            }
        }else for(int j=0;j<=30;++j)
            f.points.push_back(origin+axis*(42.-.04*(4+7*(n-34)))+side*(4+.1*j)+up*(4+7*(n-34)));
        grazing.frames.push_back(std::move(f));
    }
    auto end=analyze(grazing);
    check(end.end&&end.lastIndex==34&&end.selected.back().recovered&&end.confirmationIndex==37&&
          cv::norm(*end.end-origin-42*axis)<.2,"grazing sweep and last short joint");
    const auto summary=report(grazing,end,37);
    check(summary["last_stable_index"].toInt()==33&&summary["last_selected_index"].toInt()==34&&
          summary["confirmation_index"].toInt()==37,"separate original, recovered and confirmation frames");
    check(!analyze(grazing,36).end,"two transverse slices insufficient");
    // A recorded confirmation must remain reviewable after its evidence
    // scrolls out of the live window, but cannot manufacture a new point.
    auto replay=grazing;
    replay.reviewIndex=end.confirmationIndex;
    for(int i=38;i<=220;++i){
        Slice tail;tail.index=i;tail.id=i;tail.issue="no pose";
        replay.frames.push_back(tail);
    }
    check(!analyze(replay,36).end&&!analyze(replay,37).evidenceCount,"replay lookahead");
    for(int i:{38,160,161,220}){
        auto held=analyze(replay,i);
        auto json=report(replay,held,i);
        check(held.end&&held.evidenceCount==37&&cv::norm(*held.end-*end.end)<1.e-6&&
              json["historical_review"].toBool()&&json["through_index"].toInt()==i&&
              json["confirmation_index"].toInt()==37&&json["analysis_only"].toBool()&&
              !json["motion_control"].toBool(),"historical T review and export");
    }
    replay.reviewIndex=38;
    check(!analyze(replay).end,"incorrect review hint");
    replay.reviewIndex=37;
    replay.frames[35].points.clear();
    check(!analyze(replay).end,"stale review without evidence");
    grazing.frames[35].issue="missing pose";
    check(!analyze(grazing).end,"do not bridge lost pose at T endpoint");
    out<<"T seam: 30 shape/step cases, short arm, transverse sweep and interruption passed"<<Qt::endl;
    for(bool noise:{false,true})for(bool continuing:{false,true}){
        auto conflict=simulateConflict(continuing,noise);
        conflict.truth.reset();conflict.demo=false;
        auto r=analyze(conflict);
        int blocked=continuing?r.throughBlockedAt:r.gapBlockedAt;
        check(blocked>0&&!r.end&&!r.confirmationIndex,"do not commit a conflicting B");
        auto event=analyze(conflict,blocked),early=analyze(conflict,blocked-1);
        check(!event.end&&!early.end&&!early.gapBlockedAt&&!early.throughBlockedAt,"causal B review");
        auto o=report(conflict,event,blocked);
        check(o[continuing?"b_blocked_by_continuation_index":"b_blocked_after_gap_index"].toInt()==blocked&&
              o["candidate_mm"].toArray().isEmpty()&&o["analysis_only"].toBool(),"export rejected B without coordinates");
    }
    for(auto shape:{Plain,EndHole}){
        auto t=simulate(shape,10,5,.5,false);t.mode=SeamLine;
        // One briefly obscured upright must not permanently suppress a real end.
        auto &f=t.frames[44];
        f.joint.reset();
        f.points.erase(std::remove_if(f.points.begin(),f.points.end(),[](P p){
            return p[2]-35>.16&&p[2]-35<2.25&&std::abs((p-P(120,-80,35)).dot(P(-.6,.8,0)))<.45;
        }),f.points.end());
        check(analyze(t,45).rim.size()==1,"temporary break was actually observed");
        auto r=analyze(t);
        check(r.kind=="line_corner"&&r.end&&cv::norm(*r.end-*t.truth)<.4,"recover B after two arms return");
    }
    auto holeScan=simulate(SideHole);holeScan.mode=SeamLine;
    auto a=analyze(holeScan);
    check(a.end&&a.kind=="side_hole"&&a.firstRimAt>a.lastIndex&&a.firstRimAt<a.confirmationIndex&&
          report(holeScan,a,a.confirmationIndex)["a_first_rim_index"].toInt()==a.firstRimAt,"A evidence");
    for(bool noise:{false,true}){
        auto s=simulateContinuation(true,noise);
        const auto r=analyze(s);
        check(r.end&&r.kind=="line_corner"&&r.confirmationIndex==36,"first geometric crossing");
        auto checkAt=[&](const Scan &test,int n){
            auto before=analyze(test,n);
            return reviewContinuation(test,before,test.frames[n-1].index);
        };
        auto later=checkAt(s,38);
        check(!checkAt(s,35).through&&!checkAt(s,36).through&&!checkAt(s,37).through&&later.through==38&&
              later.first==36&&later.observations==3&&later.firstMm<0&&later.throughMm>.65,"causal crossing review");
        auto exported=reviewReport(s,38),old=report(s,r,38);
        check(exported["status"]=="b_continuation_conflict"&&exported["candidate_mm"].toArray().isEmpty()&&
            exported["confirmation_index"].isNull()&&exported["b_original_index"].toInt()==36&&
            old["candidate_mm"].toArray().size()==3&&exported["b_original_geometry_mm"]==old["candidate_mm"]&&
            reviewReport(s,35)["candidate_mm"].toArray().isEmpty()&&reviewReport(s,37)==report(s,r,37)&&
            !exported["motion_control"].toBool()&&exported["analysis_only"].toBool(),
            "isolate only in the reviewed interval");
        auto stopped=s;stopped.frames.resize(38);
        for(int mode=0;mode<7;++mode){
            auto broken=stopped;auto &next=broken.frames[36];
            if(mode==0)next.issue="missing pose";
            if(mode==1)next.id+=9;
            if(mode==2)next.points.clear();
            if(mode==3)next.points={*r.end+r.along};
            if(mode==4)next.points=broken.frames[35].points;
            if(mode==5)for(auto &p:next.points)p+=r.lateral*2.;
            if(mode==6)for(auto &p:next.points)p+=r.along*4.;
            check(!checkAt(broken,38).through,"no bridging, extrapolation, reversal or duplicate evidence");
        }
        // A stationary pair of rays with only the brightest near-root samples
        // shifted along the seam must not count as further travel.
        auto jitter=stopped;
        jitter.frames[36].points=jitter.frames[37].points;
        for(auto &p:jitter.frames[36].points){
            if(cv::norm((p-*r.end).cross(r.along))<.38)p-=.25*r.along;
        }
        check(!checkAt(jitter,38).through,"moving spot without movement of either fitted intercept");
        auto offset=stopped;
        for(auto &f:offset.frames){f.index+=900;f.id+=65535-36;if(f.id>65535)f.id-=65535;}
        auto moved=analyze(offset);auto wrap=reviewContinuation(offset,moved,938);
        check(!reviewContinuation(offset,moved,937).through&&wrap.through==938&&wrap.shown==38,
              "review frame numbers and camera counter rollover");
        offset.reviewIndex=936;
        for(int i=0;i<170;++i){
            Slice f;f.index=939+i;f.id=3+i;f.issue="missing pose";offset.frames.push_back(f);
        }
        auto frozen=analyze(offset);
        check(frozen.evidenceCount==36&&frozen.confirmationIndex==936&&
              reviewContinuation(offset,frozen,1108).through==938,"review historical candidate and later evidence");
        auto floor=simulateContinuation(false,noise);
        auto original=analyze(floor);
        auto warn=reviewContinuation(floor,original,floor.frames.back().index);
        auto flagged=reviewReport(floor,floor.frames.back().index);
        check(original.end&&warn.floorAt&&warn.floorFrames>0&&!warn.through&&
            flagged["b_needs_review"].toBool()&&flagged["candidate_mm"].toArray().size()==3&&
            flagged["status"]=="line_corner","single extension is ambiguous");
        for(auto shape:{Plain,EndHole,SideHole}){
            auto control=simulate(shape,10,5,.5,noise);control.mode=SeamLine;
            auto g=analyze(control);auto through=control.frames.back().index;
            check(g.end&&reviewReport(control,through)==report(control,g,through),"preserve normal A/B evidence");
        }
    }
    out<<"T offline review passed: causal post-contact evidence, rollover, gaps, retained candidate"<<Qt::endl;
    out<<"T seam conflict, recovery and A evidence checks passed"<<Qt::endl;
    for(auto shape:{Plain,SideHole,EndHole,Open,Blind,Incomplete}){
        Scan s=simulate(shape);Result r=analyze(s);
        QString want=QStringList{"solid","side_hole","end_hole","free","unknown","unknown"}[int(shape)];
        check(r.kind==want,"corner classification");
        check(bool(r.end)==bool(s.truth),"corner candidate availability");
        if(s.truth)check(cv::norm(*s.truth-*r.end)<.8,"corner geometry");
        if(r.width)check(std::abs(r.width-10)<.8&&std::abs(r.height-5)<.8,"corner rim size");
        check(!analyze(s,5).end,"no premature detection");
        s.target=P(400,800,120);
        check(!analyze(s).end,"wrong rough endpoint");
        out<<"Corner "<<int(shape)<<" "<<r.kind<<" "<<r.width<<" "<<r.height<<" "<<r.wallFrames<<Qt::endl;
    }
    for(auto shape:{Plain,SideHole,EndHole}){
        auto s=imageScan(shape);
        auto r=analyze(s);
        check(r.kind==QStringList{"solid","side_hole","end_hole"}[int(shape)]&&r.end&&
            cv::norm(*r.end-*s.truth)<.8,"synthetic camera corner pipeline");
        out<<"Pinhole "<<int(shape)<<" "<<r.kind<<" "<<r.accepted<<" "<<r.wallFrames<<" "<<r.width<<" "<<r.height<<" "<<r.message<<Qt::endl;
    }
    for(double step:{.25,.5,1.,1.5})for(double width:{6.,10.,14.})for(auto side:{SideHole,EndHole}){
        auto scan=simulate(side,width,5,step);
        auto result=analyze(scan);
        check(result.kind==(side==SideHole?"side_hole":"end_hole")&&result.end&&
            std::abs(result.width-width)<=1.01,"corner width and scan step");
        out<<"Sweep "<<int(side)<<" "<<step<<" "<<width<<" "<<result.kind<<" "<<result.width<<Qt::endl;
    }
    for(auto shape:{Open,SideHole}){
        auto dropped=simulate(shape);
        const int size=int(dropped.frames.size());
        for(int i=size-3;i<size;++i)dropped.frames[i].points.clear();
        check(!analyze(dropped).end,"stale end after missing data");
    }
    auto broken=simulate(Open);
    broken.frames.back().id+=2;
    check(!analyze(broken).end,"free end after frame gap");
    QJsonObject path{{"weld_position",QJsonArray{0}},{"end_angle",QJsonArray{1}}};
    check(selectMode(0,path)==SeamLine&&selectMode(1,path)==Free&&selectMode(0,{})==Free&&
        selectMode(3,path)==Inspect&&selectMode(5,{})==SeamLine,"endpoint selection");
    auto s=simulate(SideHole);
    s.mode=Wall;
    auto result=analyze(s);
    check(result.kind=="wall"&&cv::norm(*result.wall-*result.end)<.001,"intersection only");
    QTemporaryDir dir;
    check(dir.isValid(),"corner temp");
    CameraCalibration cam{"synthetic",300,220,cv::Matx33d::eye(),{},cv::Vec4d(0,0,1,-400),HandEye{}};
    Monitor recorder(cam,-1,Inspect,{},false);
    recorder.add(dir.path(),1,{{.1,.25}});
    alignment::Output o;o.input.index=1;o.input.deviceId=7;o.status="ok";o.pose=eye::Pose::eye();o.base=P(1,2,3);
    recorder.matched(o);
    recorder.add(dir.path(),2,{});o.input.index=2;o.input.deviceId=8;o.status="gap";o.pose.reset();
    recorder.matched(o);check(recorder.save(dir.path()),"save corner session");
    auto saved=loadAnalysis(dir.path());
    check(saved.frames.size()==2&&saved.frames[0].joint&&saved.frames[0].points.size()==1&&
        saved.frames[1].points.empty()&&!saved.frames[1].issue.isEmpty(),"reload corner profiles");
    out<<"Corner checks passed"<<Qt::endl;
}
