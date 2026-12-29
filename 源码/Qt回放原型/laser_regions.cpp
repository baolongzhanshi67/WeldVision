#include "laser_regions.h"

#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <chrono>
#include <stdexcept>

namespace weld {
namespace {

struct Stripe {
    cv::Rect bounds;
    int baseX;
    double slope;
};

// Estimate the lower end of the bright upper stripe. The diagonal and its
// reflection below the seam are weaker and should not determine the split.
std::vector<Stripe> brightStripes(const cv::Mat &image, std::vector<cv::Point> *bends=nullptr,
                                  const cv::Mat &seedMask={},std::vector<cv::Point> *wideBends=nullptr)
{
    cv::Mat mask=seedMask;
    if(mask.empty()){
        double peak=0;
        cv::minMaxLoc(image,nullptr,&peak);
        cv::threshold(image,mask,std::max(45.0,peak*.6),255,cv::THRESH_BINARY);
    }
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask,contours,cv::RETR_EXTERNAL,cv::CHAIN_APPROX_SIMPLE);
    std::vector<Stripe> stripes;
    for (const auto &c:contours) {
        const auto r=cv::boundingRect(c);
        if (r.height<std::max(180,image.rows*12/100) || r.width>r.height*2 ||
            cv::contourArea(c)<(seedMask.empty()?1.5:.65)*r.height) continue;
        // Both branches can form one long contour. Its end may be hundreds
        // of rows past the joint. Use bends only as seeds for the two fits.
        if (bends) {
            // Specular glare can turn a single vertex into several tiny
            // contour edges. Also seed the search along the stripe midline.
            std::vector<cv::Point> mid,wideMid;
            std::vector<int> low(r.height,r.br().x),high(r.height,-1);
            for(size_t k=0;k<c.size();++k){
                auto a=c[k],b=c[(k+1)%c.size()];
                if(a.y>b.y)std::swap(a,b);
                for(int y=a.y;y<=b.y;++y){
                    const int x=a.x+(y-a.y)*(b.x-a.x)/std::max(1,b.y-a.y);
                    low[y-r.y]=std::min(low[y-r.y],x);
                    high[y-r.y]=std::max(high[y-r.y],x);
                }
            }
            for(int i=0;i<r.height;++i){
                const int w=high[i]-low[i]+1;
                if(w<=0)continue;
                const cv::Point p((low[i]+high[i])/2,i+r.y);
                if(w<=50)mid.push_back(p);
                if(wideBends && w<=144)wideMid.push_back(p);
            }
            std::vector<cv::Point> poly;
            const auto addBends=[&](const std::vector<cv::Point> &centers,std::vector<cv::Point> &out){
                if(centers.size()<=150)return;
                cv::approxPolyDP(centers,poly,6,false);
                for(size_t k=1;k+1<poly.size();++k){
                    const auto p=poly[k];
                    if(p.y-r.y<72 || r.br().y-p.y<72)continue;
                    if(std::none_of(out.begin(),out.end(),[p](cv::Point q){
                        return std::abs(p.x-q.x)<48 && std::abs(p.y-q.y)<48;
                    }))out.push_back(p);
                }
            };
            addBends(mid,*bends);
            if(wideBends && wideMid.size()>=mid.size()+30)addBends(wideMid,*wideBends);
            cv::approxPolyDP(c,poly,10,true);
            for (size_t i=0;i<poly.size();++i) {
                const auto p=poly[i];
                auto a=poly[(i+poly.size()-1)%poly.size()], b=poly[(i+1)%poly.size()];
                if (a.y>b.y) std::swap(a,b);
                if (p.y-a.y<65 || b.y-p.y<65) continue;
                const double top=double(p.x-a.x)/(p.y-a.y), bottom=double(b.x-p.x)/(b.y-p.y);
                if (std::abs(top)<.15 || std::abs(top)>1.7 ||
                    std::abs(std::atan(top)-std::atan(bottom))<.18) continue;
                if (std::none_of(bends->begin(),bends->end(),[p](cv::Point q){
                    return std::abs(p.x-q.x)<48 && std::abs(p.y-q.y)<48;
                })) bends->push_back(p);
            }
        }
        if (r.width>r.height*.8) continue;
        cv::Vec4f axis;
        cv::fitLine(c,axis,cv::DIST_L2,0,.01,.01);
        if (std::abs(axis[0])>.6*std::abs(axis[1])) continue;
        const double slope=axis[0]/axis[1];
        const double x=axis[2]+(r.br().y-axis[3])*slope;
        if (x<0 || x>=image.cols) continue;
        stripes.push_back({r,cvRound(x),slope});
    }
    return stripes;
}

// Find thin ridges relative to their own background. A saturated return on
// another plate must not set the threshold for the dim half of the stripe.
// Closing joins only short breaks in the proposal mask. Both line fits and
// all continuity tests below still use the unmodified image.
cv::Mat ridgeSeeds(const cv::Mat &image,double minimumPeak)
{
    cv::Mat background,contrast,mask;
    cv::blur(image,background,{41,1});
    cv::subtract(image,background,contrast);
    cv::compare(contrast,std::max(12.,minimumPeak*.60),mask,cv::CMP_GE);
    cv::Mat bright;
    cv::compare(image,minimumPeak,bright,cv::CMP_GE);
    cv::bitwise_and(mask,bright,mask);
    cv::morphologyEx(mask,mask,cv::MORPH_CLOSE,cv::getStructuringElement(cv::MORPH_RECT,{3,5}));
    return mask;
}

FitOptions centered(const cv::Mat &image,const FitOptions &seed,PixelPoint p)
{
    auto box=seed;
    const int dx=std::clamp((seed.endColumn-seed.firstColumn)/2,210,320);
    const int dy=std::clamp((seed.endRow-seed.firstRow)/2,230,400);
    const int x=cvRound(p.u),y=cvRound(p.v);
    box.firstColumn=std::max(0,x-dx);
    box.endColumn=std::min(image.cols,x+dx);
    box.firstRow=std::max(0,y-dy);
    box.endRow=std::min(image.rows,y+dy);
    return box;
}

double xAt(const Stripe &s,double row)
{
    return s.baseX+s.slope*(row-s.bounds.br().y);
}

// Work only inside the selected laser's search area. A broken line can
// yield vertically disjoint pieces. Only overlapping branches compete.
bool competing(const std::vector<Stripe> &lines)
{
    for(size_t i=0;i<lines.size();++i)for(size_t j=i+1;j<lines.size();++j){
        const auto &a=lines[i].bounds,&b=lines[j].bounds;
        if(std::min(a.br().y,b.br().y)-std::max(a.y,b.y)>=60)return true;
    }
    return false;
}
} // namespace

std::vector<LaserCandidate> laserCandidates(const cv::Mat &gray,double minimumPeak,bool findStart)
{
    std::vector<LaserCandidate> candidates;
    if(gray.empty() || gray.type()!=CV_8UC1)return candidates;
    std::vector<cv::Point> bends,wideBends;
    const auto stripes=brightStripes(gray,&bends,{},&wideBends);
    const auto propose=[&](int x,int y,bool bend,int halfWidth=320){
        const int radius=bend?std::clamp(gray.rows/6,200,320):360;
        FitOptions b{std::max(0,y-(bend?radius:540)),std::min(gray.rows,y+radius),0,minimumPeak,
                     std::max(0,x-halfWidth),std::min(gray.cols,x+halfWidth)};
        const auto fit=detectJoint(gray,b,findStart);
        if(!fit.point || std::abs(fit.point->u-x)>(bend?radius/4:190) ||
           std::abs(fit.point->v-y)>(bend?radius/4:360))return;
        b=centered(gray,b,*fit.point);
        b.firstRow=std::max(0,cvRound(fit.point->v)-368);
        b.endRow=std::min(gray.rows,cvRound(fit.point->v)+368);
        const auto check=detectJoint(gray,b,findStart);
        if(!check.point || std::abs(check.point->u-fit.point->u)>8 ||
           std::abs(check.point->v-fit.point->v)>8)return;
        const bool vertical=std::max(std::abs(check.lowerSlope),std::abs(fit.lowerSlope))<verticalSlopeTolerance;
        if(vertical ? check.upperSlope*fit.upperSlope<=0 : check.lowerSlope*fit.lowerSlope<=0)return;
        if(std::none_of(candidates.begin(),candidates.end(),[&](const auto &c){
            return std::abs(c.joint.u-check.point->u)<32 && std::abs(c.joint.v-check.point->v)<32;
        })) candidates.push_back({b,*check.point});
    };
    for(const auto &s:stripes) propose(s.baseX,s.bounds.br().y,false);
    const auto searchBends=[&](const std::vector<cv::Point> &seeds){
      for(const auto &p:seeds){
        if(std::any_of(candidates.begin(),candidates.end(),[&](const auto &c){
            return std::abs(c.joint.u-p.x)<32 && std::abs(c.joint.v-p.y)<32;
        }))continue;
        propose(p.x,p.y,true);
        // A broad window can pick the other laser near the top of a small frame.
        if(std::none_of(candidates.begin(),candidates.end(),[&](const auto &c){
            return std::abs(c.joint.u-p.x)<48 && std::abs(c.joint.v-p.y)<48;
        }))propose(p.x,p.y,true,180);
      }
    };
    searchBends(bends);
    // Proposals only. A wide contour still needs two independent fits
    // on the raw pixels, including the recentered verification.
    searchBends(wideBends);
    if(candidates.size()<2){
        std::vector<cv::Point> weakBends;
        brightStripes(gray,&weakBends,ridgeSeeds(gray,minimumPeak));
        searchBends(weakBends);
        // A high peak setting may fragment the proposal mask before it
        // reaches the bend. Use the default contrast to locate it only.
        // Both raw-image fits must still meet the requested minimumPeak.
        if(minimumPeak>24 && candidates.size()<2){
            std::vector<cv::Point> hints;
            brightStripes(gray,&hints,ridgeSeeds(gray,24));
            searchBends(hints);
        }
    }
    if(findStart && candidates.size()<2){
        // A nearly horizontal arm may never seed a row-wise search. Check
        // each image half independently, then verify in the displayed box.
        for(int half:{0,1}){
            FitOptions area{0,gray.rows,0,minimumPeak,half*gray.cols/2,(half+1)*gray.cols/2};
            if(std::any_of(candidates.begin(),candidates.end(),[&](const auto &c){
                return c.joint.u>=area.firstColumn && c.joint.u<area.endColumn;
            }))continue;
            const auto seed=crossAxisStart(gray,area);
            if(!seed.point)continue;
            const auto b=centered(gray,area,*seed.point);
            const auto check=LaserTracker{}.push(gray,b,false,0,true);
            const auto &pt=check.primary.fit.point;
            if(pt && std::hypot(pt->u-seed.point->u,pt->v-seed.point->v)<8)
                candidates.push_back({b,*pt});
        }
    }
    std::sort(candidates.begin(),candidates.end(),[](const auto &a,const auto &b){return a.joint.u<b.joint.u;});
    return candidates;
}

FrameSearch LaserTracker::push(const cv::Mat &gray,const FitOptions &seed,bool adjacent,double seconds,bool findStart)
{
    const auto begin=std::chrono::steady_clock::now();
    FrameSearch result;
    if(!seed.endColumn){
        // Row-only legacy recordings have no laser assignment.
        result.primary=primary.push(gray,seed,adjacent,seconds,!findStart);
    }else{
        if(gray.type()!=CV_8UC1 || seed.firstColumn<0 || seed.firstColumn>=seed.endColumn ||
           seed.endColumn>gray.cols || seed.firstRow<0 || seed.firstRow>=seed.endRow || seed.endRow>gray.rows)
            throw std::invalid_argument("激光选区超出图像范围。");
        auto box=window.value_or(seed);
        const auto roi=[](const FitOptions &b){
            return cv::Rect(b.firstColumn,b.firstRow,b.endColumn-b.firstColumn,b.endRow-b.firstRow);
        };
        auto stripes=brightStripes(gray(roi(box)));
        // A wide imported selection can contain a second bright stripe. Narrow
        // it only if the selected center clearly singles out one branch.
        if(competing(stripes)){
            const double center=lastJoint?lastJoint->u:(box.firstColumn+box.endColumn)*.5;
            const auto distance=[&](const Stripe &s){
                return std::abs(box.firstColumn+(lastJoint?xAt(s,lastJoint->v-box.firstRow):s.baseX)-center);
            };
            std::sort(stripes.begin(),stripes.end(),[&](const Stripe &a,const Stripe &b){return distance(a)<distance(b);});
            const double gap=distance(stripes[1])-distance(stripes[0]);
            if(gap>80 && distance(stripes[0])<=(lastJoint?100:260)){
                const int x=box.firstColumn+stripes.front().baseX;
                const int radius=std::clamp(std::abs(stripes.front().baseX-stripes[1].baseX)/2,140,300);
                box.firstColumn=std::max(box.firstColumn,x-radius);
                box.endColumn=std::min(box.endColumn,x+radius);
                stripes=brightStripes(gray(roi(box)));
            }
        }
        bool ambiguous=competing(stripes);
        // Trial searches cannot advance stability, loss counters or direction twice.
        auto trial=primary;
        TrackingSample sample;
        const bool fresh=findStart && adjacent && seconds>lastJointTime && seconds-lastJointTime<=.35;
        if(!ambiguous)sample=trial.push(gray,box,adjacent,seconds,!findStart,fresh?lastJoint:std::nullopt);
        // Reacquire a large displacement only from a verified direction and
        // geometry. Never assign a distant lone line by its order in the image.
        if(lastJoint && direction && !sample.fit.point && stripes.empty() && adjacent){
            const int x=cvRound(lastJoint->u),y=cvRound(lastJoint->v);
            const auto area=cv::Rect(x-680,y-840,1360,1680)&cv::Rect(0,0,gray.cols,gray.rows);
            for(const auto &line:brightStripes(gray(area))){
                const PixelPoint pos{double(area.x+line.baseX),double(area.y+line.bounds.br().y)};
                if(std::abs(pos.u-x)>630 || std::abs(pos.v-y)>650)continue;
                auto candidate=centered(gray,seed,pos);
                candidate.firstRow=std::max(0,int(pos.v)-540);
                if(competing(brightStripes(gray(roi(candidate)))))continue;
                auto retry=primary;
                auto r=retry.push(gray,candidate,adjacent,seconds,!findStart);
                const auto &p=r.fit.point;
                if(!p || r.fit.lowerSlope*direction<=0 || std::abs(r.fit.upperSlope-lastSlope)>.15 ||
                   std::abs(p->u-pos.u)>160 || std::abs(p->u-x)>600 || std::abs(p->v-y)>500) continue;
                if(sample.fit.point){ambiguous=true;break;}
                trial=std::move(retry);
                sample=std::move(r);
                sample.scope="retry";
            }
        }
        if(ambiguous || (!sample.fit.point && stripes.empty() && sample.fit.stripeRows<60)){
            result.regions="hold";
            result.primary=primary.missing(box,adjacent,seconds);
            stripeX.reset();
        }else{
            primary=std::move(trial);
            result.primary=std::move(sample);
            result.regions=findStart?"start_only":"track_only";
            const auto &fit=result.primary.fit;
            if(fit.point){
                const auto &p=*fit.point;
                if(p.u<seed.firstColumn || p.u>=seed.endColumn || p.v<seed.firstRow || p.v>=seed.endRow)
                    result.regions="outside";
                window=centered(gray,seed,p);
                lastJoint=p;
                lastJointTime=seconds;
                stripeX.reset();
                if(result.primary.stable){direction=fit.lockedDirection;lastSlope=fit.upperSlope;}
            }else if(!lastJoint && stripes.size()==1){
                // Before the seam appears, follow displacement of the stripe
                // at a fixed row, without inventing a joint or moving the baseline.
                const double x=box.firstColumn+xAt(stripes.front(),(box.endRow-box.firstRow)*.5);
                if(stripeX && adjacent && std::abs(x-*stripeX)<=80){
                    const int shift=std::clamp(cvRound(x-*stripeX),-box.firstColumn,gray.cols-box.endColumn);
                    box.firstColumn+=shift;
                    box.endColumn+=shift;
                    window=box;
                }
                stripeX=x;
            }else stripeX.reset();
        }
    }
    result.milliseconds=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count();
    return result;
}
} // namespace weld
