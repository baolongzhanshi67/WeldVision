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
std::vector<Stripe> brightStripes(const cv::Mat &image)
{
    double peak = 0;
    cv::minMaxLoc(image,nullptr,&peak);
    cv::Mat mask;
    cv::threshold(image,mask,std::max(45.0,peak*.6),255,cv::THRESH_BINARY);
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask,contours,cv::RETR_EXTERNAL,cv::CHAIN_APPROX_SIMPLE);
    std::vector<Stripe> stripes;
    for (const auto &c:contours) {
        const auto r=cv::boundingRect(c);
        if (r.height<std::max(180,image.rows*12/100) || r.width>r.height*.8 ||
            cv::contourArea(c)<1.5*r.height) continue;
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

RegionStatus identifyPair(std::vector<Stripe> &stripes)
{
    if (stripes.size()<2) return RegionStatus::Missing;
    if (stripes.size()>2) return RegionStatus::Ambiguous;
    if (stripes[0].baseX>stripes[1].baseX) std::swap(stripes[0],stripes[1]);
    const auto &a=stripes[0].bounds, &b=stripes[1].bounds;
    // One laser on two surfaces can produce two disconnected bright segments.
    const int overlap=std::min(a.br().y,b.br().y)-std::max(a.y,b.y);
    if (overlap<std::min(a.height,b.height)/2 ||
        stripes[1].baseX-stripes[0].baseX<320) return RegionStatus::Ambiguous;
    // A crossing inside the common upper span makes left/right assignment unsafe.
    for (int y : {std::max(a.y,b.y),std::min(a.br().y,b.br().y)}) {
        const auto xAt=[&](int i){return stripes[i].baseX+stripes[i].slope*(y-stripes[i].bounds.br().y);};
        if (xAt(1)-xAt(0)<80) return RegionStatus::Ambiguous;
    }
    return RegionStatus::Found;
}

// Two pieces of one stripe may lie on different surfaces. Reject competing
// upper branches in the active window only if their vertical spans overlap.
bool competingBranches(const std::vector<Stripe> &stripes,const FitOptions &box)
{
    for (size_t i=0;i<stripes.size();++i) {
        const auto &a=stripes[i];
        for(size_t j=i+1;j<stripes.size();++j) {
            const auto &b=stripes[j];
            const int top=std::max({a.bounds.y,b.bounds.y,box.firstRow});
            const int bottom=std::min({a.bounds.br().y,b.bounds.br().y,box.endRow});
            if (bottom-top<60) continue;
            const auto inBox=[&](const Stripe &s,int y) {
                const double x=s.baseX+s.slope*(y-s.bounds.br().y);
                return x>=box.firstColumn && x<box.endColumn;
            };
            for(int y:{top,(top+bottom)/2,bottom-1})
                if(inBox(a,y)&&inBox(b,y))return true;
        }
    }
    return false;
}

// A missing auxiliary line must not reset the tracking gate. Use only a
// stripe supported inside the last verified tracking window, never the
// nearest stripe elsewhere. Disjoint fragments can belong to one laser.
bool visibleBranch(const std::vector<Stripe> &stripes,const FitOptions &box)
{
    for (const auto &s:stripes) {
        const int top=std::max(s.bounds.y,box.firstRow);
        const int bottom=std::min(s.bounds.br().y,box.endRow);
        if (bottom-top<60) continue;
        const double x=s.baseX+s.slope*((top+bottom)*.5-s.bounds.br().y);
        if (x>=box.firstColumn && x<box.endColumn) return true;
    }
    return false;
}

FitOptions workingBox(const cv::Mat &image,const std::vector<Stripe> &stripes,int i,double peak)
{
    const int split=(stripes[0].baseX+stripes[1].baseX)/2;
    const int dx=std::max(280,image.cols/5);
    const int dy=std::max(220,image.rows*18/100);
    const int x=stripes[i].baseX, y=stripes[i].bounds.br().y;
    return {std::max(0,y-dy*3/2),std::min(image.rows,y+dy),0,peak,
            std::max(i?split:0,x-dx),std::min(i?image.cols:split,x+dx)};
}

} // namespace

RegionProposal proposeLaserRegions(const cv::Mat &image, std::array<double,2> minimumPeaks)
{
    if (image.empty() || image.type()!=CV_8UC1) return {};
    auto stripes=brightStripes(image);
    const auto status=identifyPair(stripes);
    if(status!=RegionStatus::Found)return {status};
    const int dx=std::max(280,image.cols/5);
    const int dy=std::max(220,image.rows*18/100);
    RegionProposal proposal;
    for (int i=0;i<2;++i) {
        const int x=stripes[i].baseX, y=stripes[i].bounds.br().y;
        auto box=workingBox(image,stripes,i,minimumPeaks[i]);
        const auto fit=detectJoint(image,box);
        if (!fit.point || std::abs(fit.point->u-x)>dx*.40 || std::abs(fit.point->v-y)>dy ||
            fit.point->u-box.firstColumn<32 || box.endColumn-fit.point->u<32 ||
            fit.point->v-box.firstRow<85 || box.endRow-fit.point->v<117)
            return {RegionStatus::Unverified};
        // Saturation or a reflection can extend the bright core below the seam.
        // Center the reusable band on the verified fold, not the last bright row.
        const int center=cvRound(fit.point->v);
        box.firstRow=std::max(0,center-dy);
        box.endRow=std::min(image.rows,center+dy);
        const auto finalFit=detectJoint(image,box);
        if (!finalFit.point || std::abs(finalFit.point->u-fit.point->u)>8 ||
            std::abs(finalFit.point->v-fit.point->v)>8 || finalFit.lowerSlope*fit.lowerSlope<=0)
            return {RegionStatus::Unverified};
        proposal.boxes[i]=box;
        proposal.joints[i]=*finalFit.point;
    }
    proposal.status=RegionStatus::Found;
    return proposal;
}

FrameSearch LaserTracker::push(const cv::Mat &gray,const FitOptions &seed,
                              const std::optional<FitOptions> &other,bool adjacent,double seconds,bool findStart)
{
    const auto begin=std::chrono::steady_clock::now();
    FrameSearch result;
    // Only horizontally separated calibration boxes establish left/right identity.
    const bool paired=other && seed.endColumn && other->endColumn &&
        (seed.endColumn<=other->firstColumn || other->endColumn<=seed.firstColumn);
    if (!paired) {
        result.primary=primary.push(gray,seed,adjacent,seconds,!findStart);
        if(other && !findStart) result.other=secondary.push(gray,*other,adjacent,seconds);
    } else {
        const auto valid=[&](const FitOptions &b){
            return b.firstColumn>=0 && b.firstColumn<b.endColumn && b.endColumn<=gray.cols &&
                   b.firstRow>=0 && b.firstRow<b.endRow && b.endRow<=gray.rows;
        };
        if(!valid(seed)||!valid(*other)) throw std::invalid_argument("双线选区超出图像范围。");
        auto stripes=brightStripes(gray);
        if(identifyPair(stripes)!=RegionStatus::Found) {
            const auto &active=lastBoxes?(*lastBoxes)[0]:seed;
            const auto &inactive=lastBoxes?(*lastBoxes)[1]:*other;
            result.other=secondary.missing(inactive,adjacent,seconds);
            const bool clear=!competingBranches(stripes,active);
            if (findStart && clear) {
                result.regions="start_only";
                result.primary=primary.push(gray,active,adjacent,seconds,false);
            } else if (!findStart && clear && visibleBranch(stripes,active)) {
                result.regions="track_only";
                // A saturated stripe can bend near the seam or break into pieces
                // on different surfaces. Use the joint's own local support and
                // direction checks rather than extrapolating a distant segment.
                result.primary=primary.push(gray,active,adjacent,seconds,true);
            } else {
                result.regions="hold";
                result.primary=primary.missing(active,adjacent,seconds);
            }
        } else {
            const int side=seed.firstColumn < other->firstColumn ? 0 : 1;
            std::array<FitOptions,2> fullBoxes;
            const auto follow=[&](int i,const FitOptions &reference,AdaptiveTracker &tracker) {
                auto box=workingBox(gray,stripes,i,reference.minPeak);
                box.lowerSlopeSign=reference.lowerSlopeSign;
                fullBoxes[i]=box;
                PixelPoint base{double(stripes[i].baseX),double(stripes[i].bounds.br().y)};
                return tracker.push(gray,box,adjacent,seconds,!findStart,base,stripes[i].slope);
            };
            result.primary=follow(side,seed,primary);
            result.other=follow(1-side,*other,secondary);
            const auto outside=[](const TrackingSample &s,const FitOptions &roi) {
                const auto &p=s.fit.point;
                return p && (p->u<roi.firstColumn || p->u>=roi.endColumn ||
                             p->v<roi.firstRow || p->v>=roi.endRow);
            };
            result.regions=outside(result.primary,seed)||outside(*result.other,*other)?"outside":"follow";
            // Keep the complete windows for recovery, not the temporary local crop.
            if (result.primary.fit.point)
                lastBoxes=std::array<FitOptions,2>{fullBoxes[side],fullBoxes[1-side]};
        }
    }
    result.milliseconds=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count();
    return result;
}

} // namespace weld
