#include "laser_regions.h"

#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>

namespace weld {
namespace {

struct Stripe {
    cv::Rect bounds;
    int baseX;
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
        stripes.push_back({r,cvRound(x)});
    }
    return stripes;
}

} // namespace

RegionProposal proposeLaserRegions(const cv::Mat &image, std::array<double,2> minimumPeaks)
{
    if (image.empty() || image.type()!=CV_8UC1) return {};
    auto stripes=brightStripes(image);
    if (stripes.size()<2) return {};
    if (stripes.size()>2) return {RegionStatus::Ambiguous};
    if (stripes[0].baseX>stripes[1].baseX) std::swap(stripes[0],stripes[1]);
    const auto &a=stripes[0].bounds, &b=stripes[1].bounds;
    // One laser on two surfaces can produce two disconnected bright segments.
    const int overlap=std::min(a.br().y,b.br().y)-std::max(a.y,b.y);
    if (overlap<std::min(a.height,b.height)/2 ||
        stripes[1].baseX-stripes[0].baseX<320) return {RegionStatus::Ambiguous};
    const int split=(stripes[0].baseX+stripes[1].baseX)/2;
    const int dx=std::max(280,image.cols/5);
    const int dy=std::max(220,image.rows*18/100);
    RegionProposal proposal;
    for (int i=0;i<2;++i) {
        const int x=stripes[i].baseX, y=stripes[i].bounds.br().y;
        FitOptions box{std::max(0,y-dy*3/2), std::min(image.rows,y+dy),0,minimumPeaks[i],
                             std::max(i?split:0,x-dx),std::min(i?image.cols:split,x+dx)};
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

} // namespace weld
