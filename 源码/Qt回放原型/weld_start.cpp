#include "weld_start.h"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <chrono>
#include <limits>
#include <stdexcept>
#include <vector>

namespace weld {
namespace {

constexpr int stableFrameCount = 3;
constexpr double timeTolerance = 1e-9;
constexpr double stablePixels = 3;

double roundPixels(double value)
{
    return std::round(value * 1000) / 1000;
}

double median(std::vector<double> values)
{
    auto middle = values.begin() + values.size() / 2;
    std::nth_element(values.begin(), middle, values.end());
    if (values.size() % 2 != 0)
        return *middle;
    return (*middle + *std::max_element(values.begin(), middle)) / 2;
}

std::vector<PixelPoint> stripeProfile(const cv::Mat &gray, const FitOptions &options)
{
    cv::Mat blurred;
    cv::GaussianBlur(gray, blurred, {3, 3}, 0);
    std::vector<PixelPoint> points;
    for (int y = options.firstRow; y < options.endRow; ++y) {
        const auto *row = blurred.ptr<unsigned char>(y);
        const auto *maximum = std::max_element(row, row + gray.cols);
        const int x = static_cast<int>(maximum - row);
        if (*maximum < options.minPeak || x < 4 || x >= gray.cols - 4)
            continue;
        const double threshold = std::max(6.0, *maximum * 0.30);
        int left = x;
        int right = x + 1;
        while (left > 0 && row[left - 1] >= threshold)
            --left;
        while (right < gray.cols && row[right] >= threshold)
            ++right;
        if (right - left > 50 || right - left < 2 || left <= 1 || right >= gray.cols - 1)
            continue;
        double weightedX = 0;
        double weightSum = 0;
        for (int column = left; column < right; ++column) {
            const int intensity = std::max(0, row[column] - 3);
            const int weight = intensity * intensity;
            weightedX += weight * column;
            weightSum += weight;
        }
        if (weightSum > 0)
            points.push_back({weightedX / weightSum, static_cast<double>(y)});
    }
    return points;
}

struct Line
{
    double slope;
    double intercept;
    double rmse = 0;
    double coverage = 0;

    double residual(const PixelPoint &point) const
    {
        return point.u - (slope * point.v + intercept);
    }
};

using PointIterator = std::vector<PixelPoint>::const_iterator;

Line leastSquares(PointIterator first, const std::vector<int> &indices)
{
    // The degree-one fit uses v as the predictor and u as the measured value.
    double meanV = 0;
    double meanU = 0;
    for (int index : indices) {
        meanV += first[index].v;
        meanU += first[index].u;
    }
    meanV /= indices.size();
    meanU /= indices.size();
    double variance = 0;
    double covariance = 0;
    for (int index : indices) {
        const auto &point = first[index];
        const double dv = point.v - meanV;
        variance += dv * dv;
        covariance += dv * (point.u - meanU);
    }
    const double slope = covariance / variance;
    return {slope, meanU - slope * meanV};
}

std::optional<Line> fitLine(PointIterator first, PointIterator last)
{
    const int count = static_cast<int>(last - first);
    if (count < 45 || (last - 1)->v - first->v < 60)
        return std::nullopt;
    std::vector<int> inliers;
    inliers.reserve(count);
    for (int i = 0; i < count; ++i)
        inliers.push_back(i);

    std::vector<double> residuals;
    residuals.reserve(count);
    std::vector<int> next;
    next.reserve(count);
    for (int iteration = 0; iteration < 4; ++iteration) {
        if (inliers.size() < 35)
            return std::nullopt;
        const Line line = leastSquares(first, inliers);
        residuals.clear();
        for (int index : inliers)
            residuals.push_back(line.residual(first[index]));
        const double center = median(residuals);
        for (double &residual : residuals)
            residual = std::abs(residual - center);
        const double limit = std::max(1.5, 3.5 * 1.4826 * median(residuals));

        next.clear();
        for (int i = 0; i < count; ++i) {
            if (std::abs(line.residual(first[i])) < limit)
                next.push_back(i);
        }
        if (inliers == next)
            break;
        inliers.swap(next);
    }

    if (inliers.size() < 45 || first[inliers.back()].v - first[inliers.front()].v < 60)
        return std::nullopt;
    Line line = leastSquares(first, inliers);
    double squaredError = 0;
    for (int index : inliers) {
        const double residual = line.residual(first[index]);
        squaredError += residual * residual;
    }
    line.rmse = std::sqrt(squaredError / inliers.size());
    line.coverage = static_cast<double>(inliers.size()) / count;
    return line;
}

int localSupport(const std::vector<PixelPoint> &points, const Line &line, double low, double high)
{
    return static_cast<int>(std::count_if(points.begin(), points.end(), [&](const PixelPoint &point) {
        return point.v >= low && point.v <= high && std::abs(line.residual(point)) <= 3;
    }));
}

double meanAt(const unsigned char *row, int x)
{
    return (row[x - 1] + row[x] + row[x + 1]) / 3.0;
}

// A steep stripe can turn towards vertical without changing the sign of dx/dy.
// Demand a continuous single ridge through the joint. A fork can otherwise
// look like a perfectly fitted pair when the brightest pixel picks one arm.
bool clearTiltedJoint(const cv::Mat &image, const FitOptions &box,
                      const Line &upper, const Line &lower, double v, int glare=0)
{
    int near[2]{}, supported[2]{}, competing[2]{};
    for (int side : {0,1}) {
        const Line &line = side ? lower : upper;
        for (int d=1; d<=64+glare; ++d) {
            const int y=cvRound(v)+(side ? d : -d);
            if (y<box.firstRow || y>=box.endRow) continue;
            const int x=cvRound(line.slope*y+line.intercept);
            if (x<4 || x+4>=image.cols) continue;
            const auto row=image.ptr<unsigned char>(y);
            const int level=*std::max_element(row+x-4,row+x+5);
            if (level<box.minPeak) continue;
            ++supported[side];
            if (d<=16) ++near[side];
            const double cut=std::max(box.minPeak,level*.65);
            int runs=0, width=0;
            for (int i=std::max(0,x-150); i<std::min(image.cols,x+151); ++i) {
                width=row[i]>=cut ? width+1 : 0;
                if (width==3) ++runs;
            }
            if (d>glare && runs>1) ++competing[side];
        }
        if (near[side]<12 || supported[side]<55+glare || competing[side]>=12) return false;
    }
    return true;
}

// Veto an upper edge only when a continuous ridge visibly departs from
// the fitted lower ray. Look beyond the ROI for this veto, never to report
// a point outside it. A dark end alone is not evidence of another turn.
bool secondTurn(const cv::Mat &gray, PixelPoint p, double slope, double minPeak)
{
    const int length=std::clamp(gray.rows/3,200,800);
    int off=0,on=0;
    for(int d=32;d<=length;d+=3){
        const int y=cvRound(p.v)+d,x=cvRound(p.u+d*slope);
        const int radius=6+d/60;
        if(y>=gray.rows || x<radius || x+radius>=gray.cols)break;
        const auto row=gray.ptr<uchar>(y);
        if(*std::max_element(row+x-radius,row+x+radius+1)>=minPeak){
            ++on;off=0;
        }else if(on>=15){
            const int side=radius+32;
            if(*std::max_element(row+std::max(0,x-side),row+std::min(gray.cols,x+side+1))>=minPeak){
                if(++off>=9)return true;
            }else break;
        }
    }
    return false;
}

// A stripe may bend at the top edge of a plate and then again at the
// fillet. Estimate each arm locally, excluding the glare at the vertex.
// Near a vertical lower arm the sign of dx/dy is not a useful constraint.
// Verify the inclined upper arm in both the profile and the intensity data.
JointFit inclinedCorner(const cv::Mat &gray, const cv::Mat &image, const FitOptions &box,
                        const std::vector<PixelPoint> &points)
{
    JointFit best;
    if(!box.endColumn || points.size()<130)return best;
    auto at=[&](double y){
        return std::lower_bound(points.begin(),points.end(),y,
               [](const PixelPoint &p,double row){return p.v<row;});
    };
    double bestScore=-1.;
    // Longer windows help on the original sensor image. Shorter windows keep
    // the top edge out of the fit on a resized preview.
    for(int span:{92,156,236}){
        const int skip=span/5;
        if(box.endRow-box.firstRow<2*span-24)break;
        for(int y=box.firstRow+span-12;y<box.endRow-span+12;y+=6){
            const auto first=at(y-span),last=at(y+span+1);
            const auto upEnd=at(y-skip),loBegin=at(y+skip+1);
            const int need=(span-skip)*4/5;
            if(upEnd-first<need || last-loBegin<need)continue;
            // Reject straight lines cheaply before the robust fits.
            const auto slope=[](PointIterator a,PointIterator b){
                const auto &p=a[4],&q=b[-5];
                return (q.u-p.u)/(q.v-p.v);
            };
            const auto a=slope(first,upEnd),b=slope(loBegin,last);
            if(std::abs(a-b)<.085 || std::abs(a)<.16)continue;
            const auto top=fitLine(first,upEnd),bottom=fitLine(loBegin,last);
            if(!top || !bottom || std::min(top->coverage,bottom->coverage)<.83)continue;
            const auto m=top->slope,n=bottom->slope;
            const bool upright=std::abs(n)<=.25 && std::abs(m)>.18;
            if(!upright && (m*n<=0 || std::min(std::abs(m),std::abs(n))<.25))continue;
            if(std::max(std::abs(m),std::abs(n))>1.5 || box.lowerSlopeSign*n<0)continue;
            const double angle=std::abs(std::atan(m)-std::atan(n))*180/CV_PI;
            if(angle<6 || angle>(upright?65:24))continue;
            const double error=std::max(top->rmse,bottom->rmse);
            if(error>std::min(1.35,span*.009) || std::abs(m-n)*span<12*error)continue;
            const double v=(bottom->intercept-top->intercept)/(m-n),u=m*v+top->intercept;
            if(std::abs(v-y)>skip*.8 || u<12 || u>=image.cols-12)continue;
            const int above=localSupport(points,*top,v-64,v-13);
            const int below=localSupport(points,*bottom,v+13,v+64);
            // On high-resolution frames glare can spread well past the
            // vertex. Still require a continuous ridge through it, and
            // check both arms for branching over 64 rows outside it.
            const int margin=std::min(cvRound(v)-box.firstRow,box.endRow-1-cvRound(v));
            const int glare=std::clamp(gray.rows/22,0,std::max(0,margin-64));
            if(std::min(above,below)<25 || !clearTiltedJoint(image,box,*top,*bottom,v,glare))continue;
            if(secondTurn(gray,{u+box.firstColumn,v},n,box.minPeak))continue;
            // The arm on the base should continue beyond the fitting window.
            // An upper-edge fit usually runs into a second bend below it.
            int count=0,hits=0;
            for(auto it=at(v+65);it!=points.end() && it->v<=v+3*span;++it){
                if(it->v>=box.endRow)break;
                const double x=n*it->v+bottom->intercept;
                if(x<4 || x>=image.cols-4)break;
                ++count;
                if(std::abs(bottom->residual(*it))<3+.012*(it->v-v))++hits;
            }
            if(count>=35 && hits<.84*count)continue;
            const double score=hits*.015+span*.004+top->coverage+bottom->coverage
                              -top->rmse-bottom->rmse-.015*std::abs(y-v);
            if(score<=bestScore)continue;
            bestScore=score;
            best.point=PixelPoint{roundPixels(u+box.firstColumn),roundPixels(v)};
            best.reason="";
            best.stripeRows=int(points.size());
            best.structuralCandidates=1;
            best.upperSlope=m;best.lowerSlope=n;
            best.upperSupport=above;best.lowerSupport=below;
            best.angleDeg=roundPixels(angle);
            best.maxFitRmse=roundPixels(error);
        }
    }
    return best;
}


// A weaker, nearly upright branch below the corner may be hidden by a
// brighter reflection. Check for an independent ridge through the same
// vertex, separated by a dark gap. A broad bright stripe alone is not a fork.
bool forkBelow(const cv::Mat &gray,const FitOptions &box,const JointFit &fit)
{
    if(!fit.point || !box.endColumn || std::abs(fit.upperSlope)<.18)return false;
    // On a conventional diagonal a faint reflection across the steel face
    // is common. Extend the fork check only for the new upright geometry.
    const bool upright=std::abs(fit.lowerSlope)<=.25;
    if(!upright && (fit.angleDeg<15 || fit.upperSlope*fit.lowerSlope>=0))return false;
    const int y0=cvRound(fit.point->v);
    for(int k=-24;k<=24;++k){
        const double slope=k*.05;
        if(!upright && std::abs(slope)>.25)continue;
        if(std::abs(slope-fit.lowerSlope)<.30)continue;
        int hits=0;
        for(int d=28;d<=92;d+=2){
            const int y=y0+d;
            if(y>=box.endRow)break;
            const int x=cvRound(fit.point->u+slope*d);
            const int center=cvRound(fit.point->u+(slope+fit.lowerSlope)*.5*d);
            if(x-2<box.firstColumn || x+2>=box.endColumn ||
               center<box.firstColumn || center>=box.endColumn)continue;
            const auto row=gray.ptr<uchar>(y);
            const int peak=*std::max_element(row+x-2,row+x+3);
            if(peak>=std::max(36.,box.minPeak) && row[center]<peak*.4 && ++hits>=26)
                return true;
        }
    }
    return false;
}

JointFit detectBoxedJoint(const cv::Mat &roi, const FitOptions &options, JointFit result)
{
    constexpr int upperSpan = 85;
    constexpr int firstSample = 24;
    constexpr int lastSample = 116;
    constexpr int sampleStep = 4;
    if (roi.rows <= upperSpan + lastSample)
        return result;

    cv::Mat blurred;
    cv::GaussianBlur(roi, blurred, {3, 3}, 0);
    std::vector<PixelPoint> brightCore;
    brightCore.reserve(roi.rows);
    for (int y = 0; y < roi.rows; ++y) {
        const auto *row = blurred.ptr<unsigned char>(y);
        const auto *peak = std::max_element(row, row + roi.cols);
        if (*peak < options.minPeak)
            continue;
        // Use the bright core so the center of a saturated stripe includes its entire plateau.
        const double cutoff = std::max(options.minPeak, 0.88 * *peak);
        int left = static_cast<int>(peak - row);
        int right = left;
        while (left > 0 && row[left - 1] >= cutoff)
            --left;
        while (right + 1 < roi.cols && row[right + 1] >= cutoff)
            ++right;
        if (left > 1 && right < roi.cols - 2 && right > left && right - left < 60)
            brightCore.push_back({(left + right) / 2.0, static_cast<double>(y)});
    }

    const auto beforeRow = [&](int y) {
        return std::lower_bound(brightCore.cbegin(), brightCore.cend(), y,
                                [](const PixelPoint &point, int row) { return point.v < row; });
    };
    const double minContrast = std::max(4.0, options.minPeak * 0.20);
    // Share the blur, stripe extraction and upper fit for both alternatives.
    std::array<JointFit,2> candidates{result,result};
    std::array<double,2> scores{};

    for (int y = upperSpan; y + lastSample < roi.rows; ++y) {
        const auto upper = fitLine(beforeRow(y - upperSpan), beforeRow(y - 12));
        if (!upper || std::abs(upper->slope) > 0.55 || upper->rmse > 2 || upper->coverage < 0.75)
            continue;
        const int upperHits = localSupport(brightCore, *upper, y - 60, y - 15);
        if (upperHits < 30)
            continue;

        const double x = upper->slope * y + upper->intercept;
        for (int side : {-1,1}) {
            if (options.lowerSlopeSign && side!=options.lowerSlopeSign) continue;
            auto &candidate = candidates[side>0];
            auto &bestScore = scores[side>0];
            for (int slopeStep = 18; slopeStep <= 80; ++slopeStep) {
                const double slope = side * slopeStep * 0.025;
                const double angle = std::abs(std::atan(slope) - std::atan(upper->slope)) * 180 / CV_PI;
                if (angle <= 15 || angle >= 75)
                    continue;

                // A diagonal stripe must be brighter than both flanks along a continuous span.
                // A near-vertical reflection can explain a few rows but cannot follow this span.
                int lowerHits = 0;
                int nearHits = 0;
                double score = 0;
                for (int offset = firstSample; offset <= lastSample; offset += sampleStep) {
                    const int center = cvRound(x + slope * offset);
                    const int flank = cvRound(5 + 0.15 * offset);
                    if (center - flank < 1 || center + flank >= roi.cols - 1)
                        break;
                    const auto *row = blurred.ptr<unsigned char>(y + offset);
                    const double level = meanAt(row, center);
                    const double contrast = level - std::max(meanAt(row, center - flank), meanAt(row, center + flank));
                    if (level < options.minPeak || contrast < minContrast)
                        continue;
                    ++lowerHits;
                    nearHits += offset <= 56;
                    score += std::min(contrast, 60.0);
                }
                if (lowerHits < 16 || nearHits < 5)
                    continue;

                ++candidate.structuralCandidates;
                if (score <= bestScore)
                    continue;
                bestScore = score;
                candidate.point = PixelPoint{roundPixels(x + options.firstColumn), static_cast<double>(y + options.firstRow)};
                candidate.reason = "";
                candidate.stripeRows = static_cast<int>(brightCore.size());
                candidate.upperSupport = upperHits;
                candidate.lowerSupport = lowerHits;
                candidate.angleDeg = roundPixels(angle);
                candidate.maxFitRmse = roundPixels(upper->rmse);
                candidate.upperSlope = upper->slope;
                candidate.lowerSlope = slope;
            }
        }
    }
    for (auto &candidate : candidates) {
        if (!candidate.point) continue;
        const auto joint = *candidate.point;
        const int y = int(joint.v)-options.firstRow;
        const double x = joint.u-options.firstColumn;
        for (auto it = beforeRow(y-upperSpan); it != beforeRow(y-12); ++it)
            if (std::abs(it->u-x-candidate.upperSlope*(it->v-y)) <= 3)
                candidate.samples.push_back({it->u+options.firstColumn,it->v+options.firstRow});
        for (int offset=firstSample;offset<=lastSample;offset+=sampleStep) {
            const int col = cvRound(x + candidate.lowerSlope*offset), flank = cvRound(5 + .15*offset);
            if (col-flank < 1 || col+flank >= roi.cols-1) break;
            const auto *row = blurred.ptr<unsigned char>(y+offset);
            const double level = meanAt(row,col);
            if (level>=options.minPeak && level-std::max(meanAt(row,col-flank),meanAt(row,col+flank))>=minContrast)
                candidate.samples.push_back({double(col+options.firstColumn),joint.v+offset});
        }
        // Reject extrapolations through a dark gap between the two branches.
        auto peakAt = [&](int offset){
            const int col = cvRound(x + candidate.upperSlope*offset);
            if (col < 4 || col+4 >= roi.cols) return 0;
            const auto *row = blurred.ptr<unsigned char>(y+offset);
            return int(*std::max_element(row+col-4,row+col+5));
        };
        std::vector<double> reference;
        for (int offset=-84;offset<=-64;++offset) reference.push_back(peakAt(offset));
        const double threshold = std::max(options.minPeak,median(reference)*.25);
        candidate.nearSupport = 0;
        for(int offset=-24;offset<=-5;++offset)
            candidate.nearSupport += peakAt(offset)>=threshold;
        if (candidate.nearSupport<12) {
            candidate.rejected = candidate.point;
            candidate.point.reset();
            candidate.reason = "upper_branch_gap";
        }
    }
    // Two supported diagonals in the same box can be a reflection or a second
    // laser. Never use this frame to arm entry or to establish a direction.
    if (candidates[0].point && candidates[1].point) {
        result.reason = "ambiguous_direction";
        return result;
    }
    for (auto &candidate : candidates)
        if (candidate.point) return std::move(candidate);
    if (scores[0] || scores[1]) return std::move(candidates[scores[1] > scores[0]]);
    return result;
}

double verticalSpread(const std::deque<Observation> &frames, double v)
{
    double low = v;
    double high = v;
    for (const Observation &frame : frames) {
        low = std::min(low, frame.point->v);
        high = std::max(high, frame.point->v);
    }
    return high - low;
}

}  // namespace

JointFit detectJoint(const cv::Mat &gray, const FitOptions &options)
{
    if (gray.empty() || gray.type() != CV_8UC1)
        throw std::invalid_argument("Expected a Mono8 image.");
    if (options.firstRow < 0 || options.endRow <= options.firstRow || options.endRow > gray.rows)
        throw std::invalid_argument("Fit rows are outside the image.");
    const int endColumn = options.endColumn == 0 ? gray.cols : options.endColumn;
    if (options.firstColumn < 0 || endColumn <= options.firstColumn || endColumn > gray.cols)
        throw std::invalid_argument("Fit columns are outside the image.");
    if (options.lowerSlopeSign < -1 || options.lowerSlopeSign > 1)
        throw std::invalid_argument("Lower slope sign must be 0, +1 or -1.");

    const auto stripeImage = options.firstColumn == 0 && endColumn == gray.cols
        ? gray : gray.colRange(options.firstColumn, endColumn);
    const auto points = stripeProfile(stripeImage, options);
    JointFit result;
    result.stripeRows = static_cast<int>(points.size());
    const auto rejectFork=[&](JointFit &fit){
        if(!forkBelow(gray,options,fit))return false;
        fit.rejected=fit.point;
        fit.point.reset();
        fit.reason="ambiguous_direction";
        return true;
    };
    const auto tryBoxedFit = [&](JointFit rejected) {
        if (options.endColumn == 0)
            return rejected;
        auto fit=detectBoxedJoint(stripeImage.rowRange(options.firstRow,options.endRow),options,rejected);
        if(rejectFork(fit))return fit;
        if(fit.point && fit.upperSlope*fit.lowerSlope>0 && fit.angleDeg<=24 &&
           secondTurn(gray,*fit.point,fit.lowerSlope,options.minPeak))return rejected;
        return fit;
    };
    if (points.size() < 110)
        return tryBoxedFit(result);

    bool insufficientLocalSupport = false;
    double bestScore = std::numeric_limits<double>::infinity();
    const int lastSplit = options.endColumn == 0 ? std::min(options.endRow - 65, options.firstRow + 330)
                                                : options.endRow - 65;
    for (int split = options.firstRow + 65; split < lastSplit; split += 4) {
        const auto topEnd = std::lower_bound(points.begin(), points.end(), split - 12,
                                             [](const PixelPoint &point, double row) { return point.v < row; });
        const auto bottomStart = std::upper_bound(points.begin(), points.end(), split + 12,
                                                  [](double row, const PixelPoint &point) { return row < point.v; });
        const auto upper = fitLine(points.begin(), topEnd);
        const auto lower = fitLine(bottomStart, points.end());
        if (!upper || !lower)
            continue;
        const double slope = options.lowerSlopeSign ? options.lowerSlopeSign * lower->slope : std::abs(lower->slope);
        const bool tilted = std::abs(upper->slope) > 0.18;
        const bool upright=tilted && options.endColumn && std::abs(lower->slope)<=.25;
        if ((tilted && (!options.endColumn || std::abs(upper->slope)>1.5)) ||
            (upright ? slope<0 : slope<=.25) || slope>=2)
            continue;
        const double maxRmse = std::max(upper->rmse, lower->rmse);
        if (maxRmse > 1.5 || std::min(upper->coverage, lower->coverage) < 0.70)
            continue;

        const double v = (lower->intercept - upper->intercept) / (upper->slope - lower->slope);
        const double u = upper->slope * v + upper->intercept;
        if (v <= options.firstRow + 55 || v >= options.endRow - 55 || std::abs(v - split) > 35 ||
            u <= 12 || u >= stripeImage.cols - 12)
            continue;
        const double angle = std::abs(std::atan(lower->slope) - std::atan(upper->slope)) * 180 / CV_PI;
        if (angle <= 15 || angle >= 75)
            continue;
        const int upperHits = localSupport(points, *upper, v - 60, v - 15);
        const int lowerHits = localSupport(points, *lower, v + 15, v + 60);
        // Distant pieces of a background stripe may extrapolate to a tilted
        // intersection. They must not interrupt the pre-entry baseline.
        if (tilted && std::min(upperHits,lowerHits)<36) continue;
        ++result.structuralCandidates;
        if (std::min(upperHits, lowerHits) < 22) {
            insufficientLocalSupport = true;
            continue;
        }
        if (tilted && !clearTiltedJoint(stripeImage,options,*upper,*lower,v)) {
            insufficientLocalSupport = true;
            continue;
        }

        if (result.point && lower->slope * result.lowerSlope < 0 &&
            std::max(std::abs(lower->slope),std::abs(result.lowerSlope))>=verticalSlopeTolerance) {
            result.point.reset();
            result.reason = "ambiguous_direction";
            return result;
        }
        const double score = upper->rmse + lower->rmse +
                             2 * (2 - upper->coverage - lower->coverage) + 0.01 * std::abs(v - split);
        if (score < bestScore) {
            bestScore = score;
            result.point = PixelPoint{roundPixels(u + options.firstColumn), roundPixels(v)};
            result.reason = "";
            result.upperSupport = upperHits;
            result.lowerSupport = lowerHits;
            result.angleDeg = roundPixels(angle);
            result.maxFitRmse = roundPixels(maxRmse);
            result.upperSlope = upper->slope;
            result.lowerSlope = lower->slope;
        }
    }
    if(result.point && options.endColumn && (std::abs(result.lowerSlope)<=.25 ||
       (result.upperSlope*result.lowerSlope>0 && result.angleDeg<=24)) &&
       secondTurn(gray,*result.point,result.lowerSlope,options.minPeak))
        result.point.reset();
    if (!result.point && options.endColumn) {
        auto local=inclinedCorner(gray,stripeImage,options,points);
        if(local.point)result=std::move(local);
    }
    if (result.point) {
        if(rejectFork(result))return result;
        // The brightest-per-row profile can hide a second, fainter diagonal.
        // Check the other side before accepting a fast fit in an unlocked box.
        if (!options.lowerSlopeSign && options.endColumn) {
            auto opposite = options;
            opposite.lowerSlopeSign = result.lowerSlope>0 ? -1 : 1;
            if (detectBoxedJoint(stripeImage.rowRange(options.firstRow, options.endRow),opposite,{}).point) {
                result.point.reset();
                result.reason = "ambiguous_direction";
                return result;
            }
        }
        for (auto p : points) {
            p.u += options.firstColumn;
            const double dy = p.v-result.point->v;
            if (std::abs(dy)<=116 && std::abs(dy)>=12 &&
                std::abs(p.u-result.point->u-dy*(dy<0?result.upperSlope:result.lowerSlope))<=3)
                result.samples.push_back(p);
        }
        return result;
    }
    result.reason = insufficientLocalSupport ? "junction_local_support_missing" : "no_supported_two_branch_joint";
    return tryBoxedFit(result);
}

bool TrackGate::push(std::optional<PixelPoint> point, bool adjacent, double time)
{
    if (!point) { run=0; return false; }
    const bool continuous = run && adjacent && time>previousTime && time-previousTime<=.35 &&
        std::abs(previous.u-point->u)<=8 && std::abs(previous.v-point->v)<=8;
    run = continuous ? std::min(3,run+1) : 1;
    previous = *point;
    previousTime = time;
    return run==3;
}

const char *TrackContinuity::push(bool visible, bool stable, bool adjacent, double seconds)
{
    const bool gap = !adjacent || seconds<=previous || seconds-previous>.35;
    previous=seconds;
    if (stable) {
        armed=true;
        missing=0;
        const bool resumed=interrupted;
        interrupted=false;
        return resumed ? "reacquired" : "";
    }
    if (gap) {
        missing=0;
        interrupted |= armed;
        armed=false;
        return interrupted ? "frame_gap" : "";
    }
    if (!armed) return "";
    interrupted=true;
    if (visible) { missing=0; return ""; }
    if (++missing==5) {
        armed=false;
        return "end_review";
    }
    return missing==1 ? "lost" : "";
}

TrackingSample AdaptiveTracker::missing(const FitOptions &box, bool adjacent, double seconds)
{
    TrackingSample result;
    result.searched=box;
    result.scope="hold";
    result.fit.reason="uncertain_line";
    result.fit.lockedDirection=lockedDirection;
    // Lost stripe identity is not evidence that the weld has ended.
    continuity.push(false,false,false,seconds);
    result.event=adjacent ? "" : "frame_gap";
    gate.push({},adjacent,seconds);
    anchor.reset();
    previousDirection=0;
    lastTime=seconds;
    return result;
}

TrackingSample AdaptiveTracker::push(const cv::Mat &image, const FitOptions &roi, bool adjacent, double seconds,
                                     bool allowLocal)
{
    const auto start = std::chrono::steady_clock::now();
    TrackingSample result;
    auto &search = result.searched;
    search = roi;
    if (lockedDirection) search.lowerSlopeSign = lockedDirection;
    // Use the same image coordinates for the local search, overlay and projection.
    const bool local = allowLocal && anchor && adjacent && seconds > lastTime && seconds - lastTime <= .35 &&
                       roi.endColumn > 0 && roi.endRow - roi.firstRow > 400 &&
                       anchor->v >= roi.firstRow+90 && anchor->v < roi.endRow-120 &&
                       anchor->u >= roi.firstColumn && anchor->u < roi.endColumn;
    if (local) {
        const int center = cvRound(anchor->v);
        search.firstRow = std::max(roi.firstRow, center - 200);
        search.endRow = std::min(roi.endRow, center + 200);
        result.scope = "local";
    }
    result.fit = detectJoint(image, search);
    const auto &p = result.fit.point;
    if (local && (!p || std::abs(p->u - anchor->u) > 8 || std::abs(p->v - anchor->v) > 8)) {
        search = roi;
        search.lowerSlopeSign = lockedDirection;
        result.scope = "retry";
        result.fit = detectJoint(image, search);
    }
    // A change of side must never count toward three consecutive confirmations.
    // Around vertical the lower slope can change sign from subpixel noise.
    // Lock identity using the upper arm instead, never use this as a lower
    // slope sign for long-distance reacquisition.
    const bool vertical=lockedUpper || (!lockedDirection && std::abs(result.fit.lowerSlope)<verticalSlopeTolerance);
    const int side = !result.fit.point ? 0 : vertical ? (result.fit.upperSlope>0?2:-2)
                                                       : (result.fit.lowerSlope>0?1:-1);
    if (side && ((lockedUpper && (result.fit.upperSlope*lockedUpper<=0 || std::abs(result.fit.lowerSlope)>.25)) ||
        (previousDirection && previousDirection!=side && adjacent && seconds-lastTime<=.35))) {
        result.fit.point.reset();
        result.fit.reason = "ambiguous_direction";
    }
    previousDirection = side;
    result.stable = gate.push(result.fit.point, adjacent, seconds);
    if (result.stable) {
        lockedDirection=vertical?0:side;
        lockedUpper=vertical?side/2:0;
    }
    result.fit.lockedDirection = lockedDirection;
    result.event = continuity.push(result.fit.point.has_value(),result.stable,adjacent,seconds);
    anchor = result.stable ? result.fit.point : std::nullopt;
    lastTime = seconds;
    result.milliseconds = std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
    return result;
}

const char *entryModeName(EntryMode mode)
{
    if (mode == EntryMode::Appearance) return "appearance";
    if (mode == EntryMode::Shift) return "shift";
    return "pending";
}

const char *statusName(EntryStatus status)
{
    switch (status) {
    case EntryStatus::Discontinuous: return "discontinuous";
    case EntryStatus::Confirmed: return "confirmed_candidate";
    case EntryStatus::ProcessingCrossesDeadline: return "processing_crosses_deadline";
    case EntryStatus::InsufficientInitialBaseline: return "insufficient_initial_baseline";
    case EntryStatus::TransitionNotConfirmed: return "transition_not_confirmed_before_deadline";
    case EntryStatus::NoObservedTransition: return "no_observed_transition";
    }
    return "unknown";
}

EntryDetector::EntryDetector(double windowStartSeconds, double windowEndSeconds)
    : windowStart(windowStartSeconds), windowEnd(windowEndSeconds), readyTime(windowStartSeconds)
{
}

bool EntryDetector::push(const Observation &frame)
{
    if (ended)
        return true;
    if (frame.arrivalSeconds < windowStart - timeTolerance)
        return false;
    if (frame.arrivalSeconds > windowEnd + timeTolerance) {
        ended = true;
        return true;
    }
    readyTime = std::max(readyTime, frame.arrivalSeconds) + frame.processingSeconds;
    if (readyTime > windowEnd + timeTolerance) {
        processingCrossedDeadline = true;
        ended = true;
        return true;
    }
    if (!frame.point) {
        proposal.clear();
        if (baseline.size() < stableFrameCount)
            baseline.clear();
        return false;
    }

    const double v = frame.point->v;
    if (baseline.size() < stableFrameCount || frame.arrivalSeconds - baseline.back().arrivalSeconds > 1.2) {
        if (baseline.size() == stableFrameCount)
            baseline.clear();
        proposal.clear();
        if (!baseline.empty() && (frame.sequence != baseline.back().sequence + 1 ||
                                  verticalSpread(baseline, v) > stablePixels))
            baseline.clear();
        baseline.push_back(frame);
        hadBaseline = hadBaseline || baseline.size() == stableFrameCount;
        return false;
    }

    const double baselineV = median({baseline[0].point->v, baseline[1].point->v, baseline[2].point->v});
    const double shift = std::abs(v - baselineV);
    if (shift <= stablePixels) {
        baseline.pop_front();
        baseline.push_back(frame);
        proposal.clear();
        return false;
    }
    if (shift < 12) {
        proposal.clear();
        return false;
    }
    sawShift = true;
    if (!proposal.empty() && (frame.sequence != proposal.back().sequence + 1 ||
                              std::abs(frame.point->u - proposal.back().point->u) > 8 ||
                              verticalSpread(proposal, v) > stablePixels))
        proposal.clear();
    proposal.push_back(frame);
    if (proposal.size() < stableFrameCount)
        return false;

    confirmed = {EntryStatus::Confirmed, proposal.front(), frame.sequence, baselineV,
                 frame.arrivalSeconds - windowStart, readyTime - windowStart};
    ended = true;
    return true;
}

EntryResult EntryDetector::result() const
{
    if (confirmed.candidate)
        return confirmed;
    EntryResult current;
    if (processingCrossedDeadline)
        current.status = EntryStatus::ProcessingCrossesDeadline;
    else if (!hadBaseline)
        current.status = EntryStatus::InsufficientInitialBaseline;
    else if (sawShift)
        current.status = EntryStatus::TransitionNotConfirmed;
    else
        current.status = EntryStatus::NoObservedTransition;
    return current;
}

bool AutoEntryDetector::push(const Observation &frame, bool backgroundStripe)
{
    if (ended)
        return true;
    const auto finish = [&](EntryStatus status) {
        ended = true;
        outcome.status = status;
        return true;
    };
    if (frame.arrivalSeconds > 5.0 + timeTolerance)
        return finish(outcome.status);
    ready = std::max(ready, frame.arrivalSeconds) + frame.processingSeconds;
    if (ready > 5.0 + timeTolerance)
        return finish(EntryStatus::ProcessingCrossesDeadline);

    if (frame.sequence <= 0 || frame.arrivalSeconds < 0 ||
        (previous && (frame.sequence != previous+1 || frame.arrivalSeconds <= lastTime ||
                      frame.arrivalSeconds - lastTime > .35)))
        return finish(EntryStatus::Discontinuous);
    previous = frame.sequence;
    lastTime = frame.arrivalSeconds;

    // Bare darkness and a rejected extrapolation are not a valid background.
    if (outcome.mode == EntryMode::Pending && !sawPoint && !frame.point) {
        background = backgroundStripe ? background + 1 : 0;
        if (background >= 5) {
            outcome.mode = EntryMode::Appearance;
            outcome.status = EntryStatus::NoObservedTransition;
        }
        return false;
    }
    if (outcome.mode != EntryMode::Appearance) {
        sawPoint |= frame.point.has_value();
        missing = frame.point ? 0 : missing + 1;
        // The legacy edge has two unreadable frames. A longer loss invalidates
        // its reference; require a new stable baseline without switching modes.
        if (missing == 3) shift = EntryDetector(0,5);
        ended = shift.push(frame);
        const bool locked = outcome.mode == EntryMode::Shift || shift.hasBaseline();
        outcome = shift.result();
        outcome.mode = locked ? EntryMode::Shift : EntryMode::Pending;
        return ended;
    }
    if (!frame.point) {
        if (visible)
            return finish(EntryStatus::TransitionNotConfirmed);
        background = backgroundStripe ? std::min(5, background + 1) : 0;
        outcome.status = background >= 5 ? EntryStatus::NoObservedTransition : EntryStatus::InsufficientInitialBaseline;
        return false;
    }
    if (background < 5)
        return finish(EntryStatus::InsufficientInitialBaseline);

    outcome.status = EntryStatus::TransitionNotConfirmed;
    ++visible;
    points.push_back(frame);
    if (points.size() < 3)
        return false;
    const auto [lo, hi] = std::minmax_element(points.begin(), points.end(),
        [](const Observation &a, const Observation &b) { return a.point->u < b.point->u; });
    if (hi->point->u - lo->point->u <= 8 && verticalSpread(points, frame.point->v) <= 5) {
        outcome.candidate = points.front();
        outcome.confirmationSequence = frame.sequence;
        outcome.recordedConfirmationSeconds = frame.arrivalSeconds;
        outcome.modeledResultSeconds = ready;
        return finish(EntryStatus::Confirmed);
    }
    // Allow only the first, partially visible fold to be discarded.
    points.pop_front();
    return visible == 4 && finish(EntryStatus::TransitionNotConfirmed);
}

}  // namespace weld
