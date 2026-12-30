#pragma once
#include "replay_data.h"
#include <algorithm>
#include <cmath>

// Rows are kept in playback order, including frames with no usable XYZ.
namespace trace {
using Point=cv::Vec3d;
struct Sample {
    int frame=0;
    qint64 id=0;
    bool preview=false;
    bool hasPixel=false;
    bool tracking=false;
    ReplayMeasurement measure;
};
struct Mark {
    std::optional<Point> point;
    double step=-1;
    bool frameGap=false,jump=false,spike=false,filtered=false;
};
struct Series {
    std::vector<Mark> marks;
    std::vector<int> jumps,breaks;
    int valid=0,previews=0;
};
constexpr int Camera=-2,Base=-1;

inline bool adjacent(const Sample &a,const Sample &b){
    return b.frame-a.frame==1&&((b.id>a.id&&b.id-a.id==1)||(a.id==65535&&b.id==1));
}

inline Series analyze(const std::vector<Sample> &rows,int system,bool stableOnly,double limit){
    Series s;
    const int size=int(rows.size());
    s.marks.resize(size);
    for(int i=0;i<size;++i){
        auto &r=rows[i];
        auto &m=s.marks[i];
        const auto &v=r.measure;
        auto p=system==Camera?v.camera:system==Base?v.base:v.userIndex==system?v.user:std::nullopt;
        m.filtered=stableOnly&&r.preview;
        m.frameGap=i>0&&!adjacent(rows[i-1],r);
        if(!m.filtered&&p&&std::isfinite(p->x)&&std::isfinite(p->y)&&std::isfinite(p->z)){
            m.point=Point(p->x,p->y,p->z);
            ++s.valid;
            s.previews+=r.preview;
            if(i&&!m.frameGap&&s.marks[i-1].point)
                m.step=cv::norm(*m.point-*s.marks[i-1].point);
        }
        if(m.frameGap||(!m.point&&!m.filtered&&i&&s.marks[i-1].point))s.breaks.push_back(i);
    }
    // Compare against both sides so normal starts and speed changes do not
    // look like isolated leaps. Never use distances across a missing row.
    auto typical=[&](int start,int dir){
        double a[6];int n=0;
        for(int i=start;i>=1&&i<size&&n<6;i+=dir){
            double v=s.marks[i].step;
            if(v<0)break;
            a[n++]=v;
        }
        if(n<3)return -1.;
        std::sort(a,a+n);
        return a[n/2];
    };
    for(int i=1;i<size;++i){
        auto &m=s.marks[i];
        if(m.step<0)continue;
        double threshold=limit;
        if(limit<=0){
            double local=std::max(typical(i-1,-1),typical(i+1,1));
            threshold=local<0?5.:std::max(1.,local*3.);
        }
        m.jump=m.step>threshold;
    }
    // A-B-A produces two long steps, but only the centre point is suspect.
    for(int i=1;i<size;++i){
        auto &m=s.marks[i];
        if(!m.jump)continue;
        s.jumps.push_back(i);
        if(i+1<size&&s.marks[i+1].jump&&
           cv::norm(*s.marks[i-1].point-*s.marks[i+1].point)<.45*std::min(m.step,s.marks[i+1].step)){
            m.spike=true;
            s.marks[i+1].jump=false;
        }
    }
    return s;
}
}
