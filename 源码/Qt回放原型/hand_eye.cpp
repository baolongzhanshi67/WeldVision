#include "hand_eye.h"
#include <opencv2/calib3d.hpp>
#include <cmath>
#include <algorithm>
#include <stdexcept>

namespace eye {
namespace {
cv::Matx33d rotation(const Pose &p){return p.get_minor<3,3>(0,0);}
cv::Vec3d translation(const Pose &p){return {p(0,3),p(1,3),p(2,3)};}
void require(bool ok,const char *msg){if(!ok)throw std::runtime_error(msg);}
}

void check(const Pose &p)
{
    const auto R=rotation(p);
    require(cv::checkRange(cv::Mat(p))&&cv::norm(R.t()*R-cv::Matx33d::eye())<.0001&&
        std::abs(cv::determinant(R)-1)<.0001&&cv::norm(p.row(3)-Pose::eye().row(3))<1e-8&&
        cv::norm(translation(p))<1.e6,"位姿矩阵无效，检查单位、坐标系和方向向量。");
}
Pose matrix(const QJsonValue &field)
{
    const auto a=field.toArray();
    require(a.size()==4,"缺少 4 × 4 位姿矩阵。");
    Pose p;
    for(int i=0;i<4;i++){
        auto row=a[i].toArray();
        require(row.size()==4,"位姿矩阵列数错误。");
        for(int j=0;j<4;j++){
            require(row[j].isDouble(),"矩阵元素必须为数字。");
            p(i,j)=row[j].toDouble();
        }
    }
    check(p);
    return p;
}
QJsonArray rows(const Pose &p)
{
    check(p);
    QJsonArray a;
    for(int i=0;i<4;i++)a.append(QJsonArray{p(i,0),p(i,1),p(i,2),p(i,3)});
    return a;
}
QJsonObject encode(const HandEye &e)
{
    return {{"mode","eye_in_hand"},{"unit","mm"},{"tool",e.tool},{"controller",e.controller},
            {"tool_from_camera",rows(e.toolFromCamera)}};
}
HandEye decode(const QJsonObject &o)
{
    int tool=o["tool"].toInt();
    QString controller=o["controller"].toString().trimmed();
    require(o["mode"]=="eye_in_hand"&&o["unit"]=="mm"&&tool>=1&&tool<=32&&!controller.isEmpty(),
            "需要随臂相机的毫米手眼矩阵、控制器及工具号。");
    return {matrix(o["tool_from_camera"]),tool,controller};
}
double angle(const Pose &a,const Pose &b)
{
    const auto r=rotation(a).t()*rotation(b);
    const double s=.5*cv::norm(cv::Vec3d(r(2,1)-r(1,2),r(0,2)-r(2,0),r(1,0)-r(0,1)));
    return std::atan2(s,(cv::trace(r)-1.)*.5)*180./CV_PI;
}
double distance(const Pose &a,const Pose &b){return cv::norm(translation(a)-translation(b));}
void checkStill(const Pose &a,const Pose &b)
{
    check(a);check(b);
    require(distance(a,b)<=.10&&angle(a,b)<=.05,"采集前后位姿变化超过 0.10 mm 或 0.05°，请停稳后重拍。");
}
cv::Vec3d toReference(const HandEye &e,const Pose &p,int tool,const QString &controller,cv::Vec3d pt)
{
    require(e.tool==tool&&e.controller==controller,"控制器或工具号与手眼标定不一致。");
    check(e.toolFromCamera);check(p);
    const auto q=p*e.toolFromCamera*cv::Vec4d(pt[0],pt[1],pt[2],1.);
    return {q[0],q[1],q[2]};
}

namespace {
Pose estimate(const std::vector<Pair> &pairs,int omit,bool *weak=nullptr)
{
    std::vector<cv::Mat> gr,gt,br,bt;
    cv::Matx33d spread=cv::Matx33d::zeros();
    for(int i=0;i<int(pairs.size());++i){
        if(i==omit)continue;
        const auto &s=pairs[i];
        const auto r=rotation(s.referenceFromTool);
        // Sum rotational leverage about independent tool axes, in radians.
        for(int j=0;j<i;++j)if(j!=omit){
            cv::Vec3d w;
            cv::Rodrigues(rotation(pairs[j].referenceFromTool).t()*r,w);
            spread+=w*w.t();
        }
        gr.emplace_back(r);gt.emplace_back(translation(s.referenceFromTool));
        br.emplace_back(rotation(s.cameraFromBoard));bt.emplace_back(translation(s.cameraFromBoard));
    }
    cv::Mat vals;
    require(cv::eigen(spread,vals),"无法检查手眼姿态。");
    const double second=std::sqrt(std::max(0.,vals.at<double>(1))/gr.size());
    if(weak)*weak=second<=4*CV_PI/180.;
    require(second>(weak?1.e-4:4*CV_PI/180.),
            "第二个方向的转动不足。请补拍向不同方向倾斜的姿态，不能只平移或只绕一个轴旋转。");
    cv::Mat R,t;
    cv::calibrateHandEye(gr,gt,br,bt,R,t,cv::CALIB_HAND_EYE_PARK);
    Pose x=Pose::eye();
    for(int i=0;i<3;i++){
        for(int j=0;j<3;j++)x(i,j)=R.at<double>(i,j);
        x(i,3)=t.at<double>(i);
    }
    check(x);
    return x;
}
}
Result solve(const std::vector<Pair> &pairs)
{
    const int n=int(pairs.size());
    require(n>=minimum&&n<=80,"选取 8–80 组有效姿态，建议 12–16 组。");
    for(int i=0;i<n;++i){
        const auto &p=pairs[i];
        check(p.referenceFromTool);check(p.cameraFromBoard);
        require(p.cameraFromBoard(2,3)>0,"棋盘深度无效。");
        for(int j=0;j<i;++j){
            if(distance(p.referenceFromTool,pairs[j].referenceFromTool)<1. &&
               angle(p.referenceFromTool,pairs[j].referenceFromTool)<.5)
                throw std::runtime_error(QString("已选第 %1 和第 %2 组位姿重复，请取消一组并补拍。").arg(j+1).arg(i+1).toStdString());
        }
    }
    Result r;
    r.toolFromCamera=estimate(pairs,-1);
    for(int i=0;i<n;++i){
        // The held-out board must coincide with the fixed board in the fixed reference frame.
        const auto x=estimate(pairs,i);
        const auto board=[&](int k){return pairs[k].referenceFromTool*x*pairs[k].cameraFromBoard;};
        const auto predicted=board(i);
        cv::Vec3d center(0,0,0);
        double sum=0;
        for(int j=0;j<n;++j)if(j!=i){
            const auto q=board(j);
            center+=translation(q);
            sum+=std::pow(angle(q,predicted),2);
        }
        const double err=cv::norm(translation(predicted)-center*(1./(n-1)));
        const double rot=std::sqrt(sum/(n-1));
        require(std::isfinite(err)&&std::isfinite(rot),"留出检查失败。");
        r.heldMm.push_back(err);r.heldDeg.push_back(rot);
        if(err>r.heldMm[r.worst])r.worst=i;
        r.maxAngle=std::max(r.maxAngle,rot);
        r.rms+=err*err;
    }
    r.rms=std::sqrt(r.rms/n);
    return r;
}

namespace {
// A stationary board should map to a single pose in the selected reference
// frame. Fit its center and all three axes with a 100 mm angular lever arm.
cv::Mat deviations(const std::vector<Pair>& data,const Pose& x){
    cv::Mat values(int(data.size()),12,CV_64F);
    for(int i=0;i<values.rows;++i){
        const Pose board=data[i].referenceFromTool*x*data[i].cameraFromBoard;
        for(int j=0;j<12;++j)
            values.at<double>(i,j)=board(j/4,j%4)*(j%4==3?1.:100./std::sqrt(2.));
    }
    cv::Mat mean;cv::reduce(values,mean,0,cv::REDUCE_AVG);
    values-=cv::repeat(mean,values.rows,1);
    return values.reshape(1,int(data.size())*12);
}
Pose moved(Pose x,const cv::Mat& delta){
    cv::Matx33d r;
    cv::Rodrigues(cv::Vec3d(delta.at<double>(0),delta.at<double>(1),delta.at<double>(2)),r);
    const auto a=r*rotation(x);
    for(int j=0;j<3;++j){
        for(int k=0;k<3;++k)x(j,k)=a(j,k);
        x(j,3)+=delta.at<double>(j+3);
    }
    return x;
}
Pose improve(const std::vector<Pair>& data,Pose x){
    for(int iteration=0;iteration<15;++iteration){
        auto f=deviations(data,x);
        cv::Mat jac(f.rows,6,CV_64F);
        for(int j=0;j<6;++j){
            const double h=j<3?1.e-6:1.e-3;
            cv::Mat step=cv::Mat::zeros(6,1,CV_64F);step.at<double>(j)=h;
            cv::Mat gradient=(deviations(data,moved(x,step))-deviations(data,moved(x,-step)))/(2*h);
            gradient.copyTo(jac.col(j));
        }
        cv::Mat delta;
        if(!cv::solve(jac,-f,delta,cv::DECOMP_SVD)||!cv::checkRange(delta))break;
        auto next=moved(x,delta);
        if(cv::norm(deviations(data,next))>=cv::norm(f))break;
        x=next;
        if(cv::norm(delta)<1.e-6)break;
    }
    check(x);return x;
}
Result validate(const std::vector<Pair>& data,bool refine,CalibrationReview &review){
    bool weak=false;
    auto x=estimate(data,-1,&weak);
    if(weak)review.warnings<<"第二方向转动偏小，建议增加另一转轴的倾斜姿态。";
    Result r;
    r.toolFromCamera=refine?improve(data,x):x;
    if(refine&&distance(x,r.toolFromCamera)>3.)
        review.warnings<<QString("优化前后相机原点相差 %1 mm，绝对坐标需用已知点复核。").arg(distance(x,r.toolFromCamera),0,'f',1);
    int valid=0;
    for(int i=0;i<int(data.size());++i){
        double mm=-1,deg=-1;
        if(data.size()>trialMinimum){
            auto subset=data;subset.erase(subset.begin()+i);
            try{
                bool low=false;
                auto q=estimate(subset,-1,&low);
                if(refine)q=improve(subset,q);
                auto held=data[i].referenceFromTool*q*data[i].cameraFromBoard;
                cv::Vec3d center(0,0,0);
                double sum=0;
                for(auto &p:subset){
                    auto other=p.referenceFromTool*q*p.cameraFromBoard;
                    center+=translation(other);sum+=std::pow(angle(other,held),2.);
                }
                mm=cv::norm(translation(held)-center*(1./subset.size()));
                deg=std::sqrt(sum/subset.size());
                if(!std::isfinite(mm)||!std::isfinite(deg))mm=deg=-1;
            }catch(const std::exception&){ /* omitted pose was necessary for the fit */ }
        }
        if(mm>=0){
            if(!valid||mm>r.heldMm[r.worst])r.worst=i;
            r.rms+=mm*mm;++valid;r.maxAngle=std::max(r.maxAngle,deg);
        }
        r.heldMm.push_back(mm);r.heldDeg.push_back(deg);
    }
    if(valid<int(data.size()))review.warnings<<QString("%1 组无法留出复核，未计入误差。").arg(data.size()-valid);
    r.rms=valid?std::sqrt(r.rms/valid):-1.;
    if(!valid)r.maxAngle=-1;
    return r;
}
}
Result solveReviewed(const std::vector<Pair>& samples,CalibrationReview &review){
    review={};
    std::vector<Pair> data;
    for(int i=0;i<int(samples.size());++i){
        const auto &p=samples[i];
        check(p.cameraFromBoard);check(p.referenceFromTool);
        require(p.cameraFromBoard(2,3)>0,"棋盘深度无效。");
        if(std::any_of(data.begin(),data.end(),[&](const Pair &v){
            return distance(v.referenceFromTool,p.referenceFromTool)<1.&&angle(v.referenceFromTool,p.referenceFromTool)<.5;
        })){review.skipped[i]="重复工具姿态";continue;}
        data.push_back(p);review.kept.push_back(i);
    }
    require(data.size()>=trialMinimum&&data.size()<=80,"手眼至少需要 3 组不同姿态，需绕两个方向转动。");
    // Screen gross mismatches before nonlinear refinement. Never discard a
    // required independent rotation or leave fewer than eight for screening.
    while(data.size()>minimum){
        CalibrationReview scratch;
        auto r=validate(data,false,scratch);
        std::vector<double> good;
        for(auto mm:r.heldMm)if(mm>=0)good.push_back(mm);
        if(good.size()!=data.size())break;
        int worst=r.worst;
        if(r.heldMm[worst]<=std::max(3.,1.8*CalibrationReview::median(good)))break;
        auto subset=data;subset.erase(subset.begin()+worst);
        try{
            auto next=validate(subset,false,scratch);
            if(next.rms<0||next.rms>=r.rms||*std::min_element(next.heldMm.begin(),next.heldMm.end())<0)break;
        }catch(const std::exception&){break;}
        review.drop(worst,QString("初步留出偏差 %1 mm").arg(r.heldMm[worst],0,'f',2));data.swap(subset);
    }
    if(data.size()<minimum)review.warnings<<"少于 8 组，仅供流程试算。";
    auto result=validate(data,true,review);
    if(result.heldMm[result.worst]>3.||result.maxAngle>1.)
        review.warnings<<"超过试验筛查线 3 mm 或 1°，建议仅保存试用。";
    return result;
}
}
