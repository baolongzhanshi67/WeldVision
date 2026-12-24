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
Pose estimate(const std::vector<Pair> &pairs,int omit)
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
    require(cv::eigen(spread,vals)&&std::sqrt(vals.at<double>(1)/gr.size())>4*CV_PI/180.,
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
}
