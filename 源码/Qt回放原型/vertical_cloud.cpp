#include "vertical_cloud.h"
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>
#include <QDir>
#include <QJsonDocument>
#include <QJsonObject>
#include <QSaveFile>
#include <QTextStream>
#include <QUuid>
#include <QDateTime>
#include <random>
#include <algorithm>
#include <cmath>
#include <map>
#include <numeric>
#include <stdexcept>

namespace vertical {
namespace {
void require(bool ok,QString why){if(!ok)throw std::runtime_error(why.toStdString());}
constexpr size_t maxPoints=3000000;
constexpr double bin=3.0;
struct Plane {
    Point n; double d=0;
    double distance(Point p)const{return std::abs(n.dot(p)+d);}
};
Plane refine(const Points &pool,Plane plane){
    Point sum{};cv::Matx33d scatter=cv::Matx33d::zeros();int k=0;
    for(auto p:pool)if(plane.distance(p)<.85){
        const auto u=p-sum/(k?k:1);
        sum+=p;++k;
        scatter+=u*(p-sum/k).t();
    }
    if(k<30)return plane;
    cv::Matx33d vectors;Point values;
    cv::eigen(scatter,values,vectors);
    Point n(vectors(2,0),vectors(2,1),vectors(2,2));
    return {n,-n.dot(sum/k)};
}
// Only consider walls roughly parallel to base Z. A floor may dominate the scan.
std::vector<Plane> walls(const Points &cloud){
    std::mt19937 rng(2212);
    Points pool;
    const size_t n=std::min<size_t>(24000,cloud.size());
    for(size_t i=0;i<n;++i)pool.push_back(cloud[i*cloud.size()/n]);
    std::vector<Plane> found;
    for(int pass=0;pass<5&&pool.size()>=120;++pass){
        Plane best{};int votes=0;
        for(int i=0;i<650;++i){
            const Point a=pool[rng()%pool.size()],b=pool[rng()%pool.size()],c=pool[rng()%pool.size()];
            Point normal=(b-a).cross(c-a);
            if(cv::norm(normal)<10)continue;
            normal/=cv::norm(normal);
            if(std::abs(normal[2])>.36)continue;
            Plane candidate{normal,-normal.dot(a)};
            int hits=0;
            for(auto p:pool)hits+=candidate.distance(p)<.8;
            if(hits>votes){votes=hits;best=candidate;}
        }
        if(votes<90)break;
        for(int i=0;i<3;++i)best=refine(pool,best);
        if(std::abs(best.n[2])<=.36)found.push_back(best);
        pool.erase(std::remove_if(pool.begin(),pool.end(),[&](auto p){return best.distance(p)<1.1;}),pool.end());
    }
    return found;
}
struct Strip {
    int n=0;
    unsigned mask=0;
    double sx=0,sy=0,sxx=0,sxy=0,syy=0;
    double nearHeight=1e9;
    double minS=1e9,maxS=-1e9;
    void add(double x,double y,double s){
        if(std::abs(x)<3.5)nearHeight=std::min(nearHeight,std::abs(s-bin*(std::floor(s/bin)+.5)));
        if(std::abs(x)<4||std::abs(x)>32)return;
        minS=std::min(minS,s);maxS=std::max(maxS,s);
        mask|=1u<<int(std::abs(x)/2);
        ++n;sx+=x;sy+=y;sxx+=x*x;sxy+=x*y;syy+=y*y;
    }
    bool fit(double &m,double &c)const{
        int coverage=0;
        for(unsigned x=mask;x;x&=x-1)++coverage;
        double var=n*sxx-sx*sx;
        if(n<10||coverage<5||var<6.*n*n||maxS-minS<.65)return false;
        m=(n*sxy-sx*sy)/var;c=(sy-m*sx)/n;
        // At the foot of a wall the floor can fill the whole inlier band.
        // Discard broad mixed sections instead of extending through them.
        const double residual=(syy-m*sxy-c*sy)/n;
        return std::abs(m)<.18&&std::abs(c)<2&&residual<.35*.35;
    }
};
struct Slice {Strip sides[2];};
struct Candidate {
    Plane a,b;Point axis;double angle=0;
    std::vector<Section> rows;
    int valid=0,segments=0;
};
Candidate sections(const Points &points,Plane a,Plane b){
    Candidate out{};
    const double cosine=a.n.dot(b.n);
    if(std::abs(cosine)>.423)return out; // 65..115 degrees
    Point axis=a.n.cross(b.n);axis/=cv::norm(axis);
    if(axis[2]<0)axis=-axis;
    if(axis[2]<.94)return out;
    const Point u=a.n,v=axis.cross(u);
    const double bu=b.n.dot(u),bv=b.n.dot(v);
    const Point origin=-a.d*u+((a.d*bu-b.d)/bv)*v;
    const Point sideB=axis.cross(b.n);
    std::map<int,Slice> bins;
    for(auto p:points){
        Point q=p-origin;
        const double s=q.dot(axis);
        if(cv::norm(q-s*axis)>33)continue;
        double da=q.dot(a.n),db=q.dot(b.n);
        if(std::min(std::abs(da),std::abs(db))>1.2)continue;
        auto &slice=bins[int(std::floor(s/bin))];
        if(std::abs(da)<=std::abs(db))slice.sides[0].add(q.dot(v),da,s);
        else slice.sides[1].add(q.dot(sideB),db,s);
    }
    if(bins.empty()||bins.rbegin()->first-bins.begin()->first>5000)return out;
    for(int i=bins.begin()->first;i<=bins.rbegin()->first;++i){
        const auto &slice=bins[i];
        const auto &x=slice.sides[0],&y=slice.sides[1];
        Section row{origin+((i+.5)*bin)*axis,x.n,y.n};
        double ma,ca,mb,cb;
        if(!x.fit(ma,ca)||!y.fit(mb,cb))row.issue="两侧板面覆盖不足";
        else if(x.nearHeight>1.0||y.nearHeight>1.0)row.issue="角部缺测，复核孔洞或遮挡";
        else{
            // Fit two local lines in the cross-section normal to the seam.
            const Point normalB=b.n-mb*sideB;
            double du=normalB.dot(u),dv=normalB.dot(v);
            double t=(cb-du*ca)/(dv+du*ma);
            Point delta=(ma*t+ca)*u+t*v;
            if(!std::isfinite(t)||cv::norm(delta)>2)row.issue="交点偏离主体";
            else row.point+=delta;
        }
        out.rows.push_back(row);
    }
    for(size_t i=0;i<out.rows.size();){
        if(!out.rows[i].issue.isEmpty()){++i;continue;}
        size_t end=i+1;
        while(end<out.rows.size()&&out.rows[end].issue.isEmpty())++end;
        if(end-i>=4){
            ++out.segments;
            for(;i<end;++i){out.rows[i].segment=out.segments;++out.valid;}
        }else for(;i<end;++i)out.rows[i].issue="连续支持不足";
    }
    out.a=a;out.b=b;out.axis=axis;
    out.angle=std::acos(std::abs(cosine))*180/CV_PI;
    return out;
}
}
void extract(Result &r){
    r.rows.clear();r.face.clear();r.count=r.segments=0;r.angle=r.tilt=0;r.error.clear();
    require(r.points.size()>=300&&r.points.size()<=maxPoints,"点数不足或超过 300 万，请检查扫描范围。");
    for(auto p:r.points)for(auto x:p.val)require(std::isfinite(x)&&std::abs(x)<1e6,"点云坐标无效，请核对毫米单位。");
    auto planes=walls(r.points);
    Candidate best{};int second=0;
    for(size_t i=0;i<planes.size();++i)for(size_t j=0;j<i;++j){
        auto c=sections(r.points,planes[i],planes[j]);
        if(c.valid>best.valid){second=best.valid;best=std::move(c);}
        else second=std::max(second,c.valid);
    }
    require(best.valid>=6,"未找到足够连续的竖向内角。检查 Z 方向、扫描高度、两侧板面和角部光条。");
    require(second<best.valid*.8,"存在多条接近的立缝，请只保留目标内角附近的点云再分析。");
    r.rows=std::move(best.rows);r.count=best.valid;r.segments=best.segments;
    r.angle=best.angle;r.tilt=std::acos(std::min(1.,best.axis[2]))*180/CV_PI;
    r.face.reserve(r.points.size());
    for(auto p:r.points){
        double a=best.a.distance(p),b=best.b.distance(p);
        r.face.push_back(std::min(a,b)>1.2?0:a<=b?1:2);
    }
}
Points example(){
    Points p;
    std::mt19937 rng(1222);std::normal_distribution<double> noise(0,.065);
    for(int h=0;h<150;++h)for(int i=0;i<110;++i){
        double x=.4+i*.35;
        p.emplace_back(x,noise(rng),h+noise(rng));
        if(h<54||h>74||x>13)p.emplace_back(noise(rng),x,h+noise(rng));
        p.emplace_back(x,h*.26,noise(rng));
    }
    return p;
}

// One independently calibrated laser only. Reject competing bright peaks per scan line.
std::vector<cv::Point2d> stripe(const cv::Mat &gray,int threshold,int direction){
    require(gray.type()==CV_8UC1&&!gray.empty(),"需要灰度图像。");
    auto scan=[&](bool transpose){
        cv::Mat image;
        if(transpose)cv::transpose(gray,image);
        else image=gray;
        std::vector<cv::Point2d> pixels;
        for(int y=0;y<image.rows;++y){
            auto *p=image.ptr<uchar>(y);
            // Keep the bright core of wide stripes. A fixed narrow width rejects
            // most of the 2448 px bench images, while glare can join two peaks.
            int peak=*std::max_element(p,p+image.cols);
            if(peak<threshold)continue;
            int cut=std::max(threshold,peak*3/5);
            int maxWidth=std::clamp(image.cols/20,12,112);
            double first=0,second=0,center=0;
            for(int x=0;x<image.cols;){
                if(p[x]<cut){++x;continue;}
                int begin=x;double sum=0,sx=0;
                while(x<image.cols&&p[x]>=cut){double w=p[x]-cut+1;sum+=w;sx+=x*w;++x;}
                if(begin==0||x==image.cols||x-begin>maxWidth||sum<20)continue;
                if(sum>first){second=first;first=sum;center=sx/sum;}
                else second=std::max(second,sum);
            }
            if(first>0&&second<first*.48)pixels.emplace_back(center,y);
        }
        std::vector<cv::Point2d> valid;
        for(size_t i=1;i+1<pixels.size();++i){
            auto p=pixels[i];
            if(cv::norm(p-pixels[i-1])>5||cv::norm(p-pixels[i+1])>5)continue;
            valid.push_back(transpose?cv::Point2d(p.y,p.x):p);
        }
        return valid;
    };
    if(direction)return scan(direction==2);
    auto a=scan(false),b=scan(true);
    return a.size()>=b.size()?a:b;
}
Points project(const std::vector<cv::Point2d> &pixels,const CameraCalibration &cam,const eye::Pose &pose){
    require(cam.eye&&cam.plane,"缺少手眼或跟踪光平面标定。");
    if(pixels.empty())return {};
    eye::check(pose);
    std::vector<cv::Point2d> rays;
    cv::undistortPoints(pixels,rays,cam.intrinsic,cam.distortion);
    const auto transform=pose*cam.eye->toolFromCamera;
    auto pl=*cam.plane;
    Points out;
    for(auto ray:rays){
        Point v(ray.x,ray.y,1);
        double denom=v.dot(Point(pl[0],pl[1],pl[2]));
        if(std::abs(denom)<1e-8)continue;
        double z=-pl[3]/denom;
        if(z<50||z>2000||!std::isfinite(z))continue;
        auto h=transform*cv::Vec4d(v[0]*z,v[1]*z,z,1);
        out.emplace_back(h[0],h[1],h[2]);
    }
    return out;
}


namespace {
void readSession(Result &r,QString dir,int threshold,int direction){
    QDir d(dir);
    auto obj=readCameraCalibrationFile(d.filePath("experiment.json"));
    auto setup=obj["base_output"].toObject();
    require(obj["mode"]=="vertical_tracking_laser"&&setup["frame_clock"]=="timestamp_latch",
            "请选择新版「立焊点云」采集目录。普通原图缺少逐帧同步位姿。");
    auto cal=parseCameraCalibration(setup["calibration"].toObject());
    require(cal.eye&&cal.plane&&cal.serial==obj["camera_serial"].toString(),"采集标定信息不完整或相机不符。");
    QFile frames(d.filePath("frames.csv")),poses(d.filePath("profile_poses.jsonl"));
    require(frames.open(QIODevice::ReadOnly)&&poses.open(QIODevice::ReadOnly),"缺少原图索引或逐帧位姿。");
    frames.readLine();
    int index=0;
    while(!frames.atEnd()){
        auto f=frames.readLine().trimmed().split(',');
        auto pose=QJsonDocument::fromJson(poses.readLine()).object();
        ++index;
        QString name=QString("frame_%1.bmp").arg(index,6,10,QChar('0'));
        require(f.size()>=5&&f[0].toInt()==index&&f[1]==name.toUtf8()&&pose["index"].toInt()==index
            &&pose["frame_id"].toString()==QString::fromLatin1(f[2])&&pose["ticks"].toString()==QString::fromLatin1(f[3]),
            "原图与位姿编号或时间戳不符，已停止。请保留整组原始文件。");
        if(pose["status"]!="ok"){++r.skipped;continue;}
        auto m=eye::matrix(pose["base_from_tool"]);
        QFile bmp(d.filePath(name));
        if(!bmp.open(QIODevice::ReadOnly)){++r.skipped;continue;}
        auto bytes=bmp.readAll();
        cv::Mat gray=cv::imdecode(cv::Mat(1,int(bytes.size()),CV_8U,bytes.data()),cv::IMREAD_GRAYSCALE);
        require(gray.cols==cal.width&&gray.rows==cal.height,"原图与标定分辨率不一致。");
        auto xyz=project(stripe(gray,threshold,direction),cal,m);
        if(xyz.size()<30){++r.skipped;continue;}
        require(r.points.size()+xyz.size()<=maxPoints,"点数超出 300 万，请缩短采集。");
        r.points.insert(r.points.end(),xyz.begin(),xyz.end());++r.used;
    }
    require(poses.atEnd(),"位姿与原图记录长度不匹配。");
    require(r.used>=4,"有效轮廓不足 4 帧，请检查光条、阈值和位姿匹配。");
}
void readText(Result &r,QString path){
    QFile file(path);require(file.open(QIODevice::ReadOnly),"点云文件无法打开。");
    while(!file.atEnd()){
        auto line=file.readLine().trimmed();
        if(line.isEmpty()||line.startsWith('#'))continue;
        auto v=line.replace(',',' ').simplified().split(' ');
        require(v.size()>=3,"每行至少需要 X Y Z 三个数。");
        Point p;
        for(int i=0;i<3;++i){
            bool ok=false;p[i]=v[i].toDouble(&ok);
            require(ok&&std::isfinite(p[i])&&std::abs(p[i])<1e6,"请导入无表头的毫米 XYZ 点云，每行前三列为坐标。");
        }
        require(r.points.size()<maxPoints,"请裁剪至目标内角附近，最多 300 万点。");
        r.points.push_back(p);
    }
}
}
Result process(QString file,int threshold,int direction){
    Result r;
    try{
        if(file.isEmpty()){r.source="合成示例 · 单侧缺测";r.points=example();}
        else if(QFileInfo(file).isDir()){r.source="采集记录 · 基座系";readSession(r,file,threshold,direction);}
        else{r.source="导入点云 · 文件坐标系";readText(r,file);}
        try{extract(r);}catch(const std::exception &e){r.error=QString::fromUtf8(e.what());}
    }catch(const std::exception &e){r.points.clear();r.error=QString::fromUtf8(e.what());}
    return r;
}
void save(const Result &r,const QString &root,int threshold,int direction,QString &folder){
    require(!root.trimmed().isEmpty()&&!r.points.empty(),"缺少输出目录或点云。");
    QDir d(QDir(root).filePath("立焊点云/"+QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss_zzz_")
        +QUuid::createUuid().toString(QUuid::Id128).left(6)));
    require(d.mkpath("."),"无法创建结果目录。");
    auto write=[&](QString name,auto fill){
        QSaveFile f(d.filePath(name));require(f.open(QIODevice::WriteOnly),"无法写入 "+name);
        QTextStream s(&f);s.setRealNumberNotation(QTextStream::FixedNotation);s.setRealNumberPrecision(5);
        fill(s);s.flush();require(s.status()==QTextStream::Ok&&f.commit(),"保存失败 "+name);
    };
    write("cloud.xyz",[&](QTextStream &s){for(auto p:r.points)s<<p[0]<<' '<<p[1]<<' '<<p[2]<<'\n';});
    write("sections.csv",[&](QTextStream &s){
        s<<QChar(0xfeff)<<"section,segment,x_mm,y_mm,z_mm,face_a,face_b,review\n";
        int index=0;
        for(auto &v:r.rows){
            s<<++index<<','<<v.segment<<',';
            if(v.segment)s<<v.point[0]<<','<<v.point[1]<<','<<v.point[2];
            else s<<",,";
            s<<','<<v.a<<','<<v.b<<','<<v.issue<<'\n';
        }
    });
    write("复核说明.txt",[&](QTextStream &s){
        s<<r.source<<"\n毫米，假定 Z 轴竖直。截面间隔 3 mm。segment=0 表示无有效交点，禁止跨段连接。\n"
         <<"点数 "<<r.points.size()<<"，有效截面 "<<r.count<<"，分段 "<<r.segments
         <<"，有效帧 "<<r.used<<"，跳过帧 "<<r.skipped<<"\n光条阈值 "<<threshold<<"，方向模式 "<<direction
         <<"（0 自动，1 逐行，2 逐列，仅采集目录生效）\n"<<r.error
         <<"\n双板交线为局部拟合参考。未确认物理起终点、过焊孔或定位精度。禁止用作运动指令。\n";
    });
    folder=d.absolutePath();
}
}
