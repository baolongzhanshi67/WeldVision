#pragma once
#include <opencv2/core.hpp>
#include <QJsonObject>
#include <QString>
#include <QStringList>
#include <functional>
#include <memory>
#include <optional>
#include <vector>

namespace groove {
using Point=cv::Vec3d;
using Points=std::vector<Point>;
using UV=cv::Point2d;
struct Settings {
    bool vertical=false,reverse=false;
    // Flat: yaw of the weld axis. Vertical: yaw of the outward plate normal.
    double yaw=0,pitch=2,designDepth=0;
    int threshold=35,direction=0;
};
struct Axes {
    Point along,across,normal;
    Point world(double s,double u,double h)const{return along*s+across*u+normal*h;}
};
Axes axes(const Settings &cfg);
struct Lip {
    double mouth=0,top=0,root=0,bottom=0,faceSlope=0,plateSlope=0;
    double plate(double u)const{return top+plateSlope*(u-mouth);}
    double face(double u)const{return top+faceSlope*(u-mouth);}
};
struct Section {
    int key=0,segment=0;
    double s=0;
    std::vector<UV> profile;
    Lip left,right;
    std::optional<double> mouth,angle,visible,gap,rise,area,areaChange,addedOffset;
    std::optional<UV> center;
    QString issue,breakBefore;
    bool nominal=false;
    bool valid()const{return segment>0&&center&&issue.isEmpty();}
};
struct Data {
    Points points;
    QString source,frame,path;
    // Kept in memory for comparing acquisitions only. Never exported.
    QJsonObject identity;
    bool demo=false;
};
struct Scan {
    Settings cfg;
    int layer=0,pass=0,segments=0,count=0;
    QString frame,source,path;
    QByteArray fingerprint;
    QJsonObject identity;
    bool demo=false;
    std::vector<Section> rows;
    QString title()const;
    const Section *find(int key)const;
    std::optional<Point> position(const Section &r)const;
};
using Job=std::vector<std::shared_ptr<const Scan>>;
Data load(const QString &path,const Settings &cfg);
Data example(const Settings &cfg,int stage);
std::shared_ptr<const Scan> measure(Data data,const Settings &cfg,const Job &job={},int layer=0,int pass=0);
Job demonstration(Settings cfg);
QString save(const Job &job,const QString &parent);
// The exported review only contains measurements and matching hints. Read
// scan data exclusively from paths selected by the person opening the review.
struct Review {
    Settings cfg;
    bool demo=false,folders=false;
    QStringList stages;
};
Review inspectReview(const QString &file);
QStringList matchReview(const QString &file,const QString &parent);
Job reopen(const QString &file,const QStringList &sources,
           const std::function<bool(int,int)> &progress={});
QString describe(const Settings &cfg);
}
