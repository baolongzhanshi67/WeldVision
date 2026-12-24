#pragma once
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QSet>
#include <cmath>

namespace welding {
// Only the agreed fields enter an experiment record. Preserve file order and
// double precision, and replace the current list only after the final row passes.
inline QString parsePath(const QByteArray &bytes,QJsonArray &result)
{
    QJsonParseError error;
    const auto doc=QJsonDocument::fromJson(bytes,&error);
    if(error.error!=QJsonParseError::NoError)
        return QString("JSON 格式错误，字节位置 %1。").arg(error.offset);
    const auto paths=doc.object()["path"].toArray();
    if(paths.isEmpty())return "需要包含至少一条焊道的 path 数组。";
    QJsonArray parsed;
    QSet<int> ids;
    for(int i=0;i<paths.size();++i){
        const auto row=paths.at(i).toObject();
        const int id=row["seam_id"].toInt(-1);
        QString prefix=QString("第 %1 条").arg(i+1);
        if(id<=0)return prefix+"的 seam_id 应为正整数。";
        prefix+=QString("（%1 号）").arg(id);
        if(ids.contains(id))return prefix+"的 seam_id 重复。";
        ids.insert(id);
        QJsonObject clean{{"seam_id",id}};
        for(QString key:{"start_point","end_point","direction"}){
            const auto a=row[key].toArray();
            const bool direction=key=="direction";
            if(a.size()!=3)return prefix+key+" 应包含三个数值。";
            double norm2=0;
            for(const auto v:a){
                const double x=v.toDouble();
                if(!v.isDouble()||!std::isfinite(x)||std::abs(x)>(direction?1.:100000.))
                    return prefix+key+(direction?" 分量应在 -1 到 1 之间。":" 坐标应为 ±100000 mm 以内的数值。");
                norm2+=x*x;
            }
            if(direction&&std::abs(std::sqrt(norm2)-1.)>.01)
                return prefix+"direction 应为单位向量。";
            clean[key]=a;
        }
        for(QString key:{"weld_position","angle_deg","start_angle","end_angle"}){
            const auto a=row[key].toArray();
            if(a.size()!=1||!a.first().isDouble()||!std::isfinite(a.first().toDouble()))
                return prefix+key+" 应为只含一个数字的数组。";
            if(key!="angle_deg"){
                const int flag=a.first().toInt(-1);
                const bool type=key=="weld_position";
                if(flag<0||flag>(type?2:1))return prefix+key+(type?" 应为 [0]、[1] 或 [2]。":" 应为 [0] 或 [1]。");
            }
            clean[key]=a;
        }
        parsed.append(clean);
    }
    result=parsed;
    return {};
}
}
