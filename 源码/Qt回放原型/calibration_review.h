#pragma once
#include <QJsonArray>
#include <QJsonObject>
#include <QMap>
#include <QStringList>
#include <algorithm>
#include <vector>

// Positions refer to the caller's checked rows, never to an already reduced list.
struct CalibrationReview {
    std::vector<int> kept;
    QMap<int,QString> skipped;
    QStringList warnings;
    void drop(int i,QString why){
        skipped[kept.at(i)]=why;
        kept.erase(kept.begin()+i);
    }
    QString report(const std::vector<int>& rows,QJsonObject &out) const {
        QJsonArray unused;
        QStringList lines;
        for(auto it=skipped.cbegin();it!=skipped.cend();++it){
            int index=rows.at(it.key())+1;
            unused.append(QJsonObject{{"index",index},{"reason",it.value()}});
            if(lines.size()<5)lines<<QString("第 %1 项 · %2").arg(index).arg(it.value());
        }
        if(unused.size()>5)lines<<QString("另有 %1 项，详见列表和文件").arg(unused.size()-5);
        out["auto_skipped"]=unused;
        out["quality_warnings"]=QJsonArray::fromStringList(warnings);
        return (lines.isEmpty()?QString():QString("\n自动排除 %1 项\n").arg(unused.size())+lines.join("\n"))+
               (warnings.isEmpty()?QString():"\n"+warnings.join("\n"));
    }
    static double median(std::vector<double> v){
        if(v.empty())return 0;
        std::sort(v.begin(),v.end());
        return (v[v.size()/2]+v[(v.size()-1)/2])*.5;
    }
};
