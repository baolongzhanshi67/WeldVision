#pragma once
#include "weld_start.h"
#include <QtWidgets>
#include <deque>
#include <cmath>

inline QString stripeQuality(const QImage &im, QRect region={}, double peak=24)
{
    if(im.isNull())return {};
    const auto box=region.isEmpty()?im.rect():region.intersected(im.rect());
    if(box.isEmpty())return "选区超出图像";
    int rows=0,bright=0,clipped=0,multiple=0;
    for(int y=box.top(); y<=box.bottom(); y+=8) {
        const auto *line=im.constScanLine(y);
        const bool mono=im.format()==QImage::Format_Grayscale8;
        int high=0,prev=-100000,groups=0;
        for(int x=box.left(); x<=box.right();++x){
            const int v=mono?int(line[x]):qGray(im.pixel(x,y));
            high=std::max(high,v);
            if(v>=std::max(100.,peak)){
                if(x-prev>18) ++groups;
                prev=x;
            }
        }
        ++rows;bright+=high>=peak;clipped+=high==255;multiple+=groups>=2;
    }
    QStringList flags;
    if(bright*10<rows) flags<<"亮行偏少";
    if(clipped*10>=rows) flags<<"有饱和";
    if(multiple*5>=rows) flags<<"多亮带，检查反光或双线";
    return QString("亮行 %1% · 满值行 %2%").arg(100*bright/rows).arg(100*clipped/rows)
        +(flags.isEmpty()?QString():"　"+flags.join(" / "));
}

class PixelTrend : public QWidget
{
    std::deque<std::optional<weld::PixelPoint>> points;
public:
    PixelTrend() {
        setMinimumHeight(80);
        setToolTip("最近 120 帧的单帧折点像素坐标。未检出时断开，纵轴按各自数据范围缩放。");
    }
    void reset(){points.clear();update();}
    void push(std::optional<weld::PixelPoint> pt) {
        points.push_back(pt);
        if(points.size()>120)points.pop_front();
        update();
    }
    void paintEvent(QPaintEvent *) override {
        QPainter p(this);
        p.fillRect(rect(),Qt::white);
        p.setRenderHint(QPainter::Antialiasing);
        for(int k=0;k<2;++k){
            auto axis=[k](const weld::PixelPoint &pt){return k?pt.v:pt.u;};
            double lo=1e10,hi=-1e10;
            for(const auto &v:points)if(v){lo=std::min(lo,axis(*v));hi=std::max(hi,axis(*v));}
            const int h=height()/2,y=h*k;
            p.setPen(QColor("#dee7eb"));
            p.drawLine(0,y,width(),y);
            p.setPen(QPen(QColor(k?"#16639c":"#10725c"),1.7));
            const auto range=hi<lo?QString("等待数据"):QString("%1–%2").arg(qRound(lo)).arg(qRound(hi));
            p.drawText(6,y+h/2+5,(k?"v  ":"u  ")+range+" px");
            std::optional<QPointF> prev;
            int n=0;
            for(const auto &v:points){
                const double x=152+(width()-160.)*n++/119;
                if(!v){prev.reset();continue;}
                const QPointF pt(x,y+h/2-(axis(*v)-(lo+hi)/2)*(h-10)/std::max(10.,hi-lo));
                if(prev)p.drawLine(*prev,pt);
                else p.drawPoint(pt);
                prev=pt;
            }
        }
    }
};
