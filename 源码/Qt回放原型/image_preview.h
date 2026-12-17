#pragma once

#include <QImage>
#include "weld_start.h"
#include <QMouseEvent>
#include <QPainter>
#include <QWidget>
#include <QWheelEvent>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <algorithm>
#include <cmath>

#include <array>
#include <functional>
#include <optional>

class ImagePreview : public QWidget
{
public:
    void showFrame(const QString &file, const QPointF &point = {}, bool showPoint = false)
    {
        showImage(QImage(file), point, showPoint);
    }

    void showImage(const QImage &source, const QPointF &point = {}, bool showPoint = false)
    {
        if (!source.isNull() && source.size() != originalSize) {
            originalSize = source.size();
            resetZoom();
        }
        trace={};
        auxiliary.reset();
        image = source;
        marker = point;
        mark = showPoint;
        if (pointButton)
            pointButton->setEnabled(mark && !image.isNull());
        update();
    }

    void showAuxiliary(std::optional<weld::PixelPoint> p) { auxiliary=p;update(); }
    void showFit(const weld::JointFit &fit) { trace=fit;update(); }

    void resetZoom()
    {
        factor = 1;
        center = {0.5,0.5};
        pan.reset();
        unsetCursor();
        update();
    }

    QWidget *viewTools(bool allowPoint = false)
    {
        auto *tools = new QWidget;
        auto *row = new QHBoxLayout(tools);
        row->setContentsMargins(0,0,0,0);
        hint = new QLabel("滚轮缩放 · 拖动平移");
        hint->setObjectName("pixelReadout");
        hint->setToolTip("指向图像查看原图像素坐标和灰度。255 为灰度上限。双击恢复全图。");
        setMouseTracking(true);
        hint->setStyleSheet("color:#486677;font-size:13px");
        hint->setMinimumWidth(135);
        hint->setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Preferred);
        row->addWidget(hint,1);

        if (allowPoint) {
            auto *focus = new QPushButton("放大折点");
            focus->setToolTip("以当前帧折点为中心放大，切帧时保持同一观察区域");
            connect(focus, &QPushButton::clicked, this, [this] {
                if (!mark || image.isNull()) return;
                factor = 4;
                center = {marker.x()/image.width(), marker.y()/image.height()};
                clampCenter();
                update();
            });
            pointButton = focus;
            focus->setEnabled(false);
            row->addWidget(focus);
        }
        auto *fit = new QPushButton("适应窗口");
        connect(fit, &QPushButton::clicked, this, &ImagePreview::resetZoom);
        row->addWidget(fit);
        return tools;
    }

    const QImage &currentImage() const { return image; }

    void setEmptyMessage(const QString &message)
    {
        emptyMessage = message;
        update();
    }

    void showRegions(const std::array<QRect, 2> &bounds)
    {
        regions = bounds;
        update();
    }

    void onRegionSelected(const std::function<void(const QRect &)> &callback)
    {
        regionSelected = callback;
        setCursor(Qt::CrossCursor);
    }

protected:
    void paintEvent(QPaintEvent *) override
    {
        QPainter painter(this);
        const auto area = viewport();
        if (hint) {
            const auto cursor = mapFromGlobal(QCursor::pos());
            if (area.contains(cursor) && !image.isNull() && underMouse()) {
                const auto target = imageTarget();
                const auto local = cursor - target.topLeft();
                const int u = int((local.x()+.5)*image.width()/target.width());
                const int v = int((local.y()+.5)*image.height()/target.height());
                if (image.valid(u,v)) {
                    const int gray = qGray(image.pixel(u,v));
                    hint->setText(QString("(%1, %2)  灰度 %3%4").arg(u).arg(v).arg(gray).arg(gray==255 ? " · 满值" : ""));
                }
            } else {
                hint->setText("滚轮缩放 · 拖动平移");
            }
        }
        painter.fillRect(rect(), QColor("#e5edf2"));
        painter.setClipRect(area);
        painter.fillRect(area, QColor("#172630"));
        if (image.isNull()) {
            painter.setPen(QColor("#cddbe5"));
            painter.drawText(rect(), Qt::AlignCenter, emptyMessage);
            return;
        }
        const QRect target = imageTarget();
        painter.setRenderHint(QPainter::SmoothPixmapTransform);
        painter.drawImage(target, image);
        painter.save();
        painter.translate(target.topLeft());
        painter.scale(target.width() / double(image.width()), target.height() / double(image.height()));
        for (int line = 0; line < 2; ++line) {
            QPen pen(QColor(line == 0 ? "#56e0ff" : "#ffc76a"), 2);
            pen.setCosmetic(true);
            painter.setPen(pen);
            if (!regions[line].isEmpty())
                painter.drawRect(QRectF(regions[line]));
        }
        if(trace.point || trace.rejected) {
            const auto pt=trace.point?*trace.point:*trace.rejected;
            auto arm=[&](double slope,double span,QColor color) {
                QPen pen(color,1.6,trace.rejected?Qt::DashLine:Qt::SolidLine);
                pen.setCosmetic(true);painter.setPen(pen);
                painter.drawLine(QPointF(pt.u,pt.v),QPointF(pt.u+span*slope,pt.v+span));
            };
            arm(trace.upperSlope,-85,QColor("#35c9ff"));
            arm(trace.lowerSlope,116,QColor("#ffac35"));
            QPen dots(QColor("#49f58a"),3);dots.setCosmetic(true);painter.setPen(dots);
            for(const auto &v:trace.samples)painter.drawPoint(QPointF(v.u,v.v));
            if(trace.rejected) {
                QPen crossed(QColor("#ff4357"),2);crossed.setCosmetic(true);painter.setPen(crossed);
                for(int k:{-1,1})painter.drawLine(QPointF(pt.u-8,pt.v-k*8),QPointF(pt.u+8,pt.v+k*8));
            }
        }
        painter.restore();
        if (dragStart) {
            painter.setPen(QPen(Qt::white, 1, Qt::DashLine));
            painter.drawRect(dragBox);
        }
        if (auxiliary) {
            const QPointF point(target.x() + auxiliary->u * target.width()/image.width(),
                                target.y() + auxiliary->v * target.height()/image.height());
            painter.setPen(QPen(QColor("#43dafb"), 2));
            painter.drawRect(QRectF(point.x()-7,point.y()-7,14,14));
        }
        if (mark && !trace.rejected) {
            const QPointF point(target.x() + marker.x() * target.width() / image.width(),
                                target.y() + marker.y() * target.height() / image.height());
            painter.setRenderHint(QPainter::Antialiasing);
            painter.setPen(QPen(QColor("#ff7564"), 2));
            painter.drawEllipse(point, 7, 7);
        }
    }

    void mousePressEvent(QMouseEvent *event) override
    {
        if (!regionSelected && !image.isNull() && factor > 1 && event->button() == Qt::LeftButton
            && viewport().contains(event->position().toPoint())) {
            pan = event->position();
            setCursor(Qt::ClosedHandCursor);
            event->accept();
            return;
        }
        if (!regionSelected || image.isNull() || event->button() != Qt::LeftButton ||
            !imageTarget().contains(event->position().toPoint())) {
            QWidget::mousePressEvent(event);
            return;
        }
        dragStart = event->position();
        dragBox = {};
        event->accept();
    }

    void mouseMoveEvent(QMouseEvent *event) override
    {
        if (hint) update();
        if (pan) {
            const auto delta = event->position() - *pan;
            pan = event->position();
            const auto size = imageTarget().size();
            center -= QPointF(delta.x()/size.width(),delta.y()/size.height());
            clampCenter();
            update();
            return;
        }
        if (!dragStart) {
            QWidget::mouseMoveEvent(event);
            return;
        }
        dragBox = QRectF(*dragStart, event->position()).normalized().intersected(imageTarget());
        update();
    }

    void mouseReleaseEvent(QMouseEvent *event) override
    {
        if (pan && event->button() == Qt::LeftButton) {
            pan.reset();
            unsetCursor();
            return;
        }
        if (!dragStart || event->button() != Qt::LeftButton) {
            QWidget::mouseReleaseEvent(event);
            return;
        }
        const QRectF target = imageTarget();
        const auto selected = QRectF(*dragStart, event->position()).normalized().intersected(target);
        dragStart.reset();
        update();
        if (selected.isEmpty())
            return;
        const auto pixels = selected.translated(-target.topLeft());
        const double sx = image.width() / target.width();
        const double sy = image.height() / target.height();
        regionSelected(QRectF(pixels.x() * sx, pixels.y() * sy,
                              pixels.width() * sx, pixels.height() * sy).toAlignedRect()
                           .intersected(image.rect()));
    }

    void leaveEvent(QEvent *event) override
    {
        QWidget::leaveEvent(event);
        if (hint) hint->setText("滚轮缩放 · 拖动平移");
    }

    void mouseDoubleClickEvent(QMouseEvent *event) override
    {
        if (!regionSelected && event->button() == Qt::LeftButton)
            resetZoom();
    }

    void wheelEvent(QWheelEvent *event) override
    {
        const auto area = viewport();
        if (regionSelected || image.isNull() || !area.contains(event->position().toPoint())) {
            event->ignore();
            return;
        }
        const auto next = std::clamp(factor * std::pow(1.25, event->angleDelta().y()/120.), 1., 12.);
        const auto delta = event->position() - QRectF(area).center();
        center += QPointF(delta.x()/area.width(),delta.y()/area.height()) * (1/factor - 1/next);
        factor = next;
        clampCenter();
        update();
        event->accept();
    }

private:
    void clampCenter()
    {
        const double edge = .5/factor;
        center = {std::clamp(center.x(),edge,1-edge), std::clamp(center.y(),edge,1-edge)};
    }

    QRect viewport() const
    {
        const auto size = originalSize.scaled(this->size(), Qt::KeepAspectRatio);
        return {(width()-size.width())/2,(height()-size.height())/2,size.width(),size.height()};
    }

    QRect imageTarget() const
    {
        const auto area = viewport();
        const auto size = area.size()*factor;
        return {area.x()+qRound(area.width()*.5-center.x()*size.width()),
                area.y()+qRound(area.height()*.5-center.y()*size.height()),size.width(),size.height()};
    }

    QSize originalSize{2448,2048};
    double factor = 1;
    QPointF center{.5,.5};
    std::optional<QPointF> pan;
    QPushButton *pointButton = nullptr;
    QLabel *hint = nullptr;

    weld::JointFit trace;
    std::optional<weld::PixelPoint> auxiliary;
    QImage image;
    QString emptyMessage = "等待读取原图";
    QPointF marker;
    bool mark = false;
    std::array<QRect, 2> regions;
    std::function<void(const QRect &)> regionSelected;
    std::optional<QPointF> dragStart;
    QRectF dragBox;
};
