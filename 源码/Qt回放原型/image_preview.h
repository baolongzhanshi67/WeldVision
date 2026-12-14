#pragma once

#include <QImage>
#include <QMouseEvent>
#include <QPainter>
#include <QWidget>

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
        image = source;
        marker = point;
        mark = showPoint;
        update();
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
        painter.fillRect(rect(), QColor("#172630"));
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
        painter.restore();
        if (dragStart) {
            painter.setPen(QPen(Qt::white, 1, Qt::DashLine));
            painter.drawRect(dragBox);
        }
        if (mark) {
            const QPointF point(target.x() + marker.x() * target.width() / image.width(),
                                target.y() + marker.y() * target.height() / image.height());
            painter.setRenderHint(QPainter::Antialiasing);
            painter.setPen(QPen(QColor("#ff7564"), 2));
            painter.drawEllipse(point, 7, 7);
        }
    }

    void mousePressEvent(QMouseEvent *event) override
    {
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
        if (!dragStart) {
            QWidget::mouseMoveEvent(event);
            return;
        }
        dragBox = QRectF(*dragStart, event->position()).normalized().intersected(imageTarget());
        update();
    }

    void mouseReleaseEvent(QMouseEvent *event) override
    {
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

private:
    QRect imageTarget() const
    {
        const QSize size = image.size().scaled(this->size(), Qt::KeepAspectRatio);
        return {(width() - size.width()) / 2, (height() - size.height()) / 2, size.width(), size.height()};
    }

    QImage image;
    QString emptyMessage = "等待读取原图";
    QPointF marker;
    bool mark = false;
    std::array<QRect, 2> regions;
    std::function<void(const QRect &)> regionSelected;
    std::optional<QPointF> dragStart;
    QRectF dragBox;
};
