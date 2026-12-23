#pragma once

#include <QDoubleSpinBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QSpinBox>

inline constexpr double defaultSquareMm = 5.0;

inline void addBoardFields(QHBoxLayout &bar, QSpinBox &columns, QSpinBox &rows,
                           QDoubleSpinBox &pitch)
{
    columns.setRange(3, 40);
    rows.setRange(3, 40);
    columns.setValue(11);
    rows.setValue(8);
    pitch.setDecimals(3);
    pitch.setRange(.01, 500);
    pitch.setValue(defaultSquareMm);

    // Allow for the two side-by-side arrow buttons in the Windows 11 style.
    const auto addField = [&bar](const QString &name, QAbstractSpinBox &box,
                                 const QString &sample, const QString &hint) {
        auto *label = new QLabel(name);
        label->setBuddy(&box);
        label->setToolTip(hint);
        box.setToolTip(hint);
        box.setAccessibleName(name);
        box.setMinimumWidth(box.fontMetrics().horizontalAdvance(sample) + 64);
        box.setAlignment(Qt::AlignCenter);
        bar.addWidget(label);
        bar.addWidget(&box);
    };
    addField("内角点列数", columns, "88", "横向数棋盘内部的交点。配套棋盘横向 12 格，填 11。");
    bar.addSpacing(8);
    addField("内角点行数", rows, "88", "纵向数棋盘内部的交点。配套棋盘纵向 9 格，填 8。");
    bar.addSpacing(8);
    addField("方格边长（mm）", pitch, "888.888", "当前实物每格 5 mm。换板请按实测填写，旧 PDF 为 8 mm，原大板为 20 mm。");
}
