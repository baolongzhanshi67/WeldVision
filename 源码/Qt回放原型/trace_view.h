#pragma once
#include "replay_trace.h"
#include <QWidget>
#include <functional>
#include <memory>

class TraceView final:public QWidget {
public:
    explicit TraceView(QWidget *parent=nullptr);
    ~TraceView() override;
    void load(const QJsonArray &rows,const ReplayCoordinates &coords,int choice);
    void select(int index);
    std::function<void(int)> seek;
private:
    struct Data;
    std::unique_ptr<Data> d;
    void rebuild(bool reset);
};
