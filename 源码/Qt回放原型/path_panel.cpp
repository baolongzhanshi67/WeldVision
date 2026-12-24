#include "live_panel.h"
#include "robot_panel.h"
#include "welding_path.h"

namespace {
QString positionName(const QJsonObject &row){
    return QStringList{"平焊","立焊","圆弧焊"}.at(row["weld_position"].toArray().first().toInt());
}
QString description(const QJsonObject &row){
    auto contact=[&](QString key){
        return row[key].toArray().first().toInt()?QString("与板面相接"):QString("自由端或未检测到接触");
    };
    auto xyz=[&](QString key,int decimals){
        QStringList values;
        for(auto v:row[key].toArray())values<<QString::number(v.toDouble(),'f',decimals);
        return values.join("    ");
    };
    const auto angle=row["angle_deg"].toArray().first().toDouble();
    return QString("%1 号 · %2    用户系（现场全局）\n\n粗起点 XYZ / mm    %3\n粗终点 XYZ / mm    %4\n方向向量    %5\n%6    %7°\n起点    %8\n终点    %9")
        .arg(row["seam_id"].toInt()).arg(positionName(row),xyz("start_point",3),xyz("end_point",3),xyz("direction",6),
             positionName(row)=="立焊"?"焊枪朝向角":"方向角").arg(angle,0,'f',3).arg(contact("start_angle"),contact("end_angle"));
}
}

void LivePanel::setupPath(QGridLayout *grid){
    auto *bar=new QHBoxLayout;
    auto *load=new QPushButton("导入焊道 JSON");
    load->setToolTip("批量读取用户系粗起终点。按文件顺序逐条选择，本次关闭软件后需重新导入。");
    connect(load,&QPushButton::clicked,this,[this]{
        const auto path=QFileDialog::getOpenFileName(this,"导入焊道 · 用户系（现场全局）",{},"JSON (*.json)");
        if(path.isEmpty())return;
        const auto error=importPath(path);
        if(!error.isEmpty())notify("未更改焊道。"+error,Severity::Warning);
    });
    bar->addWidget(load);
    seamChoice.setObjectName("roughSeam");
    seamChoice.addItem("手动输入 · 基座系");
    seamChoice.setMinimumContentsLength(20);
    seamChoice.setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    seamChoice.setMaxVisibleItems(14);
    bar->addWidget(&seamChoice,1);
    previousSeam.setText("上一条");
    nextSeam.setText("下一条");
    seamInfo.setText("详情");
    for(auto *b:{&previousSeam,&nextSeam,&seamInfo})bar->addWidget(b);
    connect(&previousSeam,&QPushButton::clicked,this,[this]{seamChoice.setCurrentIndex(seamChoice.currentIndex()-1);});
    connect(&nextSeam,&QPushButton::clicked,this,[this]{seamChoice.setCurrentIndex(seamChoice.currentIndex()+1);});
    connect(&seamInfo,&QPushButton::clicked,this,[this]{
        QMessageBox::information(this,"焊道详情",description(paths.at(seamChoice.currentIndex()-1).toObject()));
    });
    connect(&seamChoice,&QComboBox::currentIndexChanged,this,&LivePanel::selectPath);
    trackingLimit.setRange(0,100000);
    trackingLimit.setObjectName("trackingLimit");
    trackingLimit.setSpecialValueText("手动停止");
    trackingLimit.setMinimumWidth(125);
    trackingLimit.setToolTip("只限制本轮实时跟踪。设为 0 时显示手动停止，不限制帧数。");
    bar->addSpacing(10);
    bar->addWidget(new QLabel("跟踪帧数"));
    bar->addWidget(&trackingLimit);
    grid->addLayout(bar,3,0,1,8);
    selectPath(0);
}

QString LivePanel::importPath(const QString &file){
    if(!taskInputs->isEnabled())return "请先停止采集。";
    QFile f(file);
    if(!f.open(QIODevice::ReadOnly))return "无法打开焊道文件。";
    const auto bytes=f.readAll();
    if(f.error()!=QFileDevice::NoError)return "未能完整读取焊道文件。";
    const auto error=welding::parsePath(bytes,paths);
    if(!error.isEmpty())return error;
    {
        QSignalBlocker block(seamChoice);
        seamChoice.clear();
        seamChoice.addItem("手动输入 · 基座系");
        for(int i=0;i<paths.size();++i){
            const auto row=paths.at(i).toObject();
            const int id=row["seam_id"].toInt();
            seamChoice.addItem(QString("%1 号 · %2 · 用户系    %3/%4").arg(id).arg(positionName(row)).arg(i+1).arg(paths.size()),id);
        }
        seamChoice.setCurrentIndex(1);
    }
    selectPath(1);
    notify(QString("已导入 %1 条用户系焊道。按文件顺序切换，选「手动输入」可恢复基座系粗点。").arg(paths.size()));
    return {};
}

void LivePanel::selectPath(int index){
    previousSeam.setEnabled(index>1);
    nextSeam.setEnabled(index>=0&&index<paths.size());
    seamInfo.setEnabled(index>0);
    if(!usingPath&&index<=0)return;
    if(!usingPath){
        for(int i=0;i<3;++i){
            manualDraft[i]=rough[i].value();
            manualDraft[i+3]=roughEnd[i].value();
        }
        manualOutput=outputMode.currentIndex();
        manualAutoEnd=autoEnd.isChecked();
        usingPath=true;
        pathUser.setValue(robotPanel->userNumber());
        outputMode.addItems({"用户系 · 相机时钟","用户系 · 收帧估算"});
        // A base-frame measurement must never silently become a user-frame measurement.
        autoEnd.setChecked(false);
        outputMode.setCurrentIndex(0);
    }
    if(index==0){
        usingPath=false;
        outputMode.setCurrentIndex(manualOutput);
        while(outputMode.count()>3)outputMode.removeItem(outputMode.count()-1);
        autoEnd.setChecked(manualAutoEnd);
    }
    const auto row=usingPath?paths.at(index-1).toObject():QJsonObject{};
    const auto start=row["start_point"].toArray(),end=row["end_point"].toArray();
    for(int i=0;i<3;++i){
        for(auto *box:{&rough[i],&roughEnd[i]}){
            box->setReadOnly(usingPath);
            box->setButtonSymbols(usingPath?QAbstractSpinBox::NoButtons:QAbstractSpinBox::UpDownArrows);
            box->setToolTip(usingPath?"用户系（现场全局），单位 mm。切回手动输入可恢复基座系粗点。":"机器人基座坐标，单位 mm。");
        }
        rough[i].setValue(usingPath?start.at(i).toDouble():manualDraft[i]);
        roughEnd[i].setValue(usingPath?end.at(i).toDouble():manualDraft[i+3]);
    }
    seamChoice.setToolTip(usingPath?description(row):QString());
    if(outputMode.currentIndex()==0)
        baseHint.setText(usingPath?"粗点为用户系 · 自动终点需选用户系输出":"不需要连接机械臂");
}

void LivePanel::applyRough(ExperimentSettings &cfg) const{
    if(!usingPath){
        cfg.rough={rough[0].value(),rough[1].value(),rough[2].value()};
        cfg.roughEnd={roughEnd[0].value(),roughEnd[1].value(),roughEnd[2].value()};
        return;
    }
    cfg.importedSeam=paths.at(seamChoice.currentIndex()-1).toObject();
    auto read=[&](QString key){
        const auto v=cfg.importedSeam[key].toArray();
        return ScanPosition{v.at(0).toDouble(),v.at(1).toDouble(),v.at(2).toDouble()};
    };
    cfg.rough=read("start_point");
    cfg.roughEnd=read("end_point");
    if(outputMode.currentIndex()>=3)cfg.outputUser=pathUser.value();
}
