#include "live_panel.h"
#include <cmath>
#ifdef Q_OS_WIN
#include <windows.h>
#endif
#include <stdexcept>

void LivePanel::setupProfiles(QHBoxLayout *bar)
{
    autoPath=QStandardPaths::writableLocation(QStandardPaths::AppLocalDataLocation)+"/settings-v1.json";
    importProfile.setText("导入参数");
    exportProfile.setText("导出参数");
    importProfile.setToolTip("加载完整工作台配置，保留本机输出目录。单独导入内参请用系统标定页。");
    bar->insertWidget(1,&exportProfile);
    bar->insertWidget(1,&importProfile);
    saveTimer.setSingleShot(true);
    connect(&saveTimer,&QTimer::timeout,this,[this]{saveProfile(autoPath);});
    connect(&exportProfile,&QPushButton::clicked,this,[this]{
        const auto name=QFileDialog::getSaveFileName(this,"导出工作台参数","WeldVision.json","JSON (*.json)");
        if(!name.isEmpty() && saveProfile(name)) log->add("参数","已导出 "+name);
    });
    connect(&importProfile,&QPushButton::clicked,this,[this]{
        const auto name=QFileDialog::getOpenFileName(this,"导入工作台参数",{},"JSON (*.json)");
        if(!name.isEmpty() && loadProfile(name,false)) scheduleSave();
    });
    if(QFileInfo::exists(autoPath)) loadProfile(autoPath,true);
    connect(&camera,&QComboBox::currentIndexChanged,this,[this]{
        if(!camera.currentData().toString().isEmpty()) {
            preferredCamera=camera.currentData().toString();
            scheduleSave();
        }
    });
    for(auto *box : {&fps,&exposure,&gain,&rough[0],&rough[1],&rough[2],&roughEnd[0],&roughEnd[1],&roughEnd[2]})
        connect(box,&QDoubleSpinBox::valueChanged,this,[this]{scheduleSave();});
    for(auto *box : {&trackingLimit,&imageCount})
        connect(box,&QSpinBox::valueChanged,this,[this]{scheduleSave();});
    for(auto *box : {&trackingImages,&manualExposure,&autoEnd})
        connect(box,&QCheckBox::toggled,this,[this]{scheduleSave();});
    connect(&outputMode,&QComboBox::currentIndexChanged,this,[this]{scheduleSave();});
    connect(&endRadius,&QDoubleSpinBox::valueChanged,this,[this]{scheduleSave();});
    connect(&advance,&QDoubleSpinBox::valueChanged,this,[this]{scheduleSave();});
    connect(&outputFolder,&QLineEdit::textChanged,this,[this]{scheduleSave();});
}

void LivePanel::scheduleSave()
{
    if(!restoring && !autoPath.isEmpty()) saveTimer.start(500);
}

QJsonObject LivePanel::snapshot() const
{
    QJsonArray lines,origin,end;
    for(const auto &f:fit)
        lines.append(QJsonArray{f.firstColumn,f.firstRow,f.endColumn,f.endRow,0,f.minPeak});
    for(int i=0;i<3;++i){origin.append(rough[i].value());end.append(roughEnd[i].value());}
    QJsonObject data{{"format","WeldVision/1"},{"camera",preferredCamera},{"fps",fps.value()},
        {"manual",manualExposure.isChecked()},{"exposure",exposure.value()},{"gain",gain.value()},
        {"saveImages",trackingImages.isChecked()},{"imageCount",imageCount.value()},{"limit",trackingLimit.value()},
        {"rough",origin},{"end",end},{"lines",lines},{"roiSerial",regionCameraSerial},
        {"width",regionImageSize.width()},{"height",regionImageSize.height()},{"calibration",QJsonValue::Null}};
    data["autoEnd"]=autoEnd.isChecked();data["endRadiusMm"]=endRadius.value();
    data["outputMode"]=outputMode.currentIndex();
    data["timeAdvanceMs"]=advance.value();
    if(calibration){
        auto fields=calibrationOutputFields(*calibration);
        for(int i=0;i<2;++i)
            if(laserPlanes[i]){
                const auto &p=*laserPlanes[i];
                fields[i?"tracking_laser_plane":"start_laser_plane"]=QJsonArray{p[0],p[1],p[2],p[3]};
            }
        data["calibration"]=fields;
    }
    return data;
}

bool LivePanel::saveProfile(const QString &path)
{
    auto data=snapshot();
    if(path==autoPath){
        data["output"]=outputFolder.text();
        data["appDir"]=QCoreApplication::applicationDirPath();
        QDir().mkpath(QFileInfo(path).absolutePath());
    }
    QSaveFile out(path);
    const auto bytes=QJsonDocument(data).toJson();
    if(out.open(QIODevice::WriteOnly)&&out.write(bytes)==bytes.size()&&out.commit()) return true;
#ifdef Q_OS_WIN
    // Some redirected profile directories reject Qt's native temporary-file rename.
    // Stage explicitly in the destination directory, then replace only a complete file.
    QFile stage(path+"."+QUuid::createUuid().toString(QUuid::Id128)+".tmp");
    if(stage.open(QIODevice::WriteOnly|QIODevice::NewOnly)){
        const bool complete=stage.write(bytes)==bytes.size() && stage.flush();
        stage.close();
        const auto src=QDir::toNativeSeparators(stage.fileName()).toStdWString();
        const auto dst=QDir::toNativeSeparators(QFileInfo(path).absoluteFilePath()).toStdWString();
        if(complete && MoveFileExW(src.c_str(),dst.c_str(),
                                    MOVEFILE_COPY_ALLOWED|MOVEFILE_WRITE_THROUGH|MOVEFILE_REPLACE_EXISTING)) return true;
        const auto error=GetLastError();
        stage.remove();
        log->add("参数",QString("备用写入失败，系统错误 %1").arg(error),Severity::Warning);
    }
#endif
    log->add("参数","写入失败 "+path+"  "+out.errorString(),Severity::Error);
    return false;
}

bool LivePanel::loadProfile(const QString &path,bool automatic)
{
    try{
        QFile file(path);
        if(!file.open(QIODevice::ReadOnly)) throw std::runtime_error("无法打开参数文件");
        const auto d=QJsonDocument::fromJson(file.readAll()).object();
        auto check=[](bool valid){ if(!valid) throw std::runtime_error("参数格式、取值范围或选区有误，保留当前配置"); };
        check(d["format"].toString()=="WeldVision/1" && d.contains("calibration"));
        auto number=[&](QJsonValue v,double lo,double hi,bool integer=false){
            const double x=v.toDouble();
            check(v.isDouble() && std::isfinite(x) && x>=lo && x<=hi && (!integer || x==std::floor(x)));
            return x;
        };
        for(auto key:{"manual","saveImages"}) check(d[key].isBool());
        check(d["camera"].isString() && d["roiSerial"].isString());
        if(d.contains("autoEnd"))check(d["autoEnd"].isBool());
        if(d.contains("endRadiusMm"))number(d["endRadiusMm"],1,100);
        if(d.contains("outputMode"))number(d["outputMode"],0,2,true);
        if(d.contains("timeAdvanceMs"))number(d["timeAdvanceMs"],-250,250);
        number(d["fps"],1,23.5);number(d["gain"],0,24);number(d["exposure"],1,1000000);
        number(d["imageCount"],1,5000,true);number(d["limit"],0,100000,true);
        for(auto key:{"rough","end"}){
            const auto values=d[key].toArray();
            check(values.size()==3);
            for(auto v:values) number(v,-100000,100000);
        }
        const QSize size(int(number(d["width"],-1,65535,true)),int(number(d["height"],-1,65535,true)));
        const auto lines=d["lines"].toArray();
        check(lines.size()==2);
        std::array<weld::FitOptions,2> options;
        std::array<QRect,2> boxes;
        for(int i=0;i<2;++i){
            const auto row=lines[i].toArray();
            check(row.size()==6);
            for(int j=0;j<4;++j)number(row[j],0,65535,true);
            number(row[4],-1,1,true); // Older files forced a direction. Always infer it on the new scan.
            options[i]={row[1].toInt(),row[3].toInt(),0,number(row[5],1,255),row[0].toInt(),row[2].toInt()};
            if(row[2].toInt()==0) {check(row[0].toInt()==0);continue;}
            boxes[i]=QRect(row[0].toInt(),row[1].toInt(),row[2].toInt()-row[0].toInt(),row[3].toInt()-row[1].toInt());
            check(!d["roiSerial"].toString().isEmpty() && boxes[i].width()>24 && boxes[i].height()>=150 &&
                QRect(QPoint(),size).contains(boxes[i]));
        }
        // Independent tasks may be configured at different working distances.
        std::optional<CameraCalibration> cal;
        decltype(laserPlanes) planes{};
        if(!d["calibration"].isNull()){
            const auto fields=d["calibration"].toObject();
            cal=parseCameraCalibration(fields);
            planes={parseLaserPlane(fields["start_laser_plane"]),parseLaserPlane(fields["tracking_laser_plane"])};
        }
        const auto selected=camera.currentData().toString();
        if(!selected.isEmpty() && ((cal && selected!=cal->serial) ||
           (!d["roiSerial"].toString().isEmpty() && selected!=d["roiSerial"].toString())))
            throw std::runtime_error("当前相机与文件中的选区或标定序列号不符，未导入");
        QScopedValueRollback<bool> guard(restoring,true);
        if (d["fixed"].toBool() || d["trial"].toBool() || d["calibration"].toObject()["fixed_base_from_camera"].isArray())
            log->add("参数","已忽略旧版固定基座和手动模式设置，起点将自动判断。");
        preferredCamera=selected.isEmpty()?d["camera"].toString():selected;
        calibration=cal;laserPlanes=planes;fit=options;
        autoEnd.setChecked(d["autoEnd"].toBool());endRadius.setValue(d["endRadiusMm"].toDouble(10));
        outputMode.setCurrentIndex(d["outputMode"].toInt());
        advance.setValue(d["timeAdvanceMs"].toDouble());
        regionCameraSerial=d["roiSerial"].toString();regionImageSize=size;
        fps.setValue(d["fps"].toDouble());gain.setValue(d["gain"].toDouble());
        exposure.setValue(d["exposure"].toDouble());
        imageCount.setValue(d["imageCount"].toInt());trackingLimit.setValue(d["limit"].toInt());
        manualExposure.setChecked(d["manual"].toBool());trackingImages.setChecked(d["saveImages"].toBool());
        for(int i=0;i<3;++i){
            rough[i].setValue(d["rough"].toArray()[i].toDouble());
            roughEnd[i].setValue(d["end"].toArray()[i].toDouble());
        }
        if(automatic && d["appDir"].toString()==QCoreApplication::applicationDirPath() && !d["output"].toString().isEmpty())
            outputFolder.setText(d["output"].toString());
        sensorView.showRegions({});deviceView.showRegions({});
        refreshCalibration();updateReadiness();
        log->add("参数",automatic?"已恢复上次配置，请复核设备、标定和坐标。":"参数已导入，保留本机输出目录。");
        return true;
    }catch(const std::exception &e){
        log->add("参数",QString::fromUtf8(e.what())+"  "+path,Severity::Error);
        return false;
    }
}
