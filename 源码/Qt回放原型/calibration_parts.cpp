#include "calibration_parts.h"
#include "hand_eye.h"
#include <QCryptographicHash>
#include <QJsonArray>
#include <QJsonDocument>
#include <stdexcept>

namespace {
using Part=CalibrationParts::Part;
const std::array<QString,4> keys{"camera_matrix","start_laser_plane","tracking_laser_plane","hand_eye"};
const std::array<Part,3> results{Part::Start,Part::Tracking,Part::Eye};

QString reference(const QJsonObject &o)
{
    if(!o["camera_matrix"].isArray() || !o["distortion_coefficients"].isArray())return "unknown";
    QJsonArray values{o["camera_matrix"],o["distortion_coefficients"]};
    return QString::fromLatin1(QCryptographicHash::hash(QJsonDocument(values).toJson(QJsonDocument::Compact),
                                                         QCryptographicHash::Sha256).toHex());
}
void check(bool ok,const char *message)
{
    if(!ok)throw std::runtime_error(message);
}
}

bool CalibrationParts::has(Part p) const
{
    if(p==Intrinsics)return camera.has_value();
    if(p==Eye)return eyeValue().has_value();
    if(p==All)return camera || pendingEye || planes[0] || planes[1];
    return planes[p-Start].has_value();
}

bool CalibrationParts::review(Part p) const
{
    return camera && p!=All && p!=Intrinsics && has(p) &&
           sources()[keys[p]].toString()!=reference(calibrationOutputFields(*camera));
}

void CalibrationParts::solved(Part p)
{
    camera->intrinsicRefs[keys[p]]=reference(calibrationOutputFields(*camera));
}

QJsonObject CalibrationParts::fields(Part part) const
{
    QJsonObject o;
    if(!has(part))return o;
    if(!serial.isEmpty())o["camera_serial"]=serial;
    if(width)o["image_width"]=width;
    if(height)o["image_height"]=height;
    if(camera && (part==All || part==Intrinsics)){
        o=calibrationOutputFields(*camera);
        o.remove("laser_plane");
        o.remove("hand_eye");
        o.remove("intrinsic_refs");
    }
    QJsonObject refs;
    for(auto p:results){
        if((part!=All && part!=p) || !has(p))continue;
        if(p==Eye)o[keys[p]]=eye::encode(*eyeValue());
        else{
            const auto &v=*planes[p-Start];
            o[keys[p]]=QJsonArray{v[0],v[1],v[2],v[3]};
        }
        refs[keys[p]]=sources()[keys[p]].toString("unknown");
    }
    if(!refs.isEmpty())o["intrinsic_refs"]=refs;
    return o;
}

CalibrationParts CalibrationParts::merged(QJsonObject in,Part part,const QString &selected) const
{
    // Validate the whole requested change on a copy before committing anything.
    CalibrationParts next=*this;
    if(part==All && !in.value("laser_plane").isNull() && in.contains("laser_plane"))
        throw std::runtime_error("请在对应的激光区域导入未指定用途的单线文件。");
    if(part==Eye && in.contains("tool_from_camera") && !in.contains("hand_eye"))
        in["hand_eye"]=QJsonValue(in);
    const bool readK=part==Intrinsics || (part==All && (in.contains("camera_matrix") || in.contains("distortion_coefficients")));
    auto id=in["camera_serial"].toString().trimmed();
    if(id.isEmpty())id=selected;
    check((selected.isEmpty() || selected==id) && (serial.isEmpty() || id.isEmpty() || serial==id)
          && (serial.isEmpty() || selected.isEmpty() || serial==selected),
          "相机序列号不一致，未修改标定。换相机请先导出备份并清除旧标定。");
    if(!id.isEmpty())next.serial=id;
    auto dimension=[&](const QString &key,int &current){
        if(!in.contains(key))return;
        const int n=in[key].toInt();
        check(n>0 && (!current || current==n),"图像尺寸不一致或无效，未修改标定。请核对分辨率。");
        current=n;
    };
    dimension("image_width",next.width);
    dimension("image_height",next.height);
    if(readK){
        auto k=in;
        k.remove("laser_plane");
        k.remove("hand_eye");
        k["camera_serial"]=next.serial;
        next.camera=parseCameraCalibration(k);
        next.camera->eye=eyeValue();
        next.camera->intrinsicRefs=sources();
        next.pendingSources={};
        next.pendingEye.reset();
    }
    bool found=readK;
    const auto refs=in["intrinsic_refs"].toObject();
    for(auto p:results){
        if(part!=All && part!=p)continue;
        auto v=in.value(keys[p]);
        if((p==Start || p==Tracking) && v.isUndefined() &&
           !in.contains(keys[Start]) && !in.contains(keys[Tracking]) && in["laser_plane"].isArray()){
            check(part!=All,"单线文件请在起点或跟踪光平面区域导入。");
            v=in.value("laser_plane");
        }
        if(v.isNull() || v.isUndefined())continue;
        if(p==Eye){
            auto hand=eye::decode(v.toObject());
            if(next.camera)next.camera->eye=hand;
            else next.pendingEye=hand;
        }else{
            next.planes[p-Start]=parseLaserPlane(v);
        }
        auto &target=next.camera?next.camera->intrinsicRefs:next.pendingSources;
        target[keys[p]]=refs[keys[p]].toString(reference(in));
        found=true;
    }
    check(found,"文件中没有所选项目的标定参数。请核对文件和导入区域。");
    return next;
}
