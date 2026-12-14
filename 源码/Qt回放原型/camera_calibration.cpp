#include "camera_calibration.h"

#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <opencv2/calib3d.hpp>

#include <cmath>
#include <initializer_list>
#include <stdexcept>

namespace {

cv::FileNode findNode(const cv::FileNode &root, std::initializer_list<const char *> names)
{
    for (const char *name : names) {
        const auto node = root[name];
        if (!node.empty())
            return node;
    }
    return {};
}

void appendNumbers(const cv::FileNode &node, QJsonArray &result)
{
    if (node.isSeq()) {
        for (const auto &element : node)
            appendNumbers(element, result);
    } else if (node.isMap() && node["data"].isSeq()) {
        appendNumbers(node["data"], result);
    } else if (node.isInt() || node.isReal()) {
        result.append(node.real());
    } else {
        throw std::runtime_error("标定文件中的矩阵或系数格式有误。");
    }
}

QJsonArray numericVector(const cv::FileNode &node)
{
    QJsonArray values;
    appendNumbers(node, values);
    return values;
}

QJsonArray matrixRows(const cv::FileNode &node, int dimension)
{
    const auto values = numericVector(node);
    if (values.size() != dimension * dimension)
        throw std::runtime_error("标定文件中的矩阵元素数量有误。");
    QJsonArray rows;
    for (int y = 0; y < dimension; ++y) {
        QJsonArray row;
        for (int x = 0; x < dimension; ++x)
            row.append(values[y * dimension + x]);
        rows.append(row);
    }
    return rows;
}

QJsonObject readYamlCalibration(QByteArray contents)
{
    if (contents.startsWith("\xef\xbb\xbf"))
        contents.remove(0, 3);
    contents = contents.trimmed();
    if (!contents.startsWith("%YAML")) {
        if (!contents.startsWith("---"))
            contents.prepend("---\n");
        contents.prepend("%YAML:1.0\n");
    }
    contents += '\n';

    cv::FileStorage storage(contents.toStdString(), cv::FileStorage::READ | cv::FileStorage::MEMORY);
    if (!storage.isOpened() || !storage.root().isMap())
        throw std::runtime_error("无法读取 OpenCV 单相机标定 YAML。");
    const auto root = storage.root();
    const auto camera = findNode(root, {"camera_matrix", "cameraMatrix", "intrinsic_matrix", "K"});
    const auto distortion = findNode(root, {"distortion_coefficients", "distortion_coeffs", "distCoeffs",
                                            "dist_coeffs", "dist", "D"});
    if (camera.empty() || distortion.empty())
        throw std::runtime_error("文件需要一组单相机内参和畸变系数，例如 camera_matrix 和 distortion_coefficients。");
    const auto model = findNode(root, {"distortion_model", "camera_model"});
    if (model.isString()) {
        const auto kind = QString::fromStdString(model.string()).toLower();
        if (kind == "fisheye" || kind == "equidistant" || kind == "omnidir")
            throw std::runtime_error("本工作台使用针孔相机标定参数，请导入对应模型的文件。");
    }
    QJsonObject result{{"camera_matrix", matrixRows(camera, 3)},
                       {"distortion_coefficients", numericVector(distortion)}};
    const auto serial = findNode(root, {"camera_serial", "serial_number", "cameraSerial"});
    if (serial.isString())
        result["camera_serial"] = QString::fromStdString(serial.string());
    else if (serial.isInt())
        result["camera_serial"] = QString::number(static_cast<int>(serial));
    auto width = findNode(root, {"image_width", "imageWidth"});
    auto height = findNode(root, {"image_height", "imageHeight"});
    const auto imageSize = findNode(root, {"image_size", "imageSize"});
    if (imageSize.isSeq() && imageSize.size() == 2) {
        if (width.empty()) width = imageSize[0];
        if (height.empty()) height = imageSize[1];
    } else if (imageSize.isMap()) {
        if (width.empty()) width = imageSize["width"];
        if (height.empty()) height = imageSize["height"];
    }
    if (width.isInt()) result["image_width"] = static_cast<int>(width);
    if (height.isInt()) result["image_height"] = static_cast<int>(height);

    for (const char *key : {"laser_plane", "start_laser_plane", "tracking_laser_plane"}) {
        const auto plane = root[key];
        if (plane.isSeq() || plane.isMap()) result[QString::fromLatin1(key)] = numericVector(plane);
    }
    const auto transform = root["fixed_base_from_camera"];
    if (transform.isSeq() || transform.isMap()) result["fixed_base_from_camera"] = matrixRows(transform, 4);
    return result;
}

template<int Size>
QJsonArray matrixRows(const cv::Matx<double, Size, Size> &matrix)
{
    QJsonArray rows;
    for (int y = 0; y < Size; ++y) {
        QJsonArray row;
        for (int x = 0; x < Size; ++x)
            row.append(matrix(y, x));
        rows.append(row);
    }
    return rows;
}

double finiteNumber(const QJsonValue &value)
{
    if (!value.isDouble() || !std::isfinite(value.toDouble()))
        throw std::runtime_error("标定数据需要有限数值。");
    return value.toDouble();
}

template<int Size>
cv::Matx<double, Size, Size> squareMatrix(const QJsonValue &value)
{
    const auto rows = value.toArray();
    if (rows.size() != Size)
        throw std::runtime_error("标定矩阵行数不正确。");
    cv::Matx<double, Size, Size> result;
    for (int y = 0; y < Size; ++y) {
        const auto columns = rows[y].toArray();
        if (columns.size() != Size)
            throw std::runtime_error("标定矩阵列数不正确。");
        for (int x = 0; x < Size; ++x)
            result(y, x) = finiteNumber(columns[x]);
    }
    return result;
}

}  // namespace

QJsonObject readCameraCalibrationFile(const QString &fileName)
{
    QFile file(fileName);
    if (!file.open(QIODevice::ReadOnly))
        throw std::runtime_error("无法打开标定文件。");
    const auto contents = file.readAll();
    const QString suffix = QFileInfo(fileName).suffix().toLower();
    if (suffix == "yaml" || suffix == "yml") {
        try {
            return readYamlCalibration(contents);
        } catch (const cv::Exception &) {
            throw std::runtime_error("YAML 解析失败，请检查它是不是 OpenCV 导出的相机标定文件。");
        }
    }
    const auto document = QJsonDocument::fromJson(contents);
    if (!document.isObject())
        throw std::runtime_error("标定文件需要 JSON 对象。");
    return document.object();
}

std::optional<cv::Vec4d> parseLaserPlane(const QJsonValue &field)
{
    if (field.isNull() || field.isUndefined())
        return std::nullopt;
    const auto plane = field.toArray();
    if (plane.size() != 4)
        throw std::runtime_error("请填写相机坐标系下的光平面系数 [A,B,C,D]，长度单位为毫米。");
    cv::Vec4d coefficients;
    for (int index = 0; index < 4; ++index)
        coefficients[index] = finiteNumber(plane[index]);
    const double normal = cv::norm(cv::Vec3d(coefficients[0], coefficients[1], coefficients[2]));
    if (!std::isfinite(normal) || normal < 1e-12)
        throw std::runtime_error("光平面法向量无效。");
    return coefficients / normal;
}

CameraCalibration parseCameraCalibration(const QJsonObject &fields)
{
    CameraCalibration calibration{};
    calibration.serial = fields["camera_serial"].toString().trimmed();
    calibration.width = fields["image_width"].toInt();
    calibration.height = fields["image_height"].toInt();
    if (calibration.serial.isEmpty() || calibration.width <= 0 || calibration.height <= 0)
        throw std::runtime_error("请填写相机序列号和标定时的图像尺寸。");

    calibration.intrinsic = squareMatrix<3>(fields["camera_matrix"]);
    const auto &k = calibration.intrinsic;
    if (k(0, 0) <= 0 || k(1, 1) <= 0 || std::abs(k(2, 0)) > 1e-8 ||
        std::abs(k(2, 1)) > 1e-8 || std::abs(k(2, 2) - 1) > 1e-8)
        throw std::runtime_error("相机内参矩阵无效。");

    const QJsonValue distortion = fields["distortion_coefficients"];
    if (!distortion.isArray())
        throw std::runtime_error("请填写 distortion_coefficients，零畸变时可填空数组。");
    const auto coefficients = distortion.toArray();
    const auto size = coefficients.size();
    if (size != 0 && size != 4 && size != 5 && size != 8 && size != 12 && size != 14)
        throw std::runtime_error("畸变系数数量不符合针孔相机模型。");
    for (const auto &value : coefficients)
        calibration.distortion.push_back(finiteNumber(value));

    calibration.plane = parseLaserPlane(fields["laser_plane"]);

    const QJsonValue fixedTransform = fields["fixed_base_from_camera"];
    if (!fixedTransform.isNull() && !fixedTransform.isUndefined()) {
        const auto matrix = squareMatrix<4>(fixedTransform);
        const cv::Matx33d rotation(matrix(0, 0), matrix(0, 1), matrix(0, 2),
                                  matrix(1, 0), matrix(1, 1), matrix(1, 2),
                                  matrix(2, 0), matrix(2, 1), matrix(2, 2));
        if (cv::norm(rotation.t() * rotation - cv::Matx33d::eye()) > 1e-4 ||
            std::abs(cv::determinant(rotation) - 1) > 1e-4 ||
            cv::norm(cv::Vec4d(matrix(3, 0), matrix(3, 1), matrix(3, 2), matrix(3, 3) - 1)) > 1e-8)
            throw std::runtime_error("固定相机到基座的 4×4 矩阵需要是刚体变换。");
        calibration.fixedBaseFromCamera = matrix;
    }
    return calibration;
}

QJsonObject calibrationOutputFields(const CameraCalibration &calibration)
{
    QJsonArray distortion;
    for (const auto value : calibration.distortion)
        distortion.append(value);
    QJsonObject result{{"camera_serial", calibration.serial}, {"image_width", calibration.width},
                       {"image_height", calibration.height}, {"camera_matrix", matrixRows(calibration.intrinsic)},
                       {"distortion_coefficients", distortion}, {"laser_plane", QJsonValue::Null},
                       {"fixed_base_from_camera", QJsonValue::Null}};
    if (calibration.plane) {
        const auto &plane = *calibration.plane;
        result["laser_plane"] = QJsonArray{plane[0], plane[1], plane[2], plane[3]};
    }
    if (calibration.fixedBaseFromCamera)
        result["fixed_base_from_camera"] = matrixRows(*calibration.fixedBaseFromCamera);
    return result;
}

std::optional<ScanPosition> projectLaserPixel(const CameraCalibration &calibration, weld::PixelPoint pixel)
{
    if (!calibration.plane)
        return std::nullopt;
    const std::vector<cv::Point2d> measured{{pixel.u, pixel.v}};
    std::vector<cv::Point2d> undistorted;
    cv::undistortPoints(measured, undistorted, calibration.intrinsic, calibration.distortion);
    const auto point = undistorted.front();
    const auto &plane = *calibration.plane;
    const double divisor = plane[0] * point.x + plane[1] * point.y + plane[2];
    if (std::abs(divisor) < 1e-9)
        return std::nullopt;
    const double depth = -plane[3] / divisor;
    const ScanPosition result{point.x * depth, point.y * depth, depth};
    if (depth <= 0 || !std::isfinite(result.x) || !std::isfinite(result.y) || !std::isfinite(result.z))
        return std::nullopt;
    return result;
}

ScanPosition toFixedBase(const CameraCalibration &calibration, ScanPosition point)
{
    const auto mapped = calibration.fixedBaseFromCamera.value() * cv::Vec4d(point.x, point.y, point.z, 1);
    return {mapped[0], mapped[1], mapped[2]};
}
