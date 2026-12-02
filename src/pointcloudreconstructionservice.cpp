#include "pointcloudreconstructionservice.h"

#include "cloud_selve.h"

#include <QCollator>
#include <QDateTime>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <algorithm>
#include <exception>
#include <vector>

namespace {

struct PreparedCameraInput
{
    CameraReconstructionInput input;
    QString preparedDirectory;
    int frameCount = 0;
};

QString absolutePath(const QString &path)
{
    return QDir::cleanPath(QFileInfo(path).absoluteFilePath());
}

std::string localPath(const QString &path)
{
    const QByteArray encoded = QDir::toNativeSeparators(path).toLocal8Bit();
    return std::string(encoded.constData(), static_cast<size_t>(encoded.size()));
}

QFileInfoList imageFiles(const QString &directory, bool pngOnly)
{
    const QStringList filters = pngOnly
        ? QStringList{QStringLiteral("*.png")}
        : QStringList{QStringLiteral("*.png"), QStringLiteral("*.jpg"),
                      QStringLiteral("*.jpeg"), QStringLiteral("*.bmp"),
                      QStringLiteral("*.tif"), QStringLiteral("*.tiff")};

    QFileInfoList files = QDir(directory).entryInfoList(
        filters, QDir::Files | QDir::Readable, QDir::NoSort);

    QCollator collator;
    collator.setNumericMode(true);
    collator.setCaseSensitivity(Qt::CaseInsensitive);
    std::sort(files.begin(), files.end(), [&collator](const QFileInfo &left, const QFileInfo &right) {
        return collator.compare(left.fileName(), right.fileName()) < 0;
    });
    return files;
}

cv::Mat readImage(const QString &filePath)
{
    QFile file(filePath);
    if (!file.open(QIODevice::ReadOnly)) {
        return {};
    }

    const QByteArray bytes = file.readAll();
    const std::vector<uchar> buffer(bytes.begin(), bytes.end());
    return cv::imdecode(buffer, cv::IMREAD_UNCHANGED);
}

bool writePng(const QString &filePath, const cv::Mat &image)
{
    std::vector<uchar> encoded;
    if (!cv::imencode(".png", image, encoded, {cv::IMWRITE_PNG_COMPRESSION, 1})) {
        return false;
    }

    QFile file(filePath);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
        return false;
    }

    return file.write(reinterpret_cast<const char *>(encoded.data()),
                      static_cast<qint64>(encoded.size()))
        == static_cast<qint64>(encoded.size());
}

bool normalizeImages(const CameraReconstructionInput &input,
                     const QString &destination,
                     int cameraIndex,
                     PreparedCameraInput &prepared,
                     QString &error)
{
    const QFileInfoList files = imageFiles(input.imageDirectory, false);
    if (files.isEmpty()) {
        error = QStringLiteral("相机%1目录中没有支持的图片").arg(cameraIndex);
        return false;
    }

    if (!QDir().mkpath(destination)) {
        error = QStringLiteral("无法创建相机%1规范化目录：%2").arg(cameraIndex).arg(destination);
        return false;
    }

    cv::Size expectedSize;
    for (qsizetype index = 0; index < files.size(); ++index) {
        cv::Mat source = readImage(files.at(index).absoluteFilePath());
        if (source.empty()) {
            error = QStringLiteral("无法读取图片：%1").arg(files.at(index).absoluteFilePath());
            return false;
        }

        if (index == 0) {
            expectedSize = source.size();
        } else if (source.size() != expectedSize) {
            error = QStringLiteral("相机%1图片分辨率不一致：%2")
                        .arg(cameraIndex)
                        .arg(files.at(index).fileName());
            return false;
        }

        cv::Mat normalized;
        if (source.channels() == 1) {
            normalized = source;
        } else if (source.channels() == 3) {
            // 线激光为红色时直接取 OpenCV BGR 的 R 通道，避免通道编号歧义。
            cv::extractChannel(source, normalized, 2);
        } else if (source.channels() == 4) {
            cv::extractChannel(source, normalized, 2);
        } else {
            error = QStringLiteral("不支持的图片通道数：%1").arg(files.at(index).fileName());
            return false;
        }

        if (normalized.depth() != CV_8U) {
            double minimum = 0.0;
            double maximum = 0.0;
            cv::minMaxLoc(normalized, &minimum, &maximum);
            if (maximum > minimum) {
                normalized.convertTo(normalized,
                                     CV_8U,
                                     255.0 / (maximum - minimum),
                                     -minimum * 255.0 / (maximum - minimum));
            } else {
                normalized.convertTo(normalized, CV_8U);
            }
        }

        const QString outputFile = QDir(destination).filePath(
            QStringLiteral("%1.png").arg(index, 6, 10, QLatin1Char('0')));
        if (!writePng(outputFile, normalized)) {
            error = QStringLiteral("无法写入规范化图片：%1").arg(outputFile);
            return false;
        }
    }

    prepared.input = input;
    prepared.preparedDirectory = destination;
    prepared.frameCount = files.size();
    return true;
}

bool useImagesDirectly(const CameraReconstructionInput &input,
                       int cameraIndex,
                       PreparedCameraInput &prepared,
                       QString &error)
{
    const QFileInfoList files = imageFiles(input.imageDirectory, true);
    if (files.isEmpty()) {
        error = QStringLiteral("相机%1目录中没有 PNG 图片").arg(cameraIndex);
        return false;
    }

    QStringList lexicalNames;
    QStringList naturalNames;
    for (const QFileInfo &file : files) {
        naturalNames.append(file.fileName());
        lexicalNames.append(file.fileName());
    }
    std::sort(lexicalNames.begin(), lexicalNames.end(), [](const QString &left, const QString &right) {
        return left.compare(right, Qt::CaseInsensitive) < 0;
    });
    if (lexicalNames != naturalNames) {
        error = QStringLiteral(
            "相机%1图片文件名的字典序与数字顺序不一致，请启用图片规范化")
                    .arg(cameraIndex);
        return false;
    }

    prepared.input = input;
    prepared.preparedDirectory = absolutePath(input.imageDirectory);
    prepared.frameCount = files.size();
    return true;
}

bool mergeClouds(const QString &firstCloudFile,
                 const QString &secondCloudFile,
                 const QString &outputFile,
                 int overlapMargin,
                 QString &error)
{
    pcl::PointCloud<pcl::PointXYZ>::Ptr first(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PointCloud<pcl::PointXYZ>::Ptr second(new pcl::PointCloud<pcl::PointXYZ>);

    if (pcl::io::loadPCDFile(localPath(firstCloudFile), *first) < 0 || first->empty()) {
        error = QStringLiteral("无法加载相机0点云：%1").arg(firstCloudFile);
        return false;
    }
    if (pcl::io::loadPCDFile(localPath(secondCloudFile), *second) < 0 || second->empty()) {
        error = QStringLiteral("无法加载转换后的相机1点云：%1").arg(secondCloudFile);
        return false;
    }

    float minimumX = first->front().x;
    float maximumX = first->front().x;
    for (const pcl::PointXYZ &point : first->points) {
        minimumX = std::min(minimumX, point.x);
        maximumX = std::max(maximumX, point.x);
    }

    pcl::PointCloud<pcl::PointXYZ> merged = *first;
    merged.reserve(first->size() + second->size());
    for (const pcl::PointXYZ &point : second->points) {
        if (point.x < minimumX + overlapMargin || point.x > maximumX - overlapMargin) {
            merged.push_back(point);
        }
    }

    if (pcl::io::savePCDFileBinary(localPath(outputFile), merged) < 0) {
        error = QStringLiteral("无法保存拼接点云：%1").arg(outputFile);
        return false;
    }
    return true;
}

void writeMetadata(const ReconstructionRequest &request,
                   const QList<PreparedCameraInput> &preparedCameras,
                   const ReconstructionResult &result)
{
    QJsonObject root;
    root.insert(QStringLiteral("version"), 1);
    root.insert(QStringLiteral("createdAt"),
                QDateTime::currentDateTime().toString(Qt::ISODate));
    root.insert(QStringLiteral("source"),
                request.source == ReconstructionSource::Imported
                    ? QStringLiteral("imported")
                    : QStringLiteral("captured"));
    root.insert(QStringLiteral("externalAxisStart"), request.externalAxisStart);
    root.insert(QStringLiteral("referenceAxisPosition"), request.referenceAxisPosition);
    root.insert(QStringLiteral("mergedCloudFile"), result.mergedCloudFile);

    QJsonArray cameras;
    for (qsizetype index = 0; index < preparedCameras.size(); ++index) {
        const PreparedCameraInput &camera = preparedCameras.at(index);
        QJsonObject value;
        value.insert(QStringLiteral("index"), index);
        value.insert(QStringLiteral("imageDirectory"), camera.preparedDirectory);
        value.insert(QStringLiteral("frameCount"), camera.frameCount);
        value.insert(QStringLiteral("cameraCalibration"), camera.input.cameraCalibrationFile);
        value.insert(QStringLiteral("laserPlaneCalibration"), camera.input.laserPlaneFile);
        value.insert(QStringLiteral("motionCalibration"), camera.input.motionCalibrationFile);
        if (index < result.cameraCloudFiles.size()) {
            value.insert(QStringLiteral("cloudFile"), result.cameraCloudFiles.at(index));
        }
        cameras.append(value);
    }
    root.insert(QStringLiteral("cameras"), cameras);

    QFile file(QDir(request.outputDirectory).filePath(QStringLiteral("metadata.json")));
    if (file.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
        file.write(QJsonDocument(root).toJson(QJsonDocument::Indented));
    }
}

} // namespace

ReconstructionValidationResult PointCloudReconstructionService::validate(
    const ReconstructionRequest &request)
{
    ReconstructionValidationResult result;
    if (request.cameras.isEmpty() || request.cameras.size() > 2) {
        result.errors.append(QStringLiteral("重建任务必须包含一台或两台相机"));
    }

    if (request.outputDirectory.trimmed().isEmpty()) {
        result.errors.append(QStringLiteral("请选择任务输出目录"));
    }

    const QString outputDirectory = absolutePath(request.outputDirectory);
    if (request.source == ReconstructionSource::Imported) {
        const QDir outputDir(outputDirectory);
        if (outputDir.exists()
            && !outputDir.entryList(QDir::AllEntries | QDir::NoDotAndDotDot).isEmpty()) {
            result.errors.append(QStringLiteral("任务输出目录必须为空：%1").arg(outputDirectory));
        }
    }

    for (qsizetype index = 0; index < request.cameras.size(); ++index) {
        const CameraReconstructionInput &camera = request.cameras.at(index);
        const QString prefix = QStringLiteral("相机%1：").arg(index);
        const QString imageDirectory = absolutePath(camera.imageDirectory);

        if (!QFileInfo(imageDirectory).isDir()) {
            result.errors.append(prefix + QStringLiteral("图片目录不存在"));
        } else {
            const bool pngOnly = request.source == ReconstructionSource::Captured
                || !request.normalizeImportedImages;
            if (imageFiles(imageDirectory, pngOnly).isEmpty()) {
                result.errors.append(prefix + (pngOnly
                    ? QStringLiteral("目录中没有 PNG 图片")
                    : QStringLiteral("目录中没有支持的图片")));
            }

            const QString sourcePrefix = imageDirectory + QLatin1Char('/');
            if (outputDirectory.compare(imageDirectory, Qt::CaseInsensitive) == 0
                || outputDirectory.startsWith(sourcePrefix, Qt::CaseInsensitive)) {
                result.errors.append(prefix + QStringLiteral("输出目录不能位于图片源目录内部"));
            }
        }

        const QList<QPair<QString, QString>> calibrationFiles = {
            {QStringLiteral("相机标定文件"), camera.cameraCalibrationFile},
            {QStringLiteral("光平面标定文件"), camera.laserPlaneFile},
            {QStringLiteral("运动标定文件"), camera.motionCalibrationFile}
        };
        for (const auto &entry : calibrationFiles) {
            if (!QFileInfo(entry.second).isFile()) {
                result.errors.append(prefix + entry.first + QStringLiteral("不存在：") + entry.second);
            }
        }
    }

    if (request.cameras.size() == 2
        && absolutePath(request.cameras.at(0).imageDirectory)
               .compare(absolutePath(request.cameras.at(1).imageDirectory),
                        Qt::CaseInsensitive) == 0) {
        result.errors.append(QStringLiteral("两台相机不能使用同一个图片目录"));
    }

    if (request.mergeAfterReconstruction) {
        if (request.cameras.size() != 2) {
            result.errors.append(QStringLiteral("自动拼接需要两台相机的数据"));
        }
        if (!QFileInfo(request.stereoCalibrationFile).isFile()) {
            result.errors.append(QStringLiteral("双相机外参文件不存在：%1")
                                     .arg(request.stereoCalibrationFile));
        }
    }

    return result;
}

ReconstructionResult PointCloudReconstructionService::run(
    const ReconstructionRequest &request)
{
    ReconstructionResult result;
    result.outputDirectory = absolutePath(request.outputDirectory);

    const ReconstructionValidationResult validation = validate(request);
    result.warnings = validation.warnings;
    if (!validation.isValid()) {
        result.errorMessage = validation.errors.join(QLatin1Char('\n'));
        return result;
    }

    try {
        if (!QDir().mkpath(result.outputDirectory)) {
            result.errorMessage = QStringLiteral("无法创建任务输出目录：%1")
                                      .arg(result.outputDirectory);
            return result;
        }

        QList<PreparedCameraInput> preparedCameras;
        for (qsizetype index = 0; index < request.cameras.size(); ++index) {
            PreparedCameraInput prepared;
            QString error;
            bool preparedSuccessfully = false;
            if (request.source == ReconstructionSource::Imported
                && request.normalizeImportedImages) {
                const QString destination = QDir(result.outputDirectory).filePath(
                    QStringLiteral("camera%1").arg(index));
                preparedSuccessfully = normalizeImages(request.cameras.at(index),
                                                        destination,
                                                        index,
                                                        prepared,
                                                        error);
            } else {
                preparedSuccessfully = useImagesDirectly(request.cameras.at(index),
                                                         index,
                                                         prepared,
                                                         error);
            }

            if (!preparedSuccessfully) {
                result.errorMessage = error;
                return result;
            }
            preparedCameras.append(prepared);
        }

        if (preparedCameras.size() == 2
            && preparedCameras.at(0).frameCount != preparedCameras.at(1).frameCount) {
            result.errorMessage = QStringLiteral("两台相机图片数量不一致：%1 / %2")
                                      .arg(preparedCameras.at(0).frameCount)
                                      .arg(preparedCameras.at(1).frameCount);
            return result;
        }

        Cloud_selve engine;
        const double axisOffset = request.externalAxisStart - request.referenceAxisPosition;

        for (qsizetype index = 0; index < preparedCameras.size(); ++index) {
            const PreparedCameraInput &prepared = preparedCameras.at(index);
            const CameraReconstructionInput &camera = prepared.input;

            LaserScanConfig config;
            config.column_sampling_step = 1;
            config.color_channel = 0;
            config.save_debug_images = false;
            const QString outputBase = QDir(result.outputDirectory).filePath(camera.outputBaseName);
            config.output_filename = localPath(outputBase);

            const bool generated = engine.generatePointCloud(
                prepared.preparedDirectory,
                camera.cameraCalibrationFile,
                camera.laserPlaneFile,
                camera.motionCalibrationFile,
                config,
                axisOffset,
                camera.directionA,
                camera.directionB,
                camera.directionC);

            const QString outputFile = outputBase + QStringLiteral(".pcd");
            if (!generated || !QFileInfo::exists(outputFile)) {
                result.errorMessage = QStringLiteral("相机%1点云重建失败").arg(index);
                return result;
            }
            result.cameraCloudFiles.append(outputFile);
        }

        if (request.mergeAfterReconstruction) {
            const QString transformedCloud = QDir(result.outputDirectory)
                                                 .filePath(QStringLiteral("cloud1_0.pcd"));
            if (!engine.transformCam2ToCam1(result.cameraCloudFiles.at(1),
                                            transformedCloud,
                                            request.stereoCalibrationFile)) {
                result.errorMessage = QStringLiteral("相机1点云坐标转换失败");
                return result;
            }

            result.mergedCloudFile = QDir(result.outputDirectory)
                                         .filePath(QStringLiteral("cloud.pcd"));
            QString mergeError;
            if (!mergeClouds(result.cameraCloudFiles.at(0),
                             transformedCloud,
                             result.mergedCloudFile,
                             request.mergeOverlapMargin,
                             mergeError)) {
                result.errorMessage = mergeError;
                result.mergedCloudFile.clear();
                return result;
            }
        }

        result.success = true;
        writeMetadata(request, preparedCameras, result);
        return result;
    } catch (const cv::Exception &error) {
        result.errorMessage = QStringLiteral("OpenCV处理失败：%1")
                                  .arg(QString::fromLocal8Bit(error.what()));
    } catch (const std::exception &error) {
        result.errorMessage = QStringLiteral("重建失败：%1")
                                  .arg(QString::fromLocal8Bit(error.what()));
    } catch (...) {
        result.errorMessage = QStringLiteral("重建过程中发生未知错误");
    }
    return result;
}
