#pragma once

#include <QList>
#include <QString>
#include <QStringList>

enum class ReconstructionSource
{
    Captured,
    Imported
};

struct CameraReconstructionInput
{
    QString imageDirectory;
    QString cameraCalibrationFile;
    QString laserPlaneFile;
    QString motionCalibrationFile;
    QString outputBaseName;

    double directionA = 0.0;
    double directionB = 1.0;
    double directionC = 0.0;
};

struct ReconstructionRequest
{
    ReconstructionSource source = ReconstructionSource::Captured;
    QList<CameraReconstructionInput> cameras;

    // 外轴的绝对起始位置。传给算法前会减去 referenceAxisPosition。
    double externalAxisStart = 0.0;
    double referenceAxisPosition = 2561.22;

    QString outputDirectory;
    QString stereoCalibrationFile;
    int mergeOverlapMargin = 0;

    bool normalizeImportedImages = true;
    bool mergeAfterReconstruction = false;
};

struct ReconstructionValidationResult
{
    QStringList errors;
    QStringList warnings;

    bool isValid() const { return errors.isEmpty(); }
};

struct ReconstructionResult
{
    bool success = false;
    QString errorMessage;
    QStringList warnings;
    QStringList cameraCloudFiles;
    QString mergedCloudFile;
    QString outputDirectory;
};
