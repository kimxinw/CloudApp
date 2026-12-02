#pragma once

#include "reconstructionrequest.h"

#include <QDialog>

class QCheckBox;
class QDoubleSpinBox;
class QLineEdit;
class QWidget;

class ImportReconstructionDialog final : public QDialog
{
public:
    explicit ImportReconstructionDialog(double currentAxisPosition,
                                        QWidget *parent = nullptr);

    ReconstructionRequest request() const;

protected:
    void accept() override;

private:
    QLineEdit *addDirectoryRow(const QString &label,
                               const QString &initialPath,
                               int row,
                               QWidget *container);
    QLineEdit *addFileRow(const QString &label,
                          const QString &initialPath,
                          const QString &filter,
                          int row,
                          QWidget *container);

    QLineEdit *m_camera0Directory = nullptr;
    QLineEdit *m_camera1Directory = nullptr;
    QLineEdit *m_outputDirectory = nullptr;

    QLineEdit *m_camera0Calibration = nullptr;
    QLineEdit *m_camera0LaserPlane = nullptr;
    QLineEdit *m_camera0MotionCalibration = nullptr;
    QLineEdit *m_camera1Calibration = nullptr;
    QLineEdit *m_camera1LaserPlane = nullptr;
    QLineEdit *m_camera1MotionCalibration = nullptr;
    QLineEdit *m_stereoCalibration = nullptr;

    QDoubleSpinBox *m_axisPosition = nullptr;
    QCheckBox *m_reconstructCamera1 = nullptr;
    QCheckBox *m_normalizeImages = nullptr;
    QCheckBox *m_mergeAfterReconstruction = nullptr;
};
