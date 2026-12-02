#include "importreconstructiondialog.h"
#include "pointcloudreconstructionservice.h"

#include <QCheckBox>
#include <QDateTime>
#include <QDialogButtonBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPushButton>
#include <QScrollArea>
#include <QVBoxLayout>

namespace {

QGridLayout *gridFor(QWidget *container)
{
    return qobject_cast<QGridLayout *>(container->layout());
}

} // namespace

ImportReconstructionDialog::ImportReconstructionDialog(double currentAxisPosition,
                                                       QWidget *parent)
    : QDialog(parent)
{
    setWindowTitle(QStringLiteral("导入图片重建"));
    resize(760, 620);

    auto *mainLayout = new QVBoxLayout(this);
    auto *description = new QLabel(
        QStringLiteral("选择两台相机的扫描图片目录。导入图片会复制并规范化到新的任务目录，原图不会被修改。"),
        this);
    description->setWordWrap(true);
    mainLayout->addWidget(description);

    auto *scrollArea = new QScrollArea(this);
    scrollArea->setWidgetResizable(true);
    auto *content = new QWidget(scrollArea);
    auto *contentLayout = new QVBoxLayout(content);

    auto *dataGroup = new QGroupBox(QStringLiteral("扫描数据"), content);
    new QGridLayout(dataGroup);

    const QString root = QDir::currentPath();
    const QString suggestedOutput = QDir(root).filePath(
        QStringLiteral("reconstruction/%1")
            .arg(QDateTime::currentDateTime().toString(QStringLiteral("yyyyMMdd_HHmmss"))));

    m_camera0Directory = addDirectoryRow(QStringLiteral("相机0图片目录"), QString(), 0, dataGroup);
    m_camera1Directory = addDirectoryRow(QStringLiteral("相机1图片目录"), QString(), 1, dataGroup);
    m_outputDirectory = addDirectoryRow(QStringLiteral("任务输出目录"), suggestedOutput, 2, dataGroup);

    auto *dataGrid = gridFor(dataGroup);
    dataGrid->addWidget(new QLabel(QStringLiteral("外轴起始位置"), dataGroup), 3, 0);
    m_axisPosition = new QDoubleSpinBox(dataGroup);
    m_axisPosition->setDecimals(4);
    m_axisPosition->setRange(-1000000.0, 1000000.0);
    m_axisPosition->setValue(currentAxisPosition);
    m_axisPosition->setSuffix(QStringLiteral(" mm"));
    dataGrid->addWidget(m_axisPosition, 3, 1, 1, 2);

    m_reconstructCamera1 = new QCheckBox(QStringLiteral("同时重建相机1"), dataGroup);
    m_reconstructCamera1->setChecked(true);
    dataGrid->addWidget(m_reconstructCamera1, 4, 1, 1, 2);

    m_normalizeImages = new QCheckBox(
        QStringLiteral("导入时规范化图片格式、文件名和灰度通道（推荐）"), dataGroup);
    m_normalizeImages->setChecked(true);
    dataGrid->addWidget(m_normalizeImages, 5, 1, 1, 2);

    m_mergeAfterReconstruction = new QCheckBox(QStringLiteral("重建完成后自动拼接"), dataGroup);
    m_mergeAfterReconstruction->setChecked(true);
    dataGrid->addWidget(m_mergeAfterReconstruction, 6, 1, 1, 2);

    connect(m_reconstructCamera1, &QCheckBox::toggled, this, [this](bool enabled) {
        m_camera1Directory->setEnabled(enabled);
        m_camera1Calibration->setEnabled(enabled);
        m_camera1LaserPlane->setEnabled(enabled);
        m_camera1MotionCalibration->setEnabled(enabled);
        m_stereoCalibration->setEnabled(enabled);
        m_mergeAfterReconstruction->setEnabled(enabled);
        if (!enabled) {
            m_mergeAfterReconstruction->setChecked(false);
        }
    });

    contentLayout->addWidget(dataGroup);

    auto *calibrationGroup = new QGroupBox(QStringLiteral("标定配置"), content);
    new QGridLayout(calibrationGroup);
    const QString yamlFilter = QStringLiteral("标定文件 (*.yaml *.yml);;所有文件 (*.*)");

    m_camera0Calibration = addFileRow(QStringLiteral("相机0内参"),
                                      QDir(root).filePath("camera_calib.yaml"),
                                      yamlFilter, 0, calibrationGroup);
    m_camera0LaserPlane = addFileRow(QStringLiteral("相机0光平面"),
                                     QDir(root).filePath("light_plane.yaml"),
                                     yamlFilter, 1, calibrationGroup);
    m_camera0MotionCalibration = addFileRow(QStringLiteral("相机0运动标定"),
                                            QDir(root).filePath("motion_calib.yaml"),
                                            yamlFilter, 2, calibrationGroup);
    m_camera1Calibration = addFileRow(QStringLiteral("相机1内参"),
                                      QDir(root).filePath("camera_calib1.yaml"),
                                      yamlFilter, 3, calibrationGroup);
    m_camera1LaserPlane = addFileRow(QStringLiteral("相机1光平面"),
                                     QDir(root).filePath("light_plane1.yaml"),
                                     yamlFilter, 4, calibrationGroup);
    m_camera1MotionCalibration = addFileRow(QStringLiteral("相机1运动标定"),
                                            QDir(root).filePath("motion_calib1.yaml"),
                                            yamlFilter, 5, calibrationGroup);
    m_stereoCalibration = addFileRow(QStringLiteral("双相机外参"),
                                     QDir(root).filePath("cam1_to_cam.yaml"),
                                     yamlFilter, 6, calibrationGroup);

    contentLayout->addWidget(calibrationGroup);
    contentLayout->addStretch();
    scrollArea->setWidget(content);
    mainLayout->addWidget(scrollArea);

    auto *buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    buttons->button(QDialogButtonBox::Ok)->setText(QStringLiteral("开始重建"));
    buttons->button(QDialogButtonBox::Cancel)->setText(QStringLiteral("取消"));
    connect(buttons, &QDialogButtonBox::accepted, this, &ImportReconstructionDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
    mainLayout->addWidget(buttons);
}

QLineEdit *ImportReconstructionDialog::addDirectoryRow(const QString &label,
                                                       const QString &initialPath,
                                                       int row,
                                                       QWidget *container)
{
    auto *layout = gridFor(container);
    layout->addWidget(new QLabel(label, container), row, 0);

    auto *edit = new QLineEdit(QDir::toNativeSeparators(initialPath), container);
    layout->addWidget(edit, row, 1);

    auto *browse = new QPushButton(QStringLiteral("浏览…"), container);
    connect(browse, &QPushButton::clicked, this, [this, edit, label]() {
        const QString initial = edit->text().isEmpty() ? QDir::currentPath() : edit->text();
        const QString directory = QFileDialog::getExistingDirectory(this, label, initial);
        if (!directory.isEmpty()) {
            edit->setText(QDir::toNativeSeparators(directory));
        }
    });
    layout->addWidget(browse, row, 2);
    return edit;
}

QLineEdit *ImportReconstructionDialog::addFileRow(const QString &label,
                                                  const QString &initialPath,
                                                  const QString &filter,
                                                  int row,
                                                  QWidget *container)
{
    auto *layout = gridFor(container);
    layout->addWidget(new QLabel(label, container), row, 0);

    auto *edit = new QLineEdit(QDir::toNativeSeparators(initialPath), container);
    layout->addWidget(edit, row, 1);

    auto *browse = new QPushButton(QStringLiteral("浏览…"), container);
    connect(browse, &QPushButton::clicked, this, [this, edit, label, filter]() {
        const QString file = QFileDialog::getOpenFileName(this, label, edit->text(), filter);
        if (!file.isEmpty()) {
            edit->setText(QDir::toNativeSeparators(file));
        }
    });
    layout->addWidget(browse, row, 2);
    return edit;
}

ReconstructionRequest ImportReconstructionDialog::request() const
{
    ReconstructionRequest result;
    result.source = ReconstructionSource::Imported;
    result.externalAxisStart = m_axisPosition->value();
    result.outputDirectory = QDir::cleanPath(m_outputDirectory->text().trimmed());
    result.stereoCalibrationFile = QDir::cleanPath(m_stereoCalibration->text().trimmed());
    result.normalizeImportedImages = m_normalizeImages->isChecked();
    result.mergeAfterReconstruction = m_mergeAfterReconstruction->isChecked();

    CameraReconstructionInput camera0;
    camera0.imageDirectory = QDir::cleanPath(m_camera0Directory->text().trimmed());
    camera0.cameraCalibrationFile = QDir::cleanPath(m_camera0Calibration->text().trimmed());
    camera0.laserPlaneFile = QDir::cleanPath(m_camera0LaserPlane->text().trimmed());
    camera0.motionCalibrationFile = QDir::cleanPath(m_camera0MotionCalibration->text().trimmed());
    camera0.outputBaseName = QStringLiteral("cloud0");
    camera0.directionA = -0.0084270448906421363;
    camera0.directionB = -0.99946858401195582;
    camera0.directionC = 0.031488640611291849;
    result.cameras.append(camera0);

    if (m_reconstructCamera1->isChecked()) {
        CameraReconstructionInput camera1;
        camera1.imageDirectory = QDir::cleanPath(m_camera1Directory->text().trimmed());
        camera1.cameraCalibrationFile = QDir::cleanPath(m_camera1Calibration->text().trimmed());
        camera1.laserPlaneFile = QDir::cleanPath(m_camera1LaserPlane->text().trimmed());
        camera1.motionCalibrationFile = QDir::cleanPath(m_camera1MotionCalibration->text().trimmed());
        camera1.outputBaseName = QStringLiteral("cloud1");
        camera1.directionA = 0.0024286257862979415;
        camera1.directionB = -0.99752762244646898;
        camera1.directionC = 0.070233497941401601;
        result.cameras.append(camera1);
    }

    return result;
}

void ImportReconstructionDialog::accept()
{
    const ReconstructionRequest value = request();
    const ReconstructionValidationResult validation =
        PointCloudReconstructionService::validate(value);

    if (!validation.isValid()) {
        QMessageBox::warning(this,
                             QStringLiteral("无法开始重建"),
                             validation.errors.join(QLatin1Char('\n')));
        return;
    }

    QDialog::accept();
}
