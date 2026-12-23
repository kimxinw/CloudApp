#ifndef DELECTSEAM_H
#define DELECTSEAM_H

#include <QDialog>
#include <QMap>
#include <QPolygonF>
#include <QTransform>
#include <QLineF>
#include <nlohmann/json_fwd.hpp>

namespace rib { struct Result; }
namespace Ui { class DelectSeam; }
class QTreeWidgetItem;
class QTabBar;
class QCheckBox;

class DelectSeam : public QDialog
{
    Q_OBJECT
public:
    explicit DelectSeam(QWidget *parent = nullptr);
    ~DelectSeam();

    bool saveOverview(const QString& path);
    void setCandidates(const rib::Result& result, const QPolygonF& boundary);
    // 下标对应提取结果。缺少几何依据的勾选只进入离线记录。
    QVector<int> selectedSeamIndices() const;
    QVector<int> selectedVerticalSeamIndices() const;
    QVector<int> selectedArcIndices() const;
    int approvedSide(int arc) const { return approvedSides_.value(arc,0); }
    nlohmann::json selectedPlan(const nlohmann::json& all) const;

protected:
    bool eventFilter(QObject *watched, QEvent *event) override;

private:
    enum class TaskType { FlatSeam, VerticalSeam, Arc, Pending };
    struct ArcChoice {
        int arc=0,side=0;
        bool projected=false,available=false;
        QString details;
        QPolygonF outline;
    };
    static double pointToSegmentDistance(const QPointF &point, const QLineF &line);
    QVector<int> selectedIndices(TaskType type,bool requirePath=true) const;
    QTreeWidgetItem *taskItem(TaskType type, int index) const;
    void toggleSeamAt(const QPointF &labelPosition);
    void refreshPreview();
    void setAllSeamsChecked(bool checked);
    bool confirmArcChoices();
    void fitPreview(const QRectF &box, const QSize &size);

    Ui::DelectSeam *ui;
    QTabBar* filters_;
    QCheckBox* separateSides_;
    // 一个拓扑候选可对应多个独立勾选的接触面预案，原焊缝编号始终不变。
    struct FlatChoice {
        QLineF line;
        int source;
        int pending=-1;
        int span=-1;
        QPointF outward;
        double width=0;
    };
    QVector<FlatChoice> flatChoices_;
    QVector<QLineF> screenLines_;
    QPolygonF screenDots_;
    QVector<int> mates_;
    QMap<int,QPair<int,int>> contactLines_;
    QVector<QRectF> arcLabels_,verticalLabels_,flatLabels_;
    QTransform previewTransform_;
    QPolygonF boundary_;
    QVector<ArcChoice> arcChoices_;
    QMap<int,int> approvedSides_;
    QMap<int,QString> geometryChecks_;
    QMap<int,QVector<int>> covers_;
    QMap<int,int> flatNumbers_;
    QMap<int,int> coveredSelections() const;
    QMap<int,QLineF> jointGuides_;
    QVector<QPointF> verticalSeamHitPoints_;
};
#endif
