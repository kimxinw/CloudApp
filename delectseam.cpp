#include "delectseam.h"
#include <ui_delectseam.h>

#include <QEvent>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QCheckBox>
#include <QMessageBox>
#include <QHeaderView>
#include <QTabBar>
#include "rib_topology.h"
#include <QMouseEvent>
#include <QPainter>
#include <QSignalBlocker>

#include <algorithm>
#include <cmath>
#include <limits>

namespace {
constexpr int TaskIndexRole = Qt::UserRole;
constexpr int TaskTypeRole = Qt::UserRole + 1;
constexpr int ReviewRole = Qt::UserRole + 2;
constexpr int PathRole = Qt::UserRole + 3;
constexpr int CorrectedFaceRole = Qt::UserRole + 4;
constexpr double FlatSeamHitDistance = 12.0;
constexpr double VerticalSeamHitDistance = 14.0;
}

DelectSeam::DelectSeam(QWidget *parent)
    : QDialog(parent)
    , ui(new Ui::DelectSeam)
{
    ui->setupUi(this);
    auto* header=ui->seam_list->header();
    header->setStretchLastSection(false);
    header->setSectionResizeMode(2,QHeaderView::Stretch);
    header->setSectionResizeMode(3,QHeaderView::Stretch);
    filters_=new QTabBar(this);
    filters_->setObjectName("seam_filters");
    filters_->setDrawBase(false);
    filters_->setExpanding(true);
    ui->selection_layout->insertWidget(0,filters_);
    separateSides_=new QCheckBox("拉开双侧间距（仅示意，坐标不变）",this);
    separateSides_->setObjectName("separate_sides");
    separateSides_->setChecked(true);
    ui->selection_layout->insertWidget(2,separateSides_);
    connect(separateSides_,&QCheckBox::toggled,this,[this]{refreshPreview();});
    connect(filters_,&QTabBar::currentChanged,this,[this](int tab){
        auto* tree=ui->seam_list;
        const QSignalBlocker blocker(tree);
        for (int i=0;i<tree->topLevelItemCount();++i) {
            auto* item=tree->topLevelItem(i);
            item->setHidden(tab>0 && item->data(0,TaskTypeRole).toInt()!=filters_->tabData(tab).toInt());
        }
        if (tree->currentItem() && tree->currentItem()->isHidden()) tree->setCurrentItem(nullptr);
        tree->scrollToTop();
        ui->select_all->setText(tab>0?"全选当前分类":"全选");
        ui->clear_all->setText(tab>0?"清空当前分类":"清空");
        refreshPreview();
    });
    ui->seam_list->setStyleSheet("QTreeView::item { padding:4px 2px; }");
    ui->label_pic->setCursor(Qt::PointingHandCursor);
    ui->label_pic->installEventFilter(this);
    ui->label_pic->setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Ignored);
    ui->label_pic->setMinimumSize(520,520);
    ui->selection_layout->setStretchFactor(ui->seam_list,1);

    // 放大只跟随当前行，勾选状态仍由任务选择逻辑管理。
    connect(ui->zoom_seam,&QPushButton::toggled,this,[this](bool zoom){
        ui->zoom_seam->setText(zoom ? "恢复全图" : "放大显示");
        refreshPreview();
    });
    connect(ui->seam_list,&QTreeWidget::currentItemChanged,this,[this]{ refreshPreview(); });
    connect(ui->seam_list,&QTreeWidget::itemDoubleClicked,ui->zoom_seam,&QPushButton::click);

    connect(ui->select_all, &QPushButton::clicked, this, [this]() {
        setAllSeamsChecked(true);
    });
    connect(ui->clear_all, &QPushButton::clicked, this, [this]() {
        setAllSeamsChecked(false);
    });
    connect(ui->confirm_button, &QPushButton::clicked, this, [this]{
        // 取消核查时保留当前列表和放大位置。
        QStringList adjusted;
        for (int id:selectedSeamIndices())
            if (geometryChecks_.contains(id)) adjusted.append(geometryChecks_.value(id));
        if (!adjusted.isEmpty()) {
            QMessageBox box(QMessageBox::Question,"核对双侧端点和偏置",
                QString("选中 %1 条含轮廓拼接、端点调整或板厚偏置的焊缝。请展开详细信息，对照工件核实板厚、方向及起终点。确认这些候选可用于规划？").arg(adjusted.size()),
                QMessageBox::Yes|QMessageBox::No,this);
            box.setDetailedText(adjusted.join("\n"));
            box.setDefaultButton(QMessageBox::No);
            if (box.exec()!=QMessageBox::Yes) return;
        }
        QStringList inferred;
        for (int id:selectedVerticalSeamIndices())
            if (jointGuides_.contains(id) || taskItem(TaskType::VerticalSeam,id)->data(0,CorrectedFaceRole).toBool()) {
                auto* item=taskItem(TaskType::VerticalSeam,id);
                inferred.append(item->text(0)+"   "+item->text(2)+" → "+item->text(3));
            }
        if (!inferred.isEmpty() && QMessageBox::question(this,"核对推算立焊",
                QString("以下交点由筋板拓扑推算，请对照工件确认位置、施焊侧和共同高度。\n%1\n确认生成所选路径？")
                    .arg(inferred.join("\n")),QMessageBox::Yes|QMessageBox::No,QMessageBox::No)
                    !=QMessageBox::Yes) return;
        if (confirmArcChoices()) accept();
    });
    connect(ui->cancel_button, &QPushButton::clicked, this, &QDialog::reject);
    connect(ui->seam_list, &QTreeWidget::itemChanged, this, [this](QTreeWidgetItem *) {
        refreshPreview();
    });
}

DelectSeam::~DelectSeam()
{
    delete ui;
}

namespace {
using Json=nlohmann::json;
QPointF xy(const Json& q) { return {q.at(0).get<double>(),q.at(1).get<double>()}; }
QString coords(QPointF p,QString h={})
{
    auto text=QString("%1, %2").arg(p.x(),0,'f',1).arg(p.y(),0,'f',1);
    if (!h.isEmpty()) text+=", "+h;
    return "("+text+")";
}
QString baseCoords(QPointF p,const Json& row,int end)
{
    if (!row.contains("base_height_mm")) return coords(p);
    return coords(p,QString::number(row.at("base_height_mm")[end].get<double>(),'f',1));
}
QString baseDetails(const Json& row)
{
    if (!row.contains("local_base")) return {};
    auto source=[&](int end) {return row.at("local_base")[end].get<bool>()?"局部拟合":"全局底板";};
    return QString("\n起点高度取自%1，终点高度取自%2").arg(source(0)).arg(source(1));
}
QPolygonF polygon(const Arc2D& arc)
{
    QPolygonF curve;
    const int count=std::max(32,int(std::ceil(arc.getArcLength()/2)));
    for (int k=0;k<=count;++k) {
        const auto p=arc.getPointAtAngle(arc.start_angle+(arc.end_angle-arc.start_angle)*k/count);
        curve<<QPointF(p.x,p.y);
    }
    return curve;
}
}

void DelectSeam::setCandidates(const rib::Result& result,const QPolygonF& boundary)
{
    const QSignalBlocker blocker(ui->seam_list);
    ui->seam_list->clear();
    ui->zoom_seam->setChecked(false);
    boundary_=boundary;
    flatChoices_.clear();
    arcChoices_.clear();
    verticalSeamHitPoints_.clear();
    mates_.clear();
    contactLines_.clear();
    approvedSides_.clear();
    geometryChecks_.clear();
    covers_.clear();
    flatNumbers_.clear();
    jointGuides_.clear();
    QMap<int,int> flatByNumber;
    auto add=[&](TaskType type,int index,QStringList cells,bool review,bool path,QString tip) {
        if (type==TaskType::FlatSeam) flatByNumber[cells.first().toInt()]=index;
        auto* item=new QTreeWidgetItem(ui->seam_list,cells);
        item->setData(0,TaskIndexRole,index);
        item->setData(0,TaskTypeRole,int(type));
        item->setData(0,ReviewRole,review);
        item->setData(0,PathRole,path);
        item->setFlags(Qt::ItemIsSelectable|Qt::ItemIsEnabled|Qt::ItemIsUserCheckable);
        item->setCheckState(0,path && !review?Qt::Checked:Qt::Unchecked);
        if (!path) tip.prepend("勾选后记录为待补测，不生成运动。\n");
        for (int col=0;col<4;++col) item->setToolTip(col,tip);
        return item;
    };
    const auto& g=result.graph;
    for (int i=0;i<int(result.seams.size());++i) {
        const auto& e=result.seams[i];
        QLineF line(e.start.x,e.start.y,e.end.x,e.end.y);
        bool path=g.contains("seams");
        QString label=QString::number(i+1);
        QString tip="仅有二维边界";
        if (path) {
            const auto& row=g.at("seams").at(i);
            if (row.contains("merged_into")) continue;
            label=QString::number(row.value("seam_id",i+1));
            path=row.value("has_path",true);
            tip=QString("筋板 %1 · %2 · 长度 %3 mm")
                .arg(e.rib.id).arg(e.rib.side==0?"仅见一侧":e.rib.side>0?"A 侧":"B 侧")
                .arg(line.length(),0,'f',1);
            if (row.contains("offset_mm") || row.contains("alignment") || row.contains("reconstruction")) {
                const auto kind=row.contains("offset_mm") ?
                    QString("偏置 %1 mm").arg(row.at("offset_mm").get<double>()) : row.contains("reconstruction")?QString("长筋板重建，核对接触区及施焊侧"):QString("双侧端点对齐");
                geometryChecks_[i]=label+"  "+kind+"  "+coords(line.p1())+" → "+coords(line.p2());
                tip+="\n"+geometryChecks_[i];
                if (row.value("offset_basis","")=="outward_assumption") tip+="\n偏置方向缺少实测依据";
            }
            if (row.contains("covered_by")) {
                QStringList names;
                for (const auto& key:row.at("covered_by")) {
                    int other=key.get<int>()-1;
                    covers_[i].append(other);
                    names<<QString::number(g.at("seams").at(other).at("seam_id").get<int>());
                }
                tip+="\n与 "+names.join("、")+" 重合，同时勾选时保留较长路径";
            }
            // 在候选层扣除每处推算接触区，不能同时保留跨越这些区间的整条任务。
            if (!path && row.contains("proposed_spans") && !row.at("proposed_spans").empty()) {
                const auto& spans=row.at("proposed_spans");
                const auto& pending=g.at("pending");
                int record=-1;
                for (int k=0;k<int(pending.size());++k) {
                    const auto& t=pending.at(k);
                    if (t.at("reason")=="unverified_contact_side" && t.at("edge")==row.at("edge") &&
                        t.at("spans_aligned_xy")==spans) { record=k; break; }
                }
                if (record<0) throw std::logic_error("未找到分段预案的待补测记录");
                for (int k=0;k<int(spans.size());++k) {
                    const auto& span=spans.at(k);
                    QLineF l(xy(span.at("from")),xy(span.at("to")));
                    const auto id=QString::number(row.at("span_ids").at(k).get<int>());
                    add(TaskType::FlatSeam,flatChoices_.size(),{id,"直线平焊",coords(l.p1()),coords(l.p2())},
                        true,false,QString("筋板 %1 · 第 %2 段 · 长度 %3 mm\n接触面未确定")
                            .arg(e.rib.id).arg(k+1).arg(l.length(),0,'f',1));
                    flatChoices_.append(FlatChoice{l,i,record,k});
                }
                continue;
            }
            if (row.contains("projection_joins")) {
                geometryChecks_[i]=label+"  投影轮廓拼接  "+coords(line.p1())+" → "+coords(line.p2());
                tip+="\n"+geometryChecks_[i];
            }
        }
        flatNumbers_[i]=label.toInt();
        const Json empty;
        const auto& levels=path?g.at("seams").at(i):empty;
        add(TaskType::FlatSeam,flatChoices_.size(),{label,"直线平焊",baseCoords(line.p1(),levels,0),baseCoords(line.p2(),levels,1)},
            e.rib.review,path,tip+baseDetails(levels));
        flatChoices_.append(FlatChoice{line,i});
    }
    // 用另一面在当前线段中点处的投影判断物理侧别，避免受焊接方向翻转影响。
    for (auto& c:flatChoices_) {
        const auto& tag=result.seams[c.source].rib;
        if (!tag.side || c.line.isNull()) continue;
        const auto unit=c.line.normalVector().unitVector();
        const auto n=unit.p2()-unit.p1();
        double best=std::numeric_limits<double>::max();
        for (const auto& other:flatChoices_) {
            const auto& mate=result.seams[other.source].rib;
            if (tag.id!=mate.id || mate.side!=-tag.side || other.line.isNull()) continue;
            const auto mid=c.line.center();
            const double distance=pointToSegmentDistance(mid,other.line);
            if (distance>=best) continue;
            const auto v=other.line.p2()-other.line.p1();
            const auto foot=other.line.p1()+v*(QPointF::dotProduct(mid-other.line.p1(),v)/QPointF::dotProduct(v,v));
            const double signedWidth=QPointF::dotProduct(mid-foot,n);
            if (std::abs(signedWidth)<1e-6) continue;
            best=distance;
            c.outward=signedWidth>0?n:-n;
            c.width=std::abs(signedWidth);
        }
    }
    for (int i=0;i<int(result.arcJobs.size());++i) {
        const auto& job=result.arcJobs[i];
        const auto& row=g.at("arc_jobs").at(i);
        const auto& a=result.arcs.at(job.source);
        ArcChoice c;
        c.arc=i;
        c.side=a.rib.side;
        c.outline=polygon(job.curve);
        const bool fallback=g.at("single_side").at("arcs").at(job.source).value("contour_fallback",false);
        c.projected=job.projected;
        c.available=job.available();
        const auto id=QString::number(job.seamId);
        c.details=id+" · "+(c.side>0?"背离圆心":c.side<0?"朝向圆心":"侧别待核");
        if (fallback) c.details+="\n选侧拟合未通过，保留原投影轮廓。请核对轮廓是否位于施焊侧。";
        if (row.at("segments").size()>1)
            c.details+=QString("\n合并拟合半径 %1 mm，最大偏差 %2 mm")
                .arg(job.curve.radius,0,'f',2).arg(row.at("max_error_mm").get<double>(),0,'f',2);
        for (const auto& span:row.at("segments"))
            c.details+=QString("\n%1  %2 → %3").arg(!fallback && span.at("source")=="projected"?"选侧拟合":"投影轮廓",
                coords(xy(span.at("start"))),coords(xy(span.at("end"))));
        if (!c.available) c.details+="\n仅有结构轮廓";
        c.details+=baseDetails(row);
        add(TaskType::Arc,i,{id,"圆弧平焊",baseCoords(c.outline.first(),row,0),baseCoords(c.outline.last(),row,1)},
            a.rib.review || c.projected,c.available,c.details);
        arcChoices_.append(c);
    }
    if (g.contains("vertical_tasks")) for (const auto& t:g.at("vertical_tasks")) {
        const int i=verticalSeamHitPoints_.size();
        const auto p=xy(t.at("xy"));
        verticalSeamHitPoints_.append(p);
        mates_.append(t.value("mate",0)-1);
        const bool path=t.at("has_path").get<bool>();
        auto number=[&](int n){return QString::number(g.at("vertical_tasks").at(n-1).at("seam_id").get<int>());};
        const auto id=number(i+1);
        QString tip=QString("交接 J%1").arg(t.at("joint_id").get<int>());
        if (t.contains("flat_ids") || t.contains("support_ids")) {
            const bool shared=t.contains("flat_ids");
            const auto& ids=t.at(shared?"flat_ids":"support_ids");
            const int a=ids[0],b=ids[1];
            tip+=QString(shared?" · 平焊 %1 与 %2 的交点":" · 平焊 %1 与 %2 的延长线交点").arg(a).arg(b);
            if (flatByNumber.contains(a) && flatByNumber.contains(b))
                contactLines_[i]={flatByNumber.value(a),flatByNumber.value(b)};
        }
        if (int mate=t.value("mate",0)) tip+=QString(" · 另一侧 %1").arg(number(mate));
        if (t.contains("offset_from")) {
            jointGuides_[i]=QLineF(xy(t.at("offset_from")),p);
            tip+=t.contains("offset_mm")?QString(" · 板厚偏置 %1 mm").arg(t.at("offset_mm").get<double>()):" · 另一侧交点推算";
        } else if (t.value("inferred",false)) {
            const auto& node=g.at("observations").at(i);
            const auto& edge=g.at("edges").at(node.at("branch").get<int>());
            QLineF a(xy(edge.at("start")),p),b(xy(edge.at("end")),p);
            jointGuides_[i]=a.length()<b.length()?a:b;
            tip+=" · 推算交点";
        }
        if (!path) tip+=" · 共同高度或接触面未确定";
        else if (t.at("height_observation")!=i+1)
            tip+=QString(" · 高度参考 %1").arg(number(t.at("height_observation").get<int>()));
        auto end=[&](int k){ return coords(p,path?QString::number(t.at("height_mm").at(k).get<double>(),'f',1):QString("—")); };
        if (t.value("base_contact",false))
            tip+=QString("\n起点与平焊交点共用%1高度，原始可见下限 %2 mm")
                .arg(t.at("local_base").get<bool>()?"局部底板":"全局底板")
                .arg(t.at("observed_height_mm")[0].get<double>(),0,'f',1);
        if (t.value("corrected_face",false)) tip+=" · 已按主板接触面校正";
        auto* item=add(TaskType::VerticalSeam,i,{id,"立焊",end(0),end(1)},true,path,tip);
        item->setData(0,CorrectedFaceRole,t.value("corrected_face",false));
    }
    // 未观测到的另一侧没有独立坐标，按筋板或交接编号记录需求，不虚构几何。
    if (g.contains("pending")) for (int i=0;i<int(g.at("pending").size());++i) {
        const auto& t=g.at("pending").at(i);
        const bool flat=t.at("reason")=="opposite_face_unobserved";
        if (!flat && t.at("reason")!="opposite_contact_unobserved") continue;
        const auto id=QString::number(t.at("seam_id").get<int>());
        add(TaskType::Pending,i,{id,flat?"直线平焊":"立焊","—","—"},true,false,
            QString(flat?"筋板 %1 的另一侧尚未定位":"交接 %1 的另一侧尚未定位").arg(t.at(flat?"rib_id":"joint_id").get<int>()));
    }
    const QSignalBlocker tabs(filters_);
    while (filters_->count()) filters_->removeTab(0);
    const auto total=ui->seam_list->topLevelItemCount();
    filters_->addTab(QString("全部 %1").arg(total));
    auto tab=[&](const QString& label,TaskType type,int n) {
        if (n>0) filters_->setTabData(filters_->addTab(label+" "+QString::number(n)),int(type));
    };
    tab("直线平焊",TaskType::FlatSeam,flatChoices_.size());
    tab("圆弧平焊",TaskType::Arc,arcChoices_.size());
    tab("立焊",TaskType::VerticalSeam,verticalSeamHitPoints_.size());
    tab("未定位",TaskType::Pending,total-flatChoices_.size()-arcChoices_.size()-verticalSeamHitPoints_.size());
    ui->select_all->setText("全选");
    ui->clear_all->setText("清空");
    ui->seam_list->resizeColumnToContents(0);
    ui->seam_list->resizeColumnToContents(1);
    // 以实际字体为准，为两个端点各留出三维坐标的宽度。
    const auto fm=ui->seam_list->fontMetrics();
    const int columns=ui->seam_list->columnWidth(0)+ui->seam_list->columnWidth(1);
    ui->selection_panel->setMinimumWidth(std::max(540,columns+2*fm.horizontalAdvance("(0000.0, 00000.0, 000.0)")+80));
    refreshPreview();
}

// 合并显示不代表授权推算。关闭确认框只返回列表，不写文件。
bool DelectSeam::confirmArcChoices()
{
    approvedSides_.clear();
    if (arcChoices_.isEmpty()) return true;
    const auto rows=selectedIndices(TaskType::Arc);
    for (int i:rows) {
        const auto& c=arcChoices_[i];
        if (!c.projected) continue;
        auto* arcItem=taskItem(TaskType::Arc,i);
        if (arcItem->isHidden()) filters_->setCurrentIndex(0);
        ui->seam_list->setCurrentItem(arcItem);
        QDialog confirm(this);
        confirm.setWindowTitle(QString("复核 %1 号圆弧推算路径").arg(arcItem->text(0)));
        auto* layout=new QVBoxLayout(&confirm);
        auto* hint=new QLabel(c.details);
        hint->setWordWrap(true);
        hint->setMinimumWidth(450);
        layout->addWidget(hint);
        auto* side=new QComboBox;
        side->addItem("请核对并选择施焊侧",0);
        if (c.side<=0) side->addItem("朝向圆心",-1);
        if (c.side>=0) side->addItem("背离圆心",1);
        layout->addWidget(side);
        auto* ends=new QCheckBox("已核对板面、起止点和方向，确认可导出供离线复核");
        layout->addWidget(ends);
        auto* buttons=new QDialogButtonBox(QDialogButtonBox::Ok|QDialogButtonBox::Cancel);
        auto* ok=buttons->button(QDialogButtonBox::Ok);
        ok->setText("确认本条");
        ok->setEnabled(false);
        auto update=[=]{ok->setEnabled(side->currentIndex()>0 && ends->isChecked());};
        connect(side,&QComboBox::currentIndexChanged,&confirm,update);
        connect(ends,&QCheckBox::toggled,&confirm,update);
        connect(buttons,&QDialogButtonBox::accepted,&confirm,&QDialog::accept);
        connect(buttons,&QDialogButtonBox::rejected,&confirm,&QDialog::reject);
        layout->addWidget(buttons);
        const int response=confirm.exec();
        if (response!=QDialog::Accepted || !ok->isEnabled()) return false;
        approvedSides_.insert(c.arc,side->currentData().toInt());
    }
    return true;
}

QVector<int> DelectSeam::selectedIndices(TaskType type,bool requirePath) const
{
    QVector<int> indices;
    for (int row=0;row<ui->seam_list->topLevelItemCount();++row) {
        const auto* item=ui->seam_list->topLevelItem(row);
        if (item->checkState(0)==Qt::Checked && item->data(0,TaskTypeRole).toInt()==int(type) &&
            (!requirePath || item->data(0,PathRole).toBool()))
            indices.append(item->data(0,TaskIndexRole).toInt());
    }
    return indices;
}

QMap<int,int> DelectSeam::coveredSelections() const
{
    QMap<int,int> skipped;
    if (covers_.isEmpty()) return skipped;
    auto indices=selectedIndices(TaskType::FlatSeam);
    std::stable_sort(indices.begin(),indices.end(),[&](int a,int b){
        return flatChoices_.at(a).line.length()>flatChoices_.at(b).line.length();
    });
    QVector<int> kept;
    for (int i:indices) {
        const int id=flatChoices_.at(i).source;
        for (int other:covers_.value(id)) if (kept.contains(other)) {
            skipped.insert(id,other);
            break;
        }
        if (!skipped.contains(id)) kept.append(id);
    }
    return skipped;
}

QVector<int> DelectSeam::selectedSeamIndices() const
{
    const auto skipped=coveredSelections();
    QVector<int> ids;
    for (int i:selectedIndices(TaskType::FlatSeam)) {
        const int id=flatChoices_.at(i).source;
        if (!skipped.contains(id)) ids.append(id);
    }
    return ids;
}
QVector<int> DelectSeam::selectedVerticalSeamIndices() const { return selectedIndices(TaskType::VerticalSeam); }
QVector<int> DelectSeam::selectedArcIndices() const
{
    QVector<int> ids;
    for (int i:selectedIndices(TaskType::Arc)) ids.append(arcChoices_.at(i).arc);
    return ids;
}

QTreeWidgetItem* DelectSeam::taskItem(TaskType type,int index) const
{
    for (int row=0;row<ui->seam_list->topLevelItemCount();++row) {
        auto* item=ui->seam_list->topLevelItem(row);
        if (item->data(0,TaskTypeRole).toInt()==int(type) && item->data(0,TaskIndexRole).toInt()==index)
            return item;
    }
    return nullptr;
}

// 按原始编号筛选离线草案，重排动作引用。没有路径的勾选也保留在选择记录中。
Json DelectSeam::selectedPlan(const Json& all) const
{
    const auto flat=selectedSeamIndices();
    const auto checkedFlat=selectedIndices(TaskType::FlatSeam,false);
    const auto vertical=selectedIndices(TaskType::VerticalSeam,false);
    const auto pending=selectedIndices(TaskType::Pending,false);
    QVector<int> arcs;
    for (int i:selectedIndices(TaskType::Arc,false)) arcs.append(arcChoices_.at(i).arc);
    Json out=all;
    out["scope"]="selected_candidates";
    auto& path=out["path"]=Json::array();
    auto& moves=out["motions"]=Json::array();
    auto& missing=out["pending"]=Json::array();
    Json chosen=Json::array();
    for (int row=0;row<ui->seam_list->topLevelItemCount();++row) {
        const auto* item=ui->seam_list->topLevelItem(row);
        if (item->checkState(0)==Qt::Checked) chosen.push_back(item->text(0).toInt());
    }
    out["selected_ids"]=chosen;
    const auto skipped=coveredSelections();
    for (auto it=skipped.cbegin();it!=skipped.cend();++it)
        out["skipped"].push_back({{"seam_id",flatNumbers_.value(it.key())},{"covered_by",flatNumbers_.value(it.value())},{"reason","overlapping_selection"}});
    if (!all.contains("path")) {
        for (int id:checkedFlat) {
            const auto& line=flatChoices_.at(id).line;
            missing.push_back({{"type","flat"},{"seam_id",id+1},{"reason","no_scene"},
                {"start",{line.x1(),line.y1()}},{"end",{line.x2(),line.y2()}}});
        }
        return out;
    }
    QMap<int,int> indices;
    for (int i=0;i<int(all.at("path").size());++i) {
        const auto& step=all.at("path").at(i);
        const auto& type=step.at("type");
        if (type=="arc" ? !arcs.contains(step.at("arc_job").get<int>()-1) :
            !(type=="flat"?flat:vertical).contains(step.at("id").get<int>()-1)) continue;
        indices[i]=int(path.size());
        path.push_back(step);
    }
    for (auto move:all.at("motions")) {
        const auto it=indices.find(move.at("path_index").get<int>());
        if (it==indices.end()) continue;
        move["path_index"]=it.value();
        moves.push_back(std::move(move));
    }
    for (int i=0;i<int(all.at("pending").size());++i) {
        const auto& t=all.at("pending").at(i);
        bool keep=pending.contains(i);
        if (t.contains("observation")) keep=vertical.contains(t.at("observation").get<int>()-1);
        if (t.contains("arc_job")) keep=arcs.contains(t.at("arc_job").get<int>()-1);
        if (t.at("reason")=="unverified_contact_side") {
            // 对应坐标始终取自原始底板坐标，避免表格显示精度影响导出。
            auto record=t;
            auto& spans=record["spans_aligned_xy"]=Json::array();
            for (int id:checkedFlat) {
                const auto& part=flatChoices_.at(id);
                if (part.pending!=i) continue;
                spans.push_back(t.at("spans_aligned_xy").at(part.span));
                record["span_ids"].push_back(taskItem(TaskType::FlatSeam,id)->text(0).toInt());
            }
            if (!spans.empty()) missing.push_back(std::move(record));
            continue;
        }
        if (keep) missing.push_back(t);
    }
    return out;
}

void DelectSeam::setAllSeamsChecked(bool checked)
{
    const QSignalBlocker blocker(ui->seam_list);
    const Qt::CheckState state = checked ? Qt::Checked : Qt::Unchecked;
    for (int row = 0; row < ui->seam_list->topLevelItemCount(); ++row) {
        auto* item=ui->seam_list->topLevelItem(row);
        if (item->isHidden()) continue;
        if (item->flags() & Qt::ItemIsEnabled) item->setCheckState(0,state);
    }
    refreshPreview();
}

bool DelectSeam::eventFilter(QObject *watched, QEvent *event)
{
    if (watched==ui->label_pic && event->type()==QEvent::Resize)
        refreshPreview();
    if (watched == ui->label_pic
        && (!arcChoices_.isEmpty() || !flatChoices_.isEmpty() || !verticalSeamHitPoints_.isEmpty()) &&
        event->type() == QEvent::MouseButtonRelease) {
        auto *mouseEvent = static_cast<QMouseEvent *>(event);
        if (mouseEvent->button() == Qt::LeftButton) {
            toggleSeamAt(mouseEvent->position());
            return true;
        }
    }

    return QDialog::eventFilter(watched, event);
}

double DelectSeam::pointToSegmentDistance(const QPointF &point, const QLineF &line)
{
    const double dx = line.dx();
    const double dy = line.dy();
    const double lengthSquared = dx * dx + dy * dy;
    if (lengthSquared < 1e-9) {
        return QLineF(point, line.p1()).length();
    }

    double t = ((point.x() - line.x1()) * dx +
                (point.y() - line.y1()) * dy) /
               lengthSquared;
    t = std::clamp(t, 0.0, 1.0);

    const QPointF nearestPoint(line.x1() + t * dx, line.y1() + t * dy);
    return QLineF(point, nearestPoint).length();
}

void DelectSeam::toggleSeamAt(const QPointF &labelPosition)
{
    if (arcChoices_.isEmpty() && flatChoices_.isEmpty() && verticalSeamHitPoints_.isEmpty()) {
        return;
    }

    const QRect contentRect = ui->label_pic->contentsRect();
    if (!contentRect.contains(labelPosition.toPoint()) ||
        contentRect.width() <= 0 || contentRect.height() <= 0) {
        return;
    }

    // 使用绘图时的同一变换，窗口缩放或切换当前焊缝后不会点偏。
    const QPointF local=labelPosition-contentRect.topLeft();
    // 编号优先。三种几何共用屏幕距离，不能用圆弧的行号去切换同号直线。
    auto toggle=[&](TaskType type,int i) {
        if (auto* item=taskItem(type,i)) {
            if (item->isHidden()) filters_->setCurrentIndex(0);
            ui->seam_list->setCurrentItem(item);
            item->setCheckState(0,item->checkState(0)==Qt::Checked?Qt::Unchecked:Qt::Checked);
        }
    };
    for (int i=0;i<verticalLabels_.size();++i)
        if (verticalLabels_[i].contains(local)) return toggle(TaskType::VerticalSeam,i);
    for (int i=0;i<flatLabels_.size();++i)
        if (flatLabels_[i].contains(local)) return toggle(TaskType::FlatSeam,i);
    for (int i=0;i<arcLabels_.size();++i)
        if (arcLabels_[i].contains(local)) return toggle(TaskType::Arc,i);
    int nearest=-1;
    TaskType type=TaskType::VerticalSeam;
    double distance=VerticalSeamHitDistance;
    for (int i=0;i<screenDots_.size();++i) {
        double d=QLineF(local,screenDots_[i]).length();
        if (d<distance) { distance=d; nearest=i; }
    }
    if (nearest>=0 && distance<8.) return toggle(type,nearest);
    auto test=[&](TaskType kind,int i,QLineF line) {
        double d=pointToSegmentDistance(local,line);
        if (d<FlatSeamHitDistance && d<distance) { distance=d; type=kind; nearest=i; }
    };
    for (int i=0;i<screenLines_.size();++i) test(TaskType::FlatSeam,i,screenLines_[i]);
    for (int i=0;i<arcChoices_.size();++i) {
        auto curve=[&](const QPolygonF& path) {
            for (int j=1;j<path.size();++j) test(TaskType::Arc,i,previewTransform_.map(QLineF(path[j-1],path[j])));
        };
        const auto& c=arcChoices_[i];
        curve(c.outline);
    }
    if (nearest>=0) toggle(type,nearest);
}

bool DelectSeam::saveOverview(const QString& path)
{
    ui->zoom_seam->setChecked(false);
    ui->seam_list->setCurrentItem(nullptr);
    refreshPreview();
    return ui->label_pic->pixmap().save(path);
}

void DelectSeam::fitPreview(const QRectF &box,const QSize &size)
{
    const double scale=0.84*std::min(size.width()/std::max(1.,box.width()),
                                     size.height()/std::max(1.,box.height()));
    previewTransform_.reset();
    previewTransform_.translate(size.width()/2.,size.height()/2.);
    previewTransform_.scale(scale,scale);
    previewTransform_.translate(-box.center().x(),-box.center().y());
}

void DelectSeam::refreshPreview()
{
    int count=0,missing=0;
    for (int i=0;i<ui->seam_list->topLevelItemCount();++i) {
        const auto* item=ui->seam_list->topLevelItem(i);
        if (item->checkState(0)==Qt::Checked) {
            ++count;
            if (!item->data(0,PathRole).toBool()) ++missing;
        }
    }
    ui->confirm_button->setEnabled(count>0);
    auto info=QString("已选 %1 / %2 条").arg(count).arg(ui->seam_list->topLevelItemCount());
    if (missing) info+=QString("　其中 %1 条仅记录，待补测").arg(missing);
    const int duplicates=coveredSelections().size();
    if (duplicates) info+=QString("　%1 条重合，仅保留长段").arg(duplicates);
    ui->selection_count->setText(info);
    auto* current=ui->seam_list->currentItem();
    const int index=current?current->data(0,TaskIndexRole).toInt():-1;
    const auto type=current?TaskType(current->data(0,TaskTypeRole).toInt()):TaskType::Pending;
    const bool vertical=type==TaskType::VerticalSeam;
    const bool arc=type==TaskType::Arc;
    const bool flat=type==TaskType::FlatSeam;
    const bool valid=index>=0 && type!=TaskType::Pending;
    ui->zoom_seam->setEnabled(valid);
    if (!valid && ui->zoom_seam->isChecked()) {
        ui->zoom_seam->setChecked(false);
        return;
    }
    const bool zoom=ui->zoom_seam->isChecked();
    QPixmap preview(ui->label_pic->contentsRect().size());
    preview.fill(Qt::white);
    QRectF box;
    if (zoom && vertical) {
        // 立焊投影是点，按最近的不同交点估计局部视野，保留相邻筋板作参照。
        const auto center=verticalSeamHitPoints_[index];
        double span=300.;
        for (const auto& p:verticalSeamHitPoints_) {
            const double d=QLineF(center,p).length();
            if (d>1e-6) span=std::min(span,std::max(60.,7*d));
        }
        if (jointGuides_.contains(index)) span=std::max(span,2.7*jointGuides_.value(index).length());
        box=QRectF(0,0,span,span);
        box.moveCenter(center);
    } else if (zoom && arc) {
        const auto& c=arcChoices_[index];
        box=c.outline.boundingRect();
    } else if (zoom) {
        const auto& line=flatChoices_[index].line;
        box=QRectF(line.p1(),line.p2()).normalized().adjusted(-10,-10,10,10);
    } else {
        QPolygonF extent=verticalSeamHitPoints_;
        for (const auto& item:flatChoices_) extent<<item.line.p1()<<item.line.p2();
        for (const auto& c:arcChoices_) extent+=c.outline;
        if (extent.isEmpty()) extent=boundary_;
        box=extent.boundingRect().adjusted(-10,-10,10,10);
    }
    fitPreview(box,preview.size());
    // 仅缓存屏幕坐标供绘制、编号和点击共用。放大后如实际间距足够则不再外移。
    screenLines_.clear();
    const bool separate=separateSides_->isChecked();
    for (const auto& c:flatChoices_) {
        auto l=previewTransform_.map(c.line);
        if (separate && c.width>0) {
            const double extra=std::max(0.,(zoom?26.:16.)-c.width*previewTransform_.m11());
            l.translate(c.outward*(extra/2));
        }
        screenLines_.append(l);
    }
    screenDots_=previewTransform_.map(QPolygonF(verticalSeamHitPoints_));
    if (separate) for (int i=0;i<mates_.size();++i) {
        const int j=mates_[i];
        if (j<=i || j>=screenDots_.size() || mates_[j]!=i || contactLines_.contains(i)) continue;
        QLineF pair(screenDots_[i],screenDots_[j]);
        if (pair.length()<1e-6 || pair.length()>=22.) continue;
        const auto delta=(pair.p2()-pair.p1())*((22./pair.length()-1.)/2);
        screenDots_[i]-=delta;
        screenDots_[j]+=delta;
    }
    // 分开示意时在平移后的直线上求交，同步更新端点、立焊圆点及点击区域。
    if (separate && !contactLines_.isEmpty()) {
        const auto shifted=screenLines_;
        for (auto it=contactLines_.cbegin();it!=contactLines_.cend();++it) {
            const auto [a,b]=it.value();
            QPointF p;
            if (shifted[a].intersects(shifted[b],&p)==QLineF::NoIntersection) continue;
            screenDots_[it.key()]=p;
            for (int k:{a,b}) {
                const auto& raw=flatChoices_[k].line;
                const auto& hit=verticalSeamHitPoints_[it.key()];
                if (QLineF(raw.p1(),hit).length()<1e-6) screenLines_[k].setP1(p);
                if (QLineF(raw.p2(),hit).length()<1e-6) screenLines_[k].setP2(p);
            }
        }
    }
    QPainter painter(&preview);
    painter.setPen(QPen(QColor("#c7cfd5"),zoom?2:1));
    painter.drawPoints(previewTransform_.map(boundary_));
    painter.setRenderHint(QPainter::Antialiasing);
    const QColor focus("#1665bf");
    const auto view=QRectF(preview.rect());
    // 先画背景任务，再画当前任务，最后统一标注，避免相邻线段覆盖编号。
    QVector<QColor> lineColors(flatChoices_.size());
    for (bool front:{false,true}) for (int i=0;i<flatChoices_.size();++i) {
        const auto* item=taskItem(TaskType::FlatSeam,i);
        if (!item || (item==current)!=front) continue;
        const auto line=screenLines_.at(i);
        bool checked=item->checkState(0)==Qt::Checked;
        QColor color=checked?QColor("#13964c"):item->data(0,ReviewRole).toBool()?
            QColor("#de8621"):QColor("#969696");
        if (zoom && !front) color.setAlpha(135);
        if (front) {
            painter.setPen(QPen(focus,11,Qt::SolidLine,Qt::RoundCap));
            painter.drawLine(line);
        }
        painter.setPen(QPen(color,front?6:checked?6:3,Qt::SolidLine,Qt::RoundCap));
        painter.drawLine(line);
        lineColors[i]=color;
        // 保留绿起点、红终点。局部图仅标出当前直线的端点。
        if (!zoom || front) {
            painter.setPen(QPen(Qt::white,1));
            painter.setBrush(QColor("#15974a"));
            painter.drawEllipse(line.p1(),4.,4.);
            painter.setBrush(QColor("#c43b30"));
            painter.drawEllipse(line.p2(),4.,4.);
            painter.setBrush(Qt::NoBrush);
        }
    }
    arcLabels_.fill(QRectF(),arcChoices_.size());
    for (int i=0;i<arcChoices_.size();++i) {
        const auto& c=arcChoices_[i];
        const auto* item=taskItem(TaskType::Arc,i);
        const bool front=item==current;
        QColor color=item->checkState(0)==Qt::Checked?QColor("#13964c"):QColor("#de8621");
        if (zoom && !front) color.setAlpha(130);
        auto draw=[&](const QPolygonF& curve) {
            const auto points=previewTransform_.map(curve);
            if (front) {
                painter.setPen(QPen(focus,9,Qt::SolidLine,Qt::RoundCap));
                painter.drawPolyline(points);
            }
            painter.setPen(QPen(color,front?5:4,Qt::SolidLine,Qt::RoundCap));
            painter.drawPolyline(points);
            if (front) {
                painter.setPen(Qt::white);
                painter.setBrush(QColor("#15974a"));
                painter.drawEllipse(points.first(),4.,4.);
                painter.setBrush(QColor("#c43b30"));
                painter.drawEllipse(points.last(),4.,4.);
                painter.setBrush(Qt::NoBrush);
            }
        };
        draw(c.outline);
    }
    // 虚线只表示推算范围，不进入平焊命中区域或焊接路径。
    for (auto it=jointGuides_.cbegin();it!=jointGuides_.cend();++it) {
        const bool front=vertical && index==it.key();
        painter.setPen(QPen(front?focus:QColor("#766797"),front?2:1,Qt::DashLine));
        const int i=it.key();
        if (contactLines_.contains(i)) {
            const auto& arm=screenLines_.at(contactLines_.value(i).second);
            const auto& dot=screenDots_.at(i);
            const auto& p=QLineF(arm.p1(),dot).length()<QLineF(arm.p2(),dot).length()?arm.p1():arm.p2();
            if (QLineF(p,dot).length()>1.) painter.drawLine(p,dot);
            else if (mates_.at(i)>=0) painter.drawLine(dot,screenDots_.at(mates_.at(i)));
        } else painter.drawLine(previewTransform_.map(it.value()));
    }
    verticalLabels_.fill(QRectF(),verticalSeamHitPoints_.size());
    const auto& dots=screenDots_;
    QVector<QColor> dotColors(dots.size());
    for (bool front:{false,true}) for (int i=0;i<dots.size();++i) {
        const auto* item=taskItem(TaskType::VerticalSeam,i);
        if (!item || (item==current)!=front || !view.contains(dots[i])) continue;
        const auto center=dots[i];
        const QColor color=item->checkState(0)==Qt::Checked?QColor("#ae00ca"):
            item->data(0,ReviewRole).toBool()?QColor("#de8621"):QColor("#969696");
        if (front) {
            painter.setPen(QPen(focus,2));
            painter.setBrush(Qt::white);
            painter.drawEllipse(center,12.,12.);
        }
        dotColors[i]=color;
        painter.setPen(QPen(Qt::white,1.5));
        painter.setBrush(color);
        painter.drawEllipse(center,8.,8.);
        painter.setBrush(Qt::NoBrush);
    }
    // 按编号固定标签布局，选中时只改颜色，避免两个近邻标签在点击后交换位置。
    for (int i=0;i<dots.size();++i) {
        const auto* item=taskItem(TaskType::VerticalSeam,i);
        if (!item || !view.contains(dots[i])) continue;
        const bool front=item==current;
        const auto center=dots[i];
        const auto color=dotColors[i];
        // 总览中相邻交点可能只差一个像素，把编号分到两侧，编号也可点击。
        const auto text=item->text(0);
        QRectF tag(0,0,painter.fontMetrics().horizontalAdvance(text)+10,painter.fontMetrics().height()+4);
        const qreal dx=tag.width()/2+15;
        for (auto shift:{QPointF(dx,-17),QPointF(-dx,17),QPointF(-dx,-17),QPointF(dx,17)}) {
            tag.moveCenter(center+shift);
            bool blocked=!view.contains(tag);
            for (const auto& other:verticalLabels_) blocked|=tag.intersects(other);
            for (const auto& dot:dots) blocked|=tag.adjusted(-10,-10,10,10).contains(dot);
            if (!blocked) break;
        }
        verticalLabels_[i]=tag;
        painter.setPen(QPen(front?focus:color.darker(140),1));
        painter.drawLine(center+(tag.center()-center)*0.3,tag.center());
        painter.fillRect(tag,front?focus:QColor(Qt::white));
        if (front) painter.setPen(Qt::white);
        painter.drawText(tag,Qt::AlignCenter,text);
    }
    // 背面的长缝中点可能正好压住正面的交点。优先保留交点，再按固定线号摆放
    // 平焊标签，点击引出的标签也能选中对应的那一侧。
    flatLabels_.fill(QRectF(),flatChoices_.size());
    for (int i=0;i<flatChoices_.size();++i) {
        bool front=flat && i==index;
        const bool opposite=zoom && flat && QPointF::dotProduct(flatChoices_[i].outward,flatChoices_[index].outward)<-0.9 &&
            pointToSegmentDistance(screenLines_[i].center(),screenLines_[index])<45;
        if (!lineColors[i].isValid() || (zoom && !front && !opposite)) continue;
        const auto line=screenLines_.at(i);
        const auto mid=line.center();
        if (!view.contains(mid)) continue;
        const auto text=taskItem(TaskType::FlatSeam,i)->text(0);
        QRectF tag(0,0,painter.fontMetrics().horizontalAdvance(text)+8,painter.fontMetrics().height()+3);
        const qreal dx=tag.width()/2+22,dy=tag.height()/2+18;
        for (const auto& offset:{flatChoices_[i].outward*(separate?26.:0.),QPointF(),QPointF(dx,dy),QPointF(-dx,dy),
                                QPointF(dx,-dy),QPointF(-dx,-dy),QPointF(2*dx,0),QPointF(-2*dx,0),
                                QPointF(0,dy),QPointF(0,-dy),QPointF(2*dx,dy),QPointF(-2*dx,-dy)}) {
            tag.moveCenter(mid+offset);
            if (!view.contains(tag)) continue;
            bool blocked=false;
            for (const auto& dot:dots) blocked|=tag.adjusted(-13,-13,13,13).contains(dot);
            for (const auto& other:verticalLabels_) blocked|=tag.intersects(other);
            for (const auto& other:flatLabels_) blocked|=tag.intersects(other);
            if (blocked) continue;
            flatLabels_[i]=tag;
            break;
        }
        if (flatLabels_[i].isEmpty()) {
            if (!front) continue;
            tag.moveCenter(mid);
            flatLabels_[i]=tag;
        }
        if (!tag.contains(mid)) {
            painter.setPen(QPen(front?focus:lineColors[i].darker(150),1));
            painter.drawLine(mid+(tag.center()-mid)*0.3,tag.center());
        }
        painter.fillRect(tag,front?focus:QColor(Qt::white));
        painter.setPen(front?QColor(Qt::white):lineColors[i].darker(150));
        painter.drawText(tag,Qt::AlignCenter,text);
    }
    // 弧号锚定在实际区间上，避让直线和立焊编号。
    for (int i=0;i<arcChoices_.size();++i) {
        const bool front=arc && index==i;
        if (zoom && !front) continue;
        const auto& c=arcChoices_[i];
        if (c.outline.isEmpty()) continue;
        // 将引线落在实际可选路径上，避免指向无观测的空白区域。
        const QPointF center=c.outline[c.outline.size()/2];
        const QPointF mid=previewTransform_.map(center);
        if (!preview.rect().contains(mid.toPoint())) continue;
        // 圆弧按展开角递增。内侧标注朝圆心，外侧背离圆心，避免引线跨到对侧。
        const auto k=c.outline.size()/2;
        QPointF delta(23,16);
        if (c.side && k>0 && k+1<c.outline.size()) {
            auto tangent=c.outline[k+1]-c.outline[k-1];
            delta=QPointF(tangent.y(),-tangent.x())*(c.side*32./std::max(1e-6,std::hypot(tangent.x(),tangent.y())));
        }
        const QString id=taskItem(TaskType::Arc,i)->text(0);
        const QSizeF size(painter.fontMetrics().horizontalAdvance(id)+10,painter.fontMetrics().height()+4);
        QRectF tag(QPointF(),size);
        for (const auto& offset:{delta,-delta,QPointF(35,-25),QPointF(-35,25),QPointF(),2*delta,-2*delta}) {
            tag.moveCenter(mid+offset);
            bool blocked=!view.contains(tag);
            for (const auto& other:verticalLabels_) blocked|=tag.intersects(other);
            for (const auto& other:flatLabels_) blocked|=tag.intersects(other);
            for (const auto& other:arcLabels_) blocked|=tag.intersects(other);
            if (!blocked) break;
        }
        arcLabels_[i]=tag;
        const bool selected=taskItem(TaskType::Arc,i)->checkState(0)==Qt::Checked;
        const QColor ink=selected?QColor(0,120,0):!c.available?QColor(135,135,135):QColor(65,65,65);
        painter.setPen(QPen(ink,1));
        painter.drawLine(mid,tag.center());
        painter.fillRect(tag,Qt::white);
        if (front) { painter.fillRect(tag,focus); painter.setPen(Qt::white); }
        painter.drawText(tag,Qt::AlignCenter,id);
    }
    painter.end();
    ui->label_pic->setPixmap(preview);
    ui->label_pic->update();
}
