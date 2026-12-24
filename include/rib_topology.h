#pragma once
#include "weld_search.h"
#include <memory>

// 统一采用底板对齐后的相机坐标，尺寸为 mm。高度 h = z0 - z。
namespace rib {
using Cloud = pcl::PointCloud<pcl::PointXYZ>;

struct Policy {
    double planeTolerance = 2.0;
    // 在对齐坐标系中拟合局部底板，以下长度均为 mm。无二维支撑时使用全局平面。
    double baseBand = 8;          // 仅使用全局底板附近的薄层
    double baseCell = 12;         // 网格采样间距，防止密集扫描线主导拟合
    double baseRadius = 100;      // 端点周围的搜索半径
    double baseNearest = 45;      // 最近有效网格距离上限
    double baseResidual = 1.0;    // 拟合内点残差和格内高度离散上限
    double baseSlope = 0.06;      // 局部平面相对全局底板的最大坡度
    int baseMinCells = 10;        // 局部平面至少需要的独立网格数
    double projectionClearance = 10.0; // 参与投影的最低离板高度
    int meanK = 50;
    double sigma = 1.0;
    double localRadius = 6.0;
    int minNeighbours = 3;
    double lineTolerance = 2.0;
    int minInliers = 150;
    int iterations = 600;
    int minSamples = 50;
    double gap = 5.0;
    double parallelDegrees = 3.0;
    double minWidth = 3.0;
    double maxWidth = 20.0;
    double missingWidth = 6.0; // 单侧缺测时的名义板厚，mm。0 关闭偏置，不覆盖双侧实测板厚。
    double minOverlap = 0.65;
    double junctionTolerance = 4.0;
    double minBranchDegrees = 45.0;
    double junctionGuard = 20.0;
    // 直线双面工艺只在直线任务入口启用。圆弧仍按原单面流程选侧。
    bool doubleSide = false;
    double jointSearch = 100;      // 双边支板端部最大搜索距离，mm，仅用于发现候选
    double jointSearchFraction = 0.15; // 搜索上限同时受各自实测边长度约束
    int minParallelPeers = 2;      // 弱证据须有其他平行支板在同一主面得到印证
    double verticalWindow = 70;   // 沿每块筋板分别回查交点附近的实测高度，mm
    double heightPitch = 10;      // 两板共同支撑的连续高度格，mm
    double minVerticalSpan = 20;  // 可规划的最小共同观测跨度，mm，不作为默认焊长
    // 仅允许投影持续有点带支撑的同侧片段拼接，不跨筋板交接。
    double maxReviewGap = 100;      // 局部缺测上限，mm
    double maxMissingFraction = 0.25; // 同面整条候选允许缺测的长度比例上限
    // 圆弧搜索的长度单位为 mm，角度单位为度。半径上下限只约束候选模型。
    double arcMinRadius = 35, arcMaxRadius = 1500;
    double arcGrid = 3;             // 均衡高低密度点带的投票权
    double arcTangentWindow = 18;   // 局部切向估计半径
    double arcBand = 6;             // 初搜带宽，精拟合后再区分双侧
    double arcMaxGap = 14;          // 最大无观测弧长
    double arcMinDegrees = 40;
    double arcDirectionError = 18;
    double arcMinOccupancy = 0.72;
    double arcTangentDegrees = 12;
    // 宽点带选侧拟合的高度、覆盖与精度要求。
    double faceMinHeight = 15;     // 同一角度格的高度跨度 mm
    double faceCoverage = 0.60;    // 跨高度支撑格比例
    double faceMaxP90 = 2;         // 柱面径向残差 mm
    // 凸形筋板单面焊。0 按整组的工件支撑自动选侧，±1 强制背离/朝向圆心。
    int singleSide = 0;
    double sideNear = 70;          // 近处底板支撑搜索上限，mm，排除筋板自身宽度
    double sideReach = 420;        // 相邻构件搜索上限，mm，实际不超过局部半径
    double sideMargin = 0.12;      // 双侧有效弧长覆盖率的最小差值
    double approachOffset = 20;    // 工件侧斜进退枪的水平退让量与抬高量，mm，仅用于离线草案
    double transferClearance = 50; // 离线转移平面高于场景最高观测点的距离，mm
    // 排序以转移距离为主。对称换侧和同板双面平衡的偏好按工件跨度折算，0 关闭。
    double balanceWeight = 0.08;
    double accessRadius = 4;  // 进退枪中心线周围的点云复核半径，mm，不代表焊枪外形
    double sidePitch = 10;         // 径向截面沿弧长分格，mm
    double sideQuantile = 0.75;    // 宽点带中的目标侧分位数
    double sideTail = 0.90;        // 同角度另一侧观测的判别分位数
};

struct Scene {
    Cloud aligned;  // 保留底板和原始高度，供反查
    Cloud boundary;
    Eigen::Vector3f axis = Eigen::Vector3f::UnitX();
    float angle = 0, z0 = 0;
};

// 每个可选圆弧单独编号。宽点带选侧后需独立确认。
struct ArcJob {
    int source=0, seamId=0;
    Arc2D curve;
    std::vector<Arc2D> measured;
    bool projected=false;
    bool available() const { return projected || !measured.empty(); }
};
struct BaseSurface;
struct Result {
    std::shared_ptr<const BaseSurface> baseSurface;
    std::vector<WeldSeam2D> seams;
    std::vector<WeldLSeam3D> verticals; // 仅含位置和高度均有依据的立焊侧
    std::vector<WeldArc2D> arcs;   // 投影边界拟合的结构圆弧
    std::vector<std::vector<Arc2D>> inferred; // 与 arcs 同下标，绝不写入实测区间
    std::vector<ArcJob> arcJobs; // 和 graph.arc_jobs 同顺序，保留原始 arcs/inferred 供核查
    nlohmann::json graph;  // 结构边、配对、连接、缺口、最终区间
};

bool prepare(const std::string& input, const std::string& output, Scene& scene,
             QString& error, const QString& stageDir = {}, const Policy& policy = {});
bool load(const QString& dir, Scene& scene, QString& error);
Result extract(const Scene& scene, const Policy& policy = {});
std::vector<WeldArc2D> fitArcs(const Scene& scene, std::vector<WeldSeam2D>& lines,
                              const Policy& policy = {});
void profileArcs(const Scene& scene, Result& result, const Policy& policy);
void projectArcContours(Result& result);
// 提取后执行一次。双面模式下同步整理同侧直边，原始证据保存在 graph.arcs 和 graph.raw_seams。
void planSingleSide(const Scene& scene,Result& result,const Policy& policy = {});
struct ArcApproval {
    int index; // 已整理任务时为 arcJobs 下标，否则为原始 arcs 下标
    int side;  // 人工核对的施焊侧，内侧 -1，外侧 +1
    bool sideChecked, endpointsChecked;
};
// 无单独确认时只导出直接检出的轮廓。推算区间逐条核对，不能由全选隐式授权。
nlohmann::json arcPath(const Result& result, const std::vector<int>& selected,
                       const std::vector<ArcApproval>& approvals = {});
Result build(const Scene& scene, std::vector<WeldSeam2D> edges, const Policy& policy = {});
// 选定圆弧侧别后再确定相切直边，保留原始分段以便复核。
void refineStraightPaths(const Scene& scene,Result& result,const Policy& policy);
// 在单面选侧后统一分段编号、对齐自由端，并为缺测侧构造待确认的候选。
void prepareStraightJobs(const Scene& scene,Result& result,const Policy& policy);
void prepareArcJobs(Result& result,const Policy& policy,int& serial);
// 在所有交点和偏置确定后统一计算底板高度，原始观测与实际施焊高度分开存储。
void fitBaseSurface(const Scene& scene,Result& result,const Policy& policy);
void correctArcHeight(const Result& result,const Arc2D& curve,double lo,double hi,
                      const Eigen::Matrix3d& toCamera,double z0,nlohmann::json& step);
// 在选择过滤和手眼变换之前，用完整场景判定端点接触。导出时按最终走向交换两端标志。
void markContacts(const Scene& scene,const Result& result,const Policy& policy,nlohmann::json& plan);
// 勾选完成后在相机系统一排序，再按相同顺序变换到基坐标系。
bool scheduleWelds(nlohmann::json& plan,const Scene& scene,const Policy& policy = {});
bool orderArcDetails(nlohmann::json& arcs,const nlohmann::json& scheduled);
bool buildWeldingPath(const nlohmann::json& selected,nlohmann::json& output,
                      const nlohmann::json* linearPlan=nullptr);
bool legacyExecutable(const nlohmann::json& execution);
// 仅接受本次勾选的数字编号，允许不连续和规划器重排。
bool formatRobotPath(nlohmann::json& execution,nlohmann::json& selection,
                     const std::vector<int>& seamIds);
bool matchesSelection(const nlohmann::json& execution,const nlohmann::json& selection);
void planJoints(const Scene& scene,Result& result,const Policy& policy);
// 输出完整离线候选计划。缺测和未授权推算单独列出，绝不写入机器人执行文件。
nlohmann::json allPaths(const Scene& scene,const Result& result,const Policy& policy = {},
                        const std::vector<ArcApproval>& approvals = {});
bool savePlan(const QString& path,const nlohmann::json& plan);
bool saveGraph(const QString& path, const Result& result);
}
