#pragma once
#include "weld_search.h"

// 统一采用底板对齐后的相机坐标，尺寸为 mm。高度 h = z0 - z。
namespace rib {
using Cloud = pcl::PointCloud<pcl::PointXYZ>;

struct Policy {
    double planeTolerance = 2.0;
    double projectionClearance = 10.0; // 仅供轮廓提取，根部证据单独保留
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
    double minOverlap = 0.65;
    double junctionTolerance = 4.0;
    double minBranchDegrees = 45.0;
    double junctionGuard = 20.0;
    double rootHeight = 25.0;
    double minRootCoverage = 0.6;
    int minMissingBins = 3;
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
};

struct Scene {
    Cloud aligned;  // 保留底板和原始高度，供反查
    Cloud boundary;
    Eigen::Vector3f axis = Eigen::Vector3f::UnitX();
    float angle = 0, z0 = 0;
};

struct Result {
    std::vector<WeldSeam2D> seams;
    std::vector<WeldArc2D> arcs;   // 连续结构轮廓，根部空段另记在图中
    nlohmann::json graph;  // 结构边、配对、连接、缺口、最终区间
};

bool prepare(const std::string& input, const std::string& output, Scene& scene,
             QString& error, const QString& stageDir = {}, const Policy& policy = {});
bool load(const QString& dir, Scene& scene, QString& error);
Result extract(const Scene& scene, const Policy& policy = {});
std::vector<WeldArc2D> fitArcs(const Scene& scene, std::vector<WeldSeam2D>& lines,
                              const Policy& policy = {});
void profileArcs(const Scene& scene, Result& result, const Policy& policy);
// 按独立实测区间输出，禁止用端点连线替代圆弧。
nlohmann::json arcPath(const Result& result, const std::vector<int>& selected);
Result build(const Scene& scene, std::vector<WeldSeam2D> edges, const Policy& policy = {});
bool saveGraph(const QString& path, const Result& result);
}
