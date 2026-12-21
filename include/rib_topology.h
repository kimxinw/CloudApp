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
};

struct Scene {
    Cloud aligned;  // 保留底板和原始高度，供反查
    Cloud boundary;
    Eigen::Vector3f axis = Eigen::Vector3f::UnitX();
    float angle = 0, z0 = 0;
};

struct Result {
    std::vector<WeldSeam2D> seams;
    nlohmann::json graph;  // 结构边、配对、连接、缺口、最终区间
};

bool prepare(const std::string& input, const std::string& output, Scene& scene,
             QString& error, const QString& stageDir = {}, const Policy& policy = {});
bool load(const QString& dir, Scene& scene, QString& error);
Result extract(const Scene& scene, const Policy& policy = {});
Result build(const Scene& scene, std::vector<WeldSeam2D> edges, const Policy& policy = {});
bool saveGraph(const QString& path, const Result& result);
}
