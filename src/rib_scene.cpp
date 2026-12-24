#include "rib_topology.h"
#include <QCryptographicHash>
#include <algorithm>
#include <array>
#include <set>
#include <QDir>
#include <QFile>
#include <QSaveFile>
#include <pcl/common/transforms.h>
#include <pcl/features/boundary.h>
#include <pcl/features/normal_3d.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/segmentation/sac_segmentation.h>

namespace rib {
namespace {
using Json = nlohmann::json;

std::string digest(const QString& path)
{
    QFile file(path);
    QCryptographicHash hash(QCryptographicHash::Sha256);
    if (!file.open(QIODevice::ReadOnly) || !hash.addData(&file))
        throw std::runtime_error("无法校验点云文件");
    return hash.result().toHex().toStdString();
}

// 路径文件保留分层缩进，坐标、方向和单值标记各占一行。
// 只调整排版，字符串转义和数字精度仍由 JSON 库处理。
void appendPlan(std::string& out,const Json& value,int indent)
{
    if (value.is_primitive() || value.empty()) {
        out+=value.dump();
        return;
    }
    if (value.is_array() && value.size()<=3 &&
        std::all_of(value.begin(),value.end(),[](const Json& v){return v.is_number();})) {
        out+='[';
        for (size_t i=0;i<value.size();++i) {
            if (i) out+=", ";
            out+=value[i].dump();
        }
        out+=']';
        return;
    }

    const bool object=value.is_object();
    out+=object?'{':'[';
    bool first=true;
    auto item=[&](const std::string& key,const Json& child) {
        out+=first?"\n":",\n";
        first=false;
        out.append(indent+2,' ');
        if (object) out+=Json(key).dump()+": ";
        appendPlan(out,child,indent+2);
    };
    static constexpr std::array<const char*,8> fields={
        "seam_id","start_point","end_point","direction","weld_position","angle_deg","start_angle","end_angle"};
    if (object && value.size()==fields.size() &&
        std::all_of(fields.begin(),fields.end(),[&](const char* key){return value.contains(key);})) {
        for (const char* key:fields) item(key,value.at(key));
    } else if (object) {
        for (auto it=value.begin();it!=value.end();++it) item(it.key(),*it);
    } else {
        for (const auto& child:value) item({},child);
    }
    out+='\n';
    out.append(indent,' ');
    out+=object?'}':']';
}

bool saveJson(const QString& path, const Json& value, bool plan=false)
{
    QSaveFile file(path);
    std::string data;
    if (plan) appendPlan(data,value,0);
    else data=value.dump(2);
    const auto content=QByteArray::fromStdString(data);
    return file.open(QIODevice::WriteOnly) && file.write(content) == content.size() && file.commit();
}

// SOR 对全局低密度边缘不公平。对被剔除的点再检查局部三维邻域，
// 只恢复两侧有支撑的连续采样，避免把孤立点或单端拖尾补回。
Cloud denoise(const Cloud::ConstPtr& ribs, const Policy& cfg)
{
    pcl::StatisticalOutlierRemoval<pcl::PointXYZ> sor(true);
    sor.setInputCloud(ribs);
    sor.setMeanK(std::min(cfg.meanK, int(ribs->size()) - 1));
    sor.setStddevMulThresh(cfg.sigma);
    Cloud result;
    sor.filter(result);
    pcl::search::KdTree<pcl::PointXYZ> tree;
    tree.setInputCloud(ribs);
    std::vector<int> neighbours;
    std::vector<float> distances;
    for (int i : *sor.getRemovedIndices()) {
        const auto& p = (*ribs)[i];
        if (tree.radiusSearch(p, cfg.localRadius, neighbours, distances) <= cfg.minNeighbours)
            continue;
        Eigen::Vector2f direction = Eigen::Vector2f::Zero();
        float farthest = 0;
        for (int j : neighbours) {
            const Eigen::Vector2f delta = (*ribs)[j].getVector3fMap().head<2>() -
                                          p.getVector3fMap().head<2>();
            if (delta.squaredNorm() > farthest) {
                direction = delta;
                farthest = delta.squaredNorm();
            }
        }
        if (farthest < 1e-6f) continue;
        direction.normalize();
        for (int j : neighbours) {
            const Eigen::Vector2f delta = (*ribs)[j].getVector3fMap().head<2>() -
                                          p.getVector3fMap().head<2>();
            if (direction.dot(delta) < -0.5 * delta.norm()) {
                result.push_back(p);
                break;
            }
        }
    }
    return result;
}
}

// 现有机器人程序要求 path 为唯一顶层字段。将本次路径摘要放在选择文件里，
// 防止只选圆弧、缺测或标定失败后仍加载上一次生成的直线任务。
static std::string pathDigest(const Json& execution)
{
    return QCryptographicHash::hash(QByteArray::fromStdString(execution.dump()),
                                    QCryptographicHash::Sha256).toHex().toStdString();
}

bool matchesSelection(const Json& execution,const Json& selection)
{
    if (!selection.is_object()) return false;
    if (selection.contains("robot_path_sha256"))
        return selection.at("robot_path_sha256")==pathDigest(execution);
    return selection.contains("selection_id") && selection.at("selection_id").is_string() &&
        !selection.at("selection_id").get<std::string>().empty() && execution.contains("selection_id") &&
        selection.at("selection_id")==execution.at("selection_id");
}

bool formatRobotPath(Json& execution,Json& selection,const std::vector<int>& seamIds)
{
    if (!execution.contains("path") || !execution.at("path").is_array() || seamIds.empty() ||
        execution.at("path").size()!=seamIds.size()) return false;
    Json path=Json::array(),mapping=Json::array();
    std::set<int> remaining(seamIds.begin(),seamIds.end());
    for (const auto& step:execution.at("path")) {
        if (!step.contains("seam_id") || !step.at("seam_id").is_number_integer()) return false;
        const int id=step.at("seam_id");
        if (id<1 || !remaining.erase(id)) return false;
        Json data={{"seam_id",id}};
        for (const char* key:{"start_point","end_point","direction","weld_position","angle_deg","start_angle","end_angle"}) {
            if (!step.contains(key)) return false;
            const auto& values=step.at(key);
            const std::string field=key;
            const bool vector=field=="start_point" || field=="end_point" || field=="direction";
            if (!values.is_array() || values.size()!=(vector?3:1)) return false;
            for (const auto& v:values) if (!v.is_number() || !std::isfinite(v.get<double>())) return false;
            data[key]=values;
        }
        if (data["weld_position"][0]!=0 && data["weld_position"][0]!=1 && data["weld_position"][0]!=2) return false;
        for (const char* key:{"start_angle","end_angle"})
            if (data[key][0]!=0 && data[key][0]!=1) return false;
        path.push_back(std::move(data));
        mapping.push_back({{"seam_id",id},{"display_id",id}});
    }
    execution={{"path",std::move(path)}};
    selection["robot_seams"]=std::move(mapping);
    selection["robot_path_sha256"]=pathDigest(execution);
    return true;
}

bool savePlan(const QString& path,const Json& plan)
{
    return saveJson(path,plan,true);
}

bool saveGraph(const QString& path, const Result& result)
{
    return saveJson(path, result.graph);
}

bool prepare(const std::string& input, const std::string& output, Scene& scene,
             QString& error, const QString& stageDir, const Policy& cfg)
try {
    Scene next;
    auto& cloud = next.aligned;
    const QDir dir(stageDir);
    auto stage = [&](const QString& name, const Cloud& data) {
        if (!stageDir.isEmpty() &&
            pcl::io::savePCDFileBinary(dir.filePath(name).toLocal8Bit().toStdString(), data) < 0)
            throw std::runtime_error("中间点云保存失败");
    };
    if (pcl::io::loadPCDFile(input, cloud) < 0 || cloud.size() < 3)
        throw std::runtime_error("无法加载平台过滤点云");
    pcl::SACSegmentation<pcl::PointXYZ> seg;
    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_PLANE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setDistanceThreshold(cfg.planeTolerance);
    seg.setMaxIterations(1000);
    seg.setInputCloud(cloud.makeShared());
    pcl::ModelCoefficients plane;
    pcl::PointIndices inliers;
    seg.segment(inliers, plane);
    if (inliers.indices.empty() || plane.values.size() < 4)
        throw std::runtime_error("底板拟合失败");
    Eigen::Vector3f normal(plane.values[0], plane.values[1], plane.values[2]);
    if (!normal.allFinite() || normal.norm() < 1e-6f)
        throw std::runtime_error("底板法向量无效");
    normal.normalize();
    // 同一平面法向量有两个符号。保持原相机深度方向，避免翻转 180 度。
    if (normal.z() < 0) normal = -normal;
    const Eigen::Vector3f axis = normal.cross(Eigen::Vector3f::UnitZ());
    if (axis.norm() > 1e-6f) {
        next.axis = axis.normalized();
        next.angle = std::atan2(axis.norm(), normal.z());
        Eigen::Matrix4f rotation = Eigen::Matrix4f::Identity();
        rotation.block<3,3>(0,0) = Eigen::AngleAxisf(next.angle, next.axis).matrix();
        pcl::transformPointCloud(cloud, cloud, rotation);
    }

    // 使用同一平面内点旋转后的中位数，避免首个内点的高度噪声影响整件。
    std::vector<float> heights;
    for (int i : inliers.indices) heights.push_back(cloud[i].z);
    auto mid = heights.begin() + heights.size()/2;
    std::nth_element(heights.begin(), mid, heights.end());
    next.z0 = *mid;
    if (!std::isfinite(next.z0)) throw std::runtime_error("底板高度无效");
    stage("cloud_aligned.pcd", cloud);

    Cloud::Ptr ribs(new Cloud);
    for (const auto& p : cloud)
        if (p.getVector3fMap().allFinite() && p.z >= 0 && next.z0 - p.z >= cfg.projectionClearance)
            ribs->push_back(p);
    if (ribs->size() < 30) throw std::runtime_error("底板上方有效点不足");
    stage("cloud_ribs_3d.pcd", *ribs);
    auto projected = denoise(ribs, cfg).makeShared();
    if (projected->size() < 30) throw std::runtime_error("去噪后有效点不足");
    stage("cloud_denoised.pcd", *projected);
    for (auto& p : *projected) p.z = next.z0;
    stage("cloud_projected.pcd", *projected);

    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
    pcl::NormalEstimation<pcl::PointXYZ,pcl::Normal> normals;
    normals.setInputCloud(projected);
    normals.setSearchMethod(tree);
    normals.setKSearch(20);
    pcl::PointCloud<pcl::Normal>::Ptr n(new pcl::PointCloud<pcl::Normal>);
    normals.compute(*n);
    pcl::BoundaryEstimation<pcl::PointXYZ,pcl::Normal,pcl::Boundary> edges;
    edges.setInputCloud(projected);
    edges.setInputNormals(n);
    edges.setSearchMethod(tree);
    edges.setKSearch(30);
    edges.setAngleThreshold(M_PI / 2.0);
    pcl::PointCloud<pcl::Boundary> flags;
    edges.compute(flags);
    for (size_t i = 0; i < flags.size(); ++i)
        if (flags[i].boundary_point) next.boundary.push_back((*projected)[i]);
    if (next.boundary.empty()) throw std::runtime_error("未检测到有效边界");
    stage("cloud_boundary.pcd", next.boundary);
    if (pcl::io::savePCDFileBinary(output, next.boundary) < 0)
        throw std::runtime_error("边界点云保存失败");

    // 清单最后发布。重启后校验输入、三维高度和边界属于同一次处理。
    if (!stageDir.isEmpty()) {
        Json manifest = {{"axis", {next.axis.x(), next.axis.y(), next.axis.z()}},
                         {"angle", next.angle}, {"z0", next.z0},
                         {"platform", digest(QString::fromLocal8Bit(input.c_str()))},
                         {"aligned", digest(dir.filePath("cloud_aligned.pcd"))},
                         {"boundary", digest(QString::fromLocal8Bit(output.c_str()))}};
        if (!saveJson(dir.filePath("cloud_scene.json"), manifest))
            throw std::runtime_error("底板姿态保存失败");
    }
    scene = std::move(next);
    return true;
} catch (const std::exception& e) {
    error = QString::fromUtf8(e.what());
    return false;
}

bool load(const QString& path, Scene& scene, QString& error)
try {
    QDir dir(path);
    QFile file(dir.filePath("cloud_scene.json"));
    if (!file.open(QIODevice::ReadOnly)) throw std::runtime_error("请先执行底板过滤");
    const auto data = Json::parse(file.readAll().toStdString());
    Scene next;
    auto read = [&](const QString& name, const char* key, Cloud* cloud) {
        const auto source = dir.filePath(name);
        if (digest(source) != data.at(key).get<std::string>())
            throw std::runtime_error("点云已经变化，请重新执行底板过滤");
        if (cloud && (pcl::io::loadPCDFile(source.toLocal8Bit().toStdString(), *cloud) < 0 ||
                      cloud->empty())) throw std::runtime_error("中间点云加载失败");
    };
    read("cloud_platform.pcd", "platform", nullptr);
    read("cloud_aligned.pcd", "aligned", &next.aligned);
    read("cloud_fitle.pcd", "boundary", &next.boundary);
    for (int i = 0; i < 3; ++i) next.axis[i] = data.at("axis").at(i).get<float>();
    next.angle = data.at("angle").get<float>();
    next.z0 = data.at("z0").get<float>();
    if (!next.axis.allFinite() || std::abs(next.axis.norm()-1) > 1e-4 ||
        !std::isfinite(next.angle) || !std::isfinite(next.z0) ||
        std::abs(next.boundary[0].z - next.z0) > 1e-3)
        throw std::runtime_error("底板姿态与边界不匹配");
    scene = std::move(next);
    return true;
} catch (const std::exception& e) {
    error = QString::fromUtf8(e.what());
    return false;
}
}
