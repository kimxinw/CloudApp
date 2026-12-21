// 离线验证入口。不启动界面，不连接相机或机器人。
#include "rib_topology.h"
#include <QDir>
#include <QTemporaryDir>
#include <map>
#include <iomanip>
#include <iostream>
#include <stdexcept>

using Cloud = pcl::PointCloud<pcl::PointXYZ>;

static auto extract(const Cloud& cloud)
{
    // 与直线提取按钮使用同一套参数。
    return WeldSeamExtractor::extractSeamsAndArcs(
        cloud, 2, 150, 600, 50, 5, 1, 150, 100, 200, 0.35, 0.01, 2);
}

static void require(bool ok, const char* message)
{
    if (!ok) throw std::runtime_error(message);
    std::cout << "PASS " << message << '\n';
}

static void regression()
{
    Cloud cloud;
    auto row = [&](float x, float y, float dx, float dy, int count) {
        for (int i = 0; i < count; ++i) cloud.emplace_back(x + i*dx, y + i*dy, 0.f);
    };
    auto lines = [&]() { return std::get<0>(extract(cloud)); };
    row(0, 0, 0, 2, 100);
    row(0, 205, 0, 2, 100);
    auto s = lines();
    require(s.size() == 1 && std::abs(s[0].length - 403) < 0.01, "sparse vertical, 7 mm gap");

    cloud.clear();
    row(0, 0, 0.5f, 0, 200);
    row(106.5f, 0, 0.5f, 0, 200);
    require(lines().size() == 2, "dense edge, 7 mm opening");

    cloud.clear();
    row(0, 0, 2, 0, 100);
    row(223, 0, 2, 0, 100);
    require(lines().size() == 2, "sparse edge, 25 mm opening");

    cloud.clear();
    row(0, 0, 1, 0, 180);
    row(188, 0, 1, 0, 180);
    cloud.emplace_back(183.5f, 3.f, 0.f);
    require(lines().size() == 2, "off-axis outlier cannot bridge an opening");

    cloud.clear();
    row(0, 0, 1, 0, 300);
    row(0, 0, 1, 0, 300);
    require(lines().size() == 1, "repeated samples");

    for (float width : {1.5f, 3.f, 6.f}) {
        cloud.clear();
        row(0, 0, 1, 0, 240);
        row(0, width, 1, 0, 240);
        s = lines();
        require(s.size() == 2 && std::abs(std::abs(s[0].center().y - s[1].center().y)
                                          - width) < 0.01, "independent parallel edges");
    }

    cloud.clear();
    row(0, 0, 1, 0, 300);
    row(50, 9, 1, 0, 110);
    s = lines();
    require(s.size() == 2 && std::min(s[0].length, s[1].length) > 108,
            "sparse companion edge");

    cloud.clear();
    row(0, 0, 1, 0, 401);
    row(200, 1, 0, 1, 180);
    s = lines();
    int cuts = 0;
    for (const auto& seam : s)
        if (std::abs(seam.length - 200) < 0.1 &&
            std::min(seam.start.distance({200,0}), seam.end.distance({200,0})) < 0.1)
            ++cuts;
    require(s.size() == 3 && cuts == 2, "T junction");

    cloud.clear();
    row(0, 0, 15, 0, 250);
    require(lines().empty(), "disconnected collinear points terminate");

    cloud.clear();
    row(0, 0, 0.1f, 0, 200);
    s = lines();
    require(s.size() == 1 && s[0].length < 20, "short supported seam");

    cloud.clear();
    for (int i = 0; i < 300; ++i) {
        const double angle = i * 0.01;
        cloud.emplace_back(float(150 * std::cos(angle)), float(150 * std::sin(angle)), 0.f);
    }
    auto [straight, arcs] = extract(cloud);
    require(straight.empty() && arcs.size() == 1, "arc preserved");
}

// 合成数据在模型层指定结构边，隔离随机采样，单独验证分层、拓扑和规划。
struct Fixture {
    rib::Scene scene;
    std::vector<WeldSeam2D> edges;
    Fixture() { scene.z0 = 200; }

    void edge(int x, int y, int dx, int dy, int length,
              int missingStart = -1, int missingEnd = -1)
    {
        WeldSeam2D e;
        e.start = {double(x),double(y)};
        e.end = {double(x+dx*length),double(y+dy*length)};
        e.length = length;
        e.line = Line2D(dy,-dx,dx*y-dy*x);
        e.angle = e.line.angle * 180/M_PI;
        for (int i=0; i<=length; ++i) {
            e.inlier_indices.push_back(int(scene.boundary.size()));
            float u = float(x+dx*i), v = float(y+dy*i);
            scene.boundary.emplace_back(u,v,scene.z0);
            scene.aligned.emplace_back(u,v,scene.z0-100);
            if (i<missingStart || i>=missingEnd)
                scene.aligned.emplace_back(u,v,scene.z0-12);
        }
        edges.push_back(e);
    }

    rib::Result run() { return rib::build(scene,edges); }
};

static void verifyPlan(const rib::Scene& scene, std::vector<WeldSeam2D> seams)
{
    std::vector<Point2D> points;
    for (const auto& p : scene.boundary) points.emplace_back(p.x,p.y);
    const auto result = WeldSeamExtractor::convertAndGroupTo3D(
        seams, {}, points, scene.z0,scene.axis,scene.angle,20,10,20,20,nullptr,30,true);
    std::cout << "groups=" << result.grouped_seams.size()
              << " vertical_candidates=" << result.vertical_seams.size() << '\n';
    for (const auto& group : result.grouped_seams)
        for (const auto& s : group)
            if (s.rib.id != group.front().rib.id || s.rib.side != group.front().rib.side)
                throw std::runtime_error("group crossed rib side");
    QTemporaryDir tmp;
    if (!tmp.isValid()) throw std::runtime_error("cannot create temporary directory");
    auto path = tmp.filePath("input.json").toLocal8Bit().toStdString();
    require(WeldSeamExtractor::generateJSON(result.grouped_seams, {}, {}, {},path),
            "write topology tasks");
    const auto input = nlohmann::json::parse(std::ifstream(path));
    require(input.size()==seams.size(), "all flat segments exported");
    Weld_search w;
    w.process_welding_system(path,tmp.path().toLocal8Bit().toStdString(),"",false);
    const auto plan = nlohmann::json::parse(std::ifstream(
        tmp.filePath("welding_path.json").toLocal8Bit().toStdString())).at("path");
    std::vector<bool> seen(input.size(),false);
    std::map<std::pair<int,int>,int> previous;
    for (int i=0; i<int(plan.size()); ++i) {
        const auto& item = plan.at(i);
        int index = item.at("seam_id").get<int>()-1;
        const auto& task = input.at(index);
        if (seen.at(index) || task.at("rib_id")!=item.at("rib_id") ||
            task.at("rib_side")!=item.at("rib_side") ||
            task.at("start_point")!=item.at("start_point") ||
            task.at("end_point")!=item.at("end_point"))
            throw std::runtime_error("path altered a task");
        seen[index] = true;
        auto key = std::make_pair(item.at("rib_id").get<int>(),item.at("rib_side").get<int>());
        if (previous.count(key) && previous[key] != i-1)
            throw std::runtime_error("interleaved rib side");
        previous[key] = i;
    }
    require(plan.size()==input.size(),"path keeps each task once, same-side intervals together");
}

static void topologyRegression()
{
    Fixture joint;
    joint.edge(0,0,1,0,400);
    joint.edge(400,-6,-1,0,400);
    joint.edge(195,0,0,1,180);
    joint.edge(205,180,0,-1,180);
    auto t = joint.run();
    require(t.graph["pairs"].size()==2 && t.graph["contacts"].size()==1 &&
            t.seams.size()==5 && t.seams[0].end.x==195 && t.seams[1].start.x==205 &&
            t.seams[2].length==400 && t.seams[0].rib.id==t.seams[2].rib.id &&
            t.seams[0].rib.side != t.seams[2].rib.side, "T excludes plate width on the near side only");
    require(t.graph["edges"][0]["face"]["supported"].get<bool>() &&
            !t.seams[0].rib.review, "vertical plate from multilayer support");
    verifyPlan(joint.scene,t.seams);

    Fixture hole;
    hole.edge(0,0,1,0,400,150,200);
    auto h = hole.run();
    require(h.seams.size()==2 && h.seams[0].end.x==150 && h.seams[1].start.x==200 &&
            h.graph["gaps"][0]["kind"]=="root_opening_candidate", "upper edge cannot bridge root opening");
    verifyPlan(hole.scene,h.seams);

    Fixture unseen;
    unseen.edge(0,0,0,1,300,0,301);
    auto u = unseen.run();
    require(u.seams.size()==1 && u.seams[0].rib.review && u.seams[0].rib.rootCoverage==0,
            "missing root requires review");

    Fixture cross;
    cross.edge(-100,0,1,0,200);
    cross.edge(0,-100,0,1,200);
    auto c = cross.run();
    require(c.seams.size()==2 && c.graph["nodes"][0]["kind"]=="X_candidate" &&
            c.seams[0].rib.review && c.seams[1].rib.review, "XY crossing stays unconfirmed");

    Fixture corner;
    corner.edge(0,0,1,0,100);
    corner.edge(100,0,0,1,100);
    auto l = corner.run();
    require(l.seams.size()==2 && l.graph["nodes"][0]["kind"]=="L", "L contact");

    Fixture gap;
    gap.edge(0,0,1,0,100);
    gap.edge(109,0,1,0,100);
    require(gap.run().seams.size()==2,"no evidence across gap");
    for (int x=101; x<109; ++x) gap.scene.aligned.emplace_back(float(x),0.f,100.f);
    require(gap.run().seams.size()==2,"visible flanks demand root evidence");
    for (int x=101; x<109; ++x) gap.scene.aligned.emplace_back(float(x),0.f,188.f);
    require(gap.run().seams.size()==1,"recover missing contour from 3D support");
}


int main(int argc, char** argv)
try {
    if (argc == 1) {
        regression();
        topologyRegression();
        return 0;
    }
    if (argc == 6 && std::string(argv[1]) == "--prepare") {
        QDir dir(QString::fromLocal8Bit(argv[3]));
        if (!dir.mkpath(".")) return 2;
        Weld_search w;
        QString error;
        rib::Scene scene;
        auto platform = dir.filePath("cloud_platform.pcd").toLocal8Bit().toStdString();
        auto boundary = dir.filePath("cloud_fitle.pcd").toLocal8Bit().toStdString();
        if (!w.filterPointCloud(argv[2], platform, "z", std::stod(argv[4]), std::stod(argv[5]),
                                false, error) ||
            !rib::prepare(platform, boundary, scene, error, dir.absolutePath())) {
            std::cerr << error.toStdString() << '\n';
            return 3;
        }
        std::cout << "aligned=" << scene.aligned.size() << " boundary=" << scene.boundary.size()
                  << " z0=" << scene.z0 << '\n';
        return 0;
    }
    if (argc != 3) {
        std::cerr << "Usage: SeamCheck [boundary.pcd output.txt | --prepare raw.pcd dir minZ maxZ | --scene dir]\n";
        return 2;
    }
    Cloud cloud;
    std::vector<WeldSeam2D> seams;
    std::vector<WeldArc2D> arcs;
    std::string output(argv[2]);
    if (std::string(argv[1]) == "--scene") {
        rib::Scene scene;
        QString error;
        QDir dir(QString::fromLocal8Bit(argv[2]));
        if (!rib::load(dir.absolutePath(), scene, error)) {
            std::cerr << error.toStdString() << '\n';
            return 3;
        }
        auto result = rib::extract(scene);
        if (!rib::saveGraph(dir.filePath("topology.json"), result)) return 4;
        verifyPlan(scene,result.seams);
        seams = std::move(result.seams);
        cloud = std::move(scene.boundary);
        output = dir.filePath("seams.txt").toLocal8Bit().toStdString();
    } else {
        if (pcl::io::loadPCDFile(argv[1], cloud) < 0 || cloud.empty()) return 3;
        std::tie(seams, arcs) = extract(cloud);
    }
    std::ofstream out(output);
    out << std::setprecision(10);
    for (const auto& s : seams)
        out << s.start.x << ' ' << s.start.y << ' ' << s.end.x << ' ' << s.end.y
            << ' ' << s.length << ' ' << s.inlier_indices.size() << '\n';
    out.close();
    std::cout << "points=" << cloud.size() << " lines=" << seams.size()
              << " arcs=" << arcs.size() << '\n';
    return out ? 0 : 4;
} catch (const std::exception& e) {
    std::cerr << "FAIL " << e.what() << '\n';
    return 1;
}
