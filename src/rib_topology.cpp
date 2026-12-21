#include "rib_topology.h"
#include <array>

namespace rib {
namespace {
using Json = nlohmann::json;
using Edge = WeldSeam2D;
using Interval = std::pair<double, double>;
constexpr double eps = 1e-6;

double dot(Point2D a, Point2D b) { return a.x*b.x + a.y*b.y; }
double cross(Point2D a, Point2D b) { return a.x*b.y - a.y*b.x; }
Point2D diff(Point2D a, Point2D b) { return {a.x-b.x, a.y-b.y}; }
Json xy(Point2D p) { return Json::array({p.x, p.y}); }

// 每条边以起点为零，纵向坐标以 mm 计。所有切分均在原边上收集，最后一次生成区间。
struct Track {
    Edge edge;
    Point2D dir;
    int mate = -1;
    std::vector<Interval> exclusions;
    std::vector<double> cuts;
    std::vector<unsigned char> layers;
    double bin = 0;

    explicit Track(const Edge& e) : edge(e), dir(e.direction()) {
        dir.x /= e.length;
        dir.y /= e.length;
    }
    double along(Point2D p) const { return dot(diff(p, edge.start), dir); }
    double offset(Point2D p) const { return cross(dir, diff(p, edge.start)); }
    Point2D at(double t) const { return {edge.start.x+t*dir.x, edge.start.y+t*dir.y}; }
};

// 只在两段的有限端点之间回查三维证据。沿同一高度层要有连续实测点，
// 根部可见时优先检查根部，不能用上缘跨过局部根部缺口。
bool bridge(const Track& a, const Track& b, const Scene& scene, const Policy& cfg,
            Edge& combined, Json& graph)
{
    if (std::abs(dot(a.dir,b.dir)) < std::cos(cfg.parallelDegrees*M_PI/180)) return false;
    double u = a.along(b.edge.start), v = a.along(b.edge.end);
    if (u > v) std::swap(u,v);
    const bool forward = u > a.edge.length;
    const double left = forward ? a.edge.length : v, right = forward ? u : 0;
    if (right <= left || right-left > 2*cfg.gap) return false;
    const Point2D first = forward ? a.edge.start :
        (a.along(b.edge.start) < a.along(b.edge.end) ? b.edge.start : b.edge.end);
    const Point2D last = forward ?
        (a.along(b.edge.start) > a.along(b.edge.end) ? b.edge.start : b.edge.end) : a.edge.end;
    const double length = first.distance(last);
    const Point2D dir((last.x-first.x)/length, (last.y-first.y)/length);
    auto offset = [&](Point2D p){ return std::abs(cross(dir,diff(p,first))); };
    for (const auto& p : {a.edge.start,a.edge.end,b.edge.start,b.edge.end})
        if (offset(p) > cfg.lineTolerance*0.5) return false;

    std::array<std::vector<double>,3> samples;
    bool rootVisible = false;
    for (const auto& p : scene.aligned) {
        double h = scene.z0-p.z;
        if (!p.getVector3fMap().allFinite() || h <= 2*cfg.planeTolerance) continue;
        const Point2D q(p.x,p.y);
        const double t = a.along(q);
        if (t < left-cfg.gap || t > right+cfg.gap || offset(q) > cfg.lineTolerance) continue;
        const int layer = h <= cfg.rootHeight ? 0 : h <= 2*cfg.rootHeight ? 1 : 2;
        if (layer == 0) rootVisible = true;
        samples[layer].push_back(t);
    }
    for (int layer=0; layer<(rootVisible ? 1 : 3); ++layer) {
        auto& ts = samples[layer];
        if (ts.empty()) continue;
        std::sort(ts.begin(),ts.end());
        if (ts.front()>left || ts.back()<right) continue;
        double prev = ts.front();
        int support = 0;
        for (double t : ts) {
            if (t-prev > cfg.gap) { support = 0; break; }
            if (t > left && t < right && t-prev > eps) ++support;
            prev = t;
        }
        if (support < 2) continue;
        combined = a.edge;
        combined.start = first;
        combined.end = last;
        combined.length = length;
        combined.line = Line2D(dir.y,-dir.x,dir.x*first.y-dir.y*first.x);
        combined.angle = combined.line.angle*180/M_PI;
        combined.inlier_indices.insert(combined.inlier_indices.end(),
            b.edge.inlier_indices.begin(),b.edge.inlier_indices.end());
        combined.rib.review |= b.edge.rib.review || layer != 0;
        graph["bridges"].push_back({{"from",xy(a.at(left))},{"to",xy(a.at(right))},
                                    {"layer",layer},{"observations",support}});
        return true;
    }
    return false;
}


// 配对仅建立结构假设，不在未观测的一侧生成焊缝。比较公共区间两端的间距，
// 避免短边沿长边外推后产生假交点。优先选择覆盖高、宽度稳定的组合。
void pairTracks(std::vector<Track>& tracks, Json& graph, const Policy& cfg)
{
    struct Match { size_t i, j; double width, score; };
    std::vector<Match> pairs;
    for (size_t i=0; i<tracks.size(); ++i) {
        const auto& a = tracks[i];
        for (size_t j=i+1; j<tracks.size(); ++j) {
            const auto& b = tracks[j];
            if (std::abs(dot(a.dir,b.dir)) < std::cos(cfg.parallelDegrees*M_PI/180)) continue;
            double u = a.along(b.edge.start), v = a.along(b.edge.end);
            auto lo = std::max(0., std::min(u,v));
            auto hi = std::min(a.edge.length, std::max(u,v));
            double overlap = (hi-lo)/std::max(a.edge.length, b.edge.length);
            if (overlap < cfg.minOverlap) continue;
            double r = b.offset(a.at(lo)), s = b.offset(a.at(hi));
            if (r*s <= 0 || std::min(std::abs(r), std::abs(s)) < cfg.minWidth ||
                std::max(std::abs(r), std::abs(s)) > cfg.maxWidth ||
                std::abs(r-s) > 2*cfg.lineTolerance) continue;
            double width = std::abs(r+s)*0.5;
            pairs.push_back({i,j,width,overlap/(width+std::abs(r-s))});
        }
    }
    std::stable_sort(pairs.begin(), pairs.end(), [](const Match& a, const Match& b) {
        return a.score > b.score;
    });
    for (const auto& m : pairs) {
        auto& a = tracks[m.i];
        auto& b = tracks[m.j];
        if (a.mate >= 0 || b.mate >= 0) continue;
        a.mate = int(m.j);
        b.mate = int(m.i);
        b.edge.rib.id = a.edge.rib.id;
        a.edge.rib.side = a.offset(b.edge.center()) > 0 ? -1 : 1;
        b.edge.rib.side = -a.edge.rib.side;
        graph["pairs"].push_back({{"edges", {m.i,m.j}}, {"width_mm",m.width}});
    }
}

// 先在原始高度上做分层，再沿单侧边线统计覆盖。每格只投一票，避免密集的
// 上缘代替根部。双侧共有的点归最近侧，底板噪声带不计入根部。
void profile(size_t i, std::vector<Track>& tracks, const Scene& scene, Json& graph,
             const Policy& cfg)
{
    auto& a = tracks[i];
    const int n = std::max(1, int(std::ceil(a.edge.length/cfg.gap)));
    a.bin = a.edge.length/n;
    a.layers.resize(n);
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    Eigen::Matrix3d scatter = Eigen::Matrix3d::Zero();
    std::vector<double> heights;
    for (const auto& p : scene.aligned) {
        const double h = scene.z0 - p.z;
        if (!p.getVector3fMap().allFinite() || h <= 2*cfg.planeTolerance) continue;
        const Point2D q(p.x,p.y);
        const double r = std::abs(a.offset(q));
        if (r > cfg.lineTolerance) continue;
        const double t = a.along(q);
        if (t < 0 || t > a.edge.length) continue;
        if (a.mate >= 0 && std::abs(tracks[a.mate].offset(q)) < r) continue;
        // 只用当前侧走廊内的原始三维实测点拟合板面，独立于投影后的二维法线。
        heights.push_back(h);
        Eigen::Vector3d sample(p.x,p.y,p.z);
        const Eigen::Vector3d delta = sample - mean;
        mean += delta / double(heights.size());
        scatter += delta * (sample-mean).transpose();
        a.layers[std::min(n-1, int(t/a.bin))] |= h <= cfg.rootHeight ? 1 :
                                               h <= 2*cfg.rootHeight ? 2 : 4;
    }

    Json face = {{"samples",heights.size()},{"supported",false}};
    if (heights.size() >= size_t(cfg.minSamples)) {
        auto percentile = [&](size_t percent) {
            auto it = heights.begin()+(heights.size()-1)*percent/100;
            std::nth_element(heights.begin(),it,heights.end());
            return *it;
        };
        const double bottom = percentile(5), top = percentile(95);
        face["height_p05_mm"] = bottom;
        face["height_p95_mm"] = top;
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(scatter / double(heights.size()));
        if (solver.info() == Eigen::Success && solver.eigenvalues()[1] > eps) {
            Eigen::Vector3d normal = solver.eigenvectors().col(0);
            const Eigen::Vector3d reference(-a.dir.y, a.dir.x, 0.);
            if (normal.dot(reference) < 0) normal = -normal;
            face["plane"] = {normal.x(),normal.y(),normal.z(),-normal.dot(mean)};
            face["rms_mm"] = std::sqrt(std::max(0.,solver.eigenvalues()[0]));
            // 只有上缘时，高度分布可能也能拟合平面。还须检查垂向跨度和板面方向。
            face["supported"] = top-bottom >= cfg.projectionClearance &&
                normal.dot(reference) >= std::cos(cfg.parallelDegrees*M_PI/180);
        }
    }
    if (!face.at("supported").get<bool>()) a.edge.rib.review = true;
    auto root = [&](int j) { return (a.layers[j]&1) != 0; };
    // 对局部缺失要求前后都有连续根部支撑。整条根部不可见时标记待复核，
    // 不把遮挡当成实体过焊孔，也不能把上缘直接判为可执行轨迹。
    for (int j=0; j<n;) {
        if (root(j)) { ++j; continue; }
        const int start = j;
        int upper = 0;
        while (j<n && !root(j)) {
            if (a.layers[j] & 6) ++upper;
            ++j;
        }
        if (j-start < cfg.minMissingBins) continue;
        const bool anchored = start >= 2 && j+1 < n && root(start-2) && root(j+1);
        const bool covered = upper >= (j-start)*cfg.minRootCoverage;
        a.edge.rib.review = true;
        if (anchored) a.exclusions.emplace_back(start*a.bin, j*a.bin);
        graph["gaps"].push_back({{"edge",i}, {"from",xy(a.at(start*a.bin))},
            {"to",xy(a.at(j*a.bin))}, {"excluded",anchored},
            {"kind",anchored ? (covered ? "root_opening_candidate" : "missing") : "unobserved"}});
    }
    graph["edges"].push_back({{"id",i},{"face",face},{"rib",a.edge.rib.id},{"side",a.edge.rib.side},
        {"start",xy(a.edge.start)},{"end",xy(a.edge.end)},{"bin_mm",a.bin},{"layers",a.layers}});
}

bool blocked(const Track& t, double x)
{
    return std::any_of(t.exclusions.begin(),t.exclusions.end(),[&](Interval span){
        return x > span.first && x < span.second;
    });
}

void junctions(std::vector<Track>& tracks, Json& graph, const Policy& cfg)
{
    struct Contact { size_t branch; double t; };
    std::vector<std::vector<Contact>> contacts(tracks.size());
    for (size_t i=0; i<tracks.size(); ++i) {
        auto& a = tracks[i];
        for (size_t j=i+1; j<tracks.size(); ++j) {
            auto& b = tracks[j];
            const double det = cross(a.dir,b.dir);
            if (std::abs(det) < std::sin(cfg.minBranchDegrees*M_PI/180)) continue;
            const auto delta = diff(b.edge.start,a.edge.start);
            const double u = cross(delta,b.dir)/det, v = cross(delta,a.dir)/det;
            double endA = std::min(u,a.edge.length-u), endB = std::min(v,b.edge.length-v);
            if (std::min(endA,endB) < -cfg.junctionTolerance || blocked(a,u) || blocked(b,v))
                continue;
            const bool tipA = endA <= cfg.junctionTolerance, tipB = endB <= cfg.junctionTolerance;
            if (tipA != tipB) {
                const size_t main = tipA ? j : i, branch = tipA ? i : j;
                const auto& through = tracks[main];
                const double t = tipA ? v : u;
                if (std::min(t,through.edge.length-t) < cfg.junctionGuard) continue;
                // 主板有双边时，只允许支板一侧的近边被切，保护背面。
                if (through.mate >= 0 &&
                    through.offset(tracks[through.mate].edge.center()) *
                    through.offset(tracks[branch].edge.center()) > 0) continue;
                contacts[main].push_back({branch,t});
            } else if (!tipA) {
                // 仅凭 XY 交叉不能确认连接或上下层关系，留待复核。
                a.edge.rib.review = b.edge.rib.review = true;
            }
            if (tipA || tipB) {
                a.edge.joints.push_back(a.at(u));
                b.edge.joints.push_back(a.at(u));
            }
            graph["nodes"].push_back({{"kind",tipA != tipB ? "T" : tipA ? "L" : "X_candidate"},
                                      {"edges",{i,j}},{"xy",xy(a.at(u))}});
        }
    }
    for (size_t i=0; i<tracks.size(); ++i) {
        auto& t = tracks[i];
        auto& hits = contacts[i];
        for (const auto& hit : hits) {
            const int mate = tracks[hit.branch].mate;
            auto other = std::find_if(hits.begin(),hits.end(),[&](Contact c){
                return int(c.branch) == mate;
            });
            if (other == hits.end()) {
                t.cuts.push_back(hit.t);
            } else if (hit.t < other->t) {
                // 双侧同时抵达主边，扣除实际板宽投影，禁止把两处交点合成一个切点。
                t.exclusions.emplace_back(hit.t,other->t);
                graph["contacts"].push_back({{"edge",i},{"from",xy(t.at(hit.t))},
                                              {"to",xy(t.at(other->t))}});
            }
        }
    }
}

// 交点和禁焊区间均以同一原始边为基准。禁焊区间不可被最短段规则吞并。
void generate(size_t index, Track& track, const Scene& scene, Result& result, const Policy& cfg)
{
    const auto& e = track.edge;
    std::vector<double> breaks{0., e.length};
    std::sort(track.cuts.begin(),track.cuts.end());
    double last = 0;
    for (double cut : track.cuts) {
        if (cut-last < cfg.junctionGuard) continue;
        breaks.push_back(cut);
        last = cut;
    }
    for (const auto& span : track.exclusions) {
        breaks.push_back(span.first);
        breaks.push_back(span.second);
    }
    std::sort(breaks.begin(),breaks.end());
    for (size_t k=1; k<breaks.size(); ++k) {
        const double lo = breaks[k-1], hi = breaks[k];
        if (hi-lo < eps || blocked(track,(lo+hi)/2)) continue;
        Edge seam;
        seam.line = e.line;
        seam.angle = e.angle;
        seam.length = hi-lo;
        seam.start = track.at(lo);
        seam.end = track.at(hi);
        seam.rib = e.rib;
        for (const auto& point : e.joints)
            if (std::min(point.distance(seam.start),point.distance(seam.end)) <= cfg.junctionTolerance+eps)
                seam.joints.push_back(point);
        int root = 0, bins = 0;
        for (size_t j=0; j<track.layers.size(); ++j) {
            const double middle = (j+0.5)*track.bin;
            if (middle < lo || middle >= hi) continue;
            ++bins;
            if (track.layers[j]&1) ++root;
        }
        seam.rib.rootCoverage = double(root)/std::max(1,bins);
        seam.rib.review |= seam.rib.rootCoverage < cfg.minRootCoverage ||
                           (breaks.size()>2 && seam.length < cfg.junctionGuard);
        for (int id : e.inlier_indices) {
            const auto& p = scene.boundary.at(id);
            const double t = track.along({p.x,p.y});
            if (t >= lo-eps && (t < hi-eps || (hi == e.length && t <= hi+eps)))
                seam.inlier_indices.push_back(id);
        }
        if (seam.inlier_indices.empty()) continue;
        result.graph["seams"].push_back({{"id",result.seams.size()+1},{"edge",index},
            {"rib",seam.rib.id},{"side",seam.rib.side},{"start",xy(seam.start)},{"end",xy(seam.end)},
            {"root_coverage",seam.rib.rootCoverage},{"requires_review",seam.rib.review}});
        result.seams.push_back(std::move(seam));
    }
}
}

Result build(const Scene& scene, std::vector<Edge> edges, const Policy& cfg)
{
    Result result;
    auto& graph = result.graph;
    graph["z0"] = scene.z0;
    graph["axis"] = {scene.axis.x(),scene.axis.y(),scene.axis.z()};
    graph["angle_rad"] = scene.angle;
    graph["root_height_mm"] = cfg.rootHeight;
    for (const char* key : {"edges","pairs","nodes","contacts","gaps","seams","bridges"})
        graph[key] = Json::array();
    if (!(cfg.gap > 0 && cfg.rootHeight > 2*cfg.planeTolerance))
        throw std::invalid_argument("肋板分层参数无效");
    std::vector<Track> tracks;
    for (auto& edge : edges) {
        if (!(edge.length > eps)) continue;
        edge.rib.id = int(tracks.size()+1);
        tracks.emplace_back(edge);
    }
    for (size_t i=0; i<tracks.size(); ++i) {
        for (size_t j=i+1; j<tracks.size();) {
            Edge joined;
            if (bridge(tracks[i],tracks[j],scene,cfg,joined,graph)) {
                tracks[i] = Track(joined);
                tracks.erase(tracks.begin()+j);
                j = i+1;
            } else ++j;
        }
    }
    pairTracks(tracks,graph,cfg);
    for (size_t i=0; i<tracks.size(); ++i) profile(i,tracks,scene,graph,cfg);
    junctions(tracks,graph,cfg);
    for (size_t i=0; i<tracks.size(); ++i) generate(i,tracks[i],scene,result,cfg);
    return result;
}

Result extract(const Scene& scene, const Policy& cfg)
{
    std::vector<Point2D> points;
    points.reserve(scene.boundary.size());
    for (const auto& p : scene.boundary) points.emplace_back(p.x,p.y);
    IterativeRANSACLineFitting fitter;
    fitter.setDistanceThreshold(cfg.lineTolerance);
    fitter.setMinInliers(cfg.minInliers);
    fitter.setMaxIterations(cfg.iterations);
    fitter.setMinPointsToFit(cfg.minSamples);
    fitter.setMaxGapThreshold(cfg.gap);
    auto lines = fitter.extractLineCandidates(points);
    // 拟合圆弧时仍使用全部边界，直线模型仅用作相切约束，不提前扣除点。
    auto arcs = fitArcs(scene,lines,cfg);
    auto result = build(scene,std::move(lines),cfg);
    result.arcs = std::move(arcs);
    profileArcs(scene,result,cfg);
    return result;
}
}
