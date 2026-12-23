#include "rib_topology.h"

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

    explicit Track(const Edge& e) : edge(e), dir(e.direction()) {
        dir.x /= e.length;
        dir.y /= e.length;
    }
    double along(Point2D p) const { return dot(diff(p, edge.start), dir); }
    double offset(Point2D p) const { return cross(dir, diff(p, edge.start)); }
    Point2D at(double t) const { return {edge.start.x+t*dir.x, edge.start.y+t*dir.y}; }
};

// 共线碎段只有在两端之间的投影点带连续时才连接，不区分观测高度层。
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

    std::vector<double> ts;
    for (const auto& p : scene.aligned) {
        if (!p.getVector3fMap().allFinite() || scene.z0-p.z<cfg.projectionClearance) continue;
        const Point2D q(p.x,p.y);
        const double t=a.along(q);
        if (t>=left-cfg.gap && t<=right+cfg.gap && offset(q)<=cfg.lineTolerance) ts.push_back(t);
    }
    if (ts.empty()) return false;
    std::sort(ts.begin(),ts.end());
    if (ts.front()>left || ts.back()<right) return false;
    int support=0;
    double prev=ts.front();
    for (double t:ts) {
        if (t-prev>cfg.gap) return false;
        if (t>left && t<right && t-prev>eps) ++support;
        prev=t;
    }
    if (support<2) return false;
    combined = a.edge;
    combined.start = first;
    combined.end = last;
    combined.length = length;
    combined.line = Line2D(dir.y,-dir.x,dir.x*first.y-dir.y*first.x);
    combined.angle = combined.line.angle*180/M_PI;
    combined.inlier_indices.insert(combined.inlier_indices.end(),
        b.edge.inlier_indices.begin(),b.edge.inlier_indices.end());
    combined.rib.review=true;
    graph["bridges"].push_back({{"from",xy(a.at(left))},{"to",xy(a.at(right))},
                                {"observations",support},{"method","projection"}});
    return true;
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

// 三维板面仅用于确定结构和交接关系，不按高度分层切断已拟合的边界。
void profile(size_t i, std::vector<Track>& tracks, const Scene& scene, Json& graph,
             const Policy& cfg)
{
    auto& a = tracks[i];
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
    graph["edges"].push_back({{"id",i},{"face",face},{"rib",a.edge.rib.id},{"side",a.edge.rib.side},
        {"start",xy(a.edge.start)},{"end",xy(a.edge.end)}});
}

bool blocked(const Track& t, double x)
{
    return std::any_of(t.exclusions.begin(),t.exclusions.end(),[&](Interval span){
        return x > span.first && x < span.second;
    });
}

// 一条连续背边可能对应多段正面。只把同向、同侧、宽度稳定且投影互不重叠的
// 实测片段归为同一块板。这里只补拓扑关联，不跨片段补线。
void pairFragments(std::vector<Track>& tracks,Json& graph,const Policy& cfg)
{
    struct Part { int id; double lo,hi,width; };
    for (int i=0;i<int(tracks.size());++i) {
        auto& a=tracks[i];
        if (a.mate>=0) continue;
        std::vector<Part> pieces;
        for (int j=0;j<int(tracks.size());++j) {
            const auto& b=tracks[j];
            if (i==j || b.mate>=0 || b.edge.length>=a.edge.length ||
                std::abs(dot(a.dir,b.dir))<std::cos(cfg.parallelDegrees*M_PI/180)) continue;
            double u=a.along(b.edge.start),v=a.along(b.edge.end);
            if (u>v) std::swap(u,v);
            if (u < -cfg.junctionGuard || v>a.edge.length+cfg.junctionGuard) continue;
            double r=a.offset(b.edge.start),t=a.offset(b.edge.end);
            if (r*t<=0 || std::min(std::abs(r),std::abs(t))<cfg.minWidth ||
                std::max(std::abs(r),std::abs(t))>cfg.maxWidth ||
                std::abs(r-t)>2*cfg.lineTolerance) continue;
            pieces.push_back({j,std::max(0.,u),std::min(a.edge.length,v),(r+t)/2});
        }
        if (pieces.size()<2) continue;
        std::sort(pieces.begin(),pieces.end(),[](Part a,Part b){return a.lo<b.lo;});
        double end=0,length=0,width=pieces.front().width;
        bool valid=true;
        for (auto p:pieces) {
            if (p.lo<end-cfg.lineTolerance || p.hi<=p.lo ||
                std::abs(p.width-width)>2*cfg.lineTolerance) { valid=false; break; }
            length+=p.hi-std::max(end,p.lo);
            end=p.hi;
        }
        if (!valid || length<a.edge.length*cfg.minOverlap) continue;
        a.mate=pieces.front().id;
        a.edge.rib.side=width>0?-1:1;
        for (auto p:pieces) {
            auto& b=tracks[p.id];
            b.mate=i;
            b.edge.rib.id=a.edge.rib.id;
            b.edge.rib.side=-a.edge.rib.side;
            graph["pairs"].push_back({{"edges",{i,p.id}},{"width_mm",std::abs(p.width)},{"fragment",true}});
        }
    }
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
        // 一侧交点已测得，另一条配对支边因遮挡稍短时，只在主边扣除板厚。
        // 不延伸短边，也不凭这个交点新增立焊。原始孔洞具有更高优先级。
        if (cfg.doubleSide) {
            const size_t observed=hits.size();
            for (size_t j=0;j<observed;++j) {
                const int mate=tracks[hits[j].branch].mate;
                if (mate<0 || std::any_of(hits.begin(),hits.end(),[&](Contact c){return int(c.branch)==mate;}))
                    continue;
                const auto& b=tracks[mate];
                const double det=cross(t.dir,b.dir);
                if (std::abs(det)<std::sin(cfg.minBranchDegrees*M_PI/180)) continue;
                const auto delta=diff(b.edge.start,t.edge.start);
                const double u=cross(delta,b.dir)/det,v=cross(delta,t.dir)/det;
                const double missing=std::max(-v,v-b.edge.length);
                if (missing<=0 || missing>cfg.maxWidth || std::abs(u-hits[j].t)>cfg.maxWidth/std::abs(det) ||
                    u<cfg.junctionGuard || u>t.edge.length-cfg.junctionGuard || blocked(t,u)) continue;
                hits.push_back({size_t(mate),u});
                t.edge.rib.review=true;
            }
        }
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

// 沿支板延伸方向查原始三维点。跳过主板自身的点带，防止把主板的上缘
// 当成支板抵达交点的依据。只有分格连续、且有高度跨度才允许参与实焊规划。
struct Trace {
    int cells=0,seen=0,faces=0;
    bool reaches=false;
    bool solid() const { return cells>0 && faces==cells && reaches; }
};
Trace traceTip(const Scene& scene,const Track& b,const Track& mate,double t,double gap,const Policy& cfg)
{
    Trace r;
    const double skip=cfg.junctionTolerance;
    // 只统计拟合端点之前的缺口，不能让自由端自身给延伸段投票。
    const double span=gap-skip;
    r.cells=std::max(1,int(std::ceil(span/cfg.sidePitch)));
    struct Cell { bool seen=false; int n=0; double low=1e9,high=0; };
    std::vector<Cell> cells(r.cells);
    for (const auto& p:scene.aligned) {
        const double h=scene.z0-p.z;
        if (!p.getVector3fMap().allFinite() || h<=2*cfg.planeTolerance) continue;
        const Point2D q(p.x,p.y);
        const double u=(b.along(q)-t)*(t<0?1:-1)-skip;
        if (u<0 || u>=span || std::abs(b.offset(q))>2*cfg.lineTolerance) continue;
        auto& cell=cells[std::min(r.cells-1,int(u*r.cells/span))];
        // 宽走廊可用于寻找弱线索，实焊候选必须分别得到各自近侧的点。
        if (u<=cfg.sidePitch) r.reaches=true;
        cell.seen=true;
        if (std::abs(b.offset(q))>cfg.lineTolerance ||
            std::abs(mate.offset(q))<=std::abs(b.offset(q))) continue;
        ++cell.n;
        cell.low=std::min(cell.low,h);
        cell.high=std::max(cell.high,h);
    }
    for (const auto& c:cells) {
        r.seen+=c.seen;
        r.faces+=c.n>=cfg.minNeighbours && c.high-c.low>=cfg.faceMinHeight;
    }
    return r;
}

// 只有推算时才使用较大的搜索半径。两侧必须各自有拟合边，不用板厚偏移造点。
void recoverJunctions(std::vector<Track>& tracks,Json& graph,const Scene& scene,const Policy& cfg)
{
    auto& obs=graph.at("observations");
    auto& plans=graph["proposed_contacts"]=Json::array();
    const int count=int(tracks.size());
    auto supported=[&](int i){return graph.at("edges")[i].at("face").at("supported").get<bool>();};
    auto existing=[&](int main,int branch,Point2D p) {
        for (const auto& o:obs) {
            const auto& ids=o.at("edges");
            const auto& q=o.at("xy");
            if (p.distance({q[0].get<double>(),q[1].get<double>()})>2*cfg.maxWidth) continue;
            for (int k:{0,1}) if (tracks[ids[k].get<int>()].edge.rib.id==tracks[main].edge.rib.id &&
                tracks[ids[1-k].get<int>()].edge.rib.id==tracks[branch].edge.rib.id) return true;
        }
        return false;
    };
    const double sine=std::sin(cfg.minBranchDegrees*M_PI/180);
    struct Tip { int edge; double u,t,gap; Trace trace; };
    struct Pair { int main; Tip a,b; bool strong; };
    std::vector<Pair> pairs;
    for (int i=0;i<count;++i) {
        auto& a=tracks[i];
        auto intersect=[&](int j,Tip& hit) {
            const auto& b=tracks[j];
            double det=cross(a.dir,b.dir);
            if (a.edge.rib.id==b.edge.rib.id || std::abs(det)<sine) return false;
            if (a.mate>=0 && a.offset(tracks[a.mate].edge.center())*a.offset(b.edge.center())>0) return false;
            const auto delta=diff(b.edge.start,a.edge.start);
            double u=cross(delta,b.dir)/det,t=cross(delta,a.dir)/det;
            hit={j,u,t,std::max(-t,t-b.edge.length),{}};
            return !blocked(a,u) && !blocked(b,t);
        };
        for (int j=0;j<count;++j) {
            auto& b=tracks[j];
            Tip x{},y{};
            if (!intersect(j,x)) continue;
            const double margin=std::min(x.u,a.edge.length-x.u);
            const auto p=a.at(x.u);
            if (margin< -cfg.junctionTolerance || existing(i,j,p)) continue;
            // 主面在端部附近终止，横筋末端落在其背面。端部保护只约束平焊切分，
            // 不应删除有两面支撑的角点。只裁掉超出近面的部分，不向空白延伸。
            if (margin<=cfg.junctionTolerance && a.mate>=0 && supported(i) && supported(j) &&
                x.gap< -cfg.junctionTolerance && x.gap>=-cfg.junctionGuard) {
                const auto& back=tracks[a.mate];
                const auto tip=x.t<b.edge.length/2?b.edge.start:b.edge.end;
                const double s=back.along(tip);
                if (s<0 || s>back.edge.length || std::abs(back.offset(tip))>cfg.junctionTolerance ||
                    blocked(back,s) || !b.exclusions.empty()) continue;
                obs.push_back({{"kind","end_contact"},{"edges",{i,j}},{"xy",xy(p)},{"branch",j}});
                b.exclusions.emplace_back(x.t<b.edge.length/2?0:x.t,x.t<b.edge.length/2?x.t:b.edge.length);
                b.edge.joints.push_back(p);
                a.edge.joints.push_back(p);
                b.edge.rib.review=true;
                continue;
            }
            if (margin<cfg.junctionGuard || b.mate<=j || !intersect(b.mate,y) ||
                tracks[b.mate].mate!=j || y.u<cfg.junctionGuard || y.u>a.edge.length-cfg.junctionGuard) continue;
            const double width=std::abs(x.u-y.u)*std::abs(cross(a.dir,b.dir));
            if (width<cfg.minWidth || width>cfg.maxWidth ||
                a.offset(b.edge.center())*a.offset(tracks[b.mate].edge.center())<=0) continue;
            auto allowed=[&](const Tip& h) {
                return h.gap>cfg.junctionTolerance && h.gap<=std::min(cfg.jointSearch,
                    tracks[h.edge].edge.length*cfg.jointSearchFraction);
            };
            if (!allowed(x) || !allowed(y)) continue;
            bool obstructed=false;
            for (auto span:a.exclusions)
                if (std::max(std::min(x.u,y.u),span.first)<std::min(std::max(x.u,y.u),span.second))
                    obstructed=true;
            // 支板与目标之间若已穿过其他实体边，不能跳过近边去连远处平行板。
            for (const auto& h:{x,y}) {
                const auto& edge=tracks[h.edge];
                for (const auto& other:tracks) {
                    double det=cross(edge.dir,other.dir);
                    if (other.edge.rib.id==a.edge.rib.id || std::abs(det)<sine) continue;
                    const auto delta=diff(other.edge.start,edge.edge.start);
                    double u=cross(delta,other.dir)/det,v=cross(delta,edge.dir)/det;
                    const double gap=std::max(-u,u-edge.edge.length);
                    if (gap>=0 && gap<h.gap-cfg.junctionTolerance && (u<0)==(h.t<0) &&
                        v>=0 && v<=other.edge.length && !blocked(other,v)) obstructed=true;
                }
            }
            if (obstructed) continue;
            x.trace=traceTip(scene,b,tracks[y.edge],x.t,x.gap,cfg);
            y.trace=traceTip(scene,tracks[y.edge],b,y.t,y.gap,cfg);
            if (std::max(double(x.trace.seen)/x.trace.cells,double(y.trace.seen)/y.trace.cells)<cfg.minOverlap)
                continue;
            // 支板自身会给主面交点所在格投票，可能掩盖缺口。分别在接触区外
            // 双侧主板与两条支板边均有板面依据时，直接按接触范围切分。
            const bool strong=a.mate>=0 && supported(i) && x.trace.solid() && y.trace.solid();
            pairs.push_back({i,x,y,strong});
        }
    }
    // 弱证据只在同一主面有多根同向、不同位置的横筋反复出现时保留为待补测。
    std::stable_sort(pairs.begin(),pairs.end(),[](const Pair& x,const Pair& y){
        return x.main==y.main?x.a.u<y.a.u:x.main<y.main;
    });
    for (const auto& pair:pairs) {
        auto& a=tracks[pair.main];
        const auto& b=tracks[pair.a.edge];
        int repeats=0;
        for (const auto& other:pairs) {
            const auto& t=tracks[other.a.edge];
            if (other.main!=pair.main || b.edge.rib.id==t.edge.rib.id ||
                std::abs(pair.a.u-other.a.u)<cfg.maxWidth ||
                a.offset(b.edge.center())*a.offset(t.edge.center())<=0 ||
                std::abs(dot(b.dir,t.dir))<std::cos(cfg.parallelDegrees*M_PI/180)) continue;
            if (other.a.trace.reaches || other.b.trace.reaches) ++repeats;
        }
        if (!pair.strong && repeats<cfg.minParallelPeers) continue;
        if (existing(pair.main,pair.a.edge,a.at(pair.a.u))) continue;
        const double lo=std::min(pair.a.u,pair.b.u),hi=std::max(pair.a.u,pair.b.u);
        Json contact={{"edge",pair.main},{"from",xy(a.at(lo))},{"to",xy(a.at(hi))},
            {"inferred",true},{"branch_rib",b.edge.rib.id},{"parallel_peers",repeats}};
        a.edge.rib.review=true;
        if (pair.strong) {
            a.exclusions.emplace_back(lo,hi);
            graph["contacts"].push_back(contact);
        } else plans.push_back(contact);
        for (const auto& h:{pair.a,pair.b}) {
            obs.push_back({{"kind","extended_T"},{"edges",{pair.main,h.edge}},{"branch",h.edge},
                {"xy",xy(a.at(h.u))},{"gap_mm",h.gap},{"supported_bins",h.trace.seen},
                {"bins",h.trace.cells},{"pending_contact",!pair.strong}});
            a.edge.joints.push_back(a.at(h.u));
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
        seam.rib.review |= breaks.size()>2 && seam.length<cfg.junctionGuard;
        for (int id : e.inlier_indices) {
            const auto& p = scene.boundary.at(id);
            const double t = track.along({p.x,p.y});
            if (t >= lo-eps && (t < hi-eps || (hi == e.length && t <= hi+eps)))
                seam.inlier_indices.push_back(id);
        }
        if (seam.inlier_indices.empty()) continue;
        result.graph["seams"].push_back({{"id",result.seams.size()+1},{"edge",index},
            {"rib",seam.rib.id},{"side",seam.rib.side},{"start",xy(seam.start)},{"end",xy(seam.end)},
            {"requires_review",seam.rib.review}});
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
    graph["geometry_basis"]="projected_contour";
    for (const char* key : {"edges","pairs","nodes","contacts","seams","bridges"})
        graph[key] = Json::array();
    if (!(cfg.gap > 0 && cfg.projectionClearance > 0))
        throw std::invalid_argument("筋板投影参数无效");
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
    if (cfg.doubleSide) {
        // 在重新归并正背面前保留原始交点，V 编号可回查。后续取消背面切点时
        // 不丢弃该处观测，立焊必须同时得到相交两条边的端点支持。
        auto raw=tracks;
        Result original;
        Policy observed=cfg;
        observed.doubleSide=false;
        junctions(raw,original.graph,observed);
        for (size_t i=0;i<raw.size();++i) generate(i,raw[i],scene,original,cfg);
        auto& observations=graph["observations"]=Json::array();
        for (const auto& node:original.graph["nodes"]) {
            if (node.at("kind")=="X_candidate") continue;
            const auto& p=node.at("xy");
            Point2D q(p[0].get<double>(),p[1].get<double>());
            bool attached=true;
            for (const auto& id:node.at("edges")) {
                bool found=false;
                for (size_t k=0;k<original.seams.size();++k) {
                    if (original.graph["seams"][k]["edge"]!=id) continue;
                    const auto& e=original.seams[k];
                    if (std::min(e.start.distance(q),e.end.distance(q))<=cfg.junctionTolerance+eps)
                        found=true;
                }
                attached&=found;
            }
            if (attached) observations.push_back(node);
        }
        pairFragments(tracks,graph,cfg);
        for (size_t i=0;i<tracks.size();++i) {
            graph["edges"][i]["rib"]=tracks[i].edge.rib.id;
            graph["edges"][i]["side"]=tracks[i].edge.rib.side;
        }
    }
    junctions(tracks,graph,cfg);
    if (cfg.doubleSide) {
        if (!(cfg.sidePitch>0 && cfg.jointSearch>0 && cfg.jointSearchFraction>0 && cfg.minParallelPeers>0))
            throw std::invalid_argument("交接搜索参数无效");
        recoverJunctions(tracks,graph,scene,cfg);
    }
    for (size_t i=0; i<tracks.size(); ++i) generate(i,tracks[i],scene,result,cfg);
    if (cfg.doubleSide) planJoints(scene,result,cfg);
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
