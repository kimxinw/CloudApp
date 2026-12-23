#include "rib_topology.h"
#include <map>
#include <set>

namespace rib {
namespace {
using J=nlohmann::json;
using V=Eigen::Vector2d;
using Line=WeldSeam2D;
V vec(Point2D p) { return {p.x,p.y}; }
V vec(const J& p) { return {p[0].get<double>(),p[1].get<double>()}; }
Point2D point(V p) { return {p.x(),p.y()}; }
J xy(Point2D p) { return {p.x,p.y}; }
V right(V d) { return {d.y(),-d.x()}; }

struct Piece {
    Line line;
    std::vector<int> sources;
    int from=0,to=0,chord=0;
    V flank=V::Zero();
    bool hidden=false,merged=false;
    double missing=0;
    J checks=J::array();
};

void setEnds(Line& e,V a,V b)
{
    V d=(b-a).normalized();
    e.start=point(a);
    e.end=point(b);
    e.length=(b-a).norm();
    e.line=Line2D(d.y(),-d.x(),d.x()*a.y()-d.y()*a.x());
    e.angle=e.line.angle*180/M_PI;
}

// 只处理拓扑已证实的两圆角之间的直边。A/B 编号与圆弧内外侧无固定对应，
// 使用有向切线的右法向和链的选侧，逐段比较公共投影处的实际横向位置。
void chooseTangents(const Scene& scene,const Result& result,std::vector<Piece>& pieces,const Policy& cfg)
{
    const auto& tasks=result.graph.at("single_side").at("arcs");
    for (const auto& task:tasks) {
        const int from=task.at("arc_id"),to=task.at("next_arc"),side=task.at("side");
        if (!to || !side || !task.at("active").get<bool>() ||
            !tasks.at(to-1).at("active").get<bool>() || tasks.at(to-1).at("side")!=side) continue;
        const auto& first=result.arcs[from-1];
        const auto& last=result.arcs[to-1];
        const V a=vec(first.end),b=vec(last.start);
        const double length=(b-a).norm();
        if (length<=cfg.gap) continue;
        const V d=(b-a)/length,n=side*right(d);
        struct Span {
            int index;
            double lo,hi,y0,y1;
            double at(double x) const { return y0+(x-lo)*(y1-y0)/(hi-lo); }
        };
        std::vector<Span> spans;
        for (int i=0;i<int(pieces.size());++i) {
            const auto& part=pieces[i];
            const auto& e=part.line;
            if (part.from || !e.joints.empty() || e.length<=0 ||
                std::abs(vec(e.direction()).dot(d))<e.length*std::cos(cfg.parallelDegrees*M_PI/180)) continue;
            V u=vec(e.start)-a,v=vec(e.end)-a;
            if (u.dot(d)>v.dot(d)) std::swap(u,v);
            Span s{i,u.dot(d),v.dot(d),u.dot(n),v.dot(n)};
            const double overlap=std::min(length,s.hi)-std::max(0.,s.lo);
            if (overlap<cfg.minOverlap*e.length || std::max(std::abs(s.y0),std::abs(s.y1))>cfg.maxWidth) continue;
            spans.push_back(s);
        }
        std::sort(spans.begin(),spans.end(),[](const Span& x,const Span& y){return x.lo<y.lo;});
        std::set<int> opposite;
        for (const auto& s:spans) for (const auto& t:spans) {
            double lo=std::max({0.,s.lo,t.lo}),hi=std::min({length,s.hi,t.hi});
            if (hi-lo<cfg.minOverlap*std::min(s.hi-s.lo,t.hi-t.lo)) continue;
            double w0=t.at(lo)-s.at(lo),w1=t.at(hi)-s.at(hi);
            if (std::min(w0,w1)>=cfg.lineTolerance && (w0+w1)/2>=cfg.minWidth-cfg.lineTolerance/2 &&
                std::max(w0,w1)<=cfg.maxWidth) opposite.insert(s.index);
        }
        double end=0,coverage=0;
        for (const auto& s:spans) if (!opposite.count(s.index)) {
            double hi=std::min(length,s.hi);
            coverage+=std::max(0.,hi-std::max(end,s.lo));
            end=std::max(end,hi);
        }
        if (coverage<length*cfg.minOverlap) continue;
        // 用所选圆弧的实际端点限制直边越界。没有实测支撑的空段不外推。
        const auto& left=task.at("segments");
        const auto& rightSpans=tasks.at(to-1).at("segments");
        const double begin=left.empty()?0:(vec(left.back().at("end"))-a).dot(d);
        const double finish=rightSpans.empty()?length:(vec(rightSpans.front().at("start"))-a).dot(d);
        for (const auto& s:spans) {
            auto& part=pieces[s.index];
            part.from=from; part.to=to; part.flank=n;
            part.hidden=opposite.count(s.index)>0;
            if (part.hidden) continue;
            auto& e=part.line;
            const double lo=std::max(s.lo,begin),hi=std::min(s.hi,finish);
            if (hi<=lo) { part.hidden=true; continue; }
            setEnds(e,a+lo*d+s.at(lo)*n,a+hi*d+s.at(hi)*n);
            auto& ids=e.inlier_indices;
            ids.erase(std::remove_if(ids.begin(),ids.end(),[&](int id){
                const auto& p=scene.boundary.at(id);
                double t=(V(p.x,p.y)-a).dot(d);
                return t<lo || t>hi;
            }),ids.end());
        }
    }
}

// 首次提取时的结构圆可能混合了两面。选侧重拟合后再检查孤立短弦，
// 只在同一有效弧段内比较，不能把跨开口的直边或有交接的筋板消掉。
void checkChords(const Scene& scene,const Result& result,std::vector<Piece>& pieces,const Policy& cfg)
{
    for (auto& part:pieces) {
        const auto& e=part.line;
        if (part.from || e.rib.side || !e.joints.empty() || e.inlier_indices.empty()) continue;
        for (const auto& task:result.graph.at("single_side").at("arcs")) {
            if (!task.at("active").get<bool>()) continue;
            for (const auto& s:task.at("segments")) {
                const double radius=s.at("radius_mm");
                if (e.length>=2*radius || radius-std::sqrt(radius*radius-e.length*e.length/4)<cfg.lineTolerance)
                    continue;
                const V c=vec(s.at("center")),start=vec(s.at("start"))-c;
                const double theta=std::atan2(start.y(),start.x()),sweep=s.at("length_mm").get<double>()/radius;
                auto onArc=[&](V q) {
                    V v=q-c;
                    double t=std::remainder(std::atan2(v.y(),v.x())-theta-sweep/2,2*M_PI);
                    return std::abs(v.norm()-radius)<=cfg.arcBand && std::abs(t)<=sweep/2;
                };
                if (!onArc(vec(e.start)) || !onArc(vec(e.center())) || !onArc(vec(e.end))) continue;
                int hits=0;
                for (int id:e.inlier_indices) {
                    const auto& p=scene.boundary.at(id);
                    if (onArc({p.x,p.y})) ++hits;
                }
                if (hits>=cfg.arcMinOccupancy*e.inlier_indices.size()) {
                    part.hidden=true;
                    part.chord=task.at("arc_id");
                    break;
                }
            }
            if (part.hidden) break;
        }
    }
}

// 不跨越结构交接，只检查断口处是否有连续投影支撑。
bool canBridge(const Scene& scene,const J& g,V p,V d,double gap,const Policy& cfg,J& evidence)
{
    if (gap<=0 || gap>cfg.maxReviewGap) return false;
    const V n=right(d);
    // 切分节点可能没有可用立焊高度。保留结构交点及接触区，即使立焊任务尚未生成。
    auto touches=[&](const J& xy) {
        V v=vec(xy)-p;
        return v.dot(d)>=-cfg.junctionTolerance && v.dot(d)<=gap+cfg.junctionTolerance &&
            std::abs(v.dot(n))<=cfg.junctionTolerance;
    };
    for (const char* key:{"observations","nodes"})
        for (const auto& node:g.at(key)) if (touches(node.at("xy"))) return false;
    for (const auto& c:g.at("contacts"))
        if (touches(c.at("from")) || touches(c.at("to"))) return false;
    for (const auto& c:g.at("proposed_contacts"))
        if (touches(c.at("from")) || touches(c.at("to"))) return false;
    const int bins=std::max(1,int(std::ceil(gap/cfg.sidePitch)));
    std::vector<bool> seen(bins);
    for (const auto& sample:scene.aligned) {
        if (!sample.getVector3fMap().allFinite() || scene.z0-sample.z<cfg.projectionClearance) continue;
        const V v=V(sample.x,sample.y)-p;
        const double t=v.dot(d);
        if (t<0 || t>=gap || std::abs(n.dot(v))>cfg.lineTolerance) continue;
        seen[std::min(bins-1,int(t*bins/gap))]=true;
    }
    if (std::find(seen.begin(),seen.end(),false)!=seen.end()) return false;
    evidence={{"gap_mm",gap},{"bins",bins},{"method","projected_contour"}};
    return true;
}

void stitch(const Scene& scene,J& graph,std::vector<Piece>& pieces,const Policy& cfg)
{
    std::map<std::pair<int,int>,std::vector<int>> groups;
    for (int i=0;i<int(pieces.size());++i) {
        const auto& x=pieces[i];
        if (x.hidden) continue;
        groups[{x.line.rib.id,x.line.rib.side}].push_back(i);
    }
    for (auto& entry:groups) {
        auto& ids=entry.second;
        if (ids.size()<2) continue;
        V d=vec(pieces[ids.front()].line.direction()).normalized();
        std::sort(ids.begin(),ids.end(),[&](int a,int b){
            return d.dot(vec(pieces[a].line.center()))<d.dot(vec(pieces[b].line.center()));
        });
        int previous=ids.front();
        for (size_t k=1;k<ids.size();++k) {
            const int keep=previous;
            auto& a=pieces[keep]; auto& b=pieces[ids[k]];
            previous=ids[k];
            if (a.from!=b.from || a.to!=b.to) continue;
            // 待确认接触面单独保留，禁止与相邻连续段合并后绕过禁用状态。
            if (!graph.at("raw_seams")[a.sources.front()-1].value("has_path",true) ||
                !graph.at("raw_seams")[b.sources.front()-1].value("has_path",true)) continue;
            auto& e=a.line;
            const auto& f=b.line;
            V u=vec(e.start),p=vec(e.end),q=vec(f.start),v=vec(f.end);
            if ((p-u).dot(d)<0) std::swap(p,u);
            if ((v-q).dot(d)<0) std::swap(q,v);
            const V direction=(p-u).normalized();
            if (direction.dot((v-q).normalized())<std::cos(cfg.parallelDegrees*M_PI/180)) continue;
            double gap=(q-p).dot(direction);
            const double missing=a.missing+std::max(0.,gap);
            if (missing>(v-u).norm()*cfg.maxMissingFraction ||
                std::abs((q-p).dot(right(direction)))>2*cfg.lineTolerance) continue;
            const V axis=(v-u).normalized();
            bool fits=true;
            for (int source:a.sources) for (const char* key:{"start","end"}) {
                const V pos=vec(graph.at("raw_seams")[source-1].at(key));
                if (std::abs((pos-u).dot(right(axis)))>2*cfg.lineTolerance) fits=false;
            }
            if (!fits || std::abs((q-u).dot(right(axis)))>2*cfg.lineTolerance) continue;
            J evidence;
            if (!canBridge(scene,graph,p,direction,gap,cfg,evidence)) continue;
            evidence["from"]={p.x(),p.y()}; evidence["to"]={q.x(),q.y()};
            a.checks.push_back(evidence);
            a.missing=missing;
            setEnds(e,u,v);
            e.rib.review=true;
            e.inlier_indices.insert(e.inlier_indices.end(),f.inlier_indices.begin(),f.inlier_indices.end());
            e.joints.insert(e.joints.end(),f.joints.begin(),f.joints.end());
            a.sources.insert(a.sources.end(),b.sources.begin(),b.sources.end());
            b.hidden=b.merged=true;
            previous=keep;
        }
    }
}
} // namespace

void refineStraightPaths(const Scene& scene,Result& result,const Policy& cfg)
{
    auto& g=result.graph;
    g["raw_seams"]=g.at("seams");
    std::vector<Piece> pieces;
    for (int i=0;i<int(result.seams.size());++i) pieces.push_back({result.seams[i],{i+1}});
    chooseTangents(scene,result,pieces,cfg);
    checkChords(scene,result,pieces,cfg);
    stitch(scene,g,pieces,cfg);
    result.seams.clear();
    auto& rows=g["seams"]=J::array();
    std::map<int,int> renumber;
    std::set<int> single;
    auto& links=g["tangent_lines"]=J::array();
    auto& suppressed=g["suppressed_lines"]=J::array();
    for (auto& p:pieces) {
        if (p.from) single.insert(p.line.rib.id);
        if (p.chord) {
            single.insert(p.line.rib.id);
            suppressed.push_back({{"source",p.sources.front()},{"reason","arc_chord"},{"arc",p.chord}});
        } else if (p.hidden && p.from && !p.merged) {
            suppressed.push_back({{"source",p.sources.front()},{"reason","opposite_arc_side"},{"arc_link",{p.from,p.to}}});
        }
        if (p.hidden) continue;
        auto& e=p.line;
        int id=int(result.seams.size())+1;
        for (int source:p.sources) renumber[source]=id;
        J row=g.at("raw_seams")[p.sources.front()-1];
        row["id"]=id; row["sources"]=p.sources;
        row["start"]=xy(e.start); row["end"]=xy(e.end);
        row["requires_review"]=e.rib.review;
        if (!p.checks.empty()) row["projection_joins"]=p.checks;
        if (p.from) {
            row["arc_link"]={p.from,p.to};
            V n=right(vec(e.direction()).normalized());
            if (n.dot(p.flank)<0) n=-n;
            row["flank_normal"]={n.x(),n.y()};
            links.push_back({{"line",id},{"from",p.from},{"to",p.to},{"sources",p.sources}});
        }
        rows.push_back(std::move(row));
        result.seams.push_back(std::move(e));
    }
    auto& pending=g["pending"];
    pending.erase(std::remove_if(pending.begin(),pending.end(),[&](const J& t){
        return t.at("type")=="flat" && single.count(t.at("rib_id").get<int>());
    }),pending.end());
    // 旧线号只保存在原始证据中，重建引用后才能重新计算线弧邻接和路径次序。
    const auto raw=g["tangencies"];
    g["tangencies"]=J::array();
    // 旧切点可能在已去掉的对面。选择相切直边后，按所选圆弧端点重建两端引用。
    // 仅记录端点距离，不跨越未观测的直弧间隙。
    for (const auto& link:links) {
        const int line=link.at("line");
        const auto& e=result.seams[line-1];
        for (bool start:{false,true}) {
            const int arc=link.at(start?"to":"from");
            const auto& spans=g.at("single_side").at("arcs")[arc-1].at("segments");
            if (spans.empty()) continue;
            const auto& q=start?spans.front().at("start"):spans.back().at("end");
            const auto p=point(vec(q));
            double distance=std::min(e.start.distance(p),e.end.distance(p));
            g["tangencies"].push_back({{"arc",arc},{"line",line},{"at_start",start},{"xy",q},
                {"endpoint_distance_mm",distance},{"connected",distance<=cfg.junctionTolerance}});
        }
    }
    for (auto t:raw) {
        const int old=t.at("line"),arc=t.at("arc");
        if (!renumber.count(old) || !g.at("single_side").at("arcs")[arc-1].at("active").get<bool>()) continue;
        if (rows[renumber.at(old)-1].contains("arc_link")) continue;
        t["line"]=renumber.at(old);
        const auto& e=result.seams[renumber.at(old)-1];
        const auto p=point(vec(t.at("xy")));
        double distance=std::min(e.start.distance(p),e.end.distance(p));
        t["endpoint_distance_mm"]=distance;
        t["connected"]=distance<=cfg.junctionTolerance;
        g["tangencies"].push_back(t);
    }
}
}

