#include "rib_topology.h"
#include <map>
#include <set>

// 直线双面任务与立焊共用同一份底板对齐拓扑。只在输出路径时反变换到相机系。
namespace rib {
namespace {
using Json=nlohmann::json;
using V=Eigen::Vector2d;
V xy(const Json& p) { return {p.at(0).get<double>(),p.at(1).get<double>()}; }
V point(Point2D p) { return {p.x,p.y}; }
V normal(const V& d) { return {-d.y(),d.x()}; }
struct Frame {
    Eigen::Matrix3d rotation;
    double z0;
    explicit Frame(const Scene& s):rotation(Eigen::AngleAxisd(-s.angle,s.axis.cast<double>().normalized()).toRotationMatrix()),z0(s.z0) {}
    Eigen::Vector3d back(const V& p,double height) const {
        return rotation*Eigen::Vector3d(p.x(),p.y(),z0-height);
    }
    pcl::PointXYZ camera(const V& p,double h) const {
        const auto q=back(p,h);
        return {float(q.x()),float(q.y()),float(q.z())};
    }
    Json coordinates(const V& p,double h) const {
        auto q=back(p,h);
        return {q.x(),q.y(),q.z()};
    }
};
struct Edge {
    V a,b,d;
    int rib,side;
    explicit Edge(const Json& e):a(xy(e.at("start"))),b(xy(e.at("end"))),
        d((b-a).normalized()),rib(e.at("rib")),side(e.at("side")) {}
    double tip(const V& p) const { return std::min((a-p).norm(),(b-p).norm()); }
};
struct Corner {
    V p;
    int a,b;
    int edge(int rib,const std::vector<Edge>& edges) const { return edges[a].rib==rib?a:b; }
};

// 两个观测可能分别落在主板正反面。沿支板来向选择近面，并在该面寻找
// 另一段实测边。只有朝向、板厚和有限端点均匹配时才允许换面。
bool resolveFace(Corner& x,Corner& y,const std::vector<Edge>& edges,const Policy& cfg)
{
    auto branchScore=[&](int a,int b) { return edges[a].tip(x.p)+edges[b].tip(y.p); };
    const double sa=branchScore(x.a,y.a),sb=branchScore(x.b,y.b);
    if (std::abs(sa-sb)<=cfg.lineTolerance) return false;
    const bool branchA=sa<sb;
    auto main=[&](Corner& c)->int& { return branchA?c.b:c.a; };
    auto branch=[&](const Corner& c)->const Edge& { return edges[branchA?c.a:c.b]; };
    const V n=normal(edges[main(x)].d);
    const double dx=n.dot((branch(x).a+branch(x).b)*.5-x.p);
    const double dy=n.dot((branch(y).a+branch(y).b)*.5-y.p);
    if (dx*dy<=0 || std::abs(n.dot(x.p-y.p))<cfg.minWidth) return false;
    const bool keepX=n.dot(x.p-y.p)*dx>0;
    Corner& keep=keepX?x:y;
    Corner& adjust=keepX?y:x;
    const Edge& face=edges[main(keep)];
    const Edge& arm=branch(adjust);
    const V toward=normal(arm.d);
    double best=1e30;
    int match=-1;
    V target=V::Zero();
    for (int k=0;k<int(edges.size());++k) {
        const auto& f=edges[k];
        if (f.rib!=face.rib || f.side!=face.side ||
            std::abs(f.d.dot(face.d))<std::cos(cfg.parallelDegrees*M_PI/180)) continue;
        const double det=f.d.dot(toward);
        if (std::abs(det)<std::sin(cfg.minBranchDegrees*M_PI/180)) continue;
        const V p=f.a+f.d*((arm.a-f.a).dot(toward)/det);
        const double u=(p-f.a).dot(f.d),length=(f.b-f.a).norm();
        const double width=std::abs(toward.dot(p-keep.p));
        if (width<cfg.minWidth || width>cfg.maxWidth || arm.tip(p)>cfg.junctionGuard ||
            (p-adjust.p).norm()>2*cfg.maxWidth || std::abs(n.dot(p-keep.p))>cfg.lineTolerance ||
            u < -cfg.junctionGuard || u>length+cfg.junctionGuard) continue;
        // 分段主面应从各自的交点朝相反方向延伸，不能用第一段跨过支板。
        if (k==main(keep) && (u<0 || u>length)) continue;
        if (k!=main(keep) && (f.a+f.b-2*p).dot(p-keep.p)<=0) continue;
        if (f.tip(p)<best) { best=f.tip(p); match=k; target=p; }
    }
    if (match<0) return false;
    main(adjust)=match;
    adjust.p=target;
    return true;
}

// 只采交点附近的有限板面，避开交点本身的混合点带。各高度格分别要求两块板
// 都有实测支撑，取最长连续共同区间，不跨越缺层，也不从底板补到上缘。
struct Band {
    double low=0,high=0;
    bool valid=false;
};
Band sharedHeight(const Scene& scene,const std::vector<Edge>& edges,const Corner& c,const Policy& cfg)
{
    std::map<int,std::array<int,2>> bins;
    std::vector<double> samples[2];
    int k=0;
    for (int id:{c.a,c.b}) {
        const auto& e=edges[id];
        const V n=normal(e.d);
        const double length=(e.b-e.a).norm();
        for (const auto& p:scene.aligned) {
            const double h=scene.z0-p.z;
            if (!p.getVector3fMap().allFinite() || h<=2*cfg.planeTolerance) continue;
            const V q(p.x,p.y);
            const double t=(q-e.a).dot(e.d),delta=std::abs((q-c.p).dot(e.d));
            if (t<0 || t>length || delta<cfg.sidePitch || delta>cfg.verticalWindow ||
                std::abs((q-e.a).dot(n))>cfg.lineTolerance) continue;
            samples[k].push_back(h);
            ++bins[int(h/cfg.heightPitch)][k];
        }
        if (samples[k].size()<size_t(cfg.minNeighbours)) return {};
        std::sort(samples[k].begin(),samples[k].end());
        ++k;
    }
    auto percentile=[&](int k,double p) { return samples[k][size_t((samples[k].size()-1)*p)]; };
    const double bottom=std::max(percentile(0,.05),percentile(1,.05));
    const double top=std::min(percentile(0,.95),percentile(1,.95));
    Band best;
    int first=0,prev=-2;
    for (const auto& bin:bins) {
        if (std::min(bin.second[0],bin.second[1])<cfg.minNeighbours) continue;
        if (bin.first!=prev+1) first=bin.first;
        prev=bin.first;
        double low=std::max(bottom,first*cfg.heightPitch),high=std::min(top,(prev+1)*cfg.heightPitch);
        if (high-low>best.high-best.low) best={low,high,high-low>=cfg.minVerticalSpan};
    }
    return best;
}
} // namespace

void planJoints(const Scene& scene,Result& result,const Policy& cfg)
{
    if (!(cfg.heightPitch>0 && cfg.minVerticalSpan>0 && cfg.minNeighbours>0 &&
          cfg.verticalWindow>cfg.sidePitch && cfg.sidePitch>0 && cfg.approachOffset>0))
        throw std::invalid_argument("立焊高度或进枪参数无效");
    auto& g=result.graph;
    auto& joints=g["vertical_tasks"]=Json::array();
    auto& pending=g["pending"]=Json::array();
    result.verticals.clear();
    Frame frame(scene);
    std::vector<Edge> edges;
    std::map<int,std::set<int>> sides;
    for (const auto& raw:g.at("edges")) edges.emplace_back(raw);
    for (auto& seam:result.seams) {
        sides[seam.rib.id].insert(seam.rib.side);
        if (!seam.rib.side) seam.rib.review=true;
    }
    for (auto& s:g.at("seams")) if (s.at("side")==0) s["requires_review"]=true;
    for (const auto& side:sides) if (side.second.size()<2)
        pending.push_back({{"type","flat"},{"rib_id",side.first},{"reason","opposite_face_unobserved"}});
    // 未确认主板朝向时，保留原边供查看，并在底板坐标给出分段预案。
    // 不把整条跨交点的平焊或假定的接触面写入运动序列。
    for (auto& row:g["seams"]) {
        const V a=xy(row.at("start")),b=xy(row.at("end")),d=(b-a).normalized();
        const double length=(b-a).norm();
        std::vector<std::pair<double,double>> intervals;
        for (const auto& c:g.at("proposed_contacts")) {
            if (c.at("edge")!=row.at("edge")) continue;
            double lo=(xy(c.at("from"))-a).dot(d),hi=(xy(c.at("to"))-a).dot(d);
            if (hi>0 && lo<length) intervals.emplace_back(std::max(0.,lo),std::min(length,hi));
        }
        if (intervals.empty()) continue;
        std::sort(intervals.begin(),intervals.end());
        Json spans=Json::array();
        auto interval=[&](double u,double v) {
            if (v<=u) return;
            V p=a+u*d,q=a+v*d;
            spans.push_back({{"from",{p.x(),p.y()}},{"to",{q.x(),q.y()}}});
        };
        double last=0;
        for (auto span:intervals) {
            interval(last,span.first);
            last=std::max(last,span.second);
        }
        interval(last,length);
        row["proposed_spans"]=spans;
        row["has_path"]=false;
        pending.push_back({{"type","flat"},{"rib_id",row.at("rib")},{"edge",row.at("edge")},
            {"reason","unverified_contact_side"},{"spans_aligned_xy",spans}});
    }
    std::vector<Corner> corners;
    for (const auto& n:g.at("observations")) {
        int a=n.at("edges")[0],b=n.at("edges")[1];
        if (edges[a].rib>edges[b].rib) std::swap(a,b);
        corners.push_back({xy(n.at("xy")),a,b});
    }
    // 同一对物理筋板，支板必须命中两个不同的实测侧。只有距离近不能配对。
    std::vector<int> mate(corners.size(),-1);
    auto link=[](int& entry,int id){entry=entry==-1?id:-2;};
    for (int i=0;i<int(corners.size());++i) for (int j=i+1;j<int(corners.size());++j) {
        const auto& u=corners[i]; const auto& v=corners[j];
        if (edges[u.a].rib!=edges[v.a].rib || edges[u.b].rib!=edges[v.b].rib) continue;
        if ((u.p-v.p).norm()>2*cfg.maxWidth) continue;
        if (edges[u.a].side*edges[v.a].side!=-1 && edges[u.b].side*edges[v.b].side!=-1) continue;
        link(mate[i],j); link(mate[j],i);
    }
    std::set<int> ambiguous;
    for (int i=0;i<int(corners.size());++i) {
        const int j=mate[i];
        if (j<=i || mate[j]!=i) continue;
        auto& u=corners[i]; auto& v=corners[j];
        if (edges[u.a].side*edges[v.a].side!=-1 || edges[u.b].side*edges[v.b].side!=-1) continue;
        if (!resolveFace(u,v,edges,cfg)) {
            ambiguous.insert(i); ambiguous.insert(j);
            mate[i]=mate[j]=-1;
            continue;
        }
        for (int id:{i,j}) {
            const auto& c=corners[id];
            auto& obs=g.at("observations")[id];
            if ((xy(obs.at("xy"))-c.p).norm()<1e-6) continue;
            obs["raw_xy"]=obs.at("xy");
            obs["raw_edges"]=obs.at("edges");
            obs["edges"]={c.a,c.b};
            obs["xy"]={c.p.x(),c.p.y()};
        }
    }
    std::vector<Band> bands;
    for (const auto& c:corners) bands.push_back(sharedHeight(scene,edges,c,cfg));
    for (int i=0;i<int(corners.size());++i) {
        const auto& c=corners[i];
        const int j=mate[i]>=0 && mate[mate[i]]==i?mate[i]:-1;
        int branch=c.a;
        if (j>=0) {
            const auto& other=corners[j];
            // 一端为 L、一端为 T 时，以在两处均接近端点的板为支板。
            auto score=[&](int id) {
                int k=other.edge(edges[id].rib,edges);
                if (edges[id].side*edges[k].side!=-1) return 1e12;
                return edges[id].tip(c.p)+edges[k].tip(other.p);
            };
            if (score(c.b)<score(c.a)) branch=c.b;
        } else if (edges[c.b].tip(c.p)<edges[c.a].tip(c.p)) branch=c.b;
        const auto& observation=g.at("observations")[i];
        branch=observation.value("branch",branch);
        const int main=branch==c.a?c.b:c.a;
        const int group=(j<0?i:std::min(i,j))+1;
        const auto& e=edges[branch];
        const int side=e.side;
        const bool inferred=observation.contains("branch");
        const bool unresolved=observation.value("pending_contact",false) || ambiguous.count(i);
        const bool borrowed=!inferred && !bands[i].valid && j>=0 && bands[j].valid;
        Band band=borrowed?bands[j]:bands[i];
        if (j>=0 && bands[j].valid && bands[i].valid) {
            band.low=std::max(band.low,bands[j].low);
            band.high=std::min(band.high,bands[j].high);
            band.valid=band.high-band.low>=cfg.minVerticalSpan;
        }
        if (unresolved) band.valid=false;
        Json task={{"id",i+1},{"joint_id",group},{"side",side},{"mate",j+1},
            {"ribs",{edges[main].rib,e.rib}},{"xy",{c.p.x(),c.p.y()}},{"height_observation",borrowed?j+1:i+1},
            {"requires_review",true},{"has_path",band.valid}};
        if (ambiguous.count(i)) task["contact_pending"]=true;
        if (observation.contains("raw_xy")) task["corrected_face"]=true;
        if (inferred) {
            task["inferred"]=true;
            task["source"]=observation.at("kind");
            task["contact_pending"]=unresolved;
        }
        if (j<0) pending.push_back({{"type","vertical"},{"joint_id",group},{"reason","opposite_contact_unobserved"}});
        if (!band.valid) {
            pending.push_back({{"type","vertical"},{"joint_id",group},{"observation",i+1},{"xy",task.at("xy")},
                {"reason",unresolved?"unverified_contact":"no_continuous_shared_height"}});
            joints.push_back(task);
            continue;
        }
        // 进枪方向取支板伸出方向和远离另一面的主板切向的角平分线。
        V along=e.d;
        if (along.dot((e.a+e.b)*.5-c.p)<0) along=-along;
        V tangent=edges[main].d;
        V outward=(edges[main].a+edges[main].b)*.5-c.p;
        if (j>=0) outward=c.p-corners[j].p;
        if (tangent.dot(outward)<0) tangent=-tangent;
        V approach=(along+tangent).normalized();
        const V flank=c.p+cfg.approachOffset*approach;
        WeldLSeam3D w;
        w.observation=i+1; w.jointId=group; w.side=side;
        w.start=frame.camera(c.p,band.low);
        w.end=frame.camera(c.p,band.high);
        w.approach=frame.camera(flank,band.low);
        w.angle=std::atan2(approach.y(),approach.x())*180/M_PI;
        // 高度为两板共同观测的候选范围，工艺起止余量仍由操作者复核。
        w.review=true;
        result.verticals.push_back(w);
        task["height_mm"]={band.low,band.high};
        task["flank_xy"]={flank.x(),flank.y()};
        joints.push_back(task);
    }
}

// 以支板另一面的直线与同一主面求交。固定板厚只确定平面位置，高度仍逐侧回查。
void completeVerticalJobs(const Scene& scene,Result& result,const Policy& cfg)
{
    auto& g=result.graph;
    auto& tasks=g.at("vertical_tasks");
    auto& pending=g.at("pending");
    const int count=int(tasks.size());
    const Frame frame(scene);
    std::set<int> paired;
    for (int i=0;i<count;++i) {
        auto& t=tasks[i];
        if (t.at("mate")!=0 || t.value("contact_pending",false)) continue;
        const auto& obs=g.at("observations").at(i);
        const int rib=t.at("ribs")[1];
        int a=obs.at("edges")[0],b=obs.at("edges")[1];
        if (g.at("edges")[a].at("rib")==rib) std::swap(a,b);
        Edge main(g.at("edges")[a]),branch(g.at("edges")[b]);
        const V p=xy(t.at("xy"));
        const Json* other=nullptr;
        double best=1e30;
        for (const auto& row:g.at("seams")) {
            if (row.at("rib")!=rib || row.contains("arc_link")) continue;
            if (!row.contains("offset_mm") && (branch.side==0 || row.at("side")!=-branch.side)) continue;
            Edge e(row);
            if (e.tip(p)<best) { other=&row; best=e.tip(p); }
        }
        if (!other) continue;
        Edge opposite(*other);
        const V n=normal(opposite.d);
        const double det=main.d.dot(n);
        if (std::abs(det)<std::sin(cfg.minBranchDegrees*M_PI/180)) continue;
        const V q=p+main.d*((opposite.a-p).dot(n)/det);
        if ((q-p).norm()<1e-6 || (q-p).norm()>2*cfg.maxWidth ||
            opposite.tip(q)>cfg.junctionGuard) continue;
        // 另一端已是独立观测时不再重复生成。
        bool duplicate=false;
        for (const auto& v:tasks)
            if ((xy(v.at("xy"))-q).norm()<cfg.lineTolerance) duplicate=true;
        if (duplicate) continue;
        const int id=int(tasks.size())+1,joint=t.at("joint_id");
        const int side=opposite.side;
        const bool projected=other->contains("offset_mm");
        Json mate={{"id",id},{"joint_id",joint},{"side",side},{"mate",i+1},
            {"ribs",t.at("ribs")},{"xy",{q.x(),q.y()}},{"height_observation",id},
            {"requires_review",true},{"has_path",false},{"inferred",true},
            {"source",projected?"width_offset":"opposite_intersection"},{"offset_from",t.at("xy")}};
        if (projected) mate["offset_mm"]=cfg.missingWidth;
        t["mate"]=id;
        t["side"]=-side;
        for (auto& w:result.verticals) if (w.observation==i+1) w.side=-side;
        paired.insert(joint);
        Band band=sharedHeight(scene,{main,opposite},{q,0,1},cfg);
        if (t.at("has_path").get<bool>()) {
            band.low=std::max(band.low,t.at("height_mm")[0].get<double>());
            band.high=std::min(band.high,t.at("height_mm")[1].get<double>());
        }
        const double u=(q-main.a).dot(main.d);
        if (band.valid && band.high-band.low>=cfg.minVerticalSpan &&
            u>=-cfg.junctionTolerance && u<=(main.b-main.a).norm()+cfg.junctionTolerance) {
            const V along=opposite.d.dot((opposite.a+opposite.b)*.5-q)>0?opposite.d:-opposite.d;
            const V approach=(along+(q-p).normalized()).normalized();
            const V flank=q+cfg.approachOffset*approach;
            WeldLSeam3D w;
            w.observation=id; w.jointId=joint; w.side=side; w.review=true;
            w.start=frame.camera(q,band.low); w.end=frame.camera(q,band.high);
            w.approach=frame.camera(flank,band.low);
            w.angle=std::atan2(approach.y(),approach.x())*180/M_PI;
            result.verticals.push_back(w);
            mate["has_path"]=true;
            mate["height_mm"]={band.low,band.high};
            mate["flank_xy"]={flank.x(),flank.y()};
        } else {
            pending.push_back({{"type","vertical"},{"joint_id",joint},{"observation",id},
                {"xy",mate.at("xy")},{"reason","unverified_opposite_height"},{"source",mate.at("source")}});
        }
        tasks.push_back(std::move(mate));
    }
    pending.erase(std::remove_if(pending.begin(),pending.end(),[&](const Json& t){
        return t.at("reason")=="opposite_contact_unobserved" && paired.count(t.at("joint_id").get<int>());
    }),pending.end());
}

// 机器人输入使用三维数组，离线报告读取拓扑。两者必须取自同一组最终交点。
void syncVerticalPaths(const Scene& scene,Result& result)
{
    Frame frame(scene);
    for (auto& w:result.verticals) {
        const auto& t=result.graph.at("vertical_tasks").at(w.observation-1);
        if (!t.contains("flat_ids")) continue;
        const V p=xy(t.at("xy")),f=xy(t.at("flank_xy"));
        const auto& h=t.at("height_mm");
        w.start=frame.camera(p,h[0]);
        w.end=frame.camera(p,h[1]);
        w.approach=frame.camera(f,h[0]);
        w.angle=std::atan2(f.y()-p.y(),f.x()-p.x())*180/M_PI;
    }
}

Json allPaths(const Scene& scene,const Result& result,const Policy& cfg,
              const std::vector<ArcApproval>& approvals)
{
    const auto& g=result.graph;
    Frame frame(scene);
    double lift=0;
    for (auto& p:scene.aligned) if (p.getVector3fMap().allFinite()) lift=std::max(lift,double(scene.z0)-p.z);
    lift+=cfg.transferClearance;
    Json out={{"frame","camera"},{"unit","mm"},{"offline_only",true},{"scope","all_candidates"},
        {"transfer_height_mm",lift},{"path",Json::array()},{"motions",Json::array()},{"pending",g.at("pending")}};
    auto& path=out["path"];
    auto& moves=out["motions"];
    auto append=[&](Json step,V a,V b,double low,double high,V delta,bool vertical) {
        step["start_point"]=frame.coordinates(a,low);
        step["end_point"]=frame.coordinates(b,high);
        step["approach_point"]=frame.coordinates(a+delta,lift);
        step["lead_in_point"]=frame.coordinates(a+delta,vertical?low:low+cfg.approachOffset);
        step["lead_out_point"]=frame.coordinates(b+delta,vertical?high:high+cfg.approachOffset);
        step["retract_point"]=frame.coordinates(b+delta,lift);
        step["interval_id"]=path.size()+1;
        step["new_interval"]=true;
        const char* op[]={"transfer","descend","approach","linear","depart","retract"};
        const char* key[]={"approach_point","lead_in_point","start_point","end_point","lead_out_point","retract_point"};
        for (int k=0;k<6;++k) moves.push_back({{"path_index",path.size()},{"op",op[k]},{"target",key[k]},{"welding",k==3}});
        path.push_back(std::move(step));
    };
    // 同板同侧按沿线参数排序。换面或跨 T 点时独立熄弧转移。
    std::map<std::pair<int,int>,std::vector<int>> groups;
    for (int i=0;i<int(result.seams.size());++i) {
        if (!g.at("seams").at(i).value("has_path",true)) continue;
        const auto& tag=result.seams[i].rib;
        groups[{tag.id,tag.side}].push_back(i);
    }
    for (auto& group:groups) {
        auto& ids=group.second;
        const auto& first=result.seams[ids.front()];
        const V d=point(first.direction()).normalized();
        std::sort(ids.begin(),ids.end(),[&](int a,int b){
            return d.dot(point(result.seams[a].center()))<d.dot(point(result.seams[b].center()));
        });
        for (int id:ids) {
            const auto& e=result.seams[id];
            V a=point(e.start),b=point(e.end);
            double ha=e.startHeight,hb=e.endHeight;
            const bool reverse=(b-a).dot(d)<0;
            if (reverse) {std::swap(a,b);std::swap(ha,hb);}
            V delta=V::Zero();
            // 短段与整条对面有轻微夹角时，远端中点可能落在短段延长线的错误一侧。
            // 取纵向重叠最长的一对，在重叠区中央求两线的有符号间距。
            const V u=(b-a).normalized(),n=normal(u);
            double best=-1;
            for (int j=0;j<int(result.seams.size());++j) {
                const auto& other=result.seams[j];
                if (g.at("seams").at(j).contains("merged_into") || e.rib.id!=other.rib.id ||
                    e.rib.side*other.rib.side!=-1) continue;
                const V p=point(other.start),q=point(other.end);
                const double x=u.dot(p-a),y=u.dot(q-a);
                const double lo=std::max(0.,std::min(x,y)),hi=std::min((b-a).norm(),std::max(x,y));
                if (hi<lo || hi-lo<=best || std::abs(x-y)<1e-6) continue;
                const V opposite=p+(q-p)*(((lo+hi)/2-x)/(y-x));
                const double width=n.dot(opposite-a);
                if (std::abs(width)<1e-6) continue;
                best=hi-lo;
                delta=(width>0?-1:1)*cfg.approachOffset*n;
            }
            const auto& row=g.at("seams")[id];
            if (!row.value("has_path",true)) continue;
            Json task={{"type","flat"},{"id",id+1},{"rib_id",e.rib.id},{"side",e.rib.side},
                       {"requires_review",e.rib.review}};
            for (auto key:{"seam_id","source_label","reconstruction","alignment","offset_mm","offset_vector","offset_basis","offset_sources"})
                if (row.contains(key)) task[key]=row.at(key);
            if (row.contains("offset_mm") || row.contains("alignment") || row.contains("reconstruction")) task["inferred"]=true;
            if (row.contains("arc_link")) {
                // 相切直边已经隐藏另一侧，直接沿所选圆弧一侧的法向进退。
                delta=cfg.approachOffset*xy(row.at("flank_normal"));
                task["arc_link"]=row.at("arc_link");
            }
            if (row.contains("projection_joins")) task["projection_joins"]=row.at("projection_joins");
            if (row.contains("sources")) task["sources"]=row.at("sources");
            if (row.contains("local_base")) {
                task["base_height_mm"]={ha,hb};
                task["local_base"]=row.at("local_base");
                if (reverse) std::swap(task["local_base"][0],task["local_base"][1]);
            }
            append(std::move(task),a,b,ha,hb,delta,false);
        }
    }
    std::multimap<int,const Json*> byJoint;
    for (const auto& t:g.at("vertical_tasks")) if (t.at("has_path").get<bool>()) byJoint.emplace(t.at("joint_id").get<int>(),&t);
    for (const auto& entry:byJoint) {
        const auto& t=*entry.second;
        const V p=xy(t.at("xy"));
        Json step={{"type","vertical"},{"id",t.at("id")},{"joint_id",entry.first},{"side",t.at("side")},
            {"height_observation",t.at("height_observation")},{"requires_review",true}};
        for (auto key:{"flat_ids","observed_height_mm","height_mm","base_contact","local_base"})
            if (t.contains(key)) step[key]=t.at(key);
        if (t.value("corrected_face",false)) step["corrected_face"]=true;
        if (t.contains("seam_id")) step["seam_id"]=t.at("seam_id");
        if (t.value("inferred",false)) step["inferred"]=true;
        if (t.contains("offset_from")) step["source"]=t.at("source");
        if (t.contains("offset_mm")) step["offset_mm"]=t.at("offset_mm");
        append(std::move(step),p,p,
            t.at("height_mm")[0],t.at("height_mm")[1],xy(t.at("flank_xy"))-p,true);
    }
    // 圆弧沿用单面选择和独立确认规则。完整候选报告不构成推算授权。
    if (g.contains("single_side")) {
        std::vector<int> measured;
        const auto& tasks=g.at("single_side").at("arcs");
        const bool jobs=g.contains("arc_jobs");
        if (jobs) {
            for (int i=0;i<int(result.arcJobs.size());++i) measured.push_back(i);
        } else for (const auto& t:tasks)
            if (t.at("active").get<bool>()) measured.push_back(t.at("arc_id").get<int>()-1);
        auto arcs=arcPath(result,measured,approvals);
        std::set<int> approved;
        for (const auto& step:arcs.at("path"))
            if (step.at("projection_confirmed").get<bool>()) approved.insert(step.at(jobs?"arc_job":"arc_id").get<int>());
        if (jobs) {
            for (int i=0;i<int(result.arcJobs.size());++i) {
                const auto& job=result.arcJobs[i];
                if (approved.count(i+1) || (job.available() && !job.projected)) continue;
                Json pending={{"type","arc"},{"arc_job",i+1},{"arc_id",job.source+1},{"seam_id",job.seamId},
                    {"reason",job.projected?"projection_approval":"no_path"},{"segments_aligned_xy",Json::array()}};
                for (const auto& s:g.at("arc_jobs").at(i).at("segments"))
                    if (s.at("source")=="projected") pending["segments_aligned_xy"].push_back(s);
                out["pending"].push_back(std::move(pending));
            }
        } else for (const auto& t:tasks) if (t.at("active").get<bool>()) {
            int id=t.at("arc_id");
            if (approved.count(id)) continue;
            Json missing=Json::array();
            for (const auto& s:t.at("segments")) if (s.at("source")=="projected") missing.push_back(s);
            if (t.at("segments").empty() || !missing.empty())
                out["pending"].push_back({{"type","arc"},{"arc_id",id},{"reason",t.at("segments").empty()?"no_path":"projection_approval"},
                    {"segments_aligned_xy",std::move(missing)}});
        }
        int base=int(path.size());
        for (auto& step:arcs.at("path")) {
            step["type"]="arc";
            step["interval_id"]=base+step.at("interval_id").get<int>();
            path.push_back(std::move(step));
        }
        for (auto& action:arcs.at("motions")) {
            action["path_index"]=base+action.at("path_index").get<int>();
            moves.push_back(std::move(action));
        }
    }
    return out;
}
namespace {
Eigen::Vector3d xyz(const Json& a)
{
    if (!a.is_array() || a.size()!=3) throw std::invalid_argument("坐标必须为三维");
    Eigen::Vector3d v(a[0].get<double>(),a[1].get<double>(),a[2].get<double>());
    if (!v.allFinite()) throw std::invalid_argument("坐标无效");
    return v;
}
}

// 接触是工件的属性。即使只选一条，仍参考另一块筋板的有限板面，排除平行对侧、
// 已归并碎段和光滑相切的延续。立焊的高度截断点不自动视为与底板接触。
void markContacts(const Scene& scene,const Result& result,const Policy& cfg,Json& plan)
{
    const auto rotate=Eigen::AngleAxisd(scene.angle,scene.axis.cast<double>().normalized()).toRotationMatrix();
    for (auto& step:plan.at("path")) {
        const bool vertical=step.at("type")=="vertical",arc=step.at("type")=="arc";
        const Eigen::Vector3d a=rotate*xyz(step.at("start_point")),b=rotate*xyz(step.at("end_point"));
        auto contact=[&](const Eigen::Vector3d& q) {
            if (vertical) return std::abs(scene.z0-q.z())<=cfg.planeTolerance;
            const V p=q.head<2>();
            V d=(b-a).head<2>();
            if (arc) d=normal(p-(rotate*xyz(step.at("center_point"))).head<2>());
            d.normalize();
            for (int i=0;i<int(result.seams.size());++i) {
                const auto& line=result.seams[i];
                const auto& row=result.graph.at("seams").at(i);
                if (row.contains("merged_into") || (!arc && line.rib.id==step.at("rib_id"))) continue;
                const V start=point(line.start),v=point(line.end)-start;
                if (v.squaredNorm()<1e-12 || std::abs(d.dot(v.normalized()))>
                    std::cos(cfg.minBranchDegrees*M_PI/180)) continue;
                const double t=std::clamp((p-start).dot(v)/v.squaredNorm(),0.,1.);
                if ((p-start-t*v).norm()<=cfg.junctionTolerance) return true;
            }
            return false;
        };
        step["start_contact"]=step.value("base_contact",false) || contact(a);
        step["end_contact"]=contact(b);
    }
}

// 一个列表编号只占一行。跨半圆插补时保留第一段的起始切向和最后一段的终点。
// 直线规划器可以重排或反向，按编号匹配实际端点，拒绝使用另一轮规划的几何。
bool buildWeldingPath(const Json& selected,Json& output,const Json* linearPlan)
try {
    using P=Eigen::Vector3d;
    const auto& steps=selected.at("path");
    if (!steps.is_array()) return false;
    Json path=Json::array();
    std::map<int,const Json*> linear;
    std::set<int> seen;
    auto append=[&](const Json& s,const Json& last,const Json* planned) {
        const int id=s.at("seam_id");
        const auto type=s.at("type").get<std::string>();
        const int code=type=="flat"?0:type=="vertical"?1:type=="arc"?2:-1;
        if (id<1 || code<0 || !seen.insert(id).second) return false;
        const P original=xyz(s.at("start_point")),finish=xyz(last.at("end_point"));
        P a=original,b=finish;
        int head=s.at("start_contact").get<bool>(),tail=last.at("end_contact").get<bool>();
        if (planned) {
            if (planned->at("weld_position")!=Json::array({code})) return false;
            a=xyz(planned->at("start_point")); b=xyz(planned->at("end_point"));
            const double same=std::max((a-original).norm(),(b-finish).norm());
            const double reversed=std::max((a-finish).norm(),(b-original).norm());
            if (std::min(same,reversed)>.01) return false;
            if (reversed<same) {
                // 旧规划器按坐标 Z 升序排列立焊。坐标系可能翻转，已确认的底板端必须仍为起点。
                if (code==1 && s.value("base_contact",false)) std::swap(a,b);
                else std::swap(head,tail);
            }
        }
        P direction=b-a;
        if (code==2) {
            const P r=a-xyz(s.at("center_point"));
            const P plane=(xyz(s.at("middle_point"))-a).cross(xyz(s.at("end_point"))-a);
            direction=plane.cross(r);
        }
        if (direction.norm()<1e-8 || !direction.allFinite()) return false;
        direction.normalize();
        double angle=std::atan2(direction.y(),direction.x())*180/M_PI-180.;
        if (code==1) {
            // 与 OpenCVSet 的进枪侧和 weld_search 的 azimuth - 180 采用同一约定。
            const P flank=xyz(s.at("lead_in_point"))-original;
            if (std::hypot(flank.x(),flank.y())<1e-5) return false;
            angle=std::fmod(std::atan2(flank.y(),flank.x())*180/M_PI+450.,360.)-180.;
            if (planned) angle=planned->at("angle_deg").at(0).get<double>();
        }
        if (!std::isfinite(angle)) return false;
        path.push_back({{"seam_id",id},{"start_point",{a.x(),a.y(),a.z()}},{"end_point",{b.x(),b.y(),b.z()}},
            {"direction",{direction.x(),direction.y(),direction.z()}},{"weld_position",{code}},
            {"angle_deg",{angle}},{"start_angle",{head}},{"end_angle",{tail}}});
        return true;
    };
    // 旧规划器仅提供实际走向和角度。按本次选中路径的顺序取回，不能让它重新排列任务。
    if (linearPlan) {
        if (!linearPlan->at("path").is_array()) return false;
        for (const auto& row:linearPlan->at("path"))
            if (!linear.emplace(row.at("seam_id").get<int>(),&row).second) return false;
    }
    // 只强制立焊在先，后续直线、圆弧保留联合规划器给定的相对顺序。
    for (bool vertical:{true,false}) for (size_t i=0;i<steps.size();++i) {
        const auto& first=steps[i];
        if ((first.at("type")=="vertical")!=vertical) continue;
        if (first.at("type")!="arc") {
            auto it=linear.find(first.at("seam_id").get<int>());
            if (linearPlan && it==linear.end()) return false;
            if (!append(first,first,linearPlan?it->second:nullptr)) return false;
            if (linearPlan) linear.erase(it);
            continue;
        }
        if (!first.at("new_interval").get<bool>()) return false;
        while (i+1<steps.size() && steps[i+1].at("seam_id")==first.at("seam_id")) {
            const auto& next=steps[i+1];
            if (next.at("type")!="arc" || next.at("new_interval").get<bool>() ||
                next.at("interval_id")!=first.at("interval_id") ||
                (xyz(steps[i].at("end_point"))-xyz(next.at("start_point"))).norm()>.01) return false;
            ++i;
        }
        if (!append(first,steps[i],nullptr)) return false;
    }
    if (!linear.empty()) return false;
    output={{"path",std::move(path)}};
    return true;
} catch (const std::exception&) {return false;}

// 旧执行器只有直线与立焊两种运动。必须在发出任何一条运动前检查完整文件。
bool legacyExecutable(const Json& execution)
{
    if (!execution.contains("path") || !execution.at("path").is_array() || execution.at("path").empty()) return false;
    for (const auto& row:execution.at("path")) {
        if (!row.contains("weld_position")) return false;
        const auto& pos=row.at("weld_position");
        if (pos!=Json::array({0}) && pos!=Json::array({1})) return false;
        if (!row.contains("seam_id") || !row.at("seam_id").is_number_integer()) return false;
        for (const char* key:{"start_point","end_point","direction","angle_deg","start_angle","end_angle"}) {
            if (!row.contains(key)) return false;
            const auto& a=row.at(key);
            const size_t count=std::string(key).find("angle")==std::string::npos?3:1;
            if (!a.is_array() || a.size()!=count) return false;
            for (const auto& v:a) if (!v.is_number() || !std::isfinite(v.get<float>())) return false;
        }
        for (const char* flag:{"start_angle","end_angle"})
            if (row.at(flag)!=Json::array({0}) && row.at(flag)!=Json::array({1})) return false;
        if (std::abs(row.at("angle_deg").at(0).get<double>())>360.001 ||
            std::abs(xyz(row.at("direction")).norm()-1.)>1e-4) return false;
    }
    return true;
}

}

