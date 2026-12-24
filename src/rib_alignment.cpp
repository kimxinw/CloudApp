#include "rib_topology.h"
#include <map>
#include <set>

namespace rib {
namespace {
using J=nlohmann::json;
using V=Eigen::Vector2d;
using Line=WeldSeam2D;
using Ids=std::vector<int>;
V vec(Point2D p) { return {p.x,p.y}; }
V vec(const J& p) { return {p.at(0).get<double>(),p.at(1).get<double>()}; }
J xy(V p) { return {p.x(),p.y()}; }
V left(V d) { return {-d.y(),d.x()}; }
void endpoints(Line& e,V a,V b)
{
    const V d=(b-a).normalized();
    e.start={a.x(),a.y()};
    e.end={b.x(),b.y()};
    e.length=(b-a).norm();
    e.line=Line2D(d.y(),-d.x(),d.x()*a.y()-d.y()*a.x());
    e.angle=e.line.angle*180/M_PI;
}

// 主板有横筋交接时，背面在横筋相反方向。其余按沿长度分格的板面点带投票。
// 两侧都缺少证据时仅给出外侧假设，界面必须核对实际方向和板厚。
int offsetSign(const Scene& scene,const J& g,int rib,V a,V b,V center,const Policy& cfg,std::string& basis)
{
    const V d=(b-a).normalized(),n=left(d);
    int vote=0;
    for (const auto& joint:g.at("vertical_tasks")) {
        if (joint.at("ribs")[0]!=rib) continue;
        const auto& node=g.at("observations").at(joint.at("id").get<int>()-1);
        for (const auto& id:node.at("edges")) {
            const auto& e=g.at("edges").at(id.get<int>());
            if (e.at("rib")!=joint.at("ribs")[1]) continue;
            const V mid=(vec(e.at("start"))+vec(e.at("end")))*.5;
            vote+=n.dot(mid-a)>0?-1:1;
        }
    }
    if (vote) { basis="branch_side"; return vote>0?1:-1; }
    std::set<int> bins[2];
    for (const auto& p:scene.aligned) {
        if (!p.getVector3fMap().allFinite() || scene.z0-p.z<=cfg.projectionClearance) continue;
        const V delta=V(p.x,p.y)-a;
        const double t=delta.dot(d),r=delta.dot(n);
        if (t<0 || t>(b-a).norm() || std::abs(std::abs(r)-cfg.missingWidth)>cfg.lineTolerance) continue;
        bins[r>0].insert(int(t/cfg.sidePitch));
    }
    if (bins[0].size()!=bins[1].size()) {
        basis="surface_bins";
        return bins[1].size()>bins[0].size()?1:-1;
    }
    basis="outward_assumption";
    return n.dot(center-a)>0?-1:1;
}
// 同一长筋板的上缘可能被分给多块局部筋板。先验证上缘连续和相对侧板面，
// 再由成对横筋确定接触区。原始边和立焊观测不改写，保留合并前的候选编号。
void reconcileRims(const Scene& scene,Result& result,const Policy& cfg)
{
    auto& g=result.graph;
    auto& rows=g.at("seams");
    const auto& edges=g.at("edges");
    auto& lines=result.seams;
    const double parallel=std::cos(cfg.parallelDegrees*M_PI/180);
    auto rim=[&](const J& e) {
        const auto& face=e.at("face");
        return !face.value("supported",false) && face.value("height_p05_mm",0.)>cfg.projectionClearance+cfg.faceMinHeight &&
            face.value("height_p95_mm",0.)-face.value("height_p05_mm",0.)<=cfg.heightPitch;
    };
    std::set<int> done;
    for (const auto& first:edges) for (const auto& second:edges) {
        const int rib=first.at("rib"),other=second.at("rib");
        if (rib==other || done.count(rib) || done.count(other) || first.at("side")==0 ||
            second.at("side")!=0 || !rim(first) || !rim(second)) continue;
        const double top=first.at("face").at("height_p95_mm");
        if (std::abs(top-second.at("face").at("height_p95_mm").get<double>())>cfg.heightPitch) continue;
        V a=vec(first.at("start")),p=vec(first.at("end")),q=vec(second.at("start")),b=vec(second.at("end"));
        if ((b-a).squaredNorm()<(b-p).squaredNorm()) std::swap(a,p);
        if ((q-a).squaredNorm()>(b-a).squaredNorm()) std::swap(q,b);
        if ((p-a).normalized().dot((b-q).normalized())<parallel || (p-q).norm()>cfg.maxReviewGap) continue;
        const V d=(b-a).normalized(),n=left(d);
        const double length=(b-a).norm();
        auto along=[&](V x){return d.dot(x-a);};
        auto across=[&](V x){return n.dot(x-a);};
        if (std::max(std::abs(across(p)),std::abs(across(q)))>cfg.lineTolerance ||
            along(q)<=0 || along(p)>=length) continue;
        // 已配对的板面确定内侧方向，其他局部板面必须同侧、同宽。
        int sign=0,outer=-1;
        for (int i=0;i<int(lines.size());++i) if (lines[i].rib.id==rib) {
            if (rows[i].value("edge",-1)==first.at("id")) outer=i;
            else if (rows[i].contains("edge") && edges.at(rows[i].at("edge").get<int>()).at("face").value("supported",false))
                sign=across(vec(lines[i].center()))>0?1:-1;
        }
        if (!sign || outer<0 || !std::isfinite(length) || length<=cfg.sidePitch) continue;
        std::set<int> family{rib,other};
        Ids faces;
        double lo=0,hi=length;
        for (int i=0;i<int(lines.size());++i) {
            if (!rows[i].contains("edge") || rows[i].contains("arc_link")) continue;
            const auto& e=edges.at(rows[i].at("edge").get<int>());
            if (!e.at("face").value("supported",false) || (e.at("rib")!=rib && e.at("side")!=0)) continue;
            V u=vec(e.at("start")),v=vec(e.at("end"));
            if (std::abs((u-v).normalized().dot(d))<parallel ||
                std::min(along(u),along(v)) < -cfg.junctionGuard || std::max(along(u),along(v))>length+cfg.junctionGuard ||
                std::max(std::abs(sign*across(u)-cfg.missingWidth),std::abs(sign*across(v)-cfg.missingWidth))>cfg.lineTolerance) continue;
            family.insert(lines[i].rib.id);
            faces.push_back(i);
            lo=std::min({lo,along(u),along(v)});
            hi=std::max({hi,along(u),along(v)});
        }
        if (faces.size()<2 || family.size()<3) continue;
        bool safe=true;
        Ids members;
        for (int i=0;i<int(lines.size());++i) if (family.count(lines[i].rib.id)) {
            const auto& row=rows[i];
            if (row.contains("arc_link") || row.contains("merged_into") || row.contains("projection_joins") ||
                !row.value("has_path",true)) safe=false;
            if (row.contains("edge")) {
                const int edge=row.at("edge");
                if (edge!=first.at("id") && edge!=second.at("id") &&
                    std::find(faces.begin(),faces.end(),i)==faces.end()) safe=false;
                for (auto key:{"contacts","proposed_contacts"})
                    for (const auto& c:g.at(key)) if (c.at("edge")==edge) safe=false;
            }
            members.push_back(i);
        }
        if (!safe) continue;
        // 不跨越空白点带，也不把另一侧来筋误判为无障碍背面。
        const int bins=std::max(1,int(length/cfg.sidePitch));
        std::vector<bool> seen(bins);
        for (const auto& pt:scene.aligned) {
            if (!pt.getVector3fMap().allFinite() || std::abs(scene.z0-pt.z-top)>cfg.heightPitch) continue;
            V x(pt.x,pt.y);
            if (along(x)>=0 && along(x)<length && std::abs(across(x))<=1.5*cfg.lineTolerance)
                seen[std::min(bins-1,int(along(x)*bins/length))]=true;
        }
        if (std::find(seen.begin(),seen.end(),false)!=seen.end()) continue;
        std::map<int,std::vector<double>> cuts;
        const V shift=sign*cfg.missingWidth*n;
        // 采用首尾已对齐的实测双边横筋。遮挡时一侧原始边可能未延伸至接触面。
        std::vector<double> unpaired;
        for (const auto& row:rows) {
            if (!row.contains("edge") || row.contains("merged_into") || family.count(row.at("rib").get<int>())) continue;
            const auto& e=edges.at(row.at("edge").get<int>());
            const V u=vec(row.at("start")),v=vec(row.at("end")),dir=(v-u).normalized();
            if (std::abs(dir.dot(n))<std::sin(cfg.minBranchDegrees*M_PI/180)) continue;
            const V cross=u+dir*((a+shift-u).dot(n)/dir.dot(n));
            const double t=along(cross);
            if (t<=lo || t>=hi) continue;
            if (across(u)*across(v)<0 && std::min(std::abs(across(u)),std::abs(across(v)))>cfg.junctionGuard) {
                safe=false; break;
            }
            if (std::min((u-cross).norm(),(v-cross).norm())>cfg.junctionGuard) continue;
            if (sign*across((u+v)*.5)<0) { safe=false; break; }
            if (e.at("side")!=0) cuts[e.at("rib").get<int>()].push_back(t);
            else unpaired.push_back(t);
        }
        std::vector<std::pair<double,double>> contacts;
        for (const auto& [branch,ts]:cuts) {
            if (ts.size()!=2 || std::abs(ts[0]-ts[1])<cfg.minWidth || std::abs(ts[0]-ts[1])>2*cfg.maxWidth) safe=false;
            else contacts.push_back(std::minmax(ts[0],ts[1]));
        }
        for (double t:unpaired)
            if (std::none_of(contacts.begin(),contacts.end(),[&](auto span) {
                return t>=span.first-cfg.junctionGuard && t<=span.second+cfg.junctionGuard;
            })) safe=false;
        if (!safe || contacts.size()<2) continue;
        std::sort(contacts.begin(),contacts.end());
        struct Run {int index; V start,end; bool offset;};
        std::vector<Run> runs;
        std::set<int> used{outer};
        double begin=lo;
        for (size_t k=0;k<=contacts.size();++k) {
            const double end=k==contacts.size()?hi:contacts[k].first;
            if (end-begin<cfg.gap) {safe=false; break;}
            int best=-1;
            double overlap=0;
            for (int i:members) {
                if (used.count(i) || !rows[i].contains("edge")) continue;
                const bool face=std::find(faces.begin(),faces.end(),i)!=faces.end();
                const auto& edge=edges.at(rows[i].at("edge").get<int>());
                const V u=face?vec(edge.at("start")):vec(lines[i].start);
                const V v=face?vec(edge.at("end")):vec(lines[i].end);
                const double cover=std::min(end,std::max(along(u),along(v)))-std::max(begin,std::min(along(u),along(v)));
                if (cover<cfg.minOverlap*(end-begin)) continue;
                const double score=cover+(face?length:0);
                if (score>overlap) {best=i;overlap=score;}
            }
            if (best<0) {safe=false;break;}
            used.insert(best);
            const bool offset=std::find(faces.begin(),faces.end(),best)==faces.end();
            const V anchor=offset?a+shift:vec(lines[best].start);
            const V axis=offset?d:vec(lines[best].direction()).normalized();
            auto at=[&](double t)->V { return anchor+axis*((t-along(anchor))/d.dot(axis)); };
            runs.push_back({best,at(begin),at(end),offset});
            if (k<contacts.size()) begin=contacts[k].second;
        }
        if (!safe) continue;
        J record={{"rib",rib},{"outer",rows[outer].at("seam_id")},{"upper_bins",bins},
            {"edges",{first.at("id"),second.at("id")}},{"contacts_mm",contacts},{"before",J::array()}};
        for (int i:members) {
            record["before"].push_back(rows[i]);
            rows[i].erase("covered_by");
            if (used.count(i)) continue;
            int target=outer;
            if (std::find(faces.begin(),faces.end(),i)!=faces.end()) {
                const double t=along(vec(lines[i].center()));
                for (const auto& run:runs)
                    if (t>=along(run.start) && t<=along(run.end)) target=run.index;
            }
            rows[i]["merged_into"]=rows[target].at("seam_id");
            rows[i]["has_path"]=false;
        }
        auto& jobs=g.at("straight_jobs");
        jobs.erase(std::remove_if(jobs.begin(),jobs.end(),[&](const J& j){return family.count(j.at("rib").get<int>());}),jobs.end());
        auto assign=[&](int i,V x,V y,int side,bool offset) {
            auto& line=lines[i];
            endpoints(line,x,y);
            line.rib.id=rib; line.rib.side=side; line.rib.review=true;
            auto& row=rows[i];
            row.erase("alignment");
            row["start"]=xy(x);row["end"]=xy(y);row["rib"]=rib;row["side"]=side;
            row["requires_review"]=true;
            row["reconstruction"]=i==outer?"continuous_outer_rim":"branch_side";
            if (offset) {
                row["offset_mm"]=cfg.missingWidth;row["offset_vector"]=xy(shift);
                row["offset_basis"]="continuous_outer_rim";row["offset_sources"]={outer+1};
            }
        };
        assign(outer,a+lo*d,a+hi*d,-sign,false);
        J ids=J::array();
        for (const auto& run:runs) {
            assign(run.index,run.start,run.end,sign,run.offset);
            ids.push_back(run.index+1);
            record["inner"].push_back(rows[run.index].at("seam_id"));
        }
        jobs.push_back({{"rib",rib},{"side",-sign},{"segments",{outer+1}},{"axis",xy(d)},
            {"start",xy(a+lo*d)},{"end",xy(a+hi*d)}});
        jobs.push_back({{"rib",rib},{"side",sign},{"segments",ids},{"axis",xy(d)},
            {"start",xy(runs.front().start)},{"end",xy(runs.back().end)}});
        g["rim_reconstructions"].push_back(std::move(record));
        done.insert(family.begin(),family.end());
    }
}

// 在最终平焊上统一 T 形交点。主面分段的两个内端与支板两条边各共用一个点。
// 按原始筋板追溯重建后的接触面，不按全图最近距离吸附到其他筋板。
void alignContacts(Result& result,const Policy& cfg)
{
    auto& g=result.graph;
    auto& tasks=g.at("vertical_tasks");
    auto& rows=g.at("seams");
    auto& jobs=g.at("straight_jobs");
    auto& lines=result.seams;
    std::map<int,int> family;
    if (g.contains("rim_reconstructions"))
        for (const auto& rim:g.at("rim_reconstructions"))
            for (const auto& old:rim.at("before")) family[old.at("rib")]=rim.at("rib");
    auto put=[&](int k,bool head,V p,int joint) {
        auto& line=lines[k];
        auto& row=rows[k];
        const char* key=head?"start":"end";
        V a=vec(line.start),b=vec(line.end);
        row["contact_endpoints"][key]=joint;
        if ((p-(head?a:b)).norm()>1e-6) {
            auto& change=row["alignment"][key];
            if (!change.contains("observed")) change["observed"]=xy(head?a:b);
            change["aligned"]=xy(p);
            row["requires_review"]=line.rib.review=true;
        }
        endpoints(line,head?p:a,head?b:p);
        row[key]=xy(p);
    };
    for (auto& first:tasks) {
        const int mate=first.at("mate");
        if (mate<=first.at("id").get<int>() || first.value("contact_pending",false)) continue;
        auto& second=tasks.at(mate-1);
        if (second.at("mate")!=first.at("id") || second.value("contact_pending",false) ||
            first.at("side").get<int>()*second.at("side").get<int>()!=-1) continue;
        int main=first.at("ribs")[0],branch=first.at("ribs")[1];
        int mainSide=0;
        if (family.count(main)) main=family.at(main);
        else {
            const auto& obs=g.at("observations").at(first.at("id").get<int>()-1);
            for (const auto& edge:obs.at("edges")) {
                const auto& e=g.at("edges").at(edge.get<int>());
                if (e.at("rib")==main) mainSide=e.at("side");
            }
        }
        J* pair[2]={&first,&second};
        const V center=(vec(first.at("xy"))+vec(second.at("xy")))*.5;
        // 每个有效交接区必须由同一个主板任务的相邻两段夹住。
        int m[2]={-1,-1};
        V axis=V::Zero();
        double best=1e30;
        for (const auto& job:jobs) {
            if (job.at("rib")!=main || (mainSide && job.at("side")!=mainSide)) continue;
            const auto& parts=job.at("segments");
            for (size_t j=1;j<parts.size();++j) {
                int l=parts[j-1].get<int>()-1,r=parts[j].get<int>()-1;
                if (!rows[l].value("has_path",true) || !rows[r].value("has_path",true)) continue;
                const V a=vec(lines[l].end),b=vec(lines[r].start);
                double distance=std::max((a-center).norm(),(b-center).norm());
                if (distance>cfg.junctionGuard+cfg.maxWidth || distance>=best) continue;
                m[0]=l; m[1]=r; axis=vec(job.at("axis")); best=distance;
            }
        }
        if (m[0]<0) continue;
        if (axis.dot(vec(first.at("xy"))-vec(second.at("xy")))>0) std::swap(pair[0],pair[1]);
        int arm[2]={-1,-1};
        bool head[2]={};
        V direction=V::Zero();
        for (int k=0;k<2;++k) {
            const V target=vec(pair[k]->at("xy"));
            double distance=cfg.junctionGuard+1e-6;
            for (const auto& job:jobs) {
                if (job.at("rib")!=branch || job.at("side")!=pair[k]->at("side")) continue;
                for (const auto& part:job.at("segments")) {
                    int id=part.get<int>()-1;
                    if (!rows[id].value("has_path",true) || rows[id].contains("merged_into")) continue;
                    const double a=(vec(lines[id].start)-target).norm(),b=(vec(lines[id].end)-target).norm();
                    if (std::min(a,b)>=distance) continue;
                    arm[k]=id;head[k]=a<b;distance=std::min(a,b);direction=vec(job.at("axis"));
                }
            }
        }
        if (arm[0]<0 || arm[1]<0) continue;
        // 近似垂直接头沿支板同一截面收口。斜交时保留主面真实方向。
        V n=left(axis);
        if (std::abs(n.dot(direction))>=std::cos(cfg.parallelDegrees*M_PI/180)) n=direction;
        const V anchor=(vec(lines[m[0]].end)+vec(lines[m[1]].start))*.5;
        V contact[2];
        bool ok=true;
        for (int k=0;k<2;++k) {
            const auto& line=lines[arm[k]];
            const V a=vec(line.start),b=vec(line.end),d=(b-a).normalized();
            if (std::abs(d.dot(n))<std::sin(cfg.minBranchDegrees*M_PI/180)) {ok=false;break;}
            const V p=a+d*(n.dot(anchor-a)/n.dot(d));
            const V tip=k?vec(lines[m[k]].start):vec(lines[m[k]].end);
            const V other=k?vec(lines[m[k]].end):vec(lines[m[k]].start);
            const V face=(tip-other).normalized();
            if ((p-tip).norm()>cfg.junctionGuard || (p-(head[k]?a:b)).norm()>cfg.junctionGuard ||
                (p-vec(pair[k]->at("xy"))).norm()>cfg.junctionGuard ||
                std::abs(left(face).dot(p-tip))>cfg.lineTolerance ||
                face.dot(p-other)<=cfg.gap || d.dot(head[k]?b-p:p-a)<=cfg.gap ||
                rows[m[k]].value("contact_endpoints",J::object()).contains(k?"start":"end") ||
                rows[arm[k]].value("contact_endpoints",J::object()).contains(head[k]?"start":"end")) {ok=false;break;}
            contact[k]=p;
        }
        if (!ok) continue;
        const double width=axis.dot(contact[1]-contact[0]);
        if (width<cfg.minWidth || width>2*cfg.maxWidth) continue;
        for (int k=0;k<2;++k) {
            auto& t=*pair[k];
            const V p=contact[k];
            const int joint=t.at("joint_id");
            put(m[k],k==1,p,joint);
            put(arm[k],head[k],p,joint);
            t["before_alignment"]=t.at("xy");
            t["xy"]=xy(p);
            t["ribs"][0]=main;
            t["flat_ids"]={rows[m[k]].at("seam_id"),rows[arm[k]].at("seam_id")};
            t["contact_normal"]=xy(n);
            if (t.contains("offset_from")) t["offset_from"]=xy(contact[1-k]);
            if (t.at("has_path").get<bool>()) {
                const V along=(vec(lines[arm[k]].center())-p).normalized();
                const V out=(p-contact[1-k]).normalized();
                t["flank_xy"]=xy(p+cfg.approachOffset*(along+out).normalized());
            }
            for (auto& item:g.at("pending"))
                if (item.value("observation",0)==t.at("id")) item["xy"]=xy(p);
        }
    }
    // 未收口的交接只关联已有几何。延长线交点可作示意，不能把它写成实焊端点。
    for (auto& t:tasks) {
        if (t.contains("flat_ids")) continue;
        const V p=vec(t.at("xy"));
        J support=J::array();
        for (const auto& rib:t.at("ribs")) {
            int match=0;
            double best=cfg.jointSearch;
            auto consider=[&](V a,V b,int id) {
                const V u=(b-a).normalized();
                if (std::abs(left(u).dot(p-a))>1e-5) return;
                const double gap=std::max({0.,u.dot(a-p),u.dot(p-b)});
                if (gap<best) {best=gap;match=id;}
            };
            for (const auto& row:rows) {
                if (row.at("rib")!=rib || row.contains("merged_into")) continue;
                if (row.contains("span_ids")) {
                    int k=0;
                    for (const auto& span:row.at("proposed_spans"))
                        consider(vec(span.at("from")),vec(span.at("to")),row.at("span_ids").at(k++));
                } else if (row.contains("seam_id"))
                    consider(vec(row.at("start")),vec(row.at("end")),row.at("seam_id"));
            }
            if (match) support.push_back(match);
        }
        if (support.size()==2 && support[0]!=support[1]) t["support_ids"]=support;
    }
    for (auto& job:jobs) {
        const auto& ids=job.at("segments");
        job["start"]=rows.at(ids.front().get<int>()-1).at("start");
        job["end"]=rows.at(ids.back().get<int>()-1).at("end");
    }
}

// 交点收口后再查找端部重复轮廓。只处理没有独立交接、没有实测对侧的单段，
// 整条焊缝和配对面都以已核定的角点为界，短段不能用来延长它们。
void mergeContactFragments(Result& result,const Policy& cfg,const std::set<int>& unpaired)
{
    auto& g=result.graph;
    auto& rows=g.at("seams");
    auto& jobs=g.at("straight_jobs");
    const auto& lines=result.seams;
    const auto& edges=g.at("edges");
    std::map<int,int> byNumber;
    std::map<int,Ids> byRib;
    std::set<int> connected;
    for (int i=0;i<int(rows.size());++i) {
        const auto& row=rows[i];
        if (row.contains("merged_into") || !row.contains("seam_id")) continue;
        byNumber[row.at("seam_id")]=i;
        byRib[row.at("rib")].push_back(i);
    }
    for (const auto& joint:g.at("vertical_tasks"))
        for (const auto& rib:joint.at("ribs")) connected.insert(rib.get<int>());
    const double parallel=std::cos(cfg.parallelDegrees*M_PI/180);
    std::set<int> removed;
    for (const int rib:unpaired) {
        if (connected.count(rib) || !byRib.count(rib)) continue;
        const auto& ids=byRib.at(rib);
        if (ids.size()>2) continue;
        const int id=ids.front();
        const auto& row=rows[id];
        if (!row.contains("edge") || row.contains("offset_mm") || row.contains("arc_link") ||
            row.contains("reconstruction") || row.contains("contact_endpoints") ||
            row.contains("projection_joins") || !row.value("has_path",true)) continue;
        if (ids.size()==2 && rows[ids.back()].value("offset_sources",J::array())!=J::array({id+1})) continue;
        const auto& part=lines[id];
        const auto& face=edges.at(row.at("edge").get<int>()).at("face");
        const V a=vec(part.start),b=vec(part.end),u=(b-a).normalized();
        int target=-1,opposite=-1;
        double best=1e30,overrun=0;
        bool ambiguous=false;
        for (const auto& t:g.at("vertical_tasks")) {
            if (!t.contains("flat_ids") || !t.at("mate").get<int>()) continue;
            const auto& mate=g.at("vertical_tasks").at(t.at("mate").get<int>()-1);
            if (!mate.contains("flat_ids")) continue;
            const int k=byNumber.at(t.at("flat_ids")[1]),other=byNumber.at(mate.at("flat_ids")[1]);
            const auto& host=lines[k];
            if (host.rib.id==rib || host.rib.id!=lines[other].rib.id ||
                host.rib.side*lines[other].rib.side!=-1 || rows[k].contains("offset_mm") ||
                rows[other].contains("offset_mm") || !rows[k].contains("edge") ||
                !rows[other].contains("edge") || part.length>host.length*(1-cfg.minOverlap)) continue;
            const V p=vec(t.at("xy")),d=(vec(host.center())-p).normalized(),n=left(d);
            if (std::abs(d.dot(u))<parallel) continue;
            const double lo=std::min(d.dot(a-p),d.dot(b-p)),hi=std::max(d.dot(a-p),d.dot(b-p));
            if (lo>cfg.junctionGuard || lo < -cfg.junctionTolerance || hi>host.length ||
                hi-std::max(lo,0.)<cfg.minOverlap*part.length) continue;
            const double width=n.dot(vec(mate.at("xy"))-p);
            const double ra=n.dot(a-p),rb=n.dot(b-p);
            const double error=std::max(std::abs(ra),std::abs(rb));
            if (error>cfg.lineTolerance) {
                // 上缘外翻时，短边可位于接触面外约一个实测板厚。越过角点，或虽未越过
                // 角点但整条实测高度都高于主面上缘（高位离群点带）时才合并；普通平行
                // 筋板以及有独立立面的边仍可选择。
                const auto& hostFace=edges.at(rows[k].at("edge").get<int>()).at("face");
                const double low=face.value("height_p05_mm",0.),high=face.value("height_p95_mm",0.);
                const double hostTop=hostFace.value("height_p95_mm",0.);
                if ((lo>=0 && low<hostTop) || std::abs(width)<cfg.minWidth || std::abs(width)>cfg.maxWidth ||
                    std::max(std::abs(ra+width),std::abs(rb+width))>cfg.lineTolerance ||
                    !hostFace.value("supported",false) || low<hostTop-cfg.faceMinHeight ||
                    high-low>2*cfg.faceMinHeight) continue;
            }
            if (target>=0 && target!=k && std::abs(error-best)<cfg.lineTolerance) ambiguous=true;
            if (error<best) {best=error;target=k;opposite=other;overrun=std::max(0.,-lo);}
        }
        if (target<0 || ambiguous) continue;
        for (int i:ids) {
            auto& fragment=rows[i];
            int owner=target;
            if (i!=id) {
                const auto& back=lines[opposite];
                const V normal=left(vec(back.direction()).normalized());
                if (std::max(std::abs(normal.dot(vec(lines[i].start)-vec(back.start))),
                             std::abs(normal.dot(vec(lines[i].end)-vec(back.start))))<=cfg.lineTolerance)
                    owner=opposite;
            }
            fragment["merged_into"]=rows[owner].at("seam_id");
            fragment["has_path"]=false;
            fragment.erase("covered_by");
            rows[owner]["merged_fragments"].push_back(fragment.at("seam_id"));
            g["contact_fragments"].push_back({{"seam_id",fragment.at("seam_id")},{"target",fragment.at("merged_into")},
                {"source",row.at("seam_id")},{"source_overrun_mm",overrun},{"derived",i!=id}});
        }
        removed.insert(rib);
    }
    if (removed.empty()) return;
    jobs.erase(std::remove_if(jobs.begin(),jobs.end(),[&](const J& job) {
        return removed.count(job.at("rib").get<int>());
    }),jobs.end());
    auto& pending=g.at("pending");
    pending.erase(std::remove_if(pending.begin(),pending.end(),[&](const J& item) {
        return item.at("reason")=="opposite_face_unobserved" && removed.count(item.at("rib_id").get<int>());
    }),pending.end());
}
} // namespace

void completeVerticalJobs(const Scene&,Result&,const Policy&);
void syncVerticalPaths(const Scene&,Result&);

void prepareStraightJobs(const Scene& scene,Result& result,const Policy& cfg)
{
    auto& g=result.graph;
    if (!g.contains("vertical_tasks") || g.contains("straight_jobs")) return;
    if (!std::isfinite(cfg.missingWidth) || cfg.missingWidth<0 || cfg.sidePitch<=0)
        throw std::invalid_argument("板厚或采样间距无效");
    auto& lines=result.seams;
    auto& rows=g.at("seams");
    auto& jobs=g["straight_jobs"]=J::array();
    g["missing_width_mm"]=cfg.missingWidth;
    std::map<int,std::map<int,Ids>> ribs;
    V center=V::Zero();
    for (int i=0;i<int(lines.size());++i) {
        auto& row=rows.at(i);
        row["source_label"]=std::to_string(i+1);
        center+=vec(lines[i].center());
        if (row.contains("arc_link")) continue;
        ribs[lines[i].rib.id][lines[i].rib.side].push_back(i);
    }
    if (!lines.empty()) center/=double(lines.size());
    std::set<int> missing;
    for (const auto& t:g.at("pending")) if (t.at("reason")=="opposite_face_unobserved")
        missing.insert(t.at("rib_id").get<int>());
    std::set<int> replaced;
    for (auto& [rib,sides]:ribs) {
        // 以有分段的一面为母线。无分段时沿长边方向取两侧的总范围，避免裁短实测边。
        auto extent=[&](const Ids& ids) {
            const V d=vec(lines[ids.front()].direction()).normalized();
            double lo=1e30,hi=-1e30;
            for (int id:ids) for (auto p:{lines[id].start,lines[id].end}) {
                lo=std::min(lo,d.dot(vec(p)));
                hi=std::max(hi,d.dot(vec(p)));
            }
            return hi-lo;
        };
        auto split=[&](const Ids& ids) {
            return ids.size()>1 || rows[ids.front()].contains("proposed_spans");
        };
        const Ids* reference=&sides.begin()->second;
        for (const auto& [side,ids]:sides)
            if ((split(ids) && !split(*reference)) ||
                (split(ids)==split(*reference) && extent(ids)>extent(*reference))) reference=&ids;
        const V axis=vec(lines[reference->front()].direction()).normalized();
        for (auto& [side,ids]:sides) {
            for (int i:ids) {
                auto& e=lines[i];
                if (vec(e.direction()).dot(axis)<0) endpoints(e,vec(e.end),vec(e.start));
            }
            std::sort(ids.begin(),ids.end(),[&](int i,int j){
                return axis.dot(vec(lines[i].start))<axis.dot(vec(lines[j].start));
            });
        }
        V start=vec(lines[reference->front()].start),end=vec(lines[reference->back()].end);
        const V d=(end-start).normalized();
        if (!split(*reference)) {
            for (const auto& [side,ids]:sides) {
                const double lo=d.dot(vec(lines[ids.front()].start)-start);
                const double hi=d.dot(vec(lines[ids.back()].end)-end);
                if (lo<0) start+=lo*d;
                if (hi>0) end+=hi*d;
            }
        }
        for (const auto& [side,ids]:sides) {
            // 仅校正两端，内部分段点、接触面和原有断口不动。沿本侧直线求交，保留实测宽度。
            const int first=ids.front(),last=ids.back();
            auto align=[&](int id,bool head,V anchor) {
                auto& e=lines[id];
                const V a=vec(e.start),b=vec(e.end),u=(b-a).normalized();
                const double denom=d.dot(u);
                if (denom<std::cos(cfg.parallelDegrees*M_PI/180)) return;
                const V p=head?a:b;
                const V q=p+u*((anchor-p).dot(d)/denom);
                if ((q-p).norm()<1e-6 || (head?b-q:q-a).dot(d)<=0) return;
                auto& row=rows.at(id);
                row["alignment"][head?"start":"end"]={{"observed",xy(p)},{"aligned",xy(q)}};
                endpoints(e,head?q:a,head?b:q);
                e.rib.review=true;
            };
            if (&ids!=reference || !split(*reference)) {
                align(first,true,start);
                align(last,false,end);
            }
            const auto base=std::to_string(*std::min_element(ids.begin(),ids.end())+1);
            J parts=J::array();
            int k=0;
            for (int i:ids) {
                auto& row=rows.at(i);
                const auto& line=lines[i];
                row["start"]=xy(vec(line.start));
                row["end"]=xy(vec(line.end));
                row["requires_review"]=line.rib.review;
                row["source_label"]=ids.size()>1?base+"-"+std::to_string(++k):base;
                parts.push_back(i+1);
            }
            jobs.push_back({{"rib",rib},{"side",side},{"segments",parts},{"axis",xy(d)},
                {"start",rows.at(first).at("start")},{"end",rows.at(last).at("end")}});
        }
        if (cfg.missingWidth<=0 || !missing.count(rib) || sides.size()!=1) continue;
        // 只对工艺上需要双面焊的缺测侧补一条背面。交接面切分不复制到背面。
        std::string basis;
        const int sign=offsetSign(scene,g,rib,start,end,center,cfg,basis);
        const V shift=left(d)*(sign*cfg.missingWidth);
        const int id=int(lines.size())+1;
        Line other;
        endpoints(other,start+shift,end+shift);
        other.rib={rib,sign,true};
        J sources=J::array();
        for (int i:*reference) {
            lines[i].rib.side=-sign;
            rows[i]["side"]=-sign;
            sources.push_back(i+1);
        }
        jobs.back()["side"]=-sign;
        const auto label="R"+std::to_string(rib);
        lines.push_back(std::move(other));
        rows.push_back({{"id",id},{"rib",rib},{"side",sign},{"source_label",label},{"requires_review",true},
            {"start",xy(start+shift)},{"end",xy(end+shift)},{"offset_sources",sources},
            {"offset_mm",cfg.missingWidth},{"offset_vector",xy(shift)},{"offset_basis",basis}});
        jobs.push_back({{"rib",rib},{"side",sign},{"segments",{id}},{"axis",xy(d)},
            {"start",xy(start+shift)},{"end",xy(end+shift)},{"inferred",true}});
        replaced.insert(rib);
    }
    auto& pending=g.at("pending");
    pending.erase(std::remove_if(pending.begin(),pending.end(),[&](const J& t) {
        return t.at("reason")=="opposite_face_unobserved" && replaced.count(t.at("rib_id").get<int>());
    }),pending.end());
    if (cfg.missingWidth>0) completeVerticalJobs(scene,result,cfg);
    // 先对全部候选编号，过滤、选择子集及路径重排均不改变 seam_id。
    int serial=0;
    for (auto& row:rows) {
        if (!row.value("has_path",true) && row.contains("proposed_spans") && !row.at("proposed_spans").empty()) {
            for (size_t k=0;k<row.at("proposed_spans").size();++k) row["span_ids"].push_back(++serial);
        } else row["seam_id"]=++serial;
    }
    if (cfg.missingWidth>0) reconcileRims(scene,result,cfg);
    alignContacts(result,cfg);
    mergeContactFragments(result,cfg,missing);
    // 端部延长、整侧偏置后复查重合区。两项仍可分别勾选，只有同时勾选时才去重。
    // 以两条有限线段的共同区间比较首尾法向距离，避免把相交线或筋板两侧合并。
    for (int i=0;i<int(lines.size());++i) {
        const auto& e=lines[i];
        const V p=vec(e.start),u=vec(e.direction()).normalized(),n=left(u);
        for (int j=0;j<int(lines.size());++j) {
            const auto& other=lines[j];
            if (other.rib.id==e.rib.id || other.length<e.length || (other.length==e.length && j>=i) ||
                !rows[j].value("has_path",true) || !rows[i].value("has_path",true)) continue;
            if (!rows[i].contains("offset_mm") && !rows[j].contains("offset_mm") &&
                !rows[i].contains("alignment") && !rows[j].contains("alignment")) continue;
            const V q=vec(other.start),v=vec(other.direction()).normalized();
            if (std::abs(u.dot(v))<std::cos(cfg.parallelDegrees*M_PI/180)) continue;
            const double a=u.dot(q-p),b=u.dot(vec(other.end)-p);
            const double lo=std::max(0.,std::min(a,b)),hi=std::min(e.length,std::max(a,b));
            if (hi-lo<cfg.minOverlap*e.length || e.length-(hi-lo)>2*cfg.junctionTolerance) continue;
            auto gap=[&](double t){return std::abs(n.dot(q-p+v*((t-a)/u.dot(v))));};
            if (std::max(gap(lo),gap(hi))>cfg.lineTolerance) continue;
            rows[i]["covered_by"].push_back(j+1);
        }
    }
    prepareArcJobs(result,cfg,serial);
    fitBaseSurface(scene,result,cfg);
    syncVerticalPaths(scene,result);
    auto& vertical=g.at("vertical_tasks");
    for (auto& task:vertical) task["seam_id"]=++serial;
    for (auto& t:pending) {
        if (t.contains("observation")) t["seam_id"]=vertical.at(t.at("observation").get<int>()-1).at("seam_id");
        else if (t.at("reason")=="opposite_face_unobserved" || t.at("reason")=="opposite_contact_unobserved")
            t["seam_id"]=++serial;
    }
}
}
