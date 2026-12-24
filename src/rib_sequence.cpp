#include "rib_topology.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <numeric>
#include <set>
#include <tuple>

namespace rib {
namespace {
using Json=nlohmann::json;
using Point=Eigen::Vector3d;
using Order=std::vector<int>;
Point point(const Json& v)
{
    if (!v.is_array() || v.size()!=3) throw std::invalid_argument("路径点必须为三维");
    Point p(v[0].get<double>(),v[1].get<double>(),v[2].get<double>());
    if (!p.allFinite()) throw std::invalid_argument("路径点无效");
    return p;
}

// 同一交点、同板同侧分段、有向相切链各自作为不可拆开的组。只换组序，不改焊接方向。
struct Group {
    int phase,id,side;
    Order rows;
    Point in=Point::Zero(),out=Point::Zero(),mid=Point::Zero();
};
// 相切关系来自提取拓扑，仍要求实际选中的前一段终点靠近后一段起点。
// 只连接已有编号，不跨过未选的直边或弧段。闭环从转移代价最大的接缝断开。
void joinContours(std::vector<Group>& groups,const Json& path,double tolerance)
{
    struct Link {int from,to;double gap;};
    std::vector<Link> links;
    const int n=int(groups.size());
    for (int i=0;i<n;++i) for (int j=0;j<n;++j) {
        if (i==j || !groups[i].phase || !groups[j].phase) continue;
        const auto& a=path[groups[i].rows.back()];
        const auto& b=path[groups[j].rows.front()];
        if ((a.at("type")=="arc")==(b.at("type")=="arc")) continue;
        const auto& line=a.at("type")=="flat"?a:b;
        const auto& arc=a.at("type")=="arc"?a:b;
        if (!line.contains("arc_link")) continue;
        const auto& ids=line.at("arc_link");
        if (std::find(ids.begin(),ids.end(),arc.at("arc_id"))==ids.end()) continue;
        const double gap=(point(a.at("end_point"))-point(b.at("start_point"))).norm();
        if (gap<=tolerance) links.push_back({i,j,gap});
    }
    std::stable_sort(links.begin(),links.end(),[](const Link& a,const Link& b){return a.gap<b.gap;});
    Order next(n,-1),prev(n,-1);
    for (const auto& l:links) if (next[l.from]<0 && prev[l.to]<0) {
        next[l.from]=l.to;
        prev[l.to]=l.from;
    }
    std::vector<Group> joined;
    std::vector<bool> used(n,false);
    auto chain=[&](int head) {
        Group group=groups[head];
        used[head]=true;
        for (int i=next[head];i>=0 && !used[i];i=next[i]) {
            group.rows.insert(group.rows.end(),groups[i].rows.begin(),groups[i].rows.end());
            group.side=0;
            used[i]=true;
        }
        joined.push_back(std::move(group));
    };
    for (int i=0;i<n;++i) if (prev[i]<0) chain(i);
    for (int i=0;i<n;++i) if (!used[i]) {
        int head=i;
        double maxGap=-1;
        for (int j=i;;j=next[j]) {
            const auto& a=path[groups[j].rows.back()];
            const auto& b=path[groups[next[j]].rows.front()];
            double gap=(point(a.at("retract_point"))-point(b.at("approach_point"))).norm();
            if (gap>maxGap) {maxGap=gap;head=next[j];}
            if (next[j]==i) break;
        }
        chain(head);
    }
    groups=std::move(joined);
}

double travel(const Json& path,const Order& rows)
{
    double total=0;
    for (size_t i=1;i<rows.size();++i) {
        const auto& s=path[rows[i]];
        if (s.at("new_interval").get<bool>())
            total+=(point(path[rows[i-1]].at("retract_point"))-point(s.at("approach_point"))).norm();
    }
    return total;
}

using Matrix=std::vector<std::vector<double>>;
double cost(const Order& order,const Matrix& edges)
{
    double total=0;
    for (size_t i=1;i<order.size();++i) total+=edges[order[i-1]][order[i]];
    return total;
}

// 小规模用状态压缩动态规划求有向开放路径。首尾自由，不计未知的机器人初始位置。
Order exact(const std::vector<Group>& g,const Matrix& edges)
{
    const int n=int(g.size()),states=1<<n;
    const double inf=std::numeric_limits<double>::infinity();
    std::vector<double> dp(states*n,inf);
    Order prev(states*n,-1);
    for (int i=0;i<n && g[i].phase==g.front().phase;++i) dp[(1<<i)*n+i]=0;
    for (int mask=1;mask<states-1;++mask) {
        int phase=0;
        for (int k=0;k<n;++k) if (!(mask&(1<<k))) {phase=g[k].phase;break;}
        for (int i=0;i<n;++i) if (std::isfinite(dp[mask*n+i])) {
            for (int j=0;j<n;++j) if (!(mask&(1<<j)) && g[j].phase==phase) {
                const int dest=(mask|(1<<j))*n+j;
                double candidate=dp[mask*n+i]+edges[i][j];
                if (candidate<dp[dest]) {dp[dest]=candidate;prev[dest]=i;}
            }
        }
    }
    Order order(n);
    int mask=states-1,last=int(std::min_element(dp.end()-n,dp.end())-(dp.end()-n));
    for (int k=n-1;k>=0;--k) {
        order[k]=last;
        const int next=prev[mask*n+last];
        mask^=1<<last;
        last=next;
    }
    return order;
}

// 大工件从多个起点构造初解，再在每个阶段内做有向插入、交换和区间逆序。
// 计算整条路线的代价，含立焊至平焊的跨阶段转移。
Order improve(const std::vector<Group>& g,const Matrix& edges,Order best)
{
    const int n=int(g.size());
    double bestCost=cost(best,edges);
    const auto consider=[&](const Order& candidate) {
        const double c=cost(candidate,edges);
        if (c+1e-7<bestCost) {bestCost=c;best=candidate;}
    };
    for (int start=0;start<std::min(n,32);++start) {
        Order candidate;
        std::vector<bool> used(n);
        for (int k=0;k<n;++k) {
            int j=-1;
            if ((k==0 || g[k-1].phase!=g[k].phase) && g[k].phase==g[start].phase) j=start;
            if (k==0 && j<0) j=0;
            if (j<0) for (int p=0;p<n;++p) if (!used[p] && g[p].phase==g[k].phase) {
                if (j<0 || edges[candidate.back()][p]<edges[candidate.back()][j]) j=p;
            }
            candidate.push_back(j);
            used[j]=true;
        }
        consider(candidate);
    }
    for (int pass=0;pass<std::min(n,48);++pass) {
        const Order old=best;
        for (int i=0;i<n;++i) for (int j=i+1;j<n && g[old[j]].phase==g[old[i]].phase;++j) {
            auto t=old;
            std::swap(t[i],t[j]);
            consider(t);
            if (j==i+1) continue;
            t=old;
            std::rotate(t.begin()+i,t.begin()+i+1,t.begin()+j+1);
            consider(t);
            t=old;
            std::rotate(t.begin()+i,t.begin()+j,t.begin()+j+1);
            consider(t);
            t=old;
            std::reverse(t.begin()+i,t.begin()+j+1);
            consider(t);
        }
        if (best==old) break;
    }
    return best;
}

// 动作使用 path 下标，重排时须同步更新。圆弧的多段插补共用同一 interval_id。
void permute(Json& plan,const Order& order)
{
    auto& path=plan.at("path");
    auto& actions=plan.at("motions");
    if (path.size()!=order.size()) throw std::invalid_argument("路径数量不匹配");
    std::vector<Json> byIndex(path.size(),Json::array());
    for (const auto& action:actions) byIndex.at(action.at("path_index").get<size_t>()).push_back(action);
    Json sorted=Json::array(),moves=Json::array();
    int interval=0;
    for (int old:order) {
        auto row=path.at(old);
        if (row.at("new_interval").get<bool>()) ++interval;
        row["interval_id"]=interval;
        for (auto& action:byIndex.at(old)) {
            action["path_index"]=sorted.size();
            moves.push_back(std::move(action));
        }
        sorted.push_back(std::move(row));
    }
    path=std::move(sorted);
    actions=std::move(moves);
}

// 只检查点云可观测的高位转移和竖直进退通道，不把焊接接触点算作碰撞。
Json clearance(const Json& path,const Scene& scene,const Policy& cfg)
{
    const Eigen::Matrix3d rot=Eigen::AngleAxisd(scene.angle,scene.axis.cast<double>().normalized()).toRotationMatrix();
    double top=scene.z0;
    for (const auto& p:scene.aligned) if (p.getVector3fMap().allFinite()) top=std::min(top,double(p.z));
    double gap=std::numeric_limits<double>::infinity();
    std::set<int> review;
    for (const auto& row:path) for (bool enter:{true,false}) {
        const char* high=enter?"approach_point":"retract_point";
        if (!row.contains(high)) continue;
        const Point a=rot*point(row.at(high));
        const Point b=rot*point(row.at(enter?"lead_in_point":"lead_out_point"));
        if (b.z()<a.z()) throw std::invalid_argument("进退枪高度异常");
        gap=std::min(gap,top-a.z());
        const double r=cfg.accessRadius;
        for (const auto& p:scene.aligned) {
            if (p.z<a.z()-r || p.z>b.z()+r || std::abs(p.x-a.x())>r || std::abs(p.y-a.y())>r) continue;
            const double dx=p.x-a.x(),dy=p.y-a.y(),dz=p.z-std::clamp(double(p.z),a.z(),b.z());
            if (dx*dx+dy*dy+dz*dz<=r*r) {review.insert(row.at("seam_id").get<int>());break;}
        }
    }
    return {{"access_review_ids",review},{"access_radius_mm",cfg.accessRadius},{"transfer_clearance_mm",gap}};
}
}

bool scheduleWelds(Json& plan,const Scene& scene,const Policy& cfg)
try {
    const auto& path=plan.at("path");
    if (!path.is_array()) return false;
    if (path.empty()) return true;
    if (scene.aligned.empty() || plan.at("frame")!="camera") return false;
    std::vector<Group> g;
    std::map<std::tuple<int,int,int>,int> groups;
    for (int i=0;i<int(path.size());++i) {
        const auto& s=path[i];
        const int phase=s.at("type")=="vertical"?0:s.at("type")=="flat"?1:s.at("type")=="arc"?2:-1;
        if (phase<0) return false;
        int id=phase==0?s.at("joint_id").get<int>():phase==1?s.at("rib_id").get<int>():-s.at("seam_id").get<int>();
        if (!id) id=-s.at("seam_id").get<int>();
        const int side=phase==1?s.at("side").get<int>():0;
        auto result=groups.emplace(std::make_tuple(phase,id,side),int(g.size()));
        if (result.second) g.push_back({phase==0?0:1,id,side,{}});
        g[result.first->second].rows.push_back(i);
    }
    std::stable_sort(g.begin(),g.end(),[](const Group& a,const Group& b){return a.phase<b.phase;});
    Order priority;
    for (const auto& group:g) priority.insert(priority.end(),group.rows.begin(),group.rows.end());
    const double baseline=travel(path,priority);
    joinContours(g,path,cfg.arcTangentWindow);
    const int n=int(g.size());
    Point low=Point::Constant(std::numeric_limits<double>::infinity()),high=-low;
    for (auto& group:g) {
        const auto& first=path[group.rows.front()];
        const auto& last=path[group.rows.back()];
        group.in=point(first.at("approach_point"));
        group.out=point(last.at("retract_point"));
        group.mid=(point(first.at("start_point"))+point(last.at("end_point")))*.5;
        low=low.cwiseMin(group.mid);
        high=high.cwiseMax(group.mid);
    }
    const Point center=(low+high)*.5;
    Matrix distance(n,std::vector<double>(n)),score=distance;
    for (int i=0;i<n;++i) for (int j=0;j<n;++j) {
        const auto& a=g[i];const auto& b=g[j];
        score[i][j]=distance[i][j]=(a.out-b.in).norm();
        if (a.phase==1 && b.phase==1) {
            // 同板两面或中心两侧的对称组优先，惩罚量有上界，不推算实际温度。
            const bool pair=a.id==b.id && a.side*b.side<0;
            if (!pair) score[i][j]+=cfg.balanceWeight*(a.mid+b.mid-2*center).norm();
        }
    }
    Order initial(n);
    std::iota(initial.begin(),initial.end(),0);
    constexpr int exactLimit=14;
    auto order=n<=exactLimit?exact(g,score):improve(g,score,initial);
    if (cost(order,distance)>cost(initial,distance)+1e-6) order=initial;
    auto stats=clearance(path,scene,cfg);
    if (stats.at("transfer_clearance_mm").get<double>()+0.01<cfg.transferClearance) return false;
    stats["method"]=n<=exactLimit?"dynamic_programming":"multi_start_local_search";
    stats["groups"]=n;
    stats["baseline_mm"]=baseline;
    stats["balance_weight"]=cfg.balanceWeight;
    Order rows;
    for (int index:order) {
        const auto& members=g[index].rows;
        rows.insert(rows.end(),members.begin(),members.end());
    }
    stats["transfer_mm"]=travel(path,rows);
    auto& chains=stats["linked_contours"]=Json::array();
    for (int index:order) {
        const auto& members=g[index].rows;
        bool arc=false,line=false;
        Order ids;
        for (int k:members) {
            arc|=path[k].at("type")=="arc";
            line|=path[k].at("type")=="flat";
            if (path[k].at("new_interval").get<bool>()) ids.push_back(path[k].at("seam_id"));
        }
        if (arc && line) chains.push_back(ids);
    }
    permute(plan,rows);
    plan["sequence"]=std::move(stats);
    return true;
} catch (const std::exception&) {return false;}

bool orderArcDetails(Json& arcs,const Json& scheduled)
try {
    if (arcs.at("path").empty()) {
        for (const auto& s:scheduled.at("path")) if (s.at("type")=="arc") return false;
        return true;
    }
    std::map<int,Order> byId;
    int i=0;
    for (const auto& s:arcs.at("path")) byId[s.at("seam_id").get<int>()].push_back(i++);
    Order rows;
    for (const auto& s:scheduled.at("path")) if (s.at("type")=="arc" && s.at("new_interval").get<bool>()) {
        const int id=s.at("seam_id");
        const auto& indices=byId.at(id);
        rows.insert(rows.end(),indices.begin(),indices.end());
        byId.erase(id);
    }
    if (!byId.empty()) return false;
    permute(arcs,rows);
    return true;
} catch (const std::exception&) {return false;}
}
