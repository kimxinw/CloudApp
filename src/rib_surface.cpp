#include "rib_topology.h"
#include <algorithm>
#include <cmath>
#include <map>
#include <stdexcept>

namespace rib {
using Json=nlohmann::json;
using Sample=Eigen::Vector3d;
namespace {
struct Estimate {
    double h=0;
    int cells=0;
    bool local=false;
};
struct Cell {
    std::vector<Sample> points;
    bool wall=false;
};
double median(std::vector<double>& values)
{
    auto m=values.begin()+values.size()/2;
    std::nth_element(values.begin(),m,values.end());
    return *m;
}
}

// 对齐平面中使用 h=z0-z。每个有效网格只投一票，避免密集的筋板侧壁拉偏局部底板。
struct BaseSurface {
    Policy cfg;
    std::vector<Sample> samples;
    BaseSurface(const Scene& scene,const Policy& policy):cfg(policy)
    {
        if (!(cfg.baseBand>0 && cfg.baseCell>0 && cfg.baseRadius>0 && cfg.baseNearest>0 &&
              cfg.baseResidual>0 && cfg.baseSlope>0 && cfg.baseMinCells>=3))
            throw std::invalid_argument("底板局部拟合参数无效");
        std::map<std::pair<int,int>,Cell> bins;
        for (const auto& p:scene.aligned) {
            if (!p.getVector3fMap().allFinite()) continue;
            const double h=double(scene.z0)-p.z;
            if (h< -cfg.baseBand) continue;
            auto& bin=bins[{int(std::floor(p.x/cfg.baseCell)),int(std::floor(p.y/cfg.baseCell))}];
            if (h>cfg.baseBand) bin.wall=true;
            else bin.points.emplace_back(p.x,p.y,h);
        }
        for (auto& entry:bins) {
            auto& pts=entry.second.points;
            if (entry.second.wall || pts.size()<size_t(std::max(3,cfg.minNeighbours))) continue;
            std::sort(pts.begin(),pts.end(),[](const Sample& a,const Sample& b){return a.z()<b.z();});
            if (pts[3*pts.size()/4].z()-pts[pts.size()/4].z()>cfg.baseResidual) continue;
            Sample mean=Sample::Zero();
            for (const auto& p:pts) mean+=p;
            mean/=double(pts.size());
            mean.z()=pts[pts.size()/2].z();
            samples.push_back(mean);
        }
    }

    Estimate at(Point2D q) const
    {
        std::vector<Sample> points;
        for (const auto& s:samples) {
            const double x=s.x()-q.x,y=s.y()-q.y;
            if (x*x+y*y<=cfg.baseRadius*cfg.baseRadius) points.emplace_back(x,y,s.z());
        }
        const int count=int(points.size());
        if (count<cfg.baseMinCells) return {0,count,false};

        // 中位数初始化，逐轮按残差剔除异常网格。矩阵在查询点附近中心化，避免大坐标病态。
        std::vector<double> values;
        for (const auto& p:points) values.push_back(p.z());
        Eigen::Vector2d slope=Eigen::Vector2d::Zero();
        double height=median(values);
        int accepted=0;
        for (int pass=0;pass<4;++pass) {
            values.clear();
            for (const auto& p:points) values.push_back(std::abs(p.z()-height-slope.dot(p.head<2>())));
            const double gate=pass==3?cfg.baseResidual:std::max(cfg.baseResidual,2.5*median(values));
            Eigen::Vector3d sum=Sample::Zero();
            Eigen::Matrix2d xx=Eigen::Matrix2d::Zero();
            Eigen::Vector2d xh=Eigen::Vector2d::Zero();
            double nearest=cfg.baseRadius*cfg.baseRadius;
            accepted=0;
            for (const auto& p:points) {
                const auto xy=p.head<2>();
                if (std::abs(p.z()-height-slope.dot(xy))>gate) continue;
                sum+=p;
                xx+=xy*xy.transpose();
                xh+=xy*p.z();
                nearest=std::min(nearest,xy.squaredNorm());
                ++accepted;
            }
            if (accepted<cfg.baseMinCells || accepted*5<count*3 ||
                nearest>cfg.baseNearest*cfg.baseNearest) return {0,accepted,false};
            const Sample mean=sum/accepted;
            const auto m=mean.head<2>();
            const Eigen::Matrix2d cov=xx/accepted-m*m.transpose();
            const double width2=(cov.trace()-std::hypot(cov(0,0)-cov(1,1),2*cov(0,1)))*.5;
            if (width2<cfg.baseCell*cfg.baseCell) return {0,accepted,false};
            slope=cov.inverse()*(xh/accepted-m*mean.z());
            height=mean.z()-slope.dot(m);
        }
        if (!std::isfinite(height) || std::abs(height)>cfg.baseBand || slope.norm()>cfg.baseSlope)
            return {0,accepted,false};
        return {height,accepted,true};
    }
};

void fitBaseSurface(const Scene& scene,Result& result,const Policy& cfg)
{
    result.baseSurface=std::make_shared<BaseSurface>(scene,cfg);
    const auto& base=*result.baseSurface;
    auto& g=result.graph;
    g["base_surface"]={{"frame","aligned_xy"},{"reference_z_mm",scene.z0},{"cells",base.samples.size()},
        {"cell_mm",cfg.baseCell},{"radius_mm",cfg.baseRadius},{"band_mm",cfg.baseBand},
        {"nearest_mm",cfg.baseNearest},{"min_cells",cfg.baseMinCells},{"residual_mm",cfg.baseResidual},
        {"max_slope",cfg.baseSlope}};
    auto record=[&](Json& row,Point2D p,Point2D q) {
        const auto a=base.at(p),b=base.at(q);
        row["base_height_mm"]={a.h,b.h};
        row["local_base"]={a.local,b.local};
        row["base_cells"]={a.cells,b.cells};
    };
    for (int i=0;i<int(result.seams.size());++i) {
        auto& row=g.at("seams").at(i);
        if (!row.value("has_path",true) || row.contains("merged_into")) continue;
        auto& e=result.seams[i];
        record(row,e.start,e.end);
        e.startHeight=row.at("base_height_mm")[0];
        e.endHeight=row.at("base_height_mm")[1];
    }
    for (int i=0;i<int(result.arcJobs.size());++i) {
        const auto& c=result.arcJobs[i].curve;
        record(g.at("arc_jobs")[i],c.getPointAtAngle(c.start_angle),c.getPointAtAngle(c.end_angle));
    }
    // 只下延已确定的交接立焊。缺测或只有延长线交点的任务仍须补测。
    for (auto& t:g.at("vertical_tasks")) {
        if (!t.at("has_path").get<bool>() || !t.contains("flat_ids")) continue;
        const auto& xy=t.at("xy");
        const auto h=base.at({xy[0].get<double>(),xy[1].get<double>()});
        auto& limits=t.at("height_mm");
        if (limits[1].get<double>()-h.h<cfg.minVerticalSpan) continue;
        t["observed_height_mm"]=limits;
        limits[0]=h.h;
        t["base_contact"]=true;
        t["local_base"]=h.local;
        t["base_cells"]=h.cells;
    }
}

// 起、中、终点只沿底板法向修正。再由这三个实际点求空间外接圆，保证弧心、半径和切向一致。
void correctArcHeight(const Result& result,const Arc2D& curve,double lo,double hi,
                      const Eigen::Matrix3d& toCamera,double z0,Json& step)
{
    if (!result.baseSurface) return;
    auto& heights=step["base_height_mm"]=Json::array();
    auto& local=step["local_base"]=Json::array();
    auto sample=[&](double t) {
        Point2D p=curve.getPointAtAngle(t);
        const auto fit=result.baseSurface->at(p);
        heights.push_back(fit.h);
        local.push_back(fit.local);
        return Sample(p.x,p.y,z0-fit.h);
    };
    const Sample a=sample(lo),m=sample(.5*(lo+hi)),b=sample(hi);
    if (a.z()==z0 && m.z()==z0 && b.z()==z0 && step.contains("center_point")) return;
    const Sample u=m-a,v=b-a,n=u.cross(v);
    if (n.squaredNorm()<1e-14) throw std::runtime_error("圆弧插补点退化");
    const Sample c=a+(u.squaredNorm()*v.cross(n)+v.squaredNorm()*n.cross(u))/(2*n.squaredNorm());
    auto camera=[&](const Sample& p) {
        const Sample q=toCamera*p;
        return Json::array({q.x(),q.y(),q.z()});
    };
    step["start_point"]=camera(a);
    step["middle_point"]=camera(m);
    step["end_point"]=camera(b);
    step["center_point"]=camera(c);
    step["radius"]=(a-c).norm();
    step["sweep_rad"]=2*std::atan2(n.norm(),(m-a).dot(b-m));
}
}
