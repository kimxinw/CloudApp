#include "rib_topology.h"

namespace rib {
// 轮廓提取已在投影平面完成连通性检查。保留原角域及几何来源，
// 选侧后若能拟合宽点带，使用独立的推算路径替换原轮廓。
void projectArcContours(Result& result)
{
    result.inferred.assign(result.arcs.size(),{});
    for (size_t i=0;i<result.arcs.size();++i) {
        auto& arc=result.arcs[i];
        auto& row=result.graph.at("arcs").at(i);
        const auto& c=arc.arc;
        arc.contourArcs={c};
        row["status"]="projected_contour";
        row["projection"]={{"method","projected_contour"},{"inliers",arc.inlier_indices.size()}};
        row["intervals"]=nlohmann::json::array({{
            {"from_rad",c.start_angle},{"to_rad",c.end_angle},{"center",{c.cx,c.cy}},
            {"radius",c.radius},{"start_rad",c.start_angle},{"end_rad",c.end_angle}
        }});
    }
}
}
