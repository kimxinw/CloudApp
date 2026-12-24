#pragma once
#include "Robot_Datatype.h"
#include <array>
#include <cmath>
#include <vector>

// 定义焊缝路径结构体
struct SeamPath {
    int seam_id{};
    std::vector<double> start_point;  // [x, y, z]
    std::vector<double> end_point;    // [x, y, z]
    std::vector<double> direction;    // [dx, dy, dz]
    std::vector<int> weld_position;       // ✅
    std::vector<float> angle_deg;         // ✅
    std::vector<int> start_angle;         // ✅
    std::vector<int> end_angle;
};

// 预检和下发必须使用同一组点及外部轴。沿用现场 WELDSEAM / WELDSEAM_L 的变量约定。
struct WeldTarget {
    int number;
    RPY pose{};
    std::array<float,6> axes{};
};

inline std::array<WeldTarget,5> weldTargets(const SeamPath& seam)
{
    std::array<WeldTarget,5> targets{};
    auto put=[&](int n,RPY pose,float axisY) {
        targets[n%10]={n,pose,{400.f-axisY,284.358f,0,0,0,0}};
    };
    const auto& a=seam.start_point;
    const auto& b=seam.end_point;
    const auto& d=seam.direction;
    const double degrees=180.0/std::acos(-1.);
    if (seam.weld_position[0]==0) {
        // 旧平焊作业从文件终点进枪，P12、P14 分别沿用 P11、P13 的外部轴。
        float yaw=float(std::atan2(-d[1],-d[0])*degrees);
        if (yaw<0) yaw+=360;
        auto pose=[&](double x,double y,double z) {
            return RPY{float(x),float(y),float(z),-45,-6,yaw,0};
        };
        auto p11=pose(b[0]+20*d[1],b[1]-20*d[0],b[2]+130);
        auto p10=pose(p11.px-40*d[0],p11.py-40*d[1],p11.pz);
        auto p12=pose(p11.px+100*d[0],p11.py+100*d[1],p11.pz);
        auto p13=pose(a[0],a[1],a[2]+40);
        auto p14=pose(a[0]+20*d[1],a[1]-20*d[0],a[2]+200);
        put(10,p10,p10.py);
        put(11,p11,p11.py);
        put(12,p12,p11.py);
        put(13,p13,p13.py);
        put(14,p14,p13.py);
    } else {
        const float angle=seam.angle_deg[0];
        const double rad=angle/degrees;
        const double dx=-std::cos(rad),dy=-std::sin(rad);
        const int yaw=int(angle);
        const bool turn=(yaw>90 && yaw<=180) || (yaw>-180 && yaw<=-90);
        auto position=[&](int n,int kx,int ky,int height,float rz) {
            RPY pose{float(a[0]+ky*dy),float(a[1]-kx*dx),float(a[2]+height),-45,0,rz,0};
            put(n,pose,pose.py);
        };
        position(20,20,20,200,angle);
        position(21,15,15,100,angle+45);
        position(22,turn?40:15,turn?15:40,100,angle+45);
        position(23,turn?20:150,turn?150:20,100,angle-45);
        position(24,turn?20:180,turn?180:20,100,angle-45);
    }
    return targets;
}


// 整批预检完成后才交给写入环节。调用者注入控制器查询，离线回归无需连接 SDK。
using WeldBatch=std::vector<std::array<WeldTarget,5>>;
template<class Check>
bool prepareWeldBatch(const std::vector<SeamPath>& paths,WeldBatch& ready,Check check)
{
    ready.clear();
    WeldBatch pending;
    for (const auto& seam:paths) {
        if (seam.weld_position.size()!=1 || (seam.weld_position[0]!=0 && seam.weld_position[0]!=1) ||
            seam.start_point.size()!=3 || seam.end_point.size()!=3 || seam.direction.size()!=3 ||
            seam.angle_deg.size()!=1 || !std::isfinite(seam.angle_deg[0]) || std::abs(seam.angle_deg[0])>360.001)
            return false;
        pending.push_back(weldTargets(seam));
        for (const auto& t:pending.back()) {
            const auto& p=t.pose;
            for (float v:{p.px,p.py,p.pz,p.rx,p.ry,p.rz,t.axes[0],t.axes[1]})
                if (!std::isfinite(v)) return false;
            if (!check(seam.seam_id,t)) return false;
        }
    }
    ready.swap(pending);
    return !ready.empty();
}
