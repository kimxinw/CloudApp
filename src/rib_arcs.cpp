#include "rib_topology.h"
#include <map>
#include <array>
#include <limits>

namespace rib {
namespace {
using Json = nlohmann::json;
using P = Point2D;
constexpr double turn = 2*M_PI;
constexpr double rad = M_PI/180;
P sub(P a,P b) { return {a.x-b.x,a.y-b.y}; }
P mul(P a,double s) { return {a.x*s,a.y*s}; }
double dot(P a,P b) { return a.x*b.x+a.y*b.y; }
double norm(P a) { return std::sqrt(dot(a,a)); }
double nearAngle(double x,double reference) { return reference+std::remainder(x-reference,turn); }
double angle(P p) { return std::atan2(p.y,p.x); }
Json xy(P p) { return {p.x,p.y}; }

struct Sample {
    P p, tangent;
    bool oriented=false;
};
using Samples = std::vector<Sample>;
struct Model {
    P center;
    double radius=0, start=0, end=0, score=0;
    double length() const { return radius*(end-start); }
    double offset(P p) const { return p.distance(center)-radius; }
    double theta(P p) const { return nearAngle(angle(sub(p,center)),(start+end)/2); }
    bool contains(P p,double band,double extend=0) const {
        if (std::abs(offset(p))>band) return false;
        const double t=theta(p);
        return t>=start-extend/radius && t<=end+extend/radius;
    }
};

// 网格质心只用于几何投票。局部协方差的主方向近似轮廓切线，交叉处不强行定向。
Samples resample(const Scene& scene,const Policy& cfg)
{
    struct Cell { double x=0,y=0; int count=0; };
    std::map<std::pair<int,int>,Cell> cells;
    for (const auto& p:scene.boundary) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y)) continue;
        auto& c=cells[{int(std::floor(p.x/cfg.arcGrid)),int(std::floor(p.y/cfg.arcGrid))}];
        c.x+=p.x; c.y+=p.y; ++c.count;
    }
    Samples s;
    for (const auto& item:cells) {
        const auto& c=item.second;
        s.push_back({{c.x/c.count,c.y/c.count}});
    }
    std::sort(s.begin(),s.end(),[](const Sample& a,const Sample& b){
        return a.p.x==b.p.x ? a.p.y<b.p.y : a.p.x<b.p.x;
    });
    size_t first=0;
    for (auto& a:s) {
        const double w=cfg.arcTangentWindow*1.5;
        while (s[first].p.x<a.p.x-w) ++first;
        double x=0,y=0,xx=0,xy=0,yy=0,n=0;
        for (size_t j=first;j<s.size() && s[j].p.x<=a.p.x+w;++j) {
            P v=sub(s[j].p,a.p);
            if (dot(v,v)>w*w) continue;
            x+=v.x; y+=v.y; xx+=v.x*v.x; xy+=v.x*v.y; yy+=v.y*v.y; ++n;
        }
        if (n<4) continue;
        xx-=x*x/n; xy-=x*y/n; yy-=y*y/n;
        if (std::hypot(xx-yy,2*xy)<0.55*(xx+yy)) continue;
        const double t=0.5*std::atan2(2*xy,xx-yy);
        a.tangent={std::cos(t),std::sin(t)};
        a.oriented=true;
    }
    return s;
}

// 在局部切线的两侧按多个弦长取样。检验三处切向与半径正交，避免直线或折角成圆。
bool seed(const Sample& mid,const Sample& a,const Sample& b,const Policy& cfg,Model& m)
{
    const auto u=sub(a.p,mid.p),v=sub(b.p,mid.p);
    const double det=2*(u.x*v.y-u.y*v.x);
    if (std::abs(det)<1e-6) return false;
    const P delta((dot(u,u)*v.y-dot(v,v)*u.y)/det,(dot(v,v)*u.x-dot(u,u)*v.x)/det);
    m.radius=norm(delta);
    if (m.radius<cfg.arcMinRadius || m.radius>cfg.arcMaxRadius) return false;
    m.center={mid.p.x+delta.x,mid.p.y+delta.y};
    for (auto p:{&mid,&a,&b})
        if (std::abs(dot(p->tangent,sub(p->p,m.center)))>m.radius*std::sin(cfg.arcDirectionError*rad))
            return false;
    return true;
}

// 对环形角度排序后，从最大空白处展开。以物理弧长判断断口，跨越 ±π 不会产生假切点。
Model support(Model m,const Samples& samples,const Policy& cfg,P anchor)
{
    std::vector<double> ts;
    const double limit=std::sin(rad*cfg.arcDirectionError);
    for (const auto& p:samples) {
        const P v=sub(p.p,m.center);
        if (std::abs(v.x)>m.radius+cfg.arcBand || std::abs(v.y)>m.radius+cfg.arcBand) continue;
        const double r=norm(v);
        if (std::abs(r-m.radius)>cfg.arcBand ||
            (p.oriented && std::abs(dot(p.tangent,v))>r*limit)) continue;
        ts.push_back(angle(v));
    }
    Model best;
    if (ts.size()<8) return best;
    std::sort(ts.begin(),ts.end());
    size_t cut=0;
    double largest=turn+ts.front()-ts.back();
    for (size_t i=1;i<ts.size();++i)
        if (ts[i]-ts[i-1]>largest) { cut=i; largest=ts[i]-ts[i-1]; }
    // 每条提议只保留包含自身种子的一段，同一圆上隔着孔的较短段仍有机会被检出。
    for (size_t i=0;i<cut;++i) ts[i]+=turn;
    std::rotate(ts.begin(),ts.begin()+cut,ts.end());
    for (size_t i=0;i<ts.size();) {
        size_t j=i+1;
        double covered=0;
        while (j<ts.size()) {
            double gap=(ts[j]-ts[j-1])*m.radius;
            if (gap>cfg.arcMaxGap) break;
            covered+=std::min(gap,cfg.gap);
            ++j;
        }
        m.start=ts[i]; m.end=ts[j-1];
        // 要求弓高明显大于点带厚度，排除低曲率的近直线假设。
        if (j-i>=8 && m.contains(anchor,cfg.arcBand*2,cfg.arcMaxGap) &&
            m.end-m.start>=cfg.arcMinDegrees*rad &&
            m.radius*(1-std::cos((m.end-m.start)/2))>2*cfg.arcBand &&
            covered>=cfg.arcMinOccupancy*m.length() && covered>best.score) {
            best=m; best.score=covered;
        }
        i=j;
    }
    return best;
}

// 在局部坐标系做圆拟合。每个弧长格只贡献一个质心，降低稠密端点的偏置。
bool refine(Model& m,const Samples& samples,const Policy& cfg)
{
    const int count=1+int(m.length()/cfg.gap);
    struct Bin { double x=0,y=0,n=0; };
    std::vector<Bin> bins(count);
    for (const auto& s:samples) {
        if (!m.contains(s.p,cfg.arcBand)) continue;
        auto& b=bins[std::clamp(int((m.theta(s.p)-m.start)*m.radius/cfg.gap),0,count-1)];
        b.x+=s.p.x-m.center.x; b.y+=s.p.y-m.center.y; ++b.n;
    }
    Eigen::Matrix3d a=Eigen::Matrix3d::Zero();
    Eigen::Vector3d rhs=Eigen::Vector3d::Zero();
    for (const auto& b:bins) if (b.n) {
        double x=b.x/b.n,y=b.y/b.n;
        Eigen::Vector3d row(2*x,2*y,1);
        a+=row*row.transpose();
        rhs+=row*(x*x+y*y);
    }
    const Eigen::Vector3d u=a.ldlt().solve(rhs);
    const double r=std::sqrt(u.z()+u.x()*u.x()+u.y()*u.y());
    if (!std::isfinite(r) || r<cfg.arcMinRadius || r>cfg.arcMaxRadius) return false;
    Model next=m;
    next.center={m.center.x+u.x(),m.center.y+u.y()};
    next.radius=r;
    const double mid=(m.start+m.end)*0.5;
    next=support(next,samples,cfg,{m.center.x+m.radius*std::cos(mid),m.center.y+m.radius*std::sin(mid)});
    if (next.score<m.score*0.8) return false;
    m=next;
    return true;
}

// 用整段切向的实际转角校验曲率，防止两条平行直边拼出一个虚假的大半径圆弧。
bool turns(const Model& m,const Samples& s,const Policy& cfg)
{
    std::array<std::vector<double>,5> errors;
    for (const auto& a:s) {
        if (!a.oriented || !m.contains(a.p,cfg.arcBand)) continue;
        double t=m.theta(a.p);
        double error=std::remainder(angle(a.tangent)-t-M_PI/2,M_PI);
        int k=std::clamp(int(5*(t-m.start)/(m.end-m.start)),0,4);
        errors[k].push_back(error);
    }
    double first=0,last=0;
    for (int k=0;k<5;++k) {
        auto& e=errors[k];
        if (e.size()<2) return false;
        std::sort(e.begin(),e.end());
        double median=e[e.size()/2];
        if (std::abs(median)>cfg.arcTangentDegrees*rad) return false;
        if (k==0) first=median;
        if (k==4) last=median;
    }
    return std::abs(last-first)<(m.end-m.start)*0.35;
}

std::vector<Model> detect(const Samples& samples,const Policy& cfg)
{
    std::vector<Model> proposals;
    std::map<std::pair<int,int>,bool> visited;
    const double step=cfg.arcTangentWindow*0.75;
    for (const auto& a:samples) {
        if (!a.oriented || !visited.emplace(std::make_pair(int(std::floor(a.p.x/step)),
                int(std::floor(a.p.y/step))),true).second) continue;
        // 各尺度只保留正反方向上与目标弦长最接近的轮廓点。
        struct Neighbours {
            double distance;
            const Sample* point[2]={};
            double cost[2]={1,1};
        };
        std::vector<Neighbours> levels;
        for (double d=2*cfg.arcTangentWindow;d<cfg.arcMaxRadius*1.5;d*=1.65)
            levels.push_back({d});
        for (const auto& b:samples) {
            if (!b.oriented) continue;
            const P v=sub(b.p,a.p);
            const double len=norm(v), along=dot(v,a.tangent);
            if (len<step || std::abs(along)<0.68*len) continue;
            int k=along>0;
            for (auto& l:levels) {
                if (len<0.8*l.distance) break;
                if (len>1.2*l.distance) continue;
                const double cost=std::abs(len/l.distance-1)+0.3*(1-std::abs(along)/len);
                if (cost<l.cost[k]) { l.cost[k]=cost; l.point[k]=&b; }
            }
        }
        for (const auto& l:levels) {
            Model m;
            if (!l.point[0] || !l.point[1] || !seed(a,*l.point[0],*l.point[1],cfg,m)) continue;
            m=support(m,samples,cfg,a.p);
            if (m.score>0) proposals.push_back(m);
        }
    }
    std::stable_sort(proposals.begin(),proposals.end(),[](const Model& a,const Model& b){
        return a.score>b.score;
    });
    std::vector<Model> accepted;
    for (auto m:proposals) {
        // 按共同弧长判重，不能仅比较圆心。后续在同一结构带内再区分双侧。
        auto duplicate=[&](){
            for (const auto& old:accepted) {
                int overlap=0;
                for (int i=0;i<25;++i) {
                    double t=m.start+(i+0.5)*(m.end-m.start)/25;
                    P p(m.center.x+m.radius*std::cos(t),m.center.y+m.radius*std::sin(t));
                    if (old.contains(p,cfg.arcBand*2,cfg.arcMaxGap)) ++overlap;
                }
                if (overlap>=13) return true;
            }
            return false;
        };
        if (duplicate()) continue;
        for (int i=0;i<3 && refine(m,samples,cfg);++i) {}
        if (!duplicate() && turns(m,samples,cfg)) accepted.push_back(m);
    }
    return accepted;
}

// 圆心在直线上的垂足为相切点。只接受直线向弧外延伸、端点接近且有观测支持的情况。
int tangent(Model& m,bool first,const std::vector<WeldSeam2D>& lines,const Policy& cfg)
{
    double& endpoint=first?m.start:m.end;
    double best=1e9,chosen=endpoint;
    int index=-1;
    for (int i=0;i<int(lines.size());++i) {
        const auto& l=lines[i];
        const double reach=std::sqrt(2*m.radius*cfg.arcBand);
        if (l.length<reach*1.5) continue;
        P dir=mul(l.direction(),1/l.length);
        double u=dot(sub(m.center,l.start),dir);
        bool atStart=u<l.length/2;
        P foot(l.start.x+dir.x*u,l.start.y+dir.y*u);
        double dr=std::abs(m.offset(foot)),dist=std::min(std::abs(u),std::abs(u-l.length));
        if (dr>cfg.arcBand || dist>reach*2) continue;
        double t=nearAngle(angle(sub(foot,m.center)),endpoint);
        if (std::abs(t-endpoint)>std::min(2*cfg.arcDirectionError*rad,2.3*reach/m.radius) ||
            (atStart?1:-1)*(first?-1:1)*dot(dir,{-std::sin(t),std::cos(t)})<0.95) continue;
        if ((first?endpoint-t:t-endpoint)*m.radius>cfg.arcMaxGap) continue;
        double score=dr+dist*0.025;
        if (score<best) { index=i; chosen=t; best=score; }
    }
    endpoint=chosen;
    return index;
}


// 直线内点常延伸进相切圆弧，反之亦然。以切线为约束迭代最小化径向残差，
// 不允许通过延长直线跨过没有观测的缺口。未约束的一端保留原实测终点。
void constrain(Model& m,int left,int right,const std::vector<WeldSeam2D>& lines,
               const Samples& samples,const Policy& cfg)
{
    if (left<0 && right<0) return;
    const Model initial=m;
    auto point=[&](double t) {
        return P(initial.center.x+initial.radius*std::cos(t),initial.center.y+initial.radius*std::sin(t));
    };
    for (int pass=0;pass<6;++pass) {
        Eigen::Matrix3d A=Eigen::Matrix3d::Zero();
        Eigen::Vector3d rhs=Eigen::Vector3d::Zero();
        auto add=[&](P v,double residual,double weight) {
            Eigen::Vector3d row(v.x,v.y,1);
            A+=weight*row*row.transpose();
            rhs+=weight*row*residual;
        };
        double n=0;
        for (const auto& s:samples) {
            if (!m.contains(s.p,cfg.arcBand*1.5)) continue;
            P v=sub(s.p,m.center);
            double d=norm(v);
            if (d<1e-6) continue;
            double w=1/std::max(1.,std::abs(d-m.radius)/cfg.lineTolerance);
            add(mul(v,1/d),d-m.radius,w);
            n+=w;
        }
        if (n<6) return;
        for (int idx:{left,right}) if (idx>=0) {
            const auto& l=lines[idx];
            P normal(-l.direction().y/l.length,l.direction().x/l.length);
            double dist=dot(sub(l.start,m.center),normal);
            add(mul(normal,dist>0?1:-1),std::abs(dist)-m.radius,n);
        }
        Eigen::Vector3d step=A.ldlt().solve(rhs);
        if (!step.allFinite()) return;
        Model next=m;
        next.center.x+=step.x(); next.center.y+=step.y(); next.radius+=step.z();
        if (next.radius<cfg.arcMinRadius || next.radius>cfg.arcMaxRadius ||
            std::abs(next.radius-initial.radius)>0.4*initial.radius) return;
        if (left<0) next.start=next.theta(point(initial.start));
        if (right<0) next.end=next.theta(point(initial.end));
        if (next.end-next.start<cfg.arcMinDegrees*rad*0.8) return;
        m=next;
    }
}

WeldArc2D makeArc(const Model& m,const Scene& scene,const Policy& cfg)
{
    WeldArc2D a;
    a.arc.cx=m.center.x; a.arc.cy=m.center.y; a.arc.radius=m.radius;
    a.arc.start_angle=m.start; a.arc.end_angle=m.end; a.arc.is_clockwise=false;
    a.start=a.arc.getPointAtAngle(m.start);
    a.middle=a.arc.getPointAtAngle((m.start+m.end)*0.5);
    a.end=a.arc.getPointAtAngle(m.end);
    a.length=m.length();
    for (size_t i=0;i<scene.boundary.size();++i) {
        const auto& p=scene.boundary[i];
        if (m.contains({p.x,p.y},cfg.arcBand)) a.inlier_indices.push_back(int(i));
    }
    return a;
}


// 只在多数角度上都有两个分离的径向点带时分侧。单处双峰可能来自噪声或邻板。
void splitSides(std::vector<WeldArc2D>& arcs,const Scene& scene,const Policy& cfg)
{
    int id=0;
    std::vector<WeldArc2D> separated;
    for (auto& a:arcs) {
        // 宽板两侧可能分别通过初搜。上一轮已经解析出双侧时，按角域及半径
        // 复核是否为同一侧，避免从第二个种子重复生成一对。
        bool known=false;
        for (const auto& prev:separated) {
            if (!prev.rib.side) continue;
            Model old{prev.center(),prev.radius(),prev.arc.start_angle,prev.arc.end_angle};
            int overlap=0;
            for (int i=0;i<20;++i) {
                double t=a.arc.start_angle+(i+0.5)*(a.arc.end_angle-a.arc.start_angle)/20;
                if (old.contains(a.arc.getPointAtAngle(t),cfg.lineTolerance,cfg.gap)) ++overlap;
            }
            if (overlap>=20*cfg.minOverlap) { known=true; break; }
        }
        if (known) continue;
        a.rib.id=++id;
        const int n=std::max(1,int(a.length/cfg.arcTangentWindow));
        std::vector<std::vector<double>> bins(n);
        Model m{a.center(),a.radius(),a.arc.start_angle,a.arc.end_angle};
        for (const auto& p:scene.boundary) {
            P q(p.x,p.y);
            if (m.contains(q,cfg.maxWidth)) {
                int i=std::clamp(int(n*(m.theta(q)-m.start)/(m.end-m.start)),0,n-1);
                bins[i].push_back(m.offset(q));
            }
        }
        std::vector<double> low,high;
        for (auto& v:bins) {
            if (v.size()<4) continue;
            std::sort(v.begin(),v.end());
            double widest=cfg.lineTolerance;
            size_t at=0;
            for (size_t j=2;j+1<v.size();++j) {
                if (v[j]-v[j-1]>widest) { widest=v[j]-v[j-1]; at=j; }
            }
            if (!at) continue;
            double l=v[at/2],h=v[(at+v.size())/2];
            if (h-l<cfg.minWidth || h-l>cfg.maxWidth ||
                std::min(std::abs(l),std::abs(h))>cfg.arcBand) continue;
            low.push_back(l); high.push_back(h);
        }
        if (low.size()>=n*cfg.minOverlap) {
            std::sort(low.begin(),low.end());
            std::sort(high.begin(),high.end());
            double l=low[low.size()/2],h=high[high.size()/2];
            auto stable=[&](const std::vector<double>& v) {
                return v[v.size()*3/4]-v[v.size()/4]<=cfg.lineTolerance;
            };
            if (stable(low) && stable(high) && h-l>=cfg.minWidth && h-l<=cfg.maxWidth) {
                auto previous=separated.size();
                for (int side:{-1,1}) {
                    Model b=m;
                    b.radius+=side<0?l:h;
                    Policy narrow=cfg;
                    narrow.arcBand=std::min(cfg.lineTolerance,(h-l)*0.48);
                    auto part=makeArc(b,scene,narrow);
                    part.rib.id=a.rib.id;
                    part.rib.side=side;
                    if (part.inlier_indices.size()>=size_t(cfg.minSamples))
                        separated.push_back(std::move(part));
                }
                if (separated.size()==previous+2) continue;
                separated.resize(previous);
            }
        }
        if (low.size()>=n*(1-cfg.minOverlap)) a.rib.review=true;
        separated.push_back(std::move(a));
    }
    arcs=std::move(separated);
}
// 每格只取一个根部实测点。大弧在高度不同的层上可能相差数毫米，
// 对根部重新拟合并复核 P90 残差，短弧或近直线病态拟合只允许使用已验证的结构圆。
bool rootFit(const Model& m,const std::vector<P>& points,const Policy& cfg,Arc2D& path,double& error)
{
    auto residual=[&](const Model& model) {
        std::vector<double> e;
        for (auto p:points) e.push_back(std::abs(model.offset(p)));
        if (e.empty()) return std::numeric_limits<double>::infinity();
        std::sort(e.begin(),e.end());
        return e[(e.size()-1)*9/10];
    };
    Model best=m;
    error=residual(m);
    if (points.size()>=6 && m.end-m.start>=cfg.arcMinDegrees*rad*0.5) {
        Model candidate=m;
        for (int k=0;k<5;++k) {
            Eigen::Matrix3d A=Eigen::Matrix3d::Zero();
            Eigen::Vector3d b=Eigen::Vector3d::Zero();
            for (auto p:points) {
                auto v=sub(p,candidate.center);
                double d=norm(v);
                if (d<1e-6) continue;
                Eigen::Vector3d row(v.x/d,v.y/d,1);
                double delta=d-candidate.radius;
                double w=cfg.lineTolerance/std::max(cfg.lineTolerance,std::abs(delta));
                A+=w*row*row.transpose(); b+=w*row*delta;
            }
            Eigen::Vector3d step=A.ldlt().solve(b);
            if (!step.allFinite()) break;
            candidate.center.x+=step.x(); candidate.center.y+=step.y(); candidate.radius+=step.z();
            if (candidate.radius<cfg.arcMinRadius || candidate.radius>cfg.arcMaxRadius ||
                std::abs(candidate.radius-m.radius)>0.25*m.radius) break;
            double e=residual(candidate);
            if (e<error) { best=candidate; error=e; }
        }
    }
    if (error>cfg.lineTolerance) return false;
    auto adjusted=[&](double t) {
        // 在原结构射线上求交，避免重拟合改变禁焊区间的边界。
        P u(std::cos(t),std::sin(t)),delta=sub(best.center,m.center);
        double d=dot(delta,u);
        double disc=best.radius*best.radius-dot(delta,delta)+d*d;
        if (disc<=0) return std::numeric_limits<double>::quiet_NaN();
        return nearAngle(angle(sub(mul(u,d+std::sqrt(disc)),delta)),t);
    };
    path.cx=best.center.x; path.cy=best.center.y; path.radius=best.radius;
    path.start_angle=adjusted(m.start); path.end_angle=adjusted(m.end);
    path.is_clockwise=false;
    return path.end_angle>path.start_angle && path.end_angle-path.start_angle<=turn;
}

// 线弧联合规划采用对齐平面上的实际根部端点。每个端点只有唯一配偶时才排序，
// 不跨缺口、不在 T 点选路，也不把端点之间的定位差补成一条新焊缝。
void orderContours(Result& result,const Policy& cfg)
{
    struct Segment {
        int line=0,arc=0,part=0;
        P ends[2],middle;
        bool review=false;
    };
    std::vector<Segment> tasks;
    for (size_t i=0;i<result.seams.size();++i) {
        const auto& s=result.seams[i];
        tasks.push_back({int(i+1),0,0,{s.start,s.end},s.center(),s.rib.review});
    }
    std::vector<int> first;
    for (size_t i=0;i<result.arcs.size();++i) {
        const auto& a=result.arcs[i];
        first.push_back(int(tasks.size()));
        for (size_t j=0;j<a.rootArcs.size();++j) {
            const auto& p=a.rootArcs[j];
            tasks.push_back({0,int(i+1),int(j+1),
                {p.getPointAtAngle(p.start_angle),p.getPointAtAngle(p.end_angle)},
                p.getPointAtAngle((p.start_angle+p.end_angle)/2),a.rib.review});
        }
    }
    // 每段对应两个端点，偶数为起点，奇数为终点。
    std::vector<std::vector<int>> neighbours(tasks.size()*2);
    for (const auto& t:result.graph["tangencies"]) {
        if (!t.at("connected").get<bool>()) continue;
        int line=t.at("line").get<int>()-1,arc=t.at("arc").get<int>()-1;
        const auto& a=result.arcs[arc];
        if (a.rootArcs.empty()) continue;
        bool start=t.at("at_start").get<bool>();
        int part=start?0:int(a.rootArcs.size())-1;
        int endIndex=start?0:1;
        const auto& l=result.seams[line];
        if (!l.joints.empty()) {
            P contact=start?a.start:a.end;
            if (std::any_of(l.joints.begin(),l.joints.end(),[&](P p){
                return p.distance(contact)<=cfg.junctionTolerance;
            })) continue;
        }
        const auto& root=a.rootArcs[part];
        P p=tasks[first[arc]+part].ends[endIndex];
        P dir=mul(l.direction(),1/l.length);
        double theta=start?root.start_angle:root.end_angle;
        if (std::abs(dot(dir,{std::cos(theta),std::sin(theta)}))>
            std::sin(cfg.arcTangentDegrees*rad)) continue;
        int lineEnd=p.distance(l.start)<p.distance(l.end)?0:1;
        if (p.distance(tasks[line].ends[lineEnd])>cfg.junctionTolerance) continue;
        int u=2*line+lineEnd,v=2*(first[arc]+part)+endIndex;
        neighbours[u].push_back(v);
        neighbours[v].push_back(u);
    }
    auto next=[&](int end) {
        const auto& n=neighbours[end];
        return n.size()==1 && neighbours[n[0]].size()==1 ? n[0] : -1;
    };
    auto& paths=result.graph["contour_paths"];
    paths=Json::array();
    std::vector<bool> seen(tasks.size());
    // 优先从开口走到另一个开口，剩余闭环按首次出现顺序确定起点。
    for (int pass:{0,1}) for (int i=0;i<int(neighbours.size());++i) {
        if (seen[i/2] || (!pass && next(i)>=0)) continue;
        Json path=Json::array();
        for (int e=i;e>=0 && !seen[e/2];e=next(e^1)) {
            seen[e/2]=true;
            const auto& task=tasks[e/2];
            Json entry={{"start",xy(task.ends[e%2])},{"end",xy(task.ends[1-e%2])},
                        {"reverse",bool(e%2)},{"requires_review",task.review}};
            if (task.line) entry["line"]=task.line;
            else {
                entry["arc"]=task.arc;
                entry["interval"]=task.part;
                entry["middle"]=xy(task.middle);
            }
            path.push_back(std::move(entry));
        }
        paths.push_back(std::move(path));
    }
}


} // namespace

std::vector<WeldArc2D> fitArcs(const Scene& scene,std::vector<WeldSeam2D>& lines,const Policy& cfg)
{
    if (!(cfg.arcGrid>0 && cfg.arcTangentWindow>0 && cfg.arcMinRadius>0 &&
          cfg.arcMaxRadius>cfg.arcMinRadius && std::isfinite(cfg.arcMaxRadius) &&
          cfg.gap>0 && cfg.arcMaxGap>0 && cfg.arcBand>0))
        throw std::invalid_argument("圆弧拟合参数无效");
    auto samples=resample(scene,cfg);
    auto models=detect(samples,cfg);
    std::vector<WeldArc2D> arcs;
    std::vector<bool> remove(lines.size(),false);
    for (auto& m:models) {
        int a=tangent(m,true,lines,cfg),b=tangent(m,false,lines,cfg);
        if (m.end-m.start<cfg.arcMinDegrees*rad*0.8) continue;
        constrain(m,a,b,lines,samples,cfg);
        auto arc=makeArc(m,scene,cfg);
        if (arc.inlier_indices.size()<size_t(cfg.minSamples)) continue;
        // 相切直线有时会沿曲线多走一段。只裁掉超出垂足的部分，绝不延伸过无点区。
        for (int index:{a,b}) if (index>=0) {
            auto& l=lines[index];
            P dir=mul(l.direction(),1/l.length);
            double u=dot(sub(m.center,l.start),dir);
            if (u<=0 || u>=l.length) continue;
            P foot(l.start.x+u*dir.x,l.start.y+u*dir.y);
            if (std::abs(m.offset(foot))>cfg.junctionTolerance) continue;
            bool atStart=u<l.length/2;
            auto ids=l.inlier_indices;
            ids.erase(std::remove_if(ids.begin(),ids.end(),[&](int id){
                const auto& p=scene.boundary[id];
                return dot(sub({p.x,p.y},foot),dir)*(atStart?1:-1)<0;
            }),ids.end());
            if (ids.size()<size_t(cfg.minSamples)) continue;
            if (atStart) l.start=foot; else l.end=foot;
            l.length=l.start.distance(l.end);
            l.inlier_indices.swap(ids);
        }
        // 只淘汰被连续曲线覆盖的弦段，保留真正相切的长边、交叉边和对侧直线。
        for (int i=0;i<int(lines.size());++i) {
            auto& l=lines[i];
            if (i==a || i==b || l.inlier_indices.empty()) continue;
            int count=0;
            for (int id:l.inlier_indices) {
                const auto& p=scene.boundary[id];
                if (m.contains({p.x,p.y},cfg.arcBand+cfg.lineTolerance,cfg.gap)) ++count;
            }
            P v=sub(l.center(),m.center);
            if (count>=0.75*l.inlier_indices.size() &&
                std::abs(dot(l.direction(),v))<0.35*l.length*norm(v)) remove[i]=true;
        }
        arcs.push_back(std::move(arc));
    }
    for (size_t i=lines.size();i-->0;) if (remove[i]) lines.erase(lines.begin()+i);
    return arcs;
}

// 结构轮廓与可用的根部区间分别存储。长度换算为角度，在同一展开角域内处理优弧和跨零圆弧。
void profileArcs(const Scene& scene,Result& result,const Policy& cfg)
{
    splitSides(result.arcs,scene,cfg);
    auto& graph=result.graph;
    graph["arcs"]=Json::array();
    graph["tangencies"]=Json::array();
    for (size_t id=0;id<result.arcs.size();++id) {
        auto& a=result.arcs[id];
        Model m{a.center(),a.radius(),a.arc.start_angle,a.arc.end_angle};
        int n=std::max(1,int(std::ceil(a.length/cfg.gap)));
        double pitch=(m.end-m.start)/n;
        std::vector<int> layers(n,0);
        std::vector<std::vector<P>> rootsByBin(n);
        const double width=a.rib.side ? std::min(cfg.lineTolerance,0.48*cfg.minWidth) : cfg.arcBand;
        for (const auto& p:scene.aligned) {
            double h=scene.z0-p.z;
            if (!p.getVector3fMap().allFinite() || h<=2*cfg.planeTolerance) continue;
            P q(p.x,p.y);
            if (!m.contains(q,width)) continue;
            int j=std::clamp(int((m.theta(q)-m.start)/pitch),0,n-1);
            if (h<=cfg.rootHeight) rootsByBin[j].push_back(q);
            layers[j]|=h<=cfg.rootHeight?1:h<=2*cfg.rootHeight?2:4;
        }
        auto root=[&](int j){return (layers[j]&1)!=0;};
        int roots=0,upper=0;
        for (int mask:layers) { roots+=mask&1; upper+=(mask&6)!=0; }
        a.rib.rootCoverage=double(roots)/n;
        a.rib.review|=a.rib.rootCoverage<cfg.minRootCoverage || upper<cfg.minRootCoverage*n;
        a.rootArcs.clear();
        Json gaps=Json::array(), paths=Json::array(), unsupported=Json::array();
        auto addInterval=[&](int lo,int hi) {
            while (lo<hi && !root(lo)) ++lo;
            while (hi>lo && !root(hi-1)) --hi;
            if (lo==hi) return;
            std::vector<P> pts;
            for (int k=lo;k<hi;++k) {
                auto& bin=rootsByBin[k];
                if (bin.empty()) continue;
                std::sort(bin.begin(),bin.end(),[&](P p,P q){return m.offset(p)<m.offset(q);});
                if (bin.back().distance(bin.front())>cfg.arcBand &&
                    m.offset(bin.back())-m.offset(bin.front())>cfg.minWidth) a.rib.review=true;
                pts.push_back(bin[bin.size()/2]);
            }
            Model local=m;
            local.start=m.start+lo*pitch; local.end=m.start+hi*pitch;
            double error=0;
            Arc2D path;
            if (pts.size()<3 || pts.size()<(hi-lo)*cfg.minRootCoverage ||
                !rootFit(local,pts,cfg,path,error)) {
                a.rib.review=true;
                unsupported.push_back({local.start,local.end});
                return;
            }
            a.rootArcs.push_back(path);
            paths.push_back({{"from_rad",local.start},{"to_rad",local.end},
                {"center",{path.cx,path.cy}},{"radius",path.radius},{"p90_mm",error},
                {"start_rad",path.start_angle},{"end_rad",path.end_angle}});
        };
        int start=0;
        for (int j=0;j<n;) {
            if (root(j)) { ++j; continue; }
            int i=j;
            while (j<n && !root(j)) ++j;
            if (j-i<cfg.minMissingBins) continue;
            // 根部缺失也可能是遮挡。保留整条结构弧，导出时排除缺失区，且不跨区连焊。
            a.rib.review=true;
            addInterval(start,i);
            gaps.push_back({{"from_rad",m.start+i*pitch},{"to_rad",m.start+j*pitch},
                            {"length_mm",(j-i)*pitch*m.radius}});
            start=j;
        }
        addInterval(start,n);
        if (a.rootArcs.empty()) a.rib.review=true;
        // 关联最终切分后的直线编号。相切附近只建立几何关系，不用虚构的短直线补齐端点。
        for (bool first:{true,false}) {
            auto copy=m;
            int line=tangent(copy,first,result.seams,cfg);
            if (line<0) continue;
            double t=first?m.start:m.end;
            if (std::abs((first?copy.start:copy.end)-t)*m.radius>cfg.junctionTolerance) continue;
            auto& l=result.seams[line];
            P p=first?a.start:a.end;
            double distance=std::min(p.distance(l.start),p.distance(l.end));
            graph["tangencies"].push_back({{"arc",id+1},{"line",line+1},{"at_start",first},
                {"xy",xy(p)},{"endpoint_distance_mm",distance},{"connected",distance<=cfg.junctionTolerance}});
        }
        graph["arcs"].push_back({{"id",id+1},{"arc_group",a.rib.id},{"side",a.rib.side},
            {"center",xy(a.center())},{"radius",m.radius},{"start",xy(a.start)},{"middle",xy(a.middle)},
            {"end",xy(a.end)},{"start_rad",m.start},{"end_rad",m.end},{"sweep",(m.end-m.start)/rad},
            {"length_mm",a.length},{"inliers",a.inlier_indices.size()},{"layers",layers},
            {"root_coverage",a.rib.rootCoverage},{"requires_review",a.rib.review},
            {"gaps",gaps},{"intervals",paths},{"unsupported",unsupported}});
    }
    orderContours(result,cfg);
}

Json arcPath(const Result& result,const std::vector<int>& selected)
{
    const auto& g=result.graph;
    const auto& v=g.at("axis");
    Eigen::Vector3d axis(v[0].get<double>(),v[1].get<double>(),v[2].get<double>());
    const auto rotation=Eigen::AngleAxisd(-g.at("angle_rad").get<double>(),axis.normalized()).toRotationMatrix();
    const double z0=g.at("z0").get<double>();
    auto back=[&](P p) {
        Eigen::Vector3d q=rotation*Eigen::Vector3d(p.x,p.y,z0);
        return Json::array({q.x(),q.y(),q.z()});
    };
    Json plan={{"frame","camera"},{"unit","mm"},{"path",Json::array()}};
    std::vector<bool> used(result.arcs.size());
    for (int id:selected) {
        if (id<0 || size_t(id)>=result.arcs.size() || used[id]) continue;
        used[id]=true;
        const auto& a=result.arcs[id];
        for (const auto& path:a.rootArcs) {
            double start=path.start_angle,end=path.end_angle;
            // 圆弧插补每段最多半圆，优弧与闭圆也始终有互异的起、中、终三点。
            int n=std::max(1,int(std::ceil((end-start)/M_PI-1e-9)));
            for (int k=0;k<n;++k) {
                double lo=start+(end-start)*k/n,hi=start+(end-start)*(k+1)/n;
                plan["path"].push_back({{"arc_id",id+1},{"arc_group",a.rib.id},{"side",a.rib.side},
                    {"requires_review",a.rib.review},{"is_arc",true},{"new_interval",k==0},
                    {"center_point",back({path.cx,path.cy})},{"radius",path.radius},
                    {"start_point",back(path.getPointAtAngle(lo))},
                    {"middle_point",back(path.getPointAtAngle((lo+hi)/2))},
                    {"end_point",back(path.getPointAtAngle(hi))},{"sweep_rad",hi-lo}});
            }
        }
    }
    return plan;
}
}
