#include "clearance.hpp"

#include <algorithm>
#include <array>
#include <optional>
#include <tuple>
#include <type_traits>

namespace viewer::clearance {
namespace {
using three::V;
double dot(V a,V b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
V cross(V a,V b) { return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x}; }

struct Hull {
    const detail::Solid& part;
    V low,high,bottom,center;
    explicit Hull(detail::Solid& s):part(s) {
        auto& points=s.vertices;
        std::sort(points.begin(),points.end(),[](V a,V b){
            return std::tie(a.x,a.y,a.z)<std::tie(b.x,b.y,b.z);
        });
        points.erase(std::unique(points.begin(),points.end()),points.end());
        low=high=bottom=points.front();
        for (auto v:points) {
            if (v.y<bottom.y) bottom=v;
            low={std::min(low.x,v.x),std::min(low.y,v.y),std::min(low.z,v.z)};
            high={std::max(high.x,v.x),std::max(high.y,v.y),std::max(high.z,v.z)};
            center=center+v;
        }
        center=(1./points.size())*center;
    }
    V support(V dir) const {
        auto p=part.vertices.front();
        double best=dot(dir,p);
        for (auto v:part.vertices) {
            const double score=dot(dir,v);
            if (score>best) { best=score; p=v; }
        }
        // A 0.1% inset about an internal point allows touching skins and
        // prevents a shared end cap from looking like penetration.
        return p+.001*(center-p);
    }
    bool separated(const Hull& b) const {
        return low.x>=b.high.x || high.x<=b.low.x || low.y>=b.high.y ||
               high.y<=b.low.y || low.z>=b.high.z || high.z<=b.low.z;
    }
};

// Gilbert–Johnson–Keerthi in vehicle-local metres. Each support sample
// retains its witness on A. The same barycentric weights that reconstruct
// zero in A-B give a point inside both bodies for the editor marker.
struct Sample { V delta,point; };

struct Simplex {
    std::array<Sample,4> v{};
    int count=0;

    Sample closest() {
        const auto origin=v[0].delta;
        if (count==4) {
            const V x=v[1].delta-origin,y=v[2].delta-origin,z=v[3].delta-origin;
            const double det=dot(x,cross(y,z));
            if (std::abs(det)>1e-16) {
                const double i=-dot(origin,cross(y,z))/det;
                const double j=-dot(origin,cross(z,x))/det;
                const double k=-dot(origin,cross(x,y))/det;
                if (i>=0 && j>=0 && k>=0 && i+j+k<=1)
                    return {{},(1-i-j-k)*v[0].point+i*v[1].point+j*v[2].point+k*v[3].point};
            }
        }
        // Minimise over all remaining subfaces, retaining only the winning
        // vertices. Collinear and coplanar simplexes use the lower dimensions.
        auto best=v[0];
        int mask=1;
        auto consider=[&](Sample sample,int bits) {
            if (dot(sample.delta,sample.delta)<dot(best.delta,best.delta)) {
                best=sample;
                mask=bits;
            }
        };
        for (int i=0;i<count;++i) {
            const auto a=v[i];
            consider(a,1<<i);
            for (int j=i+1;j<count;++j) {
                const V x=v[j].delta-a.delta;
                const double xx=dot(x,x),ax=-dot(a.delta,x);
                if (xx<1e-20) continue;
                const double t=ax/xx;
                if (t>0 && t<1)
                    consider({a.delta+t*x,(1-t)*a.point+t*v[j].point},(1<<i)|(1<<j));
                for (int k=j+1;k<count;++k) {
                    const V y=v[k].delta-a.delta;
                    const double xy=dot(x,y),yy=dot(y,y),ay=-dot(a.delta,y);
                    const double det=xx*yy-xy*xy;
                    if (det<=1e-15*xx*yy) continue;
                    const double u=(ax*yy-ay*xy)/det,w=(ay*xx-ax*xy)/det;
                    if (u>0 && w>0 && u+w<1)
                        consider({a.delta+u*x+w*y,(1-u-w)*a.point+u*v[j].point+w*v[k].point},
                                 (1<<i)|(1<<j)|(1<<k));
                }
            }
        }
        int n=0;
        for (int i=0;i<count;++i) if (mask&(1<<i)) v[n++]=v[i];
        count=n;
        return best;
    }
};

std::optional<V> overlap(const Hull& a,const Hull& b) {
    Simplex s;
    V direction=b.center-a.center;
    if (dot(direction,direction)<1e-16) direction={1,0,0};
    for (int i=0;i<48;++i) {
        const V p=a.support(direction),delta=p-b.support(-1.*direction);
        if (dot(direction,delta)<=0) return {};
        for (int j=0;j<s.count;++j) if (s.v[j].delta==delta) return {};
        s.v[s.count++]={delta,p};
        const auto nearest=s.closest();
        direction=-1.*nearest.delta;
        if (dot(direction,direction)<1e-16) return nearest.point;
    }
    return {};
}

// Stock parts are intentionally integrated at the manufacturer's stations.
// Only examine their mutual fit when the relative station has changed.
// Gear mounts and fuel-tank saddles are designed to meet the main wing.
bool joined(const solar::Aircraft& d,int a,int b) {
    if (a==b) return true;
    if (a<b) std::swap(a,b);
    if (a==wing && (b==gear || b==tank)) return true;
    const solar::Aircraft stock;
    const double offset[]={0,d.wingStation-stock.wingStation,d.jetStation-stock.jetStation,
                           d.gearStation-stock.gearStation,d.tankStation-stock.tankStation,
                           d.tailStation-stock.tailStation,0,0};
    return std::abs(offset[-a]-offset[-b])<1e-10;
}

std::vector<Conflict> scan(detail::Solids& parts,const solar::Aircraft* d) {
    std::vector<Conflict> result;
    std::vector<Hull> hulls;
    hulls.reserve(parts.size());
    for (auto& s:parts) {
        const Hull a(s);
        if (d && s.id>=0 && a.bottom.y<.015) {
            auto mark=a.bottom;
            mark.y=.015; // painted runway datum
            result.push_back({s.id,runway,mark,s.copy,0});
        }
        for (const auto& b:hulls) {
            if (a.separated(b)) continue;
            const auto& t=b.part;
            if (d && s.id<0 && t.id<0 && joined(*d,s.id,t.id)) continue;
            auto hit=overlap(a,b);
            if (!hit) continue;
            // Keep the movable group first when reporting a fixed obstacle.
            Conflict pair{t.id,s.id,*hit,t.copy,s.copy};
            if (t.id<0) {
                std::swap(pair.first,pair.second);
                std::swap(pair.firstCopy,pair.secondCopy);
            }
            if ((s.id>=0 && t.id>=0) ||
                std::none_of(result.begin(),result.end(),[&](const Conflict& prior){
                    return prior.first==pair.first && prior.second==pair.second &&
                           prior.firstCopy==pair.firstCopy && prior.secondCopy==pair.secondCopy;
                })) result.push_back(pair);
        }
        hulls.push_back(a);
    }
    return result;
}

template<class Design>
std::vector<Conflict> inspect(const Design& d) {
    if (!d.valid()) return {}; // malformed designs are handled by validation
    static thread_local std::optional<Design> previous;
    static thread_local std::vector<Conflict> conflicts;
    if (previous && *previous==d) return conflicts;
    detail::Solids parts;
    const solar::Aircraft* plane=nullptr;
    if constexpr (std::is_same_v<Design,solar::Aircraft>) {
        plane=&d;
        detail::stock(parts,d);
    }
    detail::mounted(parts,d);
    conflicts=scan(parts,plane);
    previous=d;
    return conflicts;
}
} // namespace

std::vector<Conflict> check(const solar::Rocket& d) { return inspect(d); }
std::vector<Conflict> check(const solar::Aircraft& d) { return inspect(d); }
} // namespace viewer::clearance
