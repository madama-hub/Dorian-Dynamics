#include "mesh.hpp"

#include <numbers>

namespace viewer::three {
namespace {
V cross(V a,V b) { return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x}; }
}

void Mesh::box(V center,V dimensions,Color color) {
    const auto lo=center-.5*dimensions, hi=center+.5*dimensions;
    const V x{hi.x,lo.y,lo.z}, y{lo.x,hi.y,lo.z}, z{lo.x,lo.y,hi.z};
    const V xy{hi.x,hi.y,lo.z}, xz{hi.x,lo.y,hi.z}, yz{lo.x,hi.y,hi.z};
    quad(lo,y,xy,x,color);
    quad(z,xz,hi,yz,color);
    quad(y,yz,hi,xy,color);
    quad(lo,x,xz,z,color);
    quad(x,xy,hi,xz,color);
    quad(lo,z,yz,y,color);
}

void Mesh::cylinder(V a,V b,double ra,double rb,Color color,int sides) {
    const double length=norm(b-a);
    if (length<1e-8 || sides<3) return;
    const auto axis=(1/length)*(b-a);
    const auto side=cross(axis,std::abs(axis.y)<.9?V{0,1,0}:V{0,0,1});
    const auto u=(1/norm(side))*side, v=cross(axis,u);
    V p=a+ra*u, q=b+rb*u;
    // The side normal of a frustum tilts with its taper. Keep the end
    // caps flat and rods with intentionally polygonal cross sections sharp.
    auto normal=[&](V d) {return sides>=12?packNormal(length*d+(ra-rb)*axis):0u;};
    auto na=normal(u);
    for (int i=1;i<=sides;++i) {
        const double t=2*std::numbers::pi*i/sides;
        const auto d=std::cos(t)*u+std::sin(t)*v;
        const auto nextA=a+ra*d,nextB=b+rb*d;
        const auto nb=normal(d);
        if (ra>0) {
            tri(a,nextA,p,color);
            if (na) smoothTri(p,nextA,q,color,na,nb,na);
            else tri(p,nextA,q,color);
        }
        if (rb>0) {
            tri(b,q,nextB,color);
            if (na) smoothTri(q,nextA,nextB,color,na,nb,nb);
            else tri(q,nextA,nextB,color);
        }
        na=nb;
        p=nextA;
        q=nextB;
    }
}
} // namespace viewer::three
