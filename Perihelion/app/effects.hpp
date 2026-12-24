#pragma once
#include "mesh.hpp"
#include "controls.hpp"

namespace viewer::three {
struct Hinge {
    V pivot,axis;
    double c,s;
    Hinge(V pivot,V axis,double degrees);
    V rotate(V direction) const;
    V apply(V p) const { return c==1 && s==0?p:pivot+rotate(p-pivot); }
};
Hinge gimbal(V nozzle,solar::Deflection);
// Failed flights stop on their last physics sample. Displace the affected
// submesh and mark its fracture in this same deterministic local pose.
void fracture(Mesh&,std::size_t first,Hinge,V displacement,double radius);
void plume(Mesh&,V nozzle,double radius,double time,double power,double altitude,solar::Deflection={});
void padSmoke(Mesh&,V foot,double time,double power,bool billboards=false);
void plasma(Mesh&,double heat,double time);
void separation(Mesh&,double time);
} // namespace viewer::three
