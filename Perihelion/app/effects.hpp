#pragma once
#include "mesh.hpp"

namespace viewer::three {
void plume(Mesh&,V nozzle,double radius,double time,double power,double altitude);
void padSmoke(Mesh&,V foot,double time,double power);
void plasma(Mesh&,double heat,double time);
void separation(Mesh&,double time);
} // namespace viewer::three
