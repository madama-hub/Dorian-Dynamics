#pragma once

#include "aircraft.hpp"
#include "controls.hpp"
#include "mesh.hpp"
#include "rocket.hpp"

namespace viewer::attached {
// All anchors are local metres in the *complete* assembly, before camera
// projection. copy is zero-based. The airplane axis is at gear.height + .1.
three::V anchor(const solar::Rocket&,const solar::Attachment&,int copy);
three::V anchor(const solar::Aircraft&,const solar::Attachment&,int copy);
double radius(const solar::Aircraft&,double station,double angle);
// Stock part categories 1 wing, 2 engine, 3 main gear, 4 tank, 5 tail.
three::V handle(const solar::Aircraft&,int category,int side=1);

// baseY is relative to the bottom of the current stack, or zero for debris.
void stage(three::Mesh&,const solar::Rocket&,int index,double baseY=0,solar::Stress={},
           int omitGroup=-1,int omitCopy=0);
void loosePart(three::Mesh&,const solar::Rocket&,int group,int copy,double baseY);
void boosterPlumes(three::Mesh&,const solar::Rocket&,int active,double time,double power,double altitude);
void plane(three::Mesh&,const solar::Aircraft&,solar::Stress={});
} // namespace viewer::attached
