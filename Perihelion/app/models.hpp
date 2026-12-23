#pragma once

#include "mesh.hpp"
#include "rocket.hpp"
#include "controls.hpp"
#include "debris.hpp"

namespace viewer::three {
// Local metres. +y is up, +x is east. A stack begins at its lowest bell.
V bell(const solar::Stage& stage, int engineIndex);
double bellRadius(const solar::Stage& stage);
void spentStage(Mesh&, const solar::Stage&);
void rocket(Mesh&, const solar::Rocket&, int active, int selected,solar::Deflection={},solar::Stress={},
            double pitch=0,double yaw=0);
void fragmentMesh(Mesh&,const solar::Rocket&,const solar::Fragment&,const solar::Fragment* companion);
void hopper(Mesh&);
void returnCapsule(Mesh&);
// Distant sites keep the same footprint and silhouette without close trim.
void pad(Mesh&, double rocketHeight, bool landing, bool simplified=false);
void port(Mesh&, bool simplified=false);
} // namespace viewer::three
