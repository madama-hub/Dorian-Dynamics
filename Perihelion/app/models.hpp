#pragma once

#include "mesh.hpp"
#include "rocket.hpp"
#include "controls.hpp"
#include "debris.hpp"
#include "raster.hpp"

namespace viewer::three {
// Local metres. +y is up, +x is east. A stack begins at its lowest bell.
V bell(const solar::Stage& stage, int engineIndex);
double bellRadius(const solar::Stage& stage);
void spentStage(Mesh&, const solar::Stage&);
struct Bend {
    double pitch=0,yaw=0; // radians at top of original lower stage
    bool operator==(const Bend&) const=default;
};
using BendChain=std::array<Bend,3>;
void rocket(Mesh&, const solar::Rocket&, int active, int selected,solar::Deflection={},solar::Stress={},
            BendChain={},bool deployArrays=false);
// The hub origin stays at the geometric center of the core. Port frames
// have local +y pointing into the core and y=0 on the mating plane.
void station(Mesh&,V center,bool deployArrays);
Transform stationPort(const Transform& hub,int socket);
const Mesh& stationSegment(int module,bool selected);
void fragmentMesh(Mesh&,const solar::Rocket&,const solar::Fragment&,const solar::Fragment* companion,
                  BendChain={});
// Inputs in body axes. The exits and unit exhaust directions use mesh axes.
struct RcsJet { V exit,exhaust; double force; };
std::vector<RcsJet> reactionJets(const solar::Stage&,V center,V force,V torque);
void fireJets(Mesh&,const std::vector<RcsJet>&,double seconds);
Transform aircraftPose(V groundPoint,solar::Quaternion orientation,double pivot);
void hopper(Mesh&);
void returnCapsule(Mesh&);
// Distant sites keep the same footprint and silhouette without close trim.
void pad(Mesh&, double rocketHeight, bool landing, bool simplified=false);
void port(Mesh&, bool simplified=false);
} // namespace viewer::three
