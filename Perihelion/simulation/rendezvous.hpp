#pragma once

#include "solar.hpp"

namespace solar {
// Impulsive delta-v in Earth-relative ICRF axes (m/s). Seconds until the
// arrival burn, miss in metres at the requested offset before that burn.
struct Rendezvous {
    bool valid=false;
    double seconds=0;
    perihelion::Vec3 departure{},arrival{};
    double miss=0;
};

// Both timelines must be in flight at the same tick. The target coasts
// without further maneuvers. Offset is chaser minus station in inertial
// metres at arrival. A successful second impulse matches inertial velocity.
// The caller checks propellant and commits both burns on the same branch.
Rendezvous rendezvous(const Timeline& chaser,const Timeline& station,perihelion::Vec3 offset);
} // namespace solar
