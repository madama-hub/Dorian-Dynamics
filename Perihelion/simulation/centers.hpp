#pragma once
#include "perihelion/binary.hpp"

namespace solar {
struct Rocket;
struct Aircraft;
// Positions in local mesh coordinates (m), referenced to the current
// stack base or runway. Power is the active engines' rated thrust (N).
// Lift is a reference force application point, not lift at zero airspeed.
struct Centers {
    perihelion::Vec3 mass{},thrust{},lift{};
    double power=0;
    bool hasLift=false;
};
Centers centers(const Rocket&,int active=0,double activeFill=1.);
Centers centers(const Aircraft&,double fill=1.);
} // namespace solar
