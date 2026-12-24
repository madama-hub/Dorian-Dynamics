#pragma once

#include "attitude.hpp"
#include <algorithm>
#include <array>
#include <cmath>

namespace solar::contact {
using V=perihelion::Vec3;
using Pads=std::array<double,4>;
using Shear=std::array<V,4>;
// Equivalent normal compliance at each pad. Constants belong to this
// fictional vehicle, in N/m, N s/m and metres. Loads cannot pull on soil.
inline constexpr double spring=800000., damper=55000., travel=.72;
inline constexpr double shearSpring=240000., shearDamper=34000., grip=.72;
inline constexpr double substep=1./256.;
inline double normal(double compression,double speedIntoGround) {
    return compression<0.?0.:std::max(0.,spring*compression+damper*speedIntoGround);
}

// A pad carries elastic shear until it slips. Limit both the restoring force
// and the total tangential reaction to the current Coulomb cone. On lift-off
// the pad has no surviving anchor. The input velocity is already tangential.
struct Grip { V anchor,force; };
inline Grip friction(V anchor,V slip,V up,double load,double dt) {
    if (load<=0.) return {};
    const double limit=load*grip;
    auto cap=[&](V force) {
        const double mag=norm(force);
        return mag<=limit?force:(limit/mag)*force;
    };
    anchor=anchor-((anchor.x*up.x+anchor.y*up.y+anchor.z*up.z)*up);
    const V elastic=cap(shearSpring*(anchor+dt*slip));
    return {(1./shearSpring)*elastic,cap((-1.)*elastic-shearDamper*slip)};
}
} // namespace solar::contact
