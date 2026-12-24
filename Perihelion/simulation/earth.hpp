#pragma once

#include "flight.hpp"
#include <cmath>

namespace solar::earth {
using perihelion::Vec3;
using perihelion::Tracer;

// NASA NESC 20150001264, geodetic model parameters. Use the catalogue
// Earth GM to match the ten-body model. Pole fixed along ICRF +Z, aligned
// longitudes at the simulation epoch (no UT1, polar motion or precession).
inline constexpr double omega=7.292115e-5; // rad/s
inline constexpr perihelion::ZonalGravity figure{earthRadius,.00108262982};
inline Vec3 spin(Vec3 r) { return {-omega*r.y,omega*r.x,0}; }
inline Vec3 rotate(Vec3 v,double time) {
    const double c=std::cos(time*omega),s=std::sin(time*omega);
    return {c*v.x-s*v.y,s*v.x+c*v.y,v.z};
}
inline Tracer inertial(Tracer fixed,double time,double plane=0) {
    const auto p=rotate(launchFrame(fixed.position,plane),time);
    return {p,rotate(launchFrame(fixed.velocity,plane),time)+spin(p)};
}
inline Tracer fixed(Tracer inertial,double time) {
    return {rotate(inertial.position,-time),
            rotate(inertial.velocity-spin(inertial.position),-time)};
}
inline Vec3 gravity(Vec3 p) {
    const double r=norm(p),mu=initial[earthIndex].state.mu;
    return (-mu/(r*r*r))*p+figure.correction(mu,p);
}
// Launch coordinates are tilted relative to the Earth-fixed equator.
// Compute cross products about the real spin axis, then transform back.
inline Vec3 rotatingAcceleration(Vec3 p,Vec3 v,double plane) {
    const Vec3 r=launchFrame(p,plane),u=launchFrame(v,plane);
    return launchFrame(gravity(r)-2*spin(u)-spin(spin(r)),-plane);
}
inline Vec3 inertialVelocity(Tracer state,double plane) {
    return state.velocity+launchFrame(spin(launchFrame(state.position,plane)),-plane);
}
}
