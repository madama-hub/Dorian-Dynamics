#pragma once

#include "perihelion/binary.hpp"
#include <algorithm>

namespace solar::atmosphere {
// One illustrative exponential, stationary Earth atmosphere. Height h is in
// meters above the reference sphere, air-relative speed in m/s.
inline constexpr double seaLevel=1.225, scaleHeight=7800.;

inline double density(double h) {
    return std::isfinite(h) ? seaLevel*std::exp(-std::max(0.,h)/scaleHeight) : 0.;
}

inline double pressure(double h,double speed) {
    const double q=.5*density(h)*speed*speed;
    return speed>0 && std::isfinite(q) ? q : 0.;
}

// Drag acceleration = -dragRate * v_air. beta = mass / (Cd A) in kg/m².
inline double dragRate(double h,double speed,double beta) {
    if (!(beta>0 && speed>0)) return 0.;
    const double rate=.5*density(h)*speed/beta;
    return std::isfinite(rate) ? rate : 0.;
}
inline perihelion::Vec3 drag(double h,perihelion::Vec3 velocity,double beta) {
    const double speed=norm(velocity), rate=dragRate(h,speed,beta);
    if (rate==0 || !std::isfinite(rate*speed)) return {};
    return (-rate)*velocity;
}

// Illustrative stagnation-point convective flux in W/m². The coefficient is
// in SI and nose radius in m. This proxy measures exposure, not skin temperature.
inline double heating(double h,double speed,double noseRadius) {
    if (!(speed>0 && noseRadius>0)) return 0.;
    const double flux=1.8e-4*std::sqrt(density(h)/noseRadius)*speed*speed*speed;
    return std::isfinite(flux) ? flux : 0.;
}
} // namespace solar::atmosphere
