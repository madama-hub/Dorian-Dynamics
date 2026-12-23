#pragma once

#include "perihelion/binary.hpp"
#include <algorithm>
#include <array>

namespace solar::atmosphere {
inline constexpr double seaLevel=1.225, seaPressure=101325., seaTemperature=288.15;
// Only for validating telemetry from files through mission 11.
inline double legacyDensity(double h) {
    return std::isfinite(h)?seaLevel*std::exp(-std::max(0.,h)/7800.):0.;
}

// U.S. Standard Atmosphere (1976), lower atmosphere. Inputs are geometric
// metres above the sphere. The lapse rates apply to geopotential height.
// https://ntrs.nasa.gov/citations/19770009539
struct Air {
    double density,temperature,pressure,soundSpeed; // kg/m³, K, Pa, m/s
};
inline constexpr double referenceRadius=6356766., gasConstant=8314.32/28.9644;
inline constexpr std::array heights{0.,11000.,20000.,32000.,47000.,51000.,71000.,84852.};
inline constexpr std::array gradient{-.0065,0.,.001,.0028,0.,-.0028,-.002,0.};
namespace detail {
struct Base { double T,p; };
inline Base integrate(Base b,double lapse,double dh) {
    constexpr double k=9.80665/gasConstant;
    const double t=b.T+lapse*dh;
    return {t,b.p*(lapse==0?std::exp(-k*dh/b.T):std::pow(t/b.T,-k/lapse))};
}
inline const auto bases=[]{
    std::array<Base,heights.size()> b{};
    b[0]={seaTemperature,seaPressure};
    for (size_t i=1;i<b.size();++i)
        b[i]=integrate(b[i-1],gradient[i-1],heights[i]-heights[i-1]);
    return b;
}();
} // namespace detail
inline Air sample(double altitude) {
    // Continue isothermally above 86 km as a low-density approximation.
    // Keep sound speed finite in vacuum so force calculations remain safe.
    const double z=std::isfinite(altitude)?std::max(0.,altitude):150000.;
    const double h=referenceRadius*(z/(referenceRadius+z));
    const size_t i=std::upper_bound(heights.begin(),heights.end(),h)-heights.begin()-1;
    auto [t,p]=detail::integrate(detail::bases[i],gradient[i],h-heights[i]);
    if (z>130000.) {
        const double f=std::clamp((150000.-z)/20000.,0.,1.);
        p*=f*f*(3-2*f);
    }
    return {seaLevel*(p/seaPressure)*(seaTemperature/t),t,p,std::sqrt(1.4*gasConstant*t)};
}
inline double density(double h) { return sample(h).density; }

// Illustrative transonic wave-drag rise for the launch vehicle. This
// multiplies profile drag only. No discontinuity or singularity at Mach 1.
inline double dragFactor(double mach) {
    if (!(mach>.6)) return 1.;
    auto smooth=[](double x) { x=std::clamp(x,0.,1.); return x*x*(3-2*x); };
    return 1.+.55*smooth((mach-.6)/.48)-.43*smooth((mach-1.08)/1.92);
}

// Dynamic pressure q. Static pressure is sample(h).pressure.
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
