#pragma once

#include <numbers>
#include <array>
#include <algorithm>
#include <cmath>

namespace solar::aero {
// Low-speed parabolic polar. Aspect ratio is b²/S. Split the coefficient
// of CL² into the ideal elliptic loading term and the measured remainder.
// The remainder includes every unmodelled lift-dependent loss in the
// reference glider. Reusing it for the fictional aircraft is an estimate.
// See experiments/01-solar-system/AERO36.md for units, fit and limitations.
struct Polar {
    double profile; // zero-lift drag coefficient on the stated area
    double aspect;
    static constexpr double liftCost=.007143;

    constexpr double curvature() const {
        return 1./(std::numbers::pi*aspect)+liftCost;
    }

    // CL uses the flow across the span. Only its corresponding fraction
    // of dynamic pressure contributes to lift-dependent and control drag.
    constexpr double drag(double cl,double crossflow=1.,double extra=0.) const {
        return profile+crossflow*(curvature()*cl*cl+extra);
    }
};
// Equivalent incidence is defined by a panel's linear lift demand,
// including flap and camber. Map the measured 0012 curve onto each wing's
// slope and maximum lift. See DAMAGE40.md for the two NASA data sets.
inline constexpr double sectionSlope=.107;  // 1/degree, TM 4074 Table I
inline constexpr double sectionPeak=1.660;
struct Section {
    double lift,dragRise;
    bool stalled;
};

inline double waveDrag(double mach) {
    // Smooth pressure drag rise anchored by TM 100527, Figures 43, 45, 47.
    // 0.76 and 0.80 are left out to test the interpolation. The peak and
    // decline above the last measurement are illustrative.
    if (mach<=.74) return 0.;
    const double u=std::min(1.,(mach-.74)/.08);
    if (mach<=.82) return .0099*u*u*u;
    const double v=std::clamp((mach-.82)/.23,0.,1.);
    return (.0099+.043*v*(2.-v))/(1.+.8*std::max(0.,mach-1.05));
}

inline Section section(double alpha,double linear,double peak,double mach) {
    // Beyond broadside the flat-plate limit must reverse lift and vanish
    // at 180 degrees. No extrapolation of the pre-stall slope to reverse flow.
    const double scaled=std::abs(linear)*sectionPeak/(sectionSlope*peak);
    const double wave=waveDrag(mach);
    if (scaled<=10.) return {linear,wave,false};
    // alpha (degrees), measured Cl and increment above low-incidence Cd.
    // The final Cd point is an assumed separated-flow extension.
    struct Point { double angle,lift,drag; };
    static constexpr std::array<Point,7> shape{{
        {10.,1.07,0.},{12.25,1.292,.002},{14.28,1.458,.0057},
        {16.18,1.590,.0113},{17.35,1.660,.017},{17.65,1.645,.03},{18.65,1.005,.24}
    }};
    const double offset=.004*std::clamp((scaled-10.)/2.25,0.,1.);
    for (std::size_t j=1;j<shape.size();++j) {
        const auto a=shape[j-1],b=shape[j];
        if (scaled>b.angle) continue;
        const double f=(scaled-a.angle)/(b.angle-a.angle);
        const double cl=std::lerp(a.lift,b.lift,f)*peak/sectionPeak;
        return {std::copysign(cl,linear),wave+offset+std::lerp(a.drag,b.drag,f),scaled>17.35};
    }
    const double blend=std::clamp((scaled-18.65)/20.,0.,1.);
    const double plate=std::sin(2*alpha);
    const double cl=std::lerp(std::copysign(shape.back().lift*peak/sectionPeak,linear),plate,blend);
    const double s=std::sin(alpha);
    return {cl,wave+std::lerp(.244,1.8*s*s,blend),true};
}
} // namespace solar::aero
