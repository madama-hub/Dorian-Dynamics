#pragma once

#include <numbers>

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
} // namespace solar::aero
