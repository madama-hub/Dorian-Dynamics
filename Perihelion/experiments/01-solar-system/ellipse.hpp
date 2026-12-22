#pragma once

#include "circle.hpp"
#include <stdexcept>

namespace binary_orbit {
// This study varies only e and i. The reference circle sets a, GM and period.
// Integer settings give the editor and snapshots exactly the same grid.
struct Elements {
    int hundredths = 0;
    int degrees = 0;
    static constexpr int maxE = 80;
    static constexpr int maxI = 180;
    static constexpr double a = circle::separation; // m, relative semimajor axis

    bool operator==(const Elements&) const = default;
    bool valid() const {
        return hundredths >= 0 && hundredths <= maxE && degrees >= 0 && degrees <= maxI;
    }
    double eccentricity() const { return hundredths/100.; }
    double inclination() const { return degrees*std::numbers::pi/180.; }
    double periapsis() const { return a*(1-eccentricity()); }
    double apoapsis() const { return a*(1+eccentricity()); }

    // Choose h once at initialization. The faster periapsis passage needs finer steps.
    int stepsPerOrbit() const {
        if (hundredths==0) return 4000;
        if (hundredths<=50) return 16384;
        if (hundredths<=65) return 32768;
        return 65536;
    }

    perihelion::Bodies initialState() const {
        if (!valid()) throw std::invalid_argument("Orbit settings outside the supported range");
        if (*this == Elements{}) return circle::initial_state();
        const double e = eccentricity();
        const double vp = std::sqrt((circle::mu/a)*(1+e)/(1-e));
        // Periapsis and ascending node on +x. Rotate the tangent about x.
        const double cy = degrees==90 ? 0. : std::cos(inclination());
        const double sz = degrees==180 ? 0. : std::sin(inclination());
        const perihelion::Vec3 q{periapsis(),0,0}, v{0,vp*cy,vp*sz};
        constexpr double f1 = -circle::mu2/circle::mu, f2 = circle::mu1/circle::mu;
        return {perihelion::Body{circle::mu1,f1*q,f1*v},
                perihelion::Body{circle::mu2,f2*q,f2*v}};
    }
};
} // namespace binary_orbit
