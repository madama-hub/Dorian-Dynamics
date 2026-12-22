#pragma once

#include "flight.hpp"
#include <chrono>

namespace solar {
// Hypothetical two-stage vehicle on a nonrotating spherical Earth. The pad is
// on +x. Local up follows the radius, and downrange initially points along +y.
struct Ascent {
    enum class Phase { ready, booster, upper, coast, orbit, failed };
    static constexpr int hz=8, stepsPerWorld=225;
    static constexpr std::array rates{1,2,4,8,16,32,64};
    static constexpr double boosterFuel=300000, upperFuel=80000; // kg
    static constexpr double boosterDry=30000, upperDry=12000; // includes payload

    Phase phase=Phase::ready;
    perihelion::Tracer state{{earthRadius,0,0},{}};
    bool paused=false;
    int rate=4;
    double fuel=boosterFuel+upperFuel, thrust=0, tilt=0; // kg, N, degrees from up
    double load=0, peakLoad=0, dynamicPressure=0, peakQ=0, insertionDv=0; // g, g, Pa, Pa, m/s
    std::vector<perihelion::Vec3> path{{earthRadius,0,0}};

    bool done() const { return phase==Phase::orbit || phase==Phase::failed; }
    bool success() const { return phase==Phase::orbit; }
    int stage() const { return separated ? 2 : 1; }
    double mass() const { return fuel+upperDry+(separated ? 0 : boosterDry); }
    double seconds() const { return double(steps)/hz; }
    double altitude() const { return norm(state.position)-earthRadius; }
    double speed() const { return norm(state.velocity); }
    double radialSpeed() const;
    std::uint64_t worldSteps() const { return steps/stepsPerWorld; }
    void launch();
    void advance(std::chrono::nanoseconds wallTime);

private:
    bool separated=false;
    std::uint64_t steps=0, fraction=0;
    void step();
    void circularize();
};
} // namespace solar
