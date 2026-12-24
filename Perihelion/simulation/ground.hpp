#pragma once

#include <array>
#include <chrono>
#include <cstdint>

namespace solar {
// Local frame at pad level. +x east, +y up, +z south. The vehicle's foot
// is the contact point. Positive tilt is east and positive bank is south.
struct Ground {
    // Centre of the Sage Flats roundabout in metres from the live rocket pad.
    static constexpr double campusEast=-460.;
    static constexpr double target=90, ceiling=120; // m, guidance targets
    static constexpr double padRadius=12, touchdownRadius=8;
    static constexpr double maxVertical=3, maxLateral=2, maxTilt=7;
    static constexpr double dryMass=12000, capacity=6000; // kg
    static constexpr double maxThrust=380000, exhaustSpeed=2860, gravity=9.81;
    static constexpr int hz=120;
    static constexpr std::array rates{.25,.5,1.,2.,4.,8.};
    enum class Phase { ready, flying, landed, crashed };

    Phase phase=Phase::ready;
    bool automatic=true, approaching=false, paused=false;
    int rate=2;
    double x=0, y=0, z=0, vx=0, vy=0, vz=0, peak=0; // m and m/s
    double fuel=capacity, throttle=.84, tilt=0, bank=0; // kg, fraction, degrees
    std::uint64_t steps=0, fraction=0;

    static double terrain(double x,double z=0);
    static double ungraded(double x,double z); // before the runway and circuit cut
    double height() const { return y-terrain(x,z); }
    double horizontalSpeed() const;
    double padDistance() const;
    double attitude() const; // combined angle from up in degrees
    double seconds() const { return double(steps)/hz; }
    double mass() const { return dryMass+fuel; }
    double thrust() const { return phase==Phase::flying && fuel>0 ? maxThrust*throttle : 0; }
    bool done() const { return phase==Phase::landed || phase==Phase::crashed; }
    bool success() const;
    void launch();
    void adjust(double power, double degrees, double lateral=0);
    void advance(std::chrono::nanoseconds elapsed);

private:
    void guide();
    void step();
};
} // namespace solar
