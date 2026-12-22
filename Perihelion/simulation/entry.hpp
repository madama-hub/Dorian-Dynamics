#pragma once

#include "flight.hpp"
#include <algorithm>
#include <chrono>

namespace solar {
// A separate Earth-relative exercise, starting at an instantaneous impulse
// from a low Earth orbit. SI units throughout, except for load in standard g.
struct EntryFlight {
    enum class Phase { ready, coast, entry, chute, landed, crashed };
    static constexpr std::array rates{1,2,4,8,16,32,64,128,256};
    static constexpr double targetPerigee=20000, entryHeight=120000;
    static constexpr double chuteHeight=2500, chuteSpeed=150, landingSpeed=10;

    explicit EntryFlight(perihelion::Tracer initialState);
    bool valid=false, paused=true;
    int rate=128; // simulated seconds per wall second
    Phase phase=Phase::ready;
    Maneuver burn{0,0,0,0};
    perihelion::Tracer state;
    double load=0, peakLoad=0, dynamicPressure=0, peakQ=0;

    void launch(perihelion::Tracer postBurn);
    void advance(std::chrono::nanoseconds wallTime);
    bool done() const { return phase==Phase::landed || phase==Phase::crashed; }
    bool success() const { return phase==Phase::landed; }
    double altitude() const { return done()?0.:std::max(0.,norm(state.position)-earthRadius); }
    double speed() const { return norm(state.velocity); }
    double radialSpeed() const; // outward positive
    double seconds() const { return t; }

private:
    std::int64_t fraction=0;
    double t=0, deployedAt=-1;
    void step();
    void telemetry();
};
} // namespace solar
