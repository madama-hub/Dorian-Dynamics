#pragma once

#include <algorithm>
#include <cmath>

namespace solar {
struct Rocket;
struct Aircraft;

// Degrees. Positive commands pitch the nose up, roll right wing down,
// yaw the nose right. Positive flap extends both trailing edges down.
// Gimbal angles describe the thrust vector toward body +Y and +Z.
// The nozzle and exhaust point opposite that vector.
struct Deflection {
    double elevator=0,aileron=0,rudder=0,flap=0;
    double gimbalY=0,gimbalZ=0;
    bool operator==(const Deflection&) const = default;
};

enum class Member { none, wing, tail, mount, airframe, stage, engine, fin };
struct Stress {
    Member member=Member::none;
    double ratio=0; // load divided by allowable load
    int group=-1,copy=0; // mounted part index or -1 for stock
    bool failed() const { return ratio>=1.; }
    bool operator==(const Stress&) const = default;
};

namespace structure {
// Independent ultimate force (N) and bending moment (N m) of a mount.
// A short lever arm cannot protect a fastener from pure force.
inline double mountLoad(double force,double moment,double forceLimit,double momentLimit) {
    return std::max(force/forceLimit,moment/momentLimit);
}

// Exact integration of tau * dr/dt + r = demand for a held normalized
// load over dt seconds. Unloading releases stress. A gross overload can
// still tear through a mount in one step. All thresholds are design values.
inline constexpr double aircraftTau=.055,radialTau=.18,rupture=1.6;
inline double response(double previous,double demand,double dt,double tau) {
    if (demand>=rupture) return demand;
    return std::lerp(previous,demand,-std::expm1(-dt/tau));
}
} // namespace structure

// Neutral pitch derivative dM/d(alpha) in N m per radian at zero
// incidence, controls fixed. Negative slope is restoring.
// Moment is signed nose-up N m at the selected angle of attack.
struct Stability {
    double slope=0,moment=0;
    Stress stress{};
};
Stability analyze(const Aircraft&,double fill,double speed,double alphaDeg,Deflection);
Stability analyze(const Rocket&,int active,double fill,double speed,double alphaDeg,Deflection);
} // namespace solar
