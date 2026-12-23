#pragma once

#include "controls.hpp"
#include <functional>
#include <optional>
#include <vector>

namespace solar {
// One rotational degree of freedom about the body +Z axis. A fixture
// constrains translation, roll and yaw. Its constant bias torque balances
// the selected steady incidence even for designs which cannot trim in flight.
struct PitchLoad {
    double moment; // N m, including physical damping but excluding fixture
    Stress stress;
};
struct PitchRig {
    double inertia; // kg m² about center of mass
    double initial, travel, slew; // pitch actuator degrees and deg/s
    std::function<PitchLoad(double,double,double)> load; // alpha rad, rate rad/s, actual deg
    std::function<double(double,double)> command; // angle error rad, rate rad/s -> degrees
};
PitchRig pitchRig(const Aircraft&,double fill,double speed,Deflection);
PitchRig pitchRig(const Rocket&,int active,double fill,double speed,Deflection);

struct PitchPoint {
    double time,offset,rate; // seconds, alpha minus reference in degrees, deg/s
    double command,actual; // deg
    double moment; // net N m including fixture
    Stress stress;
};
struct PitchTrace {
    enum class Stop { complete, overload, angle, rate };
    std::vector<PitchPoint> points;
    Stop stop=Stop::complete;
    std::optional<double> settled; // stays within 5% and 0.25 deg/s for final >=0.5 s
};
struct PitchComparison {
    static constexpr int seconds=8;
    static constexpr double kick=3.; // positive initial pitch offset, degrees
    double biasMoment=0;
    std::optional<double> damping; // local linearized, controls fixed
    PitchTrace fixed,sas;
};
PitchComparison disturb(const PitchRig&,double alphaDeg,int hz=120);
} // namespace solar
