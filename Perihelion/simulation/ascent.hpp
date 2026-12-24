#pragma once

#include "flight.hpp"
#include "attitude.hpp"
#include "rocket.hpp"
#include "resources.hpp"
#include "part_health.hpp"
#include "debris.hpp"
#include "booster.hpp"
#include "actuators.hpp"
#include <algorithm>
#include <chrono>

namespace solar {
namespace flightState { struct Private; }
// One two-axis mode at each interstage. Angles in radians, rates in rad/s.
// Positive pitch bends the upper stack toward body +Y, yaw toward +Z.
struct FlexJoint {
    static constexpr double stiffness=2.4e8, damping=.22, limit=3.e7; // N m/rad, fraction critical, N m
    double pitch=0,yaw=0,pitchRate=0,yawRate=0;
    double moment=0; // resultant spring and damper moment, N m
    double angle() const { return std::hypot(pitch,yaw); }
    double ratio() const { return moment/limit; }
    bool failed() const { return ratio()>=1.; }
    void advance(double dt,double pitchMoment,double yawMoment,double pitchInertia,double yawInertia);
    bool operator==(const FlexJoint&) const = default;
};
// Hypothetical staged vehicle in Earth-fixed launch coordinates. The pad is
// on +x. Local up follows the radius, and downrange initially points along +y.
struct Ascent {
    enum class Phase { ready, booster, upper, coast, orbit, failed };
    enum class SAS { hold, free, prograde, direct };
    static constexpr int hz=8, stepsPerWorld=225;
    static constexpr std::array rates{1,2,4,8,16,32,64};
    // Reference vehicle weights retained for the original two-stage example.
    static constexpr double boosterFuel=300000, upperFuel=80000;
    static constexpr double boosterDry=30000, upperDry=12000;

    Ascent() : Ascent(Rocket{}) {}
    explicit Ascent(Rocket rocket);
    Rocket design;
    Phase phase=Phase::ready;
    perihelion::Tracer state{{earthRadius,0,0},{}};
    bool paused=false, waiting=false;
    const char* reason="";
    double lastSeparationTime=-1;
    int rate=2;
    double fuel=0, thrust=0, tilt=0; // kg, N, degrees from up
    double load=0, peakLoad=0, dynamicPressure=0, peakQ=0, insertionDv=0; // g, g, Pa, Pa, m/s
    double heatRate=0, peakHeatRate=0, heatLoad=0; // W/m², W/m², J/m²
    Attitude attitude{};
    static constexpr double gimbalLimit=RocketBody::gimbalLimit,gimbalRate=RocketBody::gimbalRate;
    Deflection deflection{};
    Stress stress{};
    PartHealth parts;
    bool gimbalEnabled=true;
    double (*terrain)(perihelion::Vec3 unitUp)=nullptr;
    int planeDegrees=0;
    bool autopilot=true;
    SAS sas=SAS::hold;
    double pitchRate=0,yawRate=0,rollRate=0; // commanded body rates in degrees/s
    perihelion::Vec3 stick{}; // direct input about body XYZ, normalized to [-1,1]
    std::array<FlexJoint,3> joints{}; // indexed by original lower stage
    FlexJoint joint; // highest loaded attached joint for the summary display
    Actuators jets;
    Resources resources;
    Slosh slosh;
    DebrisField debris;
    bool recovery=false;
    Booster booster;
    double throttle=1, yaw=0, roll=0; // fraction, degrees, degrees
    double pitchTarget=0, yawTarget=0, rollTarget=0; // degrees in the local horizon
    std::vector<perihelion::Vec3> path{{earthRadius,0,0}};

    bool done() const { return phase==Phase::orbit || phase==Phase::failed; }
    bool success() const { return phase==Phase::orbit; }
    int stage() const { return active+1; }
    double stageFuel() const { return std::max(0.,fuel-reserve); }
    double recoveryReserve() const;
    double availableFuel() const;
    void setFeed(bool open);
    void setCrossfeed(bool open);
    void setGenerator(bool enabled);
    void setRecovery(bool enabled);
    double rcsUsed() const { return Actuators::capacity-jets.propellant; }
    double mass() const { return dry+fuel-rcsUsed(); }
    RocketBody body() const;
    std::vector<TankState> tanks() const { return body().propellant; }
    int criticalJoint() const;
    double seconds() const { return double(steps)/hz; }
    // Sample the drawing at the playhead between committed 125 ms steps.
    // None of these temporary values enter the integrator or save file.
    struct DisplayPose {
        perihelion::Tracer state;
        Quaternion orientation;
    };
    double displayRemainder() const;
    DisplayPose displayPose() const;
    Booster displayBooster() const;
    DebrisField displayDebris() const;
    double altitude() const { return std::max(0.,norm(state.position)-earthRadius); }
    double speed() const { return norm(state.velocity); }
    double radialSpeed() const;
    double mach() const;
    double isp() const;
    RocketLoads loads() const;
    std::uint64_t worldSteps() const { return steps/stepsPerWorld; }
    // A frame that straddles insertion may still have physical time left.
    std::chrono::nanoseconds coastRemainder() const {
        return std::chrono::nanoseconds(success()?fraction/hz:0);
    }
    void launch();
    bool separate();
    void adjust(double power,double pitchDegrees,double yawDegrees=0,double rollDegrees=0);
    void setAutopilot(bool enabled);
    void setSAS(SAS mode);
    void setStick(double pitchUp,double rollRight,double yawRight);
    void setGimbal(bool enabled);
    void abort();
    double angularRate() const; // degrees per second
    std::array<perihelion::Vec3,3> localBasis() const; // vehicle axes in east/up/south
    void advance(std::chrono::nanoseconds wallTime);

private:
    friend struct flightState::Private;
    // Stored numerically in saved flights. Append new codes at the end.
    enum class Failure {
        none, aborted, badDesign, liftoff, impact, timeout, empty, transverse,
        low, high, impulse, insufficientFuel, spin, structure, feed, power, count
    };
    Failure failure=Failure::none;
    int active=0;
    double dry=0, reserve=0; // attached dry mass and propellant above this stage
    std::uint64_t steps=0, fraction=0;
    void attach(int index);
    void fail(Failure code);
    double commandedThrust(bool legacy=false) const;
    Attitude turn(RocketBody body,perihelion::Vec3 midV,double density,double dragFactor,
                  double pressureAtm,Deflection& midDeflection,perihelion::Vec3& jetImpulse);
    void refreshLoads(double elapsed=0.);
    RocketLoads loadDetails(const RocketBody&,RocketBody::Reactions*) const;
    void readAngles();
    void step();
    void circularize();
};
} // namespace solar
