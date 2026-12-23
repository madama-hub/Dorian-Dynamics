#pragma once

#include "flight.hpp"
#include "attitude.hpp"
#include "rocket.hpp"
#include <algorithm>
#include <chrono>

namespace solar {
namespace flightState { struct Private; }
// Hypothetical staged vehicle on a nonrotating spherical Earth. The pad is
// on +x. Local up follows the radius, and downrange initially points along +y.
struct Ascent {
    enum class Phase { ready, booster, upper, coast, orbit, failed };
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
    bool gimbalEnabled=true;
    double (*terrain)(perihelion::Vec3 unitUp)=nullptr;
    int planeDegrees=0;
    bool autopilot=true;
    double throttle=1, yaw=0, roll=0; // fraction, degrees, degrees
    double pitchTarget=0, yawTarget=0, rollTarget=0; // degrees in the local horizon
    std::vector<perihelion::Vec3> path{{earthRadius,0,0}};

    bool done() const { return phase==Phase::orbit || phase==Phase::failed; }
    bool success() const { return phase==Phase::orbit; }
    int stage() const { return active+1; }
    double stageFuel() const { return std::max(0.,fuel-reserve); }
    double mass() const { return dry+fuel; }
    double seconds() const { return double(steps)/hz; }
    double altitude() const { return std::max(0.,norm(state.position)-earthRadius); }
    double speed() const { return norm(state.velocity); }
    double radialSpeed() const;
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
        low, high, impulse, insufficientFuel, spin, structure, count
    };
    Failure failure=Failure::none;
    int active=0;
    double dry=0, reserve=0; // attached dry mass and propellant above this stage
    std::uint64_t steps=0, fraction=0;
    void attach(int index);
    void fail(Failure code);
    double commandedThrust() const;
    Attitude turn(const RocketBody& body,perihelion::Vec3 midV,double density,Deflection& midDeflection);
    void refreshLoads();
    void readAngles();
    void step();
    void circularize();
};
} // namespace solar
