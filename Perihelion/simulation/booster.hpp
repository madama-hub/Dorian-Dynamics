#pragma once

#include "debris.hpp"
#include "damage.hpp"
#include "contact.hpp"

namespace solar {
// Detached rigid stage. State is the mass center in the rotating launch
// frame before the inclination transform, in metres and m/s. Body +X points
// toward the interstage, +Y east and +Z north on a zero-inclination pad.
struct Booster {
    using Vec3=perihelion::Vec3;
    using Terrain=double (*)(Vec3);
    enum class Phase { stowed, coast, braking, landing, landed, crashed };
    static constexpr double maxVertical=3.,maxHorizontal=2.,maxTilt=7.;
    static constexpr double legHeight=1.5,legRadius=4.5;
    static constexpr double padRange=621700.; // m east of the pad at the equator

    Phase phase=Phase::stowed;
    bool automatic=true,legs=false;
    perihelion::Tracer state{{earthRadius,0,0},{}};
    Vec3 origin{},stick{}; // mesh base to CM in body axes, normalized pilot commands
    Attitude attitude{}; // orientation, body rates relative to launch frame and applied torque
    Vec3 gimbal{},fins{},lateralForce{}; // thrust vector slopes, fin command (rad), body fin force (N)
    double separatedAt=0,fuel=0,throttle=0,thrust=0;
    double tilt=0,yaw=0,roll=0; // degrees from local vertical toward east, north, axial
    double terrainHeight=0,contactVertical=0,contactHorizontal=0;
    BoosterHeat damage{};
    contact::Pads compression{},normalLoad{}; // m, N in the drawing's foot order
    double touchTime=-1,peakStroke=0; // s from release, m
    const char* reason="";

    bool launched() const { return phase!=Phase::stowed; }
    bool done() const { return phase==Phase::landed || phase==Phase::crashed; }
    bool active() const { return launched() && !done(); }
    bool success() const { return phase==Phase::landed; }
    double seconds() const { return age; }
    double altitude() const { return norm(state.position)-earthRadius; }
    double clearance() const;
    double speed() const { return norm(state.velocity); }
    double radialSpeed() const;
    double horizontalSpeed() const;
    double mass() const { return dry+fuel; }
    Quaternion orientation() const { return attitude.orientation; }
    Vec3 inertia() const;
    void setAutomatic(bool enabled);
    void adjust(double power,double pitchDegrees,double yawDegrees=0);
    void setStick(double pitchUp,double rollRight,double yawRight);
    void toggleLegs();
    void separate(const Fragment&,const Rocket&,double seconds,int planeDegrees,Terrain);
    void advance(double dt,const Rocket&,int planeDegrees,Terrain);
    Booster displaySample(double remainder,const Rocket&,int planeDegrees,Terrain) const;
    void write(StateWriter&) const;
    void read(StateReader&,const Rocket&);

private:
    double age=0,dry=0,length=0,targetTilt=0,targetYaw=0,targetRoll=0;
    double trimStop=-1; // kg remaining at burn cutoff, negative before planning
    bool entryComplete=false;
    void readAngles();
    void planTrim(const Rocket&,int planeDegrees,Terrain);
    void legacyContact();
    enum class Strike { none, retracted, body, bottom };
    Strike strike=Strike::none;
    contact::Shear shear{};
    double quiet=0;
    void finish(Strike);
    void touch(int plane,Terrain);
    void settle(double dt,int plane,Terrain);
    double touchdownGap(int plane,Terrain) const;
    void sampleGround(int planeDegrees,Terrain);
    void step(double dt,const Rocket&,int planeDegrees,Terrain);
};
}
