#pragma once

#include "debris.hpp"

namespace solar {
// A detached first stage. Powered point-mass translation and a rate-limited
// attitude servo. State is the mass center in Ascent's unrotated launch frame.
struct Booster {
    using Vec3=perihelion::Vec3;
    using Terrain=double (*)(Vec3);
    enum class Phase { stowed, coast, braking, landing, landed, crashed };
    static constexpr double maxVertical=3.,maxHorizontal=2.,maxTilt=7.;
    static constexpr double legHeight=1.5,legRadius=4.5;

    Phase phase=Phase::stowed;
    bool automatic=true,legs=false;
    perihelion::Tracer state{{earthRadius,0,0},{}};
    Vec3 origin{},stick{}; // mesh base to CM in body axes, normalized pilot commands
    double separatedAt=0,fuel=0,throttle=0,thrust=0;
    double tilt=0,yaw=0,roll=0; // degrees from local vertical toward east, north, axial
    double terrainHeight=0,contactVertical=0,contactHorizontal=0;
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
    Quaternion orientation() const;
    void setAutomatic(bool enabled);
    void adjust(double power,double pitchDegrees,double yawDegrees=0);
    void setStick(double pitchUp,double rollRight,double yawRight);
    void toggleLegs();
    void separate(const Fragment&,const Rocket&,double seconds,int planeDegrees,Terrain);
    void advance(double dt,const Rocket&,int planeDegrees,Terrain);
    void write(StateWriter&) const;
    void read(StateReader&,const Rocket&);

private:
    double age=0,dry=0,length=0,targetTilt=0,targetYaw=0;
    bool entryComplete=false;
    void contact();
    void sampleGround(int planeDegrees,Terrain);
    void step(double dt,const Rocket&,int planeDegrees,Terrain);
};
}
