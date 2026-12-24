#pragma once

#include "attachments.hpp"
#include "actuators.hpp"
#include "centers.hpp"
#include "controls.hpp"
#include "slosh.hpp"
#include "runway.hpp"
#include <array>
#include <chrono>

namespace solar {
// Fictional components. Masses include pilot and systems in the airframe.
// SI units, dragArea = Cd A, fuelRate in kg per N of thrust per second.
struct Airframe { const char* name; double length,mass,dragArea; };
struct Wing { const char* name; double span,area,mass,maxLift,slope; };
struct Jet { const char* name; double thrust,mass,fuelRate; };
struct LandingGear { const char* name; double height,mass,rolling,maxSink,dragArea; };
struct AirTank { const char* name; double capacity,mass; };
struct Tail { const char* name; double mass,pitchRate,dragArea; };

inline constexpr std::array airframes{
    Airframe{"Swift",11,1450,.32}, Airframe{"Arrow",8.5,1020,.23}, Airframe{"Courier",13,1960,.48}
};
inline constexpr std::array wings{
    Wing{"Gull",12,24,460,1.45,4.9}, Wing{"Soarer",15,32,610,1.6,5.2},
    Wing{"Dart",9,18,370,1.25,4.3}
};
inline constexpr std::array jets{
    Jet{"Breeze",14500,440,2.4e-5}, Jet{"Whisper",10500,320,1.9e-5},
    Jet{"Torrent",22000,690,3.2e-5}
};
inline constexpr std::array landingGears{
    LandingGear{"Field",1.15,190,.025,4,.09}, LandingGear{"Sprint",.85,140,.016,2.5,.065},
    LandingGear{"Rugged",1.4,280,.038,6,.16}
};
inline constexpr std::array airTanks{
    AirTank{"Standard",500,75}, AirTank{"Light",250,48}, AirTank{"Range",900,130}
};
inline constexpr std::array tails{
    Tail{"Fin",145,10,.065}, Tail{"V-tail",115,8,.045}, Tail{"Twin",190,15,.095}
};

struct Aircraft {
    int airframe=0,wing=0,engine=0,gear=0,tank=0,tail=0;
    std::vector<Attachment> parts;
    double wingStation=.485,jetStation=.323,tailStation=.143,gearStation=.402,tankStation=.485;
    bool operator==(const Aircraft&) const = default;
    bool valid() const;
    double dryMass() const;
    double mass() const { return dryMass()+capacity(); }
    double capacity() const;
    double area() const;
    double thrust() const;
    double stallSpeed() const; // sea level, full fuel, wings level
};

// Hull intersection used by both the visual mount and its physical load.
double aircraftRadius(const Aircraft&,double station,double angle);

struct PlaneTank {
    int group=-1,copy=0; // -1 for the paired wing tanks, otherwise attachment index
    double capacity=0,kg=0;
    bool operator==(const PlaneTank&) const = default;
};

// Nose, starboard main, port main. Positive spin rolls the tire forward.
// The old editor geometry is the resting pose with 60 mm of compression.
struct Wheel {
    double compression=.06,spin=0,angle=0,steer=0; // m, rad/s, rad, rad
    double load=0,slip=0; // normal N, contact patch slip speed m/s
    bool contact=true;
    bool operator==(const Wheel&) const = default;
};
double wheelRadius(const Aircraft&,int index);
perihelion::Vec3 wheelHub(const Aircraft&,int index,double extension=1.,double compression=.06);

// Local dynamics in windless air. At Sage Flats +X is north, +Y up, +Z east.
// Degrees: pitch nose up, bank right wing down, heading from +X toward +Z.
struct PlaneFlight {
    enum class Phase { ready, roll, flying, landed, crashed, rollout };
    enum class Strike { none, wing, jet, tank, tail, gear };
    static constexpr double runwayStart=runway::first,runwayEnd=runway::last,runwayHalfWidth=runway::halfWidth;
    static constexpr int hz=120;
    static constexpr std::array rates{.25,.5,1.,2.,4.,8.};
    PlaneFlight() : PlaneFlight(Aircraft{}) {}
    explicit PlaneFlight(Aircraft aircraft);
    static PlaneFlight finalApproach(Aircraft design={});

    Aircraft design;
    Phase phase=Phase::ready;
    Strike strike=Strike::none;
    // Guidance commands attitude hold. With guidance off the pilot can
    // command angles (sas) or actual elevator and aileron targets (!sas).
    bool paused=false,automatic=true,sas=true,stalled=false;
    bool landingGuide=false;
    bool fromApproach=false; // reset origin, independent of guidance takeover
    int rate=2;
    double x=0,y=0,z=0,vx=0,vy=0,vz=0;
    // Active rotations from body xyz into the local world. Euler angles
    // below are readouts only. They are ambiguous at a vertical heading.
    Quaternion orientation{},hold{};
    perihelion::Vec3 stick{}; // normalized pitch, roll, yaw in pilot order
    Actuators jets=Actuators::aircraft();
    std::vector<PlaneTank> tanks;
    Slosh slosh;
    std::array<Wheel,3> wheels{};
    bool gearDown=true,brakes=false;
    double gearExtension=1,gearLoad=0,touchdownSpeed=0;
    double pitch=0,bank=0,heading=0,pitchTarget=0,bankTarget=0;
    // Body rates in rad/s, positive for right wing down, nose up, nose right.
    // Heading is the nose azimuth. The ground track follows atan2(vz,vx).
    double rollRate=0,pitchRate=0,yawRate=0;
    perihelion::Vec3 moment{}; // applied r × F including surfaces, N m (+roll, -yaw, +pitch)
    Deflection deflection{}; // actual angles in degrees, independent of targets
    Stress stress{};
    // Right/left wing roots, tail, airframe, then each mount by group and copy.
    using LoadResponse=std::array<double,4+2*maxAttachments>;
    LoadResponse loadResponse{};
    double rudderTarget=0; // manual bias, +/-25 degrees
    int flapTarget=0; // 0, 15 or 30 degrees
    double throttle=1,fuel=0,thrust=0,lift=0,drag=0,alpha=0; // kg, N, degrees
    std::uint64_t steps=0,fraction=0;
    double seconds() const { return double(steps)/hz; }
    double speed() const { return std::hypot(vx,vy,vz); }
    double mass() const { return design.dryMass()+fuel; }
    bool done() const { return phase==Phase::landed || phase==Phase::crashed; }
    bool success() const { return phase==Phase::landed; }
    bool onRunway() const { return runway::paved(x,z); }
    double height() const; // resting gear datum above terrain in metres
    perihelion::Tracer earthFixed() const { return runway::fixed({x,y,z},{vx,vy,vz}); }
    bool onWheels() const { return wheels[0].contact || wheels[1].contact || wheels[2].contact; }

    void launch();
    void toggleGear();
    void setBrakes(bool value) { brakes=value && !done(); }
    perihelion::Vec3 tankPosition(std::size_t index) const;
    void setStick(double pitchUp,double rollRight,double yawRight);
    void setWheels(bool enabled) { if (!done()) jets.wheels=enabled; }
    void setTank(int index,double kg);
    Centers centers() const;
    perihelion::Vec3 angularMomentum() const; // world kg m²/s about CG, including wheels
    void setOrientation(Quaternion value);
    void adjust(double power,double pitchDegrees,double bankDegrees=0);
    void setFlaps(int degrees);
    void rudder(double deltaDegrees);
    void setSas(bool enabled);
    void setAutopilot(bool enabled);
    void advance(std::chrono::nanoseconds elapsed);
private:
    void guide();
    void step();
};

namespace aircraftState {
void write(StateWriter&,const Aircraft&);
void write(StateWriter&,const PlaneFlight&);
Aircraft readAircraft(StateReader&);
PlaneFlight readFlight(StateReader&);
}
} // namespace solar
