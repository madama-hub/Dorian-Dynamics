#pragma once

#include "attachments.hpp"
#include "centers.hpp"
#include "controls.hpp"
#include "slosh.hpp"
#include <array>
#include <vector>

namespace solar {
// Fictional components. SI throughout. Engine ratings are at sea level.
// Tank capacity is combined usable propellant mass.
struct Engine { const char* name; double thrust, exhaustSpeed, mass; };
struct Tank { const char* name; double capacity, dryMass, height; };

inline constexpr std::array engines{
    Engine{"Ridge",  2.00e6,3000,2000},
    Engine{"Wisp",   1.15e6,3550,2000},
    Engine{"Petrel", 0.46e6,4050,1200},
    Engine{"Bison",  3.20e6,2850,3500}
};
inline constexpr std::array tanks{
    Tank{"T-100",100000,8000,11.0},
    Tank{"T-40",  40000,4000, 4.7},
    Tank{"T-15",  15000,1700, 2.4},
    Tank{"T-65",  65000,5500, 7.2}
};

// Hardware added above the baseline capsule. The baseline structure is
// included in the original stage mass budget to preserve legacy flights.
struct Module { const char* name; double addedMass, height; };
inline constexpr int stationModule=3;
inline constexpr double stationPayload=2000.; // plus hardware = 4200 kg dry + 120 kg RCS
inline constexpr std::array modules{
    Module{"Crew",0,5}, Module{"Survey",500,5.8}, Module{"Cargo",1500,7.2},
    Module{"Station",2320,6}
};

struct Stage {
    int engine=1, engines=1, tank=1, tanks=1; // catalogue index, count
    bool valid() const;
    double dryMass() const;
    double capacity() const;
    double thrust() const;
    double exhaustSpeed() const;
    double height() const;
    bool operator==(const Stage&) const = default;
};

// Body axes: +x nose, +y east and +z north on the initial pad. Moments
// about the current mass center, excluding guidance actuators and gravity.
struct RocketLoads {
    perihelion::Vec3 thrustMoment{},aeroMoment{},aeroForce{},thrustForce{};
    Stress stress{};
};

// Indices refer to the original vehicle. For a side tank, tank is -1 and
// group/copy identify the mount. Center includes the liquid displacement.
struct TankState {
    int stage, tank, group, copy;
    double fuel, capacity;
    perihelion::Vec3 center;
    double radius=0,length=0;
    perihelion::Vec3 offset{},velocity{};
    int surface=-1;
};

// Actual kilograms on the active stage when a valve has disturbed
// the usual forward-first drain. Radial tanks share a common fill ratio.
struct TankLayout {
    double aft=0, forward=0, radial=0;
    bool operator==(const TankLayout&) const = default;
};

struct RocketBody {
    using Vec3=perihelion::Vec3;
    // Optional output from the common force pass. Entry zero is the
    // core, with one entry per attached physical copy thereafter.
    struct Reaction { Vec3 aero; double ratio; };
    struct Reactions {
        std::array<Reaction,1+8*maxAttachments> surfaces;
        double gimbal;
    };
    static constexpr double gimbalLimit=6, gimbalRate=24, pivot=1.5; // deg, deg/s, m
    struct Surface {
        Vec3 point;
        double dragArea;
        Vec3 normal{},joint{},centroid{};
        int group=-1,copy=0;
        double kg=0,rated=0;
    };
    std::vector<Surface> surfaces;
    std::vector<TankState> propellant;
    Vec3 center{},thrustPoint{},finCenter{};
    Vec3 liquidMomentum{}; // angular momentum of liquid motion relative to the bus, kg m²/s
    double mass=0,power=0,finArea=0,corePower=0;
    Vec3 diagonal{},offDiagonal{}; // inertia tensor, kg m². Off diagonal order xy, xz, yz
    Vec3 momentum(Vec3 omega) const;
    Vec3 acceleration(Vec3 torque,Vec3 omega) const;
    bool advanceSlosh(Slosh& slosh,double dt,Vec3 specific,Vec3 omega,Vec3 alpha);
    RocketLoads loads(double thrust,double density,Vec3 airVelocity,Vec3 omega={},
                      Deflection deflection={},double dragFactor=1.,Reactions* details=nullptr) const;
};

struct Rocket {
    // Bottom stage first. Each stage carries all the stages above it.
    std::vector<Stage> stages{{0,3,0,3},{1,1,1,2}};
    double payload=2000;
    bool automatic=true;
    int module=0;
    std::vector<Attachment> parts;
    bool valid() const;
    double mass(int active=0) const;
    double fuel(int active=0) const;
    double twr(int active=0) const;
    double deltaV(int active=0) const;
    double stageDeltaV(int index) const;
    double stageDryMass(int index) const;
    double stageCapacity(int index) const;
    double stageThrust(int index,double pressure=101325.) const;
    double stageExhaustSpeed(int index,double pressure=101325.) const;
    double dragArea(int active=0) const;
    RocketBody body(int active=0,double activeFill=1.,double payloadUsed=0.,
                    const Slosh& slosh={},const TankLayout* layout=nullptr) const;
    double height(int active=0) const;
    bool operator==(const Rocket&) const = default;
};
} // namespace solar
