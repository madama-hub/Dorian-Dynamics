#pragma once

#include "actuators.hpp"
#include "booster.hpp"
#include "damage.hpp"
#include "docking.hpp"
#include "rocket.hpp"
#include <cstdint>
#include "solar.hpp"

namespace solar {
// A launched vehicle keeps its inertial attitude after insertion. Rates,
// control inputs, torques and the inertia tensor are in body axes. The
// quaternion maps those axes to Earth-relative ICRF, just like the orbit.
struct OrbitControl {
    using Vec3=perihelion::Vec3;
    static constexpr std::int64_t tick=125'000'000; // physical ns, eight impulses/second
    Actuators jets;
    Docking dock;
    struct Transfer {
        std::uint64_t remaining=0; // physical nanoseconds to the matching burn
        Vec3 arrival{};
    } transfer;
    // A separation keyframe rides with the pilot's tape. Rewind before
    // release automatically selects the previous free-flight trajectory.
    struct StationOrigin {
        Timeline::Ticks at=0;
        perihelion::Tracer base{}; // state on the grid boundary at/before at
        Quaternion orientation{};
        double fuel=Actuators::capacity;
        PowerBus bus{};
    };
    std::optional<StationOrigin> released;
    Resources resources;
    Shield shield;
    Booster booster; // shares the pilot clock after insertion
    Slosh slosh;
    Attitude attitude;
    Vec3 stick{};
    bool sas=true;
    double fuelExchange=0; // net main propellant received via the station, kg
    double fuel=0; // kg, remaining main propellant across all attached stages
    std::int64_t remainder=0;

    void setStick(double pitchUp,double rollRight,double yawRight) {
        auto unit=[](double v) { return std::clamp(v,-1.,1.); };
        stick={unit(rollRight),unit(yawRight),-unit(pitchUp)};
    }

    // Display only. Coast from the most recent control sample with its
    // angular velocity. Never feed an extrapolated pose back to dynamics.
    Quaternion displayOrientation() const {
        return (attitude.orientation*Quaternion::fromRotation((remainder*1.e-9)*attitude.omega)).normalized();
    }

    RocketBody body(const Rocket& design,int active) const {
        const double capacity=design.stageCapacity(active);
        const double fill=capacity>0?(fuel-design.fuel(active+1))/capacity:0.;
        return design.body(active,fill,Actuators::capacity-jets.propellant,slosh,resources.layout());
    }
    double mass(const Rocket& design,int active) const {
        return design.mass(active)-design.fuel(active)+fuel-(Actuators::capacity-jets.propellant);
    }
    bool translating() const {
        return jets.rcs && jets.propellant>0. && jets.translation!=Vec3{};
    }
    bool settled() const {
        return attitude.omega==Vec3{} && stick==Vec3{} && !translating() && !slosh.active();
    }
    void clearOutput() { attitude.torque=jets.torque=jets.wheelTorque=jets.force={}; }

    // One fixed interval. Return the impulse per unit mass in inertial
    // axes, to be recorded once by the orbital trajectory solver.
    Vec3 step(RocketBody rigid,double power=1.) {
        constexpr int subdivisions=4;
        constexpr double h=.125/subdivisions;
        constexpr double rate=.3490658503988659; // 20 degrees/s in rate mode
        const double initialPropellant=jets.propellant;
        Vec3 dv{};
        for (int i=0;i<subdivisions;++i) {
            const auto spin=attitude.omega;
            const auto rotor=jets.momentum;
            const auto total=rigid.momentum(spin)+rotor+rigid.liquidMomentum;
            Vec3 request;
            if (sas) {
                // Rate servo, including the torque required to carry a
                // spinning wheel in the rotating spacecraft frame.
                request=rigid.momentum(5.*(rate*stick-spin))+rotation::cross(spin,total);
            } else {
                request=rotation::product(stick,jets.authority());
                // Taper pilot torque adding spin at high rate. A reversed
                // stick always retains its braking authority.
                if (request.x*spin.x+request.y*spin.y+request.z*spin.z>0)
                    request=std::clamp((2.-norm(spin))/.5,0.,1.)*request;
            }
            const double before=jets.propellant;
            PowerBus::actuate(jets,request,spin,0.,h,power);
            const Vec3 external=jets.torque-jets.wheelTorque;
            // Advance total angular momentum (bus + wheels + liquid) in inertial
            // space. Wheel exchange is internal. Express it in the new
            // body axes before solving I omega = H - H_wheel.
            const auto predict=Quaternion::fromRotation((.5*h)*spin);
            const Vec3 mid=rigid.acceleration(predict.conjugate().rotate(total)
                            +(.5*h)*external-.5*(rotor+jets.momentum)-rigid.liquidMomentum,{});
            const auto half=Quaternion::fromRotation((.5*h)*mid);
            const auto turn=half*half;
            const auto inertial=attitude.orientation*half;
            const double mass=rigid.mass-initialPropellant+.5*(before+jets.propellant);
            dv=dv+(h/mass)*inertial.rotate(jets.force);
            rigid.advanceSlosh(slosh,h,(1/mass)*jets.force,mid,(2./h)*(mid-spin));
            const Vec3 end=turn.conjugate().rotate(total)+h*half.conjugate().rotate(external);
            attitude.orientation=(attitude.orientation*turn).normalized();
            attitude.omega=rigid.acceleration(end-jets.momentum-rigid.liquidMomentum,{});
            attitude.torque=jets.torque;
            // Outside the supported rate envelope this remains a bounded
            // demonstration. No normal flight command targets this limit.
            const auto speed=norm(attitude.omega);
            if (speed>4.) attitude.omega=(3.999999999/speed)*attitude.omega;
            if (sas && stick==Vec3{} && speed<1.e-12) attitude.omega={};
        }
        return dv;
    }
};
} // namespace solar
