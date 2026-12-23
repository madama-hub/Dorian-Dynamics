#pragma once

#include "attitude.hpp"
#include <algorithm>

namespace solar {
// One wheel and one independent thruster couple per body axis. Paired
// translation jets act through the mass centre. SI, body frame throughout.
struct Actuators {
    using Vec3=perihelion::Vec3;
    static constexpr double capacity=120., wheelLimit=15000., storage=30000.;
    static constexpr double jetForce=2000.;
    static constexpr Vec3 jetMoment{4400.,12000.,12000.};
    bool wheels=true, rcs=false;
    Vec3 translation{}, momentum{}, force{}, torque{}, wheelTorque{};
    double propellant=capacity, scale=1.;
    static Actuators aircraft() {
        Actuators a;
        a.wheels=false; a.propellant=0; a.scale=.1;
        return a;
    }
    Vec3 authority() const {
        const double w=wheels?scale*wheelLimit:0.;
        return Vec3{w,w,w}+((rcs && propellant>0.)?1.:0.)*jetMoment;
    }
    double saturation() const {
        return std::max({std::abs(momentum.x),std::abs(momentum.y),std::abs(momentum.z)})/(scale*storage);
    }
    bool valid() const {
        return propellant>=0 && propellant<=capacity && scale>0. && std::isfinite(norm(momentum))
            && saturation()<=1.+1.e-10 && norm(force)<=1.733*jetForce
            && std::isfinite(norm(torque)) && norm(wheelTorque)<=1.733*(wheelLimit+4.*storage)*scale;
    }
    static double isp(double pressureAtm) { return 240.-140.*std::clamp(pressureAtm,0.,1.); }
    void advance(Vec3 request, Vec3 omega, double pressureAtm, double dt) {
        force=torque=wheelTorque={};
        if (!(dt>0.)) return;
        const Vec3 old=momentum;
        if (wheels) {
            // Saturate rotor angular momentum, then recover the exact
            // opposite angular impulse imparted to the spacecraft.
            auto spin=[&](double h,double cmd) {
                const double limit=scale*wheelLimit;
                return std::clamp(h-dt*std::clamp(cmd,-limit,limit),-scale*storage,scale*storage);
            };
            momentum={spin(old.x,request.x),spin(old.y,request.y),spin(old.z,request.z)};
        }
        const Vec3 motor=(1./dt)*(old-momentum);
        // Even a disconnected rotor carries momentum in a rotating frame.
        wheelTorque=motor-rotation::cross(omega,.5*(old+momentum));
        torque=wheelTorque;
        if (!rcs || propellant<=0.) return;
        auto unit=[](double x) { return std::clamp(x,-1.,1.); };
        const Vec3 residual=request-motor;
        const Vec3 duty{unit(residual.x/jetMoment.x),unit(residual.y/jetMoment.y),unit(residual.z/jetMoment.z)};
        const Vec3 drive{unit(translation.x),unit(translation.y),unit(translation.z)};
        auto sum=[](Vec3 v) { return std::abs(v.x)+std::abs(v.y)+std::abs(v.z); };
        const double cost=dt*jetForce*(sum(drive)+sum(duty))/(9.80665*isp(pressureAtm));
        if (!(cost>0.)) return;
        // A partial last pulse scales all six demands equally.
        const double fraction=std::min(1.,propellant/cost);
        force=(fraction*jetForce)*drive;
        torque=wheelTorque+fraction*rotation::product(duty,jetMoment);
        propellant=std::max(0.,propellant-cost);
    }
};
}
