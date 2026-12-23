#include "stability.hpp"
#include "atmosphere.hpp"
#include "rocket.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace solar {
namespace {
constexpr double rad=std::numbers::pi/180.;

// Use midpoint angular rates and torques. Each servo receives a new target
// once per tick, with continuous rate-limited motion inside that tick.
PitchTrace release(const PitchRig& rig,double reference,double bias,int hz,bool assist) {
    using Stop=PitchTrace::Stop;
    const double h=1./hz;
    double angle=PitchComparison::kick*rad,rate=0,actual=rig.initial;
    PitchTrace trace;
    trace.points.reserve(hz*PitchComparison::seconds+1);
    double lastOutside=0;
    for (int i=0;i<=hz*PitchComparison::seconds;++i) {
        const double time=double(i)/hz;
        const double command=assist?std::clamp(rig.command(-angle,rate),-rig.travel,rig.travel):rig.initial;
        const auto load=rig.load(reference+angle,rate,actual);
        const double moment=load.moment+bias;
        trace.points.push_back({time,angle/rad,rate/rad,command,actual,moment,load.stress});
        if (load.stress.failed()) trace.stop=Stop::overload;
        else if (std::abs(angle)>=30*rad) trace.stop=Stop::angle;
        else if (std::abs(rate)>=180*rad) trace.stop=Stop::rate;
        if (trace.stop!=Stop::complete) break;
        if (std::abs(angle)>.05*PitchComparison::kick*rad || std::abs(rate)>.25*rad)
            lastOutside=time+h;
        if (i==hz*PitchComparison::seconds) {
            if (time-lastOutside>=.5) trace.settled=lastOutside;
            break;
        }
        auto servo=[&](double dt) {
            return actual+std::clamp(command-actual,-rig.slew*dt,rig.slew*dt);
        };
        const double midRate=rate+.5*h*moment/rig.inertia;
        const auto half=rig.load(reference+angle+.5*h*rate,midRate,servo(.5*h));
        if (half.stress.failed()) {
            trace.stop=Stop::overload;
            trace.points.push_back({time+.5*h,(angle+.5*h*rate)/rad,midRate/rad,
                                    command,servo(.5*h),half.moment+bias,half.stress});
            break;
        }
        actual=servo(h);
        angle+=h*midRate;
        rate+=h*(half.moment+bias)/rig.inertia;
    }
    return trace;
}
} // namespace

PitchComparison disturb(const PitchRig& rig,double alphaDeg,int hz) {
    if (hz<30 || hz>1920 || !std::isfinite(alphaDeg) || !(rig.inertia>0) ||
        !(std::abs(rig.initial)<=rig.travel) || !(rig.slew>0))
        throw std::invalid_argument("Invalid pitch experiment.");
    const double a=alphaDeg*rad,u=rig.initial;
    PitchComparison result;
    result.biasMoment=-rig.load(a,0,u).moment;
    // For I θ'' + c θ' + k θ = 0, ζ = c / (2 sqrt(k I)).
    // A non-restoring pitch stiffness has no real damping ratio.
    constexpr double eps=1.e-4;
    const double k=(rig.load(a-eps,0,u).moment-rig.load(a+eps,0,u).moment)/(2*eps);
    const double c=(rig.load(a,-eps,u).moment-rig.load(a,eps,u).moment)/(2*eps);
    if (k>1.e-6) result.damping=c/(2*std::sqrt(k*rig.inertia));
    result.fixed=release(rig,a,result.biasMoment,hz,false);
    result.sas=release(rig,a,result.biasMoment,hz,true);
    return result;
}

PitchRig pitchRig(const Rocket& d,int active,double fill,double speed,Deflection u) {
    if (!d.valid() || active<0 || active>=int(d.stages.size()) ||
        !std::isfinite(fill) || !std::isfinite(speed) || speed<0 ||
        !std::isfinite(u.gimbalY) || !std::isfinite(u.gimbalZ))
        throw std::invalid_argument("Invalid rocket test condition.");
    const auto body=d.body(active,std::clamp(fill,0.,1.));
    const auto air=atmosphere::sample(0);
    const double drag=atmosphere::dragFactor(speed/air.soundSpeed);
    // Keep Z fixed, leaving only this much transverse travel in the cone.
    constexpr double cone=RocketBody::gimbalLimit;
    u.gimbalZ=std::clamp(u.gimbalZ,-cone,cone);
    const double travel=std::sqrt(std::max(0.,cone*cone-u.gimbalZ*u.gimbalZ));
    u.gimbalY=std::clamp(u.gimbalY,-travel,travel);
    const double authority=(body.center.x-RocketBody::pivot)*body.corePower;
    const double inertia=body.diagonal.z;
    return {inertia,u.gimbalY,travel,RocketBody::gimbalRate,
        [=](double angle,double rate,double actual) {
            auto controls=u;
            controls.gimbalY=actual;
            const auto v=speed*perihelion::Vec3{std::cos(angle),-std::sin(angle),0};
            const auto l=body.loads(body.power,air.density,v,{0,0,rate},controls,drag);
            return PitchLoad{l.thrustMoment.z+l.aeroMoment.z,l.stress};
        },
        [=](double error,double rate) {
            // Pitch channel of the launch controller. Positive +Y thrust
            // applied aft produces a negative moment about +Z.
            const double moment=inertia*7*(2*error-rate);
            return authority>0?u.gimbalY-std::asin(std::clamp(moment/authority,-1.,1.))/rad:u.gimbalY;
        }};
}
} // namespace solar
