#include "booster.hpp"
#include "atmosphere.hpp"

#include <algorithm>
#include <numbers>

namespace solar {
namespace {
using V=perihelion::Vec3;
constexpr double rad=std::numbers::pi/180.;
double dot(V a,V b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
V up(V p) { return (1/norm(p))*p; }
Quaternion horizon(V p) {
    return Quaternion::fromRotation({0,0,std::atan2(p.y,p.x)})*
        Quaternion::fromRotation({0,-std::atan2(p.z,std::hypot(p.x,p.y)),0});
}
V gravity(V p) {
    const double r=norm(p);
    return (-initial[earthIndex].state.mu/(r*r*r))*p;
}

void require(bool ok) {
    if (!ok) throw std::invalid_argument("Invalid booster recovery state.");
}
}

Quaternion Booster::orientation() const {
    return horizon(state.position)*Quaternion::fromRotation({0,0,rad*tilt})*
           Quaternion::fromRotation({0,-rad*yaw,0})*Quaternion::fromRotation({rad*roll,0,0});
}

double Booster::radialSpeed() const { return dot(up(state.position),state.velocity); }
double Booster::horizontalSpeed() const {
    return norm(state.velocity-radialSpeed()*up(state.position));
}

double Booster::clearance() const {
    if (!launched() || done()) return 0.;
    const double cosine=std::cos(tilt*rad)*std::cos(yaw*rad);
    const double sine=std::sqrt(std::max(0.,1.-cosine*cosine));
    const double base=dot(up(state.position),orientation().rotate(origin));
    const double end=base+std::max(0.,-length*cosine)+2.2*sine;
    const double foot=base+legHeight*cosine+legRadius*sine;
    return altitude()-terrainHeight-(legs?std::max(end,foot):end);
}

void Booster::sampleGround(int plane,Terrain terrain) {
    terrainHeight=terrain && altitude()<15000 ?
                  terrain(launchFrame(up(state.position),plane)):0.;
}

void Booster::separate(const Fragment& p,const Rocket& d,double seconds,int plane,Terrain terrain) {
    *this={};
    separatedAt=seconds;
    phase=Phase::coast;
    state=p.state;
    length=p.length;
    origin=p.origin;
    dry=d.stageDryMass(0);
    fuel=std::max(0.,p.mass-dry);
    const auto local=horizon(state.position).conjugate()*p.orientation;
    const auto nose=local.rotate({1,0,0});
    tilt=targetTilt=std::atan2(nose.y,nose.x)/rad;
    yaw=targetYaw=std::asin(std::clamp(nose.z,-1.,1.))/rad;
    roll=std::atan2(local.rotate({0,1,0}).z,local.rotate({0,0,1}).z)/rad;
    sampleGround(plane,terrain);
    if (clearance()<=0.) contact();
}

void Booster::setAutomatic(bool enabled) {
    if (!active()) return;
    automatic=enabled;
    targetTilt=tilt;
    targetYaw=yaw;
    stick={};
}

void Booster::adjust(double power,double pitchDegrees,double yawDegrees) {
    if (!active()) return;
    if (automatic) setAutomatic(false);
    throttle=std::clamp(throttle+power,0.,1.);
    targetTilt=std::clamp(targetTilt+pitchDegrees,-180.,180.);
    targetYaw=std::clamp(targetYaw+yawDegrees,-89.,89.);
}

void Booster::setStick(double pitchUp,double rollRight,double yawRight) {
    if (!active()) return;
    auto axis=[](double x){return std::clamp(x,-1.,1.);};
    const V cmd{axis(rollRight),axis(yawRight),-axis(pitchUp)};
    if (automatic && cmd!=V{}) setAutomatic(false);
    stick=cmd;
}

void Booster::toggleLegs() {
    if (active()) legs=!legs;
}

void Booster::contact() {
    const auto angle=std::acos(std::clamp(std::cos(rad*tilt)*std::cos(rad*yaw),-1.,1.))/rad;
    if (active()) {
        state.position=state.position-clearance()*up(state.position);
        contactVertical=radialSpeed();
        contactHorizontal=horizontalSpeed();
    }
    if (!legs) reason="Landing legs retracted";
    else if (std::abs(contactVertical)>maxVertical) reason="Vertical impact too fast";
    else if (contactHorizontal>maxHorizontal) reason="Too much sideways speed";
    else if (angle>maxTilt) reason="Excessive touchdown tilt";
    else reason="";
    phase=*reason?Phase::crashed:Phase::landed;
    state.velocity={};
    throttle=thrust=0.;
    stick={};
}

void Booster::advance(double dt,const Rocket& d,int plane,Terrain terrain) {
    while (active() && dt>0.) {
        const double h=std::min(dt,1./32.);
        step(h,d,plane,terrain);
        dt-=h;
    }
}

void Booster::step(double h,const Rocket& d,int plane,Terrain terrain) {
    const double oldClearance=clearance();
    if (oldClearance<=0.) return contact();
    const auto [r,v]=state;
    const auto frame=horizon(r);
    const auto local=frame.conjugate().rotate(v);
    const auto air=atmosphere::sample(altitude());
    const double rated=d.stageThrust(0,air.pressure);
    const double exhaust=d.stageExhaustSpeed(0,air.pressure);
    const auto drag=[&](V position,V velocity,double mass,V direction) {
        // Project the barrel and end disk into the oncoming flow.
        const double speed=norm(velocity);
        if (speed<=0.) return V{};
        const auto air=atmosphere::sample(norm(position)-earthRadius);
        const double c=std::clamp(std::abs(dot(direction,velocity))/speed,0.,1.);
        const double area=16.*c+.92*4.4*length*std::sqrt(1.-c*c)+(legs?3.:0.);
        return (-.5*air.density*atmosphere::dragFactor(speed/air.soundSpeed)*area*speed/mass)*velocity;
    };
    const double height=oldClearance;
    const bool descending=local.x<0.;
    const double landingFuel=.19*dry;
    if (fuel<=landingFuel || (descending && (height<12000 || (height<45000 && speed()<1450))))
        entryComplete=true;
    if (descending && height<8000) phase=Phase::landing;
    else if (descending && height<45000 && !entryComplete) phase=Phase::braking;
    else phase=Phase::coast;
    if (automatic) {
        throttle=0.;
        targetTilt=targetYaw=0.;
        if (descending) {
            // Slew retrograde during ballistic coast before the entry brake.
            targetTilt=std::atan2(-local.y,-local.x)/rad;
            targetYaw=std::atan2(-local.z,std::hypot(local.x,local.y))/rad;
            if (phase==Phase::braking) {
                const double thrustLimit=std::min(35.*mass(),(fuel-landingFuel)*exhaust/h);
                throttle=std::clamp(thrustLimit/rated,0.,1.);
            } else if (entryComplete) {
                // Avoid snapping broadside in dense air. Estimate how
                // much projected side area fits a 45 m/s² drag target.
                const double q=.5*air.density*speed()*speed()*atmosphere::dragFactor(speed()/air.soundSpeed);
                const double area=45.*mass()/std::max(q,1.);
                const double incidence=std::asin(std::clamp((area-16.)/(.92*4.4*length),0.,1.));
                const double angle=std::atan2(std::hypot(local.y,local.z),-local.x);
                const double retained=angle>0.?std::max(0.,1.-incidence/angle):0.;
                targetTilt*=retained;
                targetYaw*=retained;
            }
        }
        if (phase==Phase::landing && height<5000.) {
            if (height<400.) legs=true;
            // Track a constant-deceleration approach, blending to a linear
            // descent profile near terrain. Feed forward the slope of the
            // selected velocity profile and compensate gravity and drag.
            const double slow=1.1+.55*height;
            const double fast=std::sqrt(1.1*1.1+16.*height);
            const double goal=std::min(fast,slow);
            const double slope=slow<fast?.55:8./fast;
            const double g=initial[earthIndex].state.mu/(norm(r)*norm(r));
            const auto resistance=drag(r,v,mass(),orientation().rotate({1,0,0}));
            const double natural=-g+dot(up(r),resistance)+(local.y*local.y+local.z*local.z)/norm(r);
            const double vertical=std::clamp(-slope*local.x+1.65*(-goal-local.x)-natural,0.,32.);
            // Limit the lean cone so braking cannot lose vertical support.
            const double lateral=std::hypot(local.y,local.z);
            const double gain=lateral>0?std::min({.55,.065*vertical,.75*vertical/lateral}):0.;
            const V drive{vertical,-gain*local.y,-gain*local.z};
            if (vertical>0.) {
                targetTilt=std::atan2(drive.y,drive.x)/rad;
                targetYaw=std::atan2(drive.z,std::hypot(drive.x,drive.y))/rad;
                throttle=std::min(1.,mass()*norm(drive)/rated);
            }
        }
    } else {
        targetTilt=std::clamp(targetTilt+h*18.*stick.z,-180.,180.);
        targetYaw=std::clamp(targetYaw-h*18.*stick.y,-89.,89.);
        roll=std::remainder(roll+45.*h*stick.x,360.);
    }
    const auto slew=[&](double angle,double target) {
        return angle+std::clamp(target-angle,-24.*h,24.*h);
    };
    tilt=slew(tilt,targetTilt);
    yaw=slew(yaw,targetYaw);
    const auto axis=orientation().rotate({1,0,0});
    const double used=std::min(fuel,throttle*rated*h/exhaust);
    thrust=used*exhaust/h;
    if (fuel==0) throttle=0.;
    auto acceleration=[&](V p,V velocity,double m) {
        return gravity(p)+drag(p,velocity,m,axis)+(thrust/m)*axis;
    };
    // Explicit midpoint for the freely translating, decreasing-mass stage.
    const auto midV=v+(.5*h)*acceleration(r,v,mass());
    const auto midR=r+(.5*h)*v;
    state={r+h*midV,v+h*acceleration(midR,midV,mass()-.5*used)};
    fuel-=used;
    if (used>0) {
        // Recover the lower stage's own first moment from the same
        // draining tanks used in ascent, excluding the detached payload.
        const auto all=d.body(0,fuel/d.stageCapacity(0));
        const auto top=d.body(1);
        origin=(1/mass())*(all.mass*all.center-top.mass*(V{length,0,0}+top.center));
    }
    age+=h;
    sampleGround(plane,terrain);
    const double nextClearance=clearance();
    if (nextClearance<=0.) {
        // Interpolate the first contact, refunding only the unflown part
        // of this final finite burn. Keep impact velocity for the report.
        const double s=oldClearance/(oldClearance-nextClearance);
        state={r+s*(state.position-r),v+s*(state.velocity-v)};
        fuel+=(1.-s)*used;
        age-=(1.-s)*h;
        sampleGround(plane,terrain);
        contact();
    }
}

void Booster::write(StateWriter& out) const {
    out.word(int(phase));
    if (!launched()) return;
    out.flag(automatic); out.flag(legs); out.flag(entryComplete);
    out.vector(state.position); out.vector(state.velocity);
    out.vector(origin); out.vector(stick);
    for (double x:{separatedAt,age,fuel,throttle,thrust,tilt,yaw,roll,targetTilt,targetYaw,
                   terrainHeight,contactVertical,contactHorizontal}) out.number(x);
}

void Booster::read(StateReader& in,const Rocket& design) {
    *this={};
    phase=Phase(in.integer(0,int(Phase::crashed)));
    if (!launched()) return;
    require(design.valid() && design.stages.size()>1);
    dry=design.stageDryMass(0);
    length=design.stages.front().height();
    automatic=in.flag(); legs=in.flag(); entryComplete=in.flag();
    state={in.vector(),in.vector()};
    origin=in.vector(); stick=in.vector();
    separatedAt=in.number(); age=in.number(); fuel=in.number();
    throttle=in.number(); thrust=in.number();
    tilt=in.number(); yaw=in.number(); roll=in.number();
    targetTilt=in.number(); targetYaw=in.number();
    terrainHeight=in.number(); contactVertical=in.number(); contactHorizontal=in.number();
    require(separatedAt>=0 && separatedAt<=3600 && age>=0 && age<=1.e10 &&
            altitude()>-20000 && altitude()<1.e16 && speed()<1.e6 &&
            norm(origin)<128 && std::abs(stick.x)<=1 && std::abs(stick.y)<=1 && std::abs(stick.z)<=1 &&
            fuel>=0 && fuel<=design.stageCapacity(0)+1.e-6 && throttle>=0 && throttle<=1 &&
            thrust>=0 && thrust<=design.stageThrust(0,0)+1.e-6 &&
            std::abs(tilt)<=180 && std::abs(targetTilt)<=180 && std::abs(yaw)<=90 &&
            std::abs(targetYaw)<=90 && std::abs(roll)<=180 && std::abs(terrainHeight)<20000 &&
            std::abs(contactVertical)<1.e6 && contactHorizontal>=0 && contactHorizontal<1.e6);
    if (done()) {
        const auto saved=phase;
        require(speed()==0 && thrust==0 && throttle==0);
        contact();
        require(saved==phase);
    } else require(contactVertical==0 && contactHorizontal==0);
}
} // namespace solar
