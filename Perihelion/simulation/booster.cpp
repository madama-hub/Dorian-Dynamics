#include "booster.hpp"
#include "atmosphere.hpp"
#include "earth.hpp"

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
using rotation::cross;
using rotation::product;
Quaternion pointing(double tilt,double yaw,double roll) {
    return Quaternion::fromRotation({0,0,rad*tilt})*
           Quaternion::fromRotation({0,-rad*yaw,0})*Quaternion::fromRotation({rad*roll,0,0});
}
V limit(V v,double bound) {
    const double mag=norm(v);
    return mag<=bound?v:(bound/mag)*v;
}
V quotient(V a,V b) { return {a.x/b.x,a.y/b.y,a.z/b.z}; }
// Four pads, 45 degrees from the body Y/Z axes. Use the same instantaneous
// tangent plane as the terrain contact solver for the whole footprint.
constexpr double side=Booster::legRadius/std::numbers::sqrt2;
V lowestFoot(V vertical) {
    return {-Booster::legHeight,vertical.y>0.?-side:side,vertical.z>0.?-side:side};
}

// The four grid fins act in opposite pairs at the top of the barrel.
// An equal pair makes a transverse force. Opposed deflections make roll.
// Fin response to the air velocity at the hinge damps body rotation.
constexpr double finRadius=2.7,finTravel=25.*rad,finSlopeArea=4.;
constexpr double jetExhaust=2200.; // m/s, attitude couples fed by stage fuel
constexpr V jetLimit{4200.,18500.,18500.}; // N m
struct Wrench { V force,torque; };
Wrench grid(V flow,V omega,double q,double arm,V command) {
    const double speed=norm(flow);
    if (speed<.1) return {};
    const V local=flow+cross(omega,{arm,0,0});
    const double k=q*finSlopeArea;
    auto lift=[&](double angle) {return k*std::clamp(angle,-.58,.58);};
    const V force{0,lift(command.z-local.y/speed),lift(-command.y-local.z/speed)};
    const double axial=2.*finRadius*lift(command.x-finRadius*omega.x/speed);
    return {force,cross({arm,0,0},force)+V{axial,0,0}};
}

V airResistance(V velocity,double length,bool legs,V axis,double density,double soundSpeed) {
    const double speed=norm(velocity);
    if (speed<=0.) return {};
    const double c=std::clamp(std::abs(dot(axis,velocity))/speed,0.,1.);
    const double area=16.*c+.92*4.4*length*std::sqrt(1.-c*c)+(legs?3.:0.);
    return (-.5*density*atmosphere::dragFactor(speed/soundSpeed)*area*speed)*velocity;
}

void require(bool ok) {
    if (!ok) throw std::invalid_argument("Invalid booster recovery state.");
}
}

Booster::Vec3 Booster::inertia() const {
    // Axisymmetric cylinder approximation about the instantaneous CM.
    const double transverse=mass()*(length*length/12.+2.2*2.2/4.);
    return {.5*mass()*2.2*2.2,transverse,transverse};
}

void Booster::readAngles() {
    const auto local=horizon(state.position).conjugate()*orientation();
    const auto nose=local.rotate({1,0,0});
    tilt=std::atan2(nose.y,nose.x)/rad;
    yaw=std::asin(std::clamp(nose.z,-1.,1.))/rad;
    roll=std::atan2(local.rotate({0,1,0}).z,local.rotate({0,0,1}).z)/rad;
}

double Booster::radialSpeed() const { return dot(up(state.position),state.velocity); }
double Booster::horizontalSpeed() const {
    return norm(state.velocity-radialSpeed()*up(state.position));
}

double Booster::clearance() const {
    if (!launched() || done()) return 0.;
    const auto vertical=orientation().conjugate().rotate(up(state.position));
    const double cosine=vertical.x;
    const double sine=std::sqrt(std::max(0.,1.-cosine*cosine));
    const double base=dot(vertical,origin);
    const double end=base+std::max(0.,-length*cosine)+2.2*sine;
    const double foot=base-dot(vertical,lowestFoot(vertical));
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
    attitude={p.orientation,p.omega,{}};
    readAngles();
    targetTilt=tilt;
    targetYaw=yaw;
    targetRoll=roll;
    sampleGround(plane,terrain);
    if (clearance()<=0.) contact();
}

void Booster::setAutomatic(bool enabled) {
    if (!active()) return;
    automatic=enabled;
    targetTilt=tilt;
    targetYaw=yaw;
    targetRoll=roll;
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
        const auto vertical=up(state.position);
        const auto lever=lowestFoot(orientation().conjugate().rotate(vertical))-origin;
        const auto tip=state.velocity+orientation().rotate(cross(attitude.omega,lever));
        const auto speed=legs && angle<=maxTilt?tip:state.velocity;
        contactVertical=dot(vertical,speed);
        contactHorizontal=norm(speed-contactVertical*vertical);
    }
    if (!legs) reason="Landing legs retracted";
    else if (std::abs(contactVertical)>maxVertical) reason="Vertical impact too fast";
    else if (contactHorizontal>maxHorizontal) reason="Too much sideways speed";
    else if (angle>maxTilt) reason="Excessive touchdown tilt";
    else reason="";
    phase=*reason?Phase::crashed:Phase::landed;
    state.velocity={};
    attitude.omega=attitude.torque=lateralForce={};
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

// The equatorial pad is fixed in the world. Try up to four copies of
// the same dynamics with different apogee burns and interpolate between
// their predicted misses. The launch plane can be tilted to miss this pad
// by hundreds of kilometres. In that case recover downrange instead.
void Booster::planTrim(const Rocket& d,int plane,Terrain terrain) {
    trimStop=fuel;
    if (plane!=0 || fuel<.24*dry || tilt> -80. || tilt< -100.) return;
    auto miss=[&](double kg) {
        auto trial=*this;
        trial.trimStop=fuel-kg;
        trial.advance(360.,d,plane,terrain);
        const auto p=trial.state.position;
        return earthRadius*std::atan2(p.y,p.x)-padRange;
    };
    double low=0.,high=std::min(.20*fuel,fuel-.24*dry);
    double far=miss(low);
    if (far<=0.) return;
    double near=miss(high);
    if (near>0. || !(near<far)) return;
    for (int i=0;i<2;++i) {
        const double kg=low+(high-low)*far/(far-near);
        const auto offset=miss(kg);
        trimStop=fuel-kg;
        if (std::abs(offset)<2.) return;
        if (offset>0.) { low=kg; far=offset; }
        else { high=kg; near=offset; }
    }
}

void Booster::step(double h,const Rocket& d,int plane,Terrain terrain) {
    const double oldClearance=clearance();
    if (oldClearance<=0.) return contact();
    const auto [r,v]=state;
    const auto frame=horizon(r);
    const auto local=frame.conjugate().rotate(v);
    const auto air=atmosphere::sample(altitude());
    const auto gravity=earth::rotatingAcceleration(r,v,plane);
    const double rated=d.stageThrust(0,air.pressure);
    const double exhaust=d.stageExhaustSpeed(0,air.pressure);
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
        targetTilt=targetYaw=targetRoll=0.;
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
        if (height>85000. && local.x<400. && local.x>-125.) {
            targetTilt=-90.;
            if (descending && trimStop<0.) planTrim(d,plane,terrain);
            if (descending && fuel>trimStop) {
                throttle=std::clamp(std::min(25.*mass(),(fuel-trimStop)*exhaust/h)/rated,0.,1.);
                phase=Phase::braking;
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
            const auto resistance=(1./mass())*airResistance(v,length,legs,orientation().rotate({1,0,0}),air.density,air.soundSpeed);
            const double natural=dot(up(r),gravity+resistance)+(local.y*local.y+local.z*local.z)/norm(r);
            const double vertical=std::clamp(-slope*local.x+1.65*(-goal-local.x)-natural,0.,32.);
            // Reduce position error at a rate set by the remaining
            // descent time. Only home to the pad if it is in reach.
            const auto theta=padRange/earthRadius;
            const auto pad=launchFrame({std::cos(theta),std::sin(theta),0},-plane);
            auto offset=frame.conjugate().rotate(earthRadius*pad);
            offset.x=0.;
            const auto target=norm(offset)<450. && dot(r,pad)>0.?
                              std::min(.24,1.65*goal/(height+25.))*offset:V{};
            const auto correction=limit(.50*(target-V{0,local.y,local.z}),.24*vertical);
            const V drive=V{vertical,0,0}+correction;
            if (vertical>0.) {
                targetTilt=std::atan2(drive.y,drive.x)/rad;
                targetYaw=std::atan2(drive.z,std::hypot(drive.x,drive.y))/rad;
                throttle=std::min(1.,mass()*norm(drive)/rated);
            }
        }
    } else {
        targetTilt=std::clamp(targetTilt+h*18.*stick.z,-180.,180.);
        targetYaw=std::clamp(targetYaw-h*18.*stick.y,-89.,89.);
        targetRoll=std::remainder(targetRoll+45.*h*stick.x,360.);
    }

    // Guidance only commands actuators. No Euler angle or angular velocity
    // is assigned by the pilot or the autopilot.
    const auto q0=orientation();
    const auto rate=attitude.omega;
    const auto inertia0=inertia();
    const auto target=frame*pointing(targetTilt,targetYaw,targetRoll);
    const auto error=(q0.conjugate()*target).rotation();
    const double q=.5*air.density*dot(v,v);
    const double arm=std::max(.5,length-origin.x-1.6);
    const double lever=std::max(.5,origin.x-RocketBody::pivot);
    const double k=q*finSlopeArea;
    const double main=std::min(throttle*rated,fuel*exhaust/h);
    const double tvc=std::sin(rad*RocketBody::gimbalLimit);
    const double authority=arm*k*finTravel+main*lever*tvc;
    auto aim=[](double delta,double rate,double accel) {
        const double wanted=std::min({.42,2.1*std::abs(delta),std::sqrt(1.45*accel*std::abs(delta))});
        return 6.*(std::copysign(wanted,delta)-rate);
    };
    const V alpha{aim(error.x,rate.x,(jetLimit.x+2*finRadius*finTravel*k)/inertia0.x),
                  aim(error.y,rate.y,(jetLimit.y+authority)/inertia0.y),
                  aim(error.z,rate.z,(jetLimit.z+authority)/inertia0.z)};
    const auto requested=product(inertia0,alpha)+cross(rate,product(inertia0,rate));
    const auto flow=q0.conjugate().rotate(v);
    const auto free=grid(flow,rate,q,arm,{});
    const auto need=requested-free.torque;

    // Split lateral authority between aerodynamic steering and nozzle
    // deflection. Thrust acts aft of the center, so the signs are opposite.
    const double scale=authority>0.?1./authority:0.;
    const V finsWanted=k<2.?V{}:limit({need.x/(2.*finRadius*k),need.y*scale*finTravel,
                                      need.z*scale*finTravel},finTravel);
    const V nozzleWanted=main>0.?limit({0,-need.z*scale*tvc,need.y*scale*tvc},tvc):V{};
    const auto newFins=fins+limit(finsWanted-fins,h*150.*rad);
    const auto newGimbal=gimbal+limit(nozzleWanted-gimbal,h*rad*RocketBody::gimbalRate);
    const auto finMid=.5*(fins+newFins);
    const auto nozzleMid=.5*(gimbal+newGimbal);
    const auto dir=V{std::sqrt(std::max(0.,1.-dot(nozzleMid,nozzleMid))),nozzleMid.y,nozzleMid.z};
    const auto finStart=grid(flow,rate,q,arm,finMid);
    const auto engineMoment=cross({-lever,0,0},dir);
    const auto remainder=requested-finStart.torque-main*engineMoment;
    auto clamp=[](double x,double bound){return std::clamp(x,-bound,bound);};
    const V couple{clamp(remainder.x,jetLimit.x),clamp(remainder.y,jetLimit.y),clamp(remainder.z,jetLimit.z)};
    // Two equal and opposite jets separated by 2b generate 2bF. The
    // propellant cost is therefore |torque| dt / (b * exhaust speed).
    const double jets=(std::abs(couple.x)/2.2+(std::abs(couple.y)+std::abs(couple.z))/(.4*length))/jetExhaust;
    const double cost=h*(main/exhaust+jets);
    const double used=std::min(fuel,cost);
    const double power=cost>0.?used/cost:0.;
    thrust=power*main;
    if (fuel==0) throttle=0.;
    const auto actuator=thrust*engineMoment+power*couple;
    // Explicit midpoint for position, velocity, angular momentum and the
    // unit quaternion. Convert rotating rates to inertial rates in Euler's
    // equation, then subtract the changing body components of Earth spin.
    const auto spin=launchFrame({0,0,earth::omega},-plane);
    auto derivative=[&](Quaternion pose,V omega,V torque,V inertia) {
        const auto frameRate=pose.conjugate().rotate(spin);
        const auto inertial=omega+frameRate;
        return quotient(torque-cross(inertial,product(inertia,inertial)),inertia)+cross(omega,frameRate);
    };
    const auto midPose=(q0*Quaternion::fromRotation((.5*h)*rate)).normalized();
    const auto midRate=rate+(.5*h)*derivative(q0,rate,actuator+finStart.torque,inertia0);
    const auto resistance=airResistance(v,length,legs,q0.rotate({1,0,0}),air.density,air.soundSpeed);
    const auto midV=v+(.5*h)*(gravity+(1./mass())*(resistance+q0.rotate(thrust*dir+finStart.force)));
    const auto midR=r+(.5*h)*v;
    const auto midAir=atmosphere::sample(norm(midR)-earthRadius);
    const auto midFlow=midPose.conjugate().rotate(midV);
    const auto grids=grid(midFlow,midRate,.5*midAir.density*dot(midV,midV),arm,finMid);
    const auto midDrag=airResistance(midV,length,legs,midPose.rotate({1,0,0}),midAir.density,midAir.soundSpeed);
    lateralForce=grids.force;
    const auto midMass=mass()-.5*used;
    const auto acc=earth::rotatingAcceleration(midR,midV,plane)+(1./midMass)*(midDrag+midPose.rotate(thrust*dir+lateralForce));
    attitude.torque=actuator+grids.torque;
    attitude.omega=rate+h*derivative(midPose,midRate,attitude.torque,(midMass/mass())*inertia0);
    attitude.orientation=(q0*Quaternion::fromRotation(h*midRate)).normalized();
    fins=newFins;
    gimbal=newGimbal;
    state={r+h*midV,v+h*acc};
    readAngles();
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
        attitude.orientation=(q0*Quaternion::fromRotation((h*s)*midRate)).normalized();
        attitude.omega=rate+s*(attitude.omega-rate);
        readAngles();
        fuel+=(1.-s)*used;
        age-=(1.-s)*h;
        sampleGround(plane,terrain);
        contact();
    }
}

void Booster::write(StateWriter& out) const {
    out.word(0x36444f46u); // 6DOF marker. Older records began with the phase.
    out.word(int(phase));
    if (!launched()) return;
    out.flag(automatic); out.flag(legs); out.flag(entryComplete);
    out.vector(state.position); out.vector(state.velocity);
    out.vector(origin); out.vector(stick);
    for (double x:{separatedAt,age,fuel,throttle,thrust,tilt,yaw,roll,targetTilt,targetYaw,
                   terrainHeight,contactVertical,contactHorizontal}) out.number(x);
    out.number(attitude.orientation.w); out.vector(attitude.orientation.v);
    out.vector(attitude.omega); out.vector(attitude.torque);
    out.vector(gimbal); out.vector(fins); out.vector(lateralForce);
    out.number(targetRoll); out.number(trimStop);
}

void Booster::read(StateReader& in,const Rocket& design) {
    *this={};
    const auto tag=in.word();
    const bool rigid=tag==0x36444f46u;
    require(rigid || tag<=std::uint64_t(Phase::crashed));
    phase=rigid?Phase(in.integer(0,int(Phase::crashed))):Phase(tag);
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
    if (rigid) {
        attitude.orientation={in.number(),in.vector()};
        attitude.omega=in.vector(); attitude.torque=in.vector();
        gimbal=in.vector(); fins=in.vector(); lateralForce=in.vector();
        targetRoll=in.number(); trimStop=in.number();
        require(std::abs(std::hypot(attitude.orientation.w,norm(attitude.orientation.v))-1.)<1.e-8 &&
                norm(attitude.omega)<1.e3 && norm(attitude.torque)<1.e14 &&
                norm(gimbal)<=.106 && gimbal.x==0 && norm(fins)<=finTravel+1.e-8 &&
                norm(lateralForce)<1.e14 && std::abs(targetRoll)<=180 &&
                trimStop>=-1. && trimStop<=design.stageCapacity(0)+1.e-6);
    } else {
        attitude.orientation=horizon(state.position)*pointing(tilt,yaw,roll);
        targetRoll=roll;
    }
    if (done()) {
        const auto saved=phase;
        require(speed()==0 && thrust==0 && throttle==0);
        contact();
        require(saved==phase);
    } else require(contactVertical==0 && contactHorizontal==0);
}
} // namespace solar
