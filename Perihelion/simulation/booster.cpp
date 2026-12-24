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
Wrench grid(V flow,V omega,double q,double arm,V command,const BoosterHeat& damage) {
    const double speed=norm(flow);
    if (speed<.1) return {};
    const V local=flow+cross(omega,{arm,0,0});
    const double k=q*finSlopeArea;
    auto lift=[&](double angle) {return k*std::clamp(angle,-.58,.58);};
    const V force{0,lift(command.z-local.y/speed),lift(-command.y-local.z/speed)};
    const double axial=2.*finRadius*lift(command.x-finRadius*omega.x/speed);
    if (!damage.lost) return {force,cross({arm,0,0},force)+V{axial,0,0}};
    // Each transverse pair carries half the corresponding lift at each
    // hinge. Losing one leaves its partner with an uncompensated moment.
    Wrench out{};
    for (int i=0;i<4;i++) if (!damage.failedFin(i)) {
        const double y=i==0?1.:i==2?-1.:0.;
        const double z=i==1?-1.:i==3?1.:0.;
        const V at{arm,finRadius*y,finRadius*z};
        const V applied{0,z*z*.5*force.y-z*axial/(4.*finRadius),y*y*.5*force.z+y*axial/(4.*finRadius)};
        out.force=out.force+applied;
        out.torque=out.torque+cross(at,applied);
    }
    return out;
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
    const double h=altitude()-terrainHeight-(legs?std::max(end,foot):end);
    return touchTime>=0.?std::max(0.,h):h;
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
    if (touchdownGap(plane,terrain)<=0.) touch(plane,terrain);
}

void Booster::setAutomatic(bool enabled) {
    if (!active() || touchTime>=0.) return;
    automatic=enabled;
    targetTilt=tilt;
    targetYaw=yaw;
    targetRoll=roll;
    stick={};
}

void Booster::adjust(double power,double pitchDegrees,double yawDegrees) {
    if (!active() || touchTime>=0.) return;
    if (automatic) setAutomatic(false);
    throttle=std::clamp(throttle+power,0.,1.);
    targetTilt=std::clamp(targetTilt+pitchDegrees,-180.,180.);
    targetYaw=std::clamp(targetYaw+yawDegrees,-89.,89.);
}

void Booster::setStick(double pitchUp,double rollRight,double yawRight) {
    if (!active() || touchTime>=0.) return;
    auto axis=[](double x){return std::clamp(x,-1.,1.);};
    const V cmd{axis(rollRight),axis(yawRight),-axis(pitchUp)};
    if (automatic && cmd!=V{}) setAutomatic(false);
    stick=cmd;
}

void Booster::toggleLegs() {
    if (active() && touchTime<0.) legs=!legs;
}

void Booster::legacyContact() {
    const auto angle=std::acos(std::clamp(std::cos(rad*tilt)*std::cos(rad*yaw),-1.,1.))/rad;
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

namespace {
const std::array<V,4> feet{{
    {-Booster::legHeight,side,-side}, {-Booster::legHeight,-side,-side},
    {-Booster::legHeight,-side,side}, {-Booster::legHeight,side,side}
}};

// Signed radial clearance of a pad at its full extension. Follow the
// terrain under each individual foot, including on an inclined launch.
double gap(V r,int plane,Booster::Terrain terrain) {
    return norm(r)-earthRadius-(terrain?terrain(launchFrame(up(r),plane)):0.);
}

double skinGap(const Booster& b,int plane,Booster::Terrain terrain,double length) {
    const auto vertical=b.orientation().conjugate().rotate(up(b.state.position));
    const auto radial=std::hypot(vertical.y,vertical.z);
    const V rim{vertical.x<0?length:0.,radial>0?-2.2*vertical.y/radial:0.,
                radial>0?-2.2*vertical.z/radial:0.};
    return gap(b.state.position+b.orientation().rotate(rim-b.origin),plane,terrain);
}

struct Reaction {
    V force{},torque{}; // rotating launch axes and body axes respectively
    contact::Pads compression{},load{};
    contact::Shear shear{};
    double stroke=0;
};

// Evaluate the slope of a bilinear height patch at each of its four
// corners using the two edge chords meeting there. Foot arrays run in
// counterclockwise order looking aft along -X in mesh coordinates.
Reaction suspension(perihelion::Tracer state,V origin,Quaternion q,V rate,int plane,
                    Booster::Terrain terrain,const contact::Shear& memory,double dt) {
    Reaction result;
    std::array<V,4> ground;
    std::array<double,4> depth;
    for (int i=0;i<4;i++) {
        const auto tip=state.position+q.rotate(feet[i]-origin);
        depth[i]=-gap(tip,plane,terrain);
        ground[i]=tip+depth[i]*up(tip);
    }
    const auto axis=q.rotate({1,0,0});
    for (int i=0;i<4;i++) {
        if (depth[i]<0.) continue;
        auto n=cross(ground[(i+1)%4]-ground[i],ground[(i+3)%4]-ground[i]);
        if (norm(n)<1.e-9) continue;
        n=up(n);
        auto vertical=up(ground[i]);
        if (dot(n,vertical)<0.) n=(-1.)*n;
        const double cos=std::max(.1,dot(n,axis));
        const double overlap=depth[i]*dot(n,vertical);
        result.compression[i]=overlap/cos;
        result.stroke=std::max(result.stroke,result.compression[i]);
        const auto lever=feet[i]-origin+result.compression[i]*V{1,0,0};
        const auto tip=state.velocity+q.rotate(cross(rate,lever));
        const double vn=dot(tip,n);
        // Compliance along the terrain normal, with axial stroke used
        // for the actuator travel limit and the displayed mesh.
        const double force=contact::normal(overlap,-vn);
        result.load[i]=force;
        const auto slip=tip-vn*n;
        const auto grip=contact::friction(memory[i],slip,n,force,.5*dt);
        result.shear[i]=contact::friction(memory[i],slip,n,force,dt).anchor;
        const auto reaction=force*n+grip.force;
        result.force=result.force+reaction;
        result.torque=result.torque+cross(lever,q.conjugate().rotate(reaction));
    }
    return result;
}

V angularDerivative(Quaternion pose,V omega,V torque,V inertia,V spin) {
    const auto frameRate=pose.conjugate().rotate(spin);
    const auto inertial=omega+frameRate;
    return quotient(torque-cross(inertial,product(inertia,inertial)),inertia)+cross(omega,frameRate);
}
}

double Booster::touchdownGap(int plane,Terrain terrain) const {
    // At altitude the inertial and footprint clearances differ by only a
    // few metres. Avoid extra terrain samples outside the approach region.
    const double height=clearance();
    if (height>40.) return height;
    double best=skinGap(*this,plane,terrain,length);
    if (legs) for (auto foot:feet)
        best=std::min(best,gap(state.position+orientation().rotate(foot-origin),plane,terrain));
    return best;
}

void Booster::finish(Strike s) {
    strike=s;
    switch(s) {
        case Strike::retracted: reason="Landing legs retracted"; break;
        case Strike::body: reason="Booster body struck terrain"; break;
        case Strike::bottom: reason="Landing leg bottomed out"; break;
        case Strike::none: reason=""; break;
    }
    phase=s==Strike::none?Phase::landed:Phase::crashed;
    state.velocity=attitude.omega=attitude.torque={};
    throttle=thrust=0.;
    stick=lateralForce={};
}

void Booster::touch(int plane,Terrain terrain) {
    touchTime=age;
    const auto vertical=up(state.position);
    double best=1.e30;
    auto tip=state.velocity;
    if (legs) for (auto foot:feet) {
        const auto offset=foot-origin;
        const double height=gap(state.position+orientation().rotate(offset),plane,terrain);
        if (height<best) {
            best=height;
            tip=state.velocity+orientation().rotate(cross(attitude.omega,offset));
        }
    }
    contactVertical=dot(vertical,tip);
    contactHorizontal=norm(tip-contactVertical*vertical);
    if (!legs) return finish(Strike::retracted);
    if (skinGap(*this,plane,terrain,length)<=0) return finish(Strike::body);
    phase=Phase::landing;
    throttle=thrust=0.;
    stick=lateralForce={};
}

// Engine shutdown at first contact. The rigid-body state remains live during
// sliding, bouncing and rocking. Run the same midpoint rule with a shorter
// step so a stiff pad can unload without skipping a force reversal.
void Booster::settle(double h,int plane,Terrain terrain) {
    const auto spin=launchFrame({0,0,earth::omega},-plane);
    const auto q=orientation();
    const auto w=attitude.omega;
    const auto I=inertia();
    const auto [r,v]=state;
    const auto a=suspension(state,origin,q,w,plane,terrain,shear,0.);
    const auto midQ=(q*Quaternion::fromRotation((.5*h)*w)).normalized();
    const auto midW=w+(.5*h)*angularDerivative(q,w,a.torque,I,spin);
    const auto midR=r+(.5*h)*v;
    const auto midV=v+(.5*h)*(earth::rotatingAcceleration(r,v,plane)+(1./mass())*a.force);
    const auto mid=suspension({midR,midV},origin,midQ,midW,plane,terrain,shear,h);
    attitude.torque=mid.torque;
    attitude.omega=w+h*angularDerivative(midQ,midW,mid.torque,I,spin);
    attitude.orientation=(q*Quaternion::fromRotation(h*midW)).normalized();
    state={r+h*midV,v+h*(earth::rotatingAcceleration(midR,midV,plane)+(1./mass())*mid.force)};
    // Store the full-step friction memory, sampled with the same mid velocity.
    shear=mid.shear;
    compression=mid.compression;
    normalLoad=mid.load;
    peakStroke=std::max({peakStroke,a.stroke,mid.stroke});
    age+=h;
    sampleGround(plane,terrain);
    readAngles();
    const auto air=atmosphere::sample(altitude());
    damage.advance(h,0.,air.temperature,air.density,midQ.conjugate().rotate(midV),0.,0.);
    if (peakStroke>=contact::travel) return finish(Strike::bottom);
    if (skinGap(*this,plane,terrain,length)<=0.) return finish(Strike::body);
    const auto loaded=std::count_if(normalLoad.begin(),normalLoad.end(),[](double f){return f>0.;});
    quiet=(loaded>=3 && speed()<.01 && norm(attitude.omega)<.001)?quiet+h:0.;
    if (quiet>=.25) finish(Strike::none);
}

Booster Booster::displaySample(double remainder,const Rocket& d,int plane,Terrain terrain) const {
    auto sample=*this;
    if (remainder>0. && active()) {
        // Only the committed flight may run the expensive landing-range
        // search. Until a trim burn is planned, draw a coast through apogee.
        if (sample.trimStop<0.) sample.trimStop=sample.fuel;
        sample.advance(remainder,d,plane,terrain);
    }
    return sample;
}

void Booster::advance(double dt,const Rocket& d,int plane,Terrain terrain) {
    while (active() && dt>0.) {
        const double h=std::min(dt,touchTime>=0.?contact::substep:1./32.);
        if (touchTime>=0.) settle(h,plane,terrain);
        else step(h,d,plane,terrain);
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
        // Aim the first contact. The free rocking after engine cutoff
        // does not belong in the range predictor.
        while (trial.touchTime<0. && trial.age<age+360.)
            trial.advance(1./32.,d,plane,terrain);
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
    const double oldClearance=touchdownGap(plane,terrain);
    if (oldClearance<=0.) {
        touch(plane,terrain);
        if (active()) advance(h,d,plane,terrain);
        return;
    }
    const auto [r,v]=state;
    const auto frame=horizon(r);
    const auto local=frame.conjugate().rotate(v);
    const auto air=atmosphere::sample(altitude());
    const auto gravity=earth::rotatingAcceleration(r,v,plane);
    const double rated=d.stageThrust(0,air.pressure);
    const double exhaust=d.stageExhaustSpeed(0,air.pressure);
    const double height=std::max(0.,clearance());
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
    const auto free=grid(flow,rate,q,arm,{},damage);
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
    const auto finStart=grid(flow,rate,q,arm,finMid,damage);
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
        return angularDerivative(pose,omega,torque,inertia,spin);
    };
    const auto midPose=(q0*Quaternion::fromRotation((.5*h)*rate)).normalized();
    const auto midRate=rate+(.5*h)*derivative(q0,rate,actuator+finStart.torque,inertia0);
    const auto resistance=airResistance(v,length,legs,q0.rotate({1,0,0}),air.density,air.soundSpeed);
    const auto midV=v+(.5*h)*(gravity+(1./mass())*(resistance+q0.rotate(thrust*dir+finStart.force)));
    const auto midR=r+(.5*h)*v;
    const auto midAir=atmosphere::sample(norm(midR)-earthRadius);
    const auto midFlow=midPose.conjugate().rotate(midV);
    const auto grids=grid(midFlow,midRate,.5*midAir.density*dot(midV,midV),arm,finMid,damage);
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
    const auto updateOrigin=[&]() {
        // Recover the lower stage's own first moment from the same
        // draining tanks used in ascent, excluding the detached payload.
        const auto all=d.body(0,fuel/d.stageCapacity(0));
        const auto top=d.body(1);
        origin=(1/mass())*(all.mass*all.center-top.mass*(V{length,0,0}+top.center));
    };
    if (used>0.) updateOrigin();
    age+=h;
    sampleGround(plane,terrain);
    const auto heat=[&](double seconds){
        const double speed=norm(midV);
        damage.advance(seconds,atmosphere::heating(norm(midR)-earthRadius,speed,1.),
                       midAir.temperature,midAir.density,midFlow,throttle,.5*midAir.density*speed*speed);
    };
    const double nextClearance=touchdownGap(plane,terrain);
    if (nextClearance<=0.) {
        // Interpolate the first contact, refunding only the unflown part
        // of this final finite burn. Keep impact velocity for the report.
        const double s=oldClearance/(oldClearance-nextClearance);
        state={r+s*(state.position-r),v+s*(state.velocity-v)};
        attitude.orientation=(q0*Quaternion::fromRotation((h*s)*midRate)).normalized();
        attitude.omega=rate+s*(attitude.omega-rate);
        readAngles();
        fuel+=(1.-s)*used;
        if (used>0.) updateOrigin();
        age-=(1.-s)*h;
        sampleGround(plane,terrain);
        heat(s*h);
        touch(plane,terrain);
        if (active()) advance((1.-s)*h,d,plane,terrain);
    } else heat(h);
}

void Booster::write(StateWriter& out) const {
    out.word(0x344c4547u); // Four-leg contact with thermal grid-fin state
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
    out.number(touchTime); out.number(peakStroke); out.number(quiet); out.word(int(strike));
    for (int i=0;i<4;i++) {
        out.number(compression[i]); out.number(normalLoad[i]); out.vector(shear[i]);
    }
    damage.write(out);
}

void Booster::read(StateReader& in,const Rocket& design) {
    *this={};
    const auto tag=in.word();
    const bool suspension=tag==0x344c4547u;
    const bool rigid=suspension || tag==0x36444f46u;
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
    if (suspension) {
        touchTime=in.number(); peakStroke=in.number(); quiet=in.number();
        strike=Strike(in.integer(0,int(Strike::bottom)));
        require((touchTime==-1 || (touchTime>=0 && touchTime<=age)) &&
                peakStroke>=0 && peakStroke<1e6 && quiet>=0 && quiet<.26);
        for (int i=0;i<4;i++) {
            compression[i]=in.number(); normalLoad[i]=in.number(); shear[i]=in.vector();
            require(compression[i]>=0 && compression[i]<=peakStroke && normalLoad[i]>=0 &&
                    normalLoad[i]<1e14 && norm(shear[i])<1e8);
        }
        damage.read(in);
        if (touchTime<0) require(peakStroke==0 && quiet==0 && strike==Strike::none &&
                                normalLoad==contact::Pads{} && shear==contact::Shear{});
        else {
            require(thrust==0 && throttle==0 && (legs || strike==Strike::retracted));
            require((strike!=Strike::none)==(phase==Phase::crashed));
            require((peakStroke>=contact::travel)==(strike==Strike::bottom));
            require(done() || (phase==Phase::landing && quiet<.25));
            if (success()) require(quiet>=.25);
        }
    }
    if (done()) {
        const auto saved=phase;
        require(speed()==0 && thrust==0 && throttle==0);
        if (touchTime<0) legacyContact();
        else finish(strike);
        require(saved==phase);
    } else if (touchTime<0) require(contactVertical==0 && contactHorizontal==0);
}
} // namespace solar
