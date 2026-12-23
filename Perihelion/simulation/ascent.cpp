#include "ascent.hpp"
#include "atmosphere.hpp"
#include "solar.hpp"

#include <algorithm>
#include <numbers>
#include <utility>

namespace solar {
namespace {
using perihelion::Vec3;
static_assert(Ascent::stepsPerWorld*Timeline::perDay==Ascent::hz*day);
constexpr double dt=1./Ascent::hz;
// This pitch program is fixed across designs, independent of separation.
constexpr double turnTime=150.;
constexpr double g0=9.81, turnAngle=71.; // m/s², degrees
constexpr double rad=std::numbers::pi/180.;

double dot(Vec3 a, Vec3 b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
double pitch(double t) {
    if (t<=turnTime) return turnAngle*std::clamp((t-12)/(turnTime-12),0.,1.);
    return turnAngle+(90.-turnAngle)*std::min(1.,(t-turnTime)/180.);
}

// Up, east, north in the inertial axes, including flights out of the xy plane.
Quaternion horizon(Vec3 p) {
    const double lon=std::atan2(p.y,p.x), lat=std::atan2(p.z,std::hypot(p.x,p.y));
    return Quaternion::fromRotation({0,0,lon})*Quaternion::fromRotation({0,-lat,0});
}
Vec3 direction(const Attitude& attitude) {
    return attitude.orientation.rotate({1,0,0});
}

// Specific force is what an onboard accelerometer measures. Gravity
// contributes to the trajectory, but drops out of the measured g load.
RocketLoads bodyLoads(const RocketBody& body,const Attitude& pose,double thrust,double density,Vec3 v) {
    return body.loads(thrust,density,pose.orientation.conjugate().rotate(v),pose.omega);
}
Vec3 specificForce(Vec3 r,Vec3 v,double mass,double thrust,const Attitude& pose,const RocketBody* body) {
    const double altitude=norm(r)-earthRadius;
    if (!body) return (thrust/mass)*direction(pose)+atmosphere::drag(altitude,v,mass/9.);
    const auto loads=bodyLoads(*body,pose,thrust,atmosphere::density(altitude),v);
    return (1/mass)*pose.orientation.rotate(Vec3{thrust,0,0}+loads.aeroForce);
}
Vec3 gravity(Vec3 position) {
    const auto r=norm(position);
    return (-initial[earthIndex].state.mu/(r*r*r))*position;
}
} // namespace

Ascent::Ascent(Rocket rocket) : design(std::move(rocket)) {
    attach(0);
}

void Ascent::attach(int index) {
    active=index;
    // Tanks above the active stage remain full. On early separation the
    // discarded stage takes all its unspent propellant with it.
    fuel=design.fuel(active);
    reserve=design.fuel(active+1);
    dry=design.mass(active)-fuel;
}

double Ascent::commandedThrust() const {
    if (waiting || (phase!=Phase::booster && phase!=Phase::upper)) return 0;
    return std::min({throttle*design.stageThrust(active),(active==0?5.5:4.)*g0*mass(),
                     stageFuel()*design.stageExhaustSpeed(active)/dt});
}

std::array<Vec3,3> Ascent::localBasis() const {
    auto local=horizon(state.position).conjugate()*attitude.orientation;
    auto map=[&](Vec3 axis) {
        const auto d=local.rotate(axis);
        return Vec3{d.y,d.x,-d.z};
    };
    return {map({0,1,0}),map({1,0,0}),map({0,0,-1})};
}

void Ascent::readAngles() {
    const auto [east,nose,south]=localBasis();
    tilt=std::atan2(nose.x,nose.y)/rad;
    yaw=std::asin(std::clamp(-nose.z,-1.,1.))/rad;
    roll=std::atan2(-east.z,south.z)/rad;
    if (autopilot) pitchTarget=pitch(seconds());
}

double Ascent::angularRate() const { return norm(attitude.omega)/rad; }

void Ascent::setAutopilot(bool enabled) {
    if (done() || autopilot==enabled) return;
    autopilot=enabled;
    pitchTarget=enabled?pitch(seconds()):tilt;
    yawTarget=enabled?0:yaw;
    rollTarget=enabled?0:roll;
    if (enabled) throttle=1;
    thrust=commandedThrust();
}

void Ascent::adjust(double power,double pitchDegrees,double yawDegrees,double rollDegrees) {
    if (done()) return;
    setAutopilot(false);
    throttle=std::clamp(throttle+power,0.,1.);
    pitchTarget=std::clamp(pitchTarget+pitchDegrees,-120.,120.);
    yawTarget=std::clamp(yawTarget+yawDegrees,-75.,75.);
    rollTarget=std::remainder(rollTarget+rollDegrees,360.);
    thrust=commandedThrust();
}

void Ascent::abort() {
    if (!done() && phase!=Phase::ready) fail(Failure::aborted);
}

RocketLoads Ascent::loads() const {
    if (!design.valid()) return {};
    const auto body=design.body(active,stageFuel()/design.stageCapacity(active));
    return bodyLoads(body,attitude,thrust,atmosphere::density(altitude()),state.velocity);
}

Attitude Ascent::turn(double fuelUsed,const RocketBody* body,Vec3 midV,double density) {
    constexpr int substeps=8;
    constexpr double h=dt/substeps, radius=2.2;
    const double length=design.height(active), rated=design.stageThrust(active);
    // Idealized control jets remain available during coasts. Their torque
    // limits scale with the active stack. No separate jet propellant budget.
    const double axial=.02*rated*radius, lateral=.025*rated*length;
    auto target=[&](double future) {
        const double degrees=autopilot?pitch(seconds()+future):pitchTarget;
        return horizon(state.position+future*state.velocity)
              *Quaternion::fromRotation({0,0,rad*degrees})
              *Quaternion::fromRotation({0,-rad*yawTarget,0})
              *Quaternion::fromRotation({rad*rollTarget,0,0});
    };
    auto command=target(0);
    Attitude mid{};
    for (int i=0;i<substeps;++i) {
        // Preserve the original uniform cylinder for bare-core flights.
        const double kg=mass()-fuelUsed*(i+.5)/substeps;
        const double transverse=kg*(3*radius*radius+length*length)/12;
        const Vec3 inertia{.5*kg*radius*radius,transverse,transverse};
        const auto error=attitude.orientation.conjugate()*command;
        const auto next=target((i+1)*h);
        const auto refRate=(1/h)*(command.conjugate()*next).rotation();
        const auto rateError=error.rotate(refRate)-attitude.omega;
        const auto request=7.*(rateError+2.*error.rotation());
        const auto torque=body?body->momentum(request):rotation::product(inertia,request);
        const Vec3 control{std::clamp(torque.x,-axial,axial),
                           std::clamp(torque.y,-lateral,lateral),
                           std::clamp(torque.z,-lateral,lateral)};
        if (!body) attitude.advance(control,inertia,h);
        else {
            // Only actuator torque saturates. Thrust-line errors and air
            // loads act on the body even when guidance exhausts its authority.
            const auto v=state.velocity+((2*i+1.)/substeps)*(midV-state.velocity);
            auto acceleration=[&](const Attitude& pose) {
                const auto f=bodyLoads(*body,pose,thrust,density,v);
                return body->acceleration(control+f.thrustMoment+f.aeroMoment,pose.omega);
            };
            const auto q=attitude.orientation;
            Attitude half{q*Quaternion::fromRotation((.5*h)*attitude.omega),
                          attitude.omega+(.5*h)*acceleration(attitude),control};
            attitude.orientation=(q*Quaternion::fromRotation(h*half.omega)).normalized();
            attitude.omega=attitude.omega+h*acceleration(half);
            attitude.torque=control; // snapshot schema records only the commanded torque
            // A half-radian sweep per translation step already gives about
            // 1% midpoint impulse error for steady rotation, 1-sinc(0.25).
            // Stop at the last resolved tick instead of clipping the spin.
            if (!(dt*norm(attitude.omega)<=.5)) {
                fail(Failure::spin);
                return {};
            }
        }
        if (i+1==substeps/2) mid=attitude;
        command=next;
    }
    return mid;
}

bool Ascent::separate() {
    if ((phase!=Phase::booster && phase!=Phase::upper) ||
        active+1>=int(design.stages.size())) return false;
    // No separation impulse. The retained stack inherits position and velocity.
    attach(active+1);
    lastSeparationTime=seconds();
    phase=Phase::upper;
    waiting=false;
    thrust=commandedThrust();
    load=norm(Vec3{thrust,0,0}+loads().aeroForce)/(mass()*g0);
    return true;
}

void Ascent::fail(Failure code) {
    static constexpr std::array messages{
        "", "Ascent aborted", "Invalid stage or payload", "Too little thrust for liftoff",
        "Vehicle hit the ground", "No insertion within one hour", "Out of propellant",
        "Insufficient transverse speed", "Below 200 km at insertion", "Above 500 km at insertion",
        "Insertion needs over 500 m/s", "Too little fuel for insertion",
        "Spin exceeds the 4 rad/s solver limit"
    };
    static_assert(messages.size()==int(Failure::count));
    phase=Phase::failed;
    thrust=0;
    waiting=false;
    failure=code;
    reason=messages[int(code)];
}

double Ascent::radialSpeed() const {
    return dot(state.position,state.velocity)/norm(state.position);
}

void Ascent::launch() {
    if (phase!=Phase::ready) return;
    if (!design.valid()) return fail(Failure::badDesign);
    if (throttle*design.twr()<=1) return fail(Failure::liftoff);
    attach(0);
    phase=Phase::booster;
    paused=false;
    thrust=commandedThrust();
    load=peakLoad=thrust/(mass()*g0);
}

void Ascent::advance(std::chrono::nanoseconds wallTime) {
    if (paused || phase==Phase::ready || done() || wallTime.count()<=0) return;
    constexpr std::uint64_t nanos=1'000'000'000;
    const auto elapsed=std::min<std::uint64_t>(wallTime.count(),3600*nanos);
    fraction+=elapsed*hz*rates[std::clamp(rate,0,int(rates.size())-1)];
    while (fraction>=nanos && !done()) {
        fraction-=nanos;
        step();
    }
}

void Ascent::step() {
    auto& [r,v]=state;
    const double m=mass();
    const double exhaust=design.stageExhaustSpeed(active);
    thrust=commandedThrust();
    const double used=thrust*dt/exhaust;
    // Freeze the geometry at mean fill for one translation step. The fuel
    // change and any separation are reflected on the next step.
    RocketBody model;
    const RocketBody* body=nullptr;
    if (!design.parts.empty()) {
        model=design.body(active,(stageFuel()-.5*used)/design.stageCapacity(active));
        if (model.surfaces.size()>1) body=&model;
    }
    // Explicit midpoint for position, velocity and the decreasing burn mass.
    const auto acceleration=gravity(r)+specificForce(r,v,m,thrust,attitude,body);
    const auto midR=r+(.5*dt)*v, midV=v+(.5*dt)*acceleration;
    const auto before=attitude;
    const auto midPose=turn(used,body,midV,atmosphere::density(norm(midR)-earthRadius));
    if (done()) {
        attitude=before;
        if (steps%hz) path.push_back(r);
        load=norm(loads().aeroForce)/(mass()*g0);
        return;
    }
    const auto force=specificForce(midR,midV,m-.5*used,thrust,midPose,body);
    r=r+dt*midV;
    v=v+dt*(gravity(midR)+force);
    fuel=std::max(reserve,fuel-used);
    ++steps;
    readAngles();
    peakLoad=std::max(peakLoad,norm(force)/g0);
    dynamicPressure=atmosphere::pressure(altitude(),speed());
    peakQ=std::max(peakQ,dynamicPressure);
    const auto flux=atmosphere::heating(altitude(),speed(),1.);
    heatLoad+=.5*(heatRate+flux)*dt;
    heatRate=flux;
    peakHeatRate=std::max(peakHeatRate,heatRate);

    const auto radius=norm(r);
    const auto transverse=norm(v-(radialSpeed()/radius)*r);
    const auto mu=initial[earthIndex].state.mu;
    const double elevation=terrain && altitude()<15000 ?
        terrain(launchFrame((1/radius)*r,planeDegrees)):0;
    if (altitude()<=elevation) {
        r=((earthRadius+elevation)/radius)*r;
        fail(Failure::impact);
    }
    else if (seconds()>=3600) fail(Failure::timeout);
    else if (!waiting && stageFuel()<1e-8) {
        fuel=reserve;
        if (active+1==int(design.stages.size())) fail(Failure::empty);
        else if (design.automatic) separate();
        else waiting=true; // ballistic flight until manual separation
    } else if (phase==Phase::coast && steps%stepsPerWorld==0) {
        // Choose the closest solar tick to apogee using the local radial
        // deceleration. The insertion impulse also cancels residual climb.
        const auto deceleration=mu/(radius*radius)-transverse*transverse/radius;
        if (radialSpeed()<=.5*stepsPerWorld*dt*deceleration) circularize();
    } else if (!waiting && transverse>=.982*std::sqrt(mu/radius)) {
        phase=Phase::coast;
    }
    thrust=commandedThrust();
    load=design.parts.empty()?norm(specificForce(r,v,mass(),thrust,attitude,nullptr))/g0:
        norm(Vec3{thrust,0,0}+loads().aeroForce)/(mass()*g0);
    if (steps%hz==0 || done()) path.push_back(r);
}

void Ascent::circularize() {
    const auto radius=norm(state.position);
    const auto tangent=state.velocity-(radialSpeed()/radius)*state.position;
    if (norm(tangent)<1) return fail(Failure::transverse);
    const auto target=(std::sqrt(initial[earthIndex].state.mu/radius)/norm(tangent))*tangent;
    const auto impulse=target-state.velocity;
    const auto dv=norm(impulse);
    const auto needed=-mass()*std::expm1(-dv/design.stageExhaustSpeed(active));
    if (altitude()<200000) return fail(Failure::low);
    if (altitude()>500000) return fail(Failure::high);
    if (dv>500) return fail(Failure::impulse);
    if (needed>stageFuel()) return fail(Failure::insufficientFuel);
    fuel-=needed;
    insertionDv=dv;
    state.velocity=state.velocity+impulse;
    phase=Phase::orbit;
}
} // namespace solar
