#include "ascent.hpp"
#include "atmosphere.hpp"
#include "solar.hpp"
#include "earth.hpp"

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
double pitch(double t,double plane) {
    if (t<=turnTime) return turnAngle*std::clamp((t-12)/(turnTime-12),0.,1.);
    // Earth's eastward spin subtracts from westbound inertial speed.
    // Loft slightly during the upper-stage turn to retain climb while
    // building transverse speed. The trim and its slope vanish at both ends.
    const double u=std::min(1.,(t-turnTime)/180.);
    const double west=std::max(0.,-std::cos(plane*rad));
    const double trim=std::sin(std::numbers::pi*u);
    return turnAngle+(90.-turnAngle)*u-2.*west*trim*trim;
}

// Up, east, north in the rotating launch axes, including flights out of the xy plane.
Quaternion horizon(Vec3 p) {
    const double lon=std::atan2(p.y,p.x), lat=std::atan2(p.z,std::hypot(p.x,p.y));
    return Quaternion::fromRotation({0,0,lon})*Quaternion::fromRotation({0,-lat,0});
}
// Specific force is what an onboard accelerometer measures. Gravity
// contributes to the trajectory, but drops out of the measured g load.
RocketLoads bodyLoads(const RocketBody& body,const Attitude& pose,double thrust,double density,
                      Vec3 v,Deflection angles,double dragFactor,Vec3 centerShift={},
                      RocketBody::Reactions* details=nullptr) {
    auto f=body.loads(thrust,density,pose.orientation.conjugate().rotate(v),pose.omega,angles,dragFactor,details);
    // First-order shift of the mass center changes the external force arms.
    f.thrustMoment=f.thrustMoment-rotation::cross(centerShift,f.thrustForce);
    f.aeroMoment=f.aeroMoment-rotation::cross(centerShift,f.aeroForce);
    return f;
}
Vec3 flexShift(const FlexJoint& joint,const RocketBody& upper,double mass) {
    return (upper.mass/mass)*rotation::cross({0,-joint.yaw,joint.pitch},upper.center);
}

// Small-angle bending on a moving backbone. Joint i rotates *every*
// stage above it. For i <= j the overlap of their velocity fields is the
// inertia of sub-stack j about its hinge plus the extra arm to hinge i.
struct Backbone {
    struct Section {
        RocketBody upper;
        Vec3 hinge;
        double pitchI,yawI;
    };
    std::array<Section,3> section{};
    int first,end;

    Backbone(const Ascent& a,const RocketBody& body)
        : first(a.stage()-1),end(int(a.design.stages.size())-1) {
        const auto length=a.design.height(first);
        double height=0.;
        for (int i=first;i<end;++i) {
            height+=a.design.stages[i].height();
            auto& s=section[i];
            s.upper=a.design.body(i+1,1,a.rcsUsed());
            // Share the core's drag by length rather than counting a new
            // frontal area for each nested sub-stack.
            s.upper.surfaces.front().dragArea*=(length-height)/length;
            s.hinge=Vec3{height,0,0}-body.center;
            const auto [x,y,z]=s.upper.center;
            s.pitchI=s.upper.diagonal.z+s.upper.mass*(x*x+y*y);
            s.yawI=s.upper.diagonal.y+s.upper.mass*(x*x+z*z);
        }
    }

    void bend(std::array<FlexJoint,3>& joints,double h,Vec3 localVelocity,Vec3 omega,Vec3 alpha,
              Vec3 acceleration,Vec3 actuatorMoment,double density,double dragFactor) const {
        using rotation::cross;
        std::array<Vec3,3> moment{};
        Vec3 rate{},pivotVelocity{};
        for (int i=first;i<end;++i) {
            const auto& [upper,hinge,Ip,Iy]=section[i];
            const auto u=upper.center;
            const auto bendRate=Vec3{0,-joints[i].yawRate,joints[i].pitchRate};
            rate=rate+bendRate;
            pivotVelocity=pivotVelocity-cross(bendRate,hinge);
            const auto incident=localVelocity+cross(omega+rate,hinge+u)+pivotVelocity;
            const auto load=upper.loads(0,density,incident,omega+rate,{},dragFactor);
            const auto hingeAccel=acceleration+cross(alpha,hinge)+cross(omega,cross(omega,hinge));
            const auto m=load.aeroMoment+actuatorMoment+cross(u,load.aeroForce-upper.mass*hingeAccel);
            moment[i]={0,-m.y+Iy*alpha.y,m.z-Ip*alpha.z};
        }
        if (end-first==1) {
            const auto& s=section[first];
            joints[first].advance(h,moment[first].z,moment[first].y,s.pitchI,s.yawI);
            return;
        }
        // Implicit midpoint for M q'' + C q' + K q = f. The 2x2 or 3x3
        // system stays positive definite even for very short upper stages.
        auto axis=[&](bool pitch) {
            constexpr auto k=FlexJoint::stiffness;
            double A[3][3]{},rhs[3]{},c[3]{},reaction[3]{};
            for (int i=first;i<end;++i) {
                const auto& s=section[i];
                const double I=pitch?s.pitchI:s.yawI;
                for (int j=first;j<i;++j)
                    A[i][j]=A[j][i]=I+s.upper.mass*s.upper.center.x*(s.hinge.x-section[j].hinge.x);
                c[i]=2*FlexJoint::damping*std::sqrt(k*I);
                A[i][i]=I+.5*h*c[i]+.25*h*h*k;
                const auto& q=joints[i];
                const auto angle=pitch?q.pitch:q.yaw,v=pitch?q.pitchRate:q.yawRate;
                rhs[i]=h*((pitch?moment[i].z:moment[i].y)-c[i]*v-k*(angle+.5*h*v));
            }
            for (int i=first;i<end;++i) for (int j=i+1;j<end;++j) {
                const auto factor=A[j][i]/A[i][i];
                for (int l=i+1;l<end;++l) A[j][l]-=factor*A[i][l];
                rhs[j]-=factor*rhs[i];
            }
            for (int i=end-1;i>=first;--i) {
                for (int j=i+1;j<end;++j) rhs[i]-=A[i][j]*rhs[j];
                rhs[i]/=A[i][i];
                auto& q=joints[i];
                auto& angle=pitch?q.pitch:q.yaw;
                auto& v=pitch?q.pitchRate:q.yawRate;
                angle+=h*(v+.5*rhs[i]);
                v+=rhs[i];
                reaction[i]=k*angle+c[i]*v;
            }
            return std::array{reaction[0],reaction[1],reaction[2]};
        };
        const auto p=axis(true),y=axis(false);
        for (int i=first;i<end;++i) joints[i].moment=std::hypot(p[i],y[i]);
    }
};
Vec3 specificForce(Vec3 r,Vec3 v,double mass,double thrust,const Attitude& pose,
                   const RocketBody& body,Deflection angles) {
    const auto air=atmosphere::sample(norm(r)-earthRadius);
    const auto loads=bodyLoads(body,pose,thrust,air.density,v,angles,
                               atmosphere::dragFactor(norm(v)/air.soundSpeed));
    return (1/mass)*pose.orientation.rotate(loads.thrustForce+loads.aeroForce);
}

void slew(Deflection& d,Vec3 desired,double authority,double seconds) {
    // At arm -L x̂, torque_y = L F_z and torque_z = -L F_y.
    // Limit both the steering cone and angular speed as vectors.
    const double moment=std::hypot(desired.y,desired.z);
    double scale=0;
    if (authority>0 && moment>0)
        scale=std::min(RocketBody::gimbalLimit,std::asin(std::min(1.,moment/authority))/rad)/moment;
    const double dy=-desired.z*scale-d.gimbalY,dz=desired.y*scale-d.gimbalZ;
    const double distance=std::hypot(dy,dz);
    const double step=distance>0?std::min(1.,seconds*RocketBody::gimbalRate/distance):0.;
    d.gimbalY+=step*dy;
    d.gimbalZ+=step*dz;
}
} // namespace

void FlexJoint::advance(double h,double pitchMoment,double yawMoment,double pitchInertia,double yawInertia) {
    // Exact damped oscillator step for a moment held over this substep.
    // I q'' + 2 zeta sqrt(k I) q' + k q = M. Each axis uses its own inertia.
    auto axis=[&](double& angle,double& rate,double applied,double inertia) {
        const double w=std::sqrt(stiffness/inertia),decay=damping*w;
        const double wd=w*std::sqrt(1-damping*damping);
        const double equilibrium=applied/stiffness,x=angle-equilibrium;
        const double e=std::exp(-decay*h),c=e*std::cos(wd*h),s=e*std::sin(wd*h)/wd;
        angle=equilibrium+x*c+(rate+decay*x)*s;
        rate=rate*c-(w*w*x+decay*rate)*s;
        return stiffness*angle+2*decay*inertia*rate;
    };
    const double p=axis(pitch,pitchRate,pitchMoment,pitchInertia);
    const double y=axis(yaw,yawRate,yawMoment,yawInertia);
    moment=std::hypot(p,y);
}

Ascent::Ascent(Rocket rocket) : design(std::move(rocket)) {
    attach(0);
}

void Ascent::attach(int index) {
    active=index;
    if (active) parts.retain(design,active);
    else parts.reset(design,0);
    deflection={}; // The next stage has its own centered engine cluster.
    for (int k=0;k<active;++k) joints[k]={};
    const auto k=criticalJoint();
    joint=k<0?FlexJoint{}:joints[k];
    // Tanks above the active stage remain full. On early separation the
    // discarded stage takes all its unspent propellant with it.
    fuel=design.fuel(active);
    reserve=design.fuel(active+1);
    dry=design.mass(active)-fuel;
}

int Ascent::criticalJoint() const {
    int k=-1;
    for (int i=active;i+1<int(design.stages.size()) && i<int(joints.size());++i)
        if (k<0 || joints[i].moment>joints[k].moment) k=i;
    return k;
}

RocketBody Ascent::body() const {
    if (!design.valid()) return {};
    return design.body(active,stageFuel()/design.stageCapacity(active),rcsUsed(),slosh,resources.layout());
}

double Ascent::mach() const { return speed()/atmosphere::sample(altitude()).soundSpeed; }

void Ascent::setRecovery(bool enabled) {
    if (phase==Phase::ready) recovery=enabled && design.stages.size()>1;
}

double Ascent::recoveryReserve() const {
    return recovery && active==0 && design.stages.size()>1?.05*design.stageCapacity(0):0.;
}

double Ascent::availableFuel() const {
    return resources.available(stageFuel(),recoveryReserve());
}

void Ascent::setFeed(bool open) {
    if (done()) return;
    resources.valve=open;
    thrust=commandedThrust();
}

void Ascent::setCrossfeed(bool open) {
    if (done() || !design.valid()) return;
    resources.connect(open,design,active,stageFuel());
    thrust=commandedThrust();
}

void Ascent::setGenerator(bool enabled) {
    if (!done()) resources.power.generator=enabled;
}

double Ascent::isp() const {
    return design.stageExhaustSpeed(active,atmosphere::sample(altitude()).pressure)/9.80665;
}

double Ascent::commandedThrust(bool legacy) const {
    if (waiting || (phase!=Phase::booster && phase!=Phase::upper)) return 0;
    const double p=legacy?atmosphere::seaPressure:atmosphere::sample(altitude()).pressure;
    return std::min({throttle*design.stageThrust(active,p),(active==0?5.5:4.)*g0*mass(),
                     availableFuel()*design.stageExhaustSpeed(active,p)/dt});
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
    if (autopilot) pitchTarget=pitch(seconds(),planeDegrees);
}

double Ascent::angularRate() const { return norm(attitude.omega)/rad; }

void Ascent::setAutopilot(bool enabled) {
    if (done() || autopilot==enabled) return;
    autopilot=enabled;
    sas=SAS::hold;
    stick={};
    pitchRate=yawRate=rollRate=0;
    pitchTarget=enabled?pitch(seconds(),planeDegrees):tilt;
    yawTarget=enabled?0:yaw;
    rollTarget=enabled?0:roll;
    if (enabled) throttle=1;
    thrust=commandedThrust();
}

void Ascent::setSAS(SAS mode) {
    if (done()) return;
    setAutopilot(false);
    sas=mode;
    stick={};
    pitchRate=yawRate=rollRate=0;
    pitchTarget=tilt;
    yawTarget=yaw;
    rollTarget=mode==SAS::prograde?0:roll;
}

void Ascent::setStick(double pitchUp,double rollRight,double yawRight) {
    if (done()) return;
    auto unit=[](double v) { return std::clamp(v,-1.,1.); };
    const Vec3 axes{unit(rollRight),unit(yawRight),-unit(pitchUp)};
    if (sas==SAS::direct) {
        stick=axes;
        return;
    }
    if (axes==Vec3{} && sas!=SAS::free) return;
    if (sas!=SAS::free) setSAS(SAS::free);
    pitchRate=20.*axes.z;
    rollRate=20.*axes.x;
    yawRate=-20.*axes.y;
}

void Ascent::adjust(double power,double pitchDegrees,double yawDegrees,double rollDegrees) {
    if (done()) return;
    setAutopilot(false);
    throttle=std::clamp(throttle+power,0.,1.);
    if (sas==SAS::direct) {
        stick.x=std::clamp(stick.x+rollDegrees/50.,-1.,1.);
        stick.y=std::clamp(stick.y-yawDegrees/20.,-1.,1.);
        stick.z=std::clamp(stick.z+pitchDegrees/20.,-1.,1.);
    } else if (sas==SAS::free) {
        pitchRate=std::clamp(pitchRate+pitchDegrees,-20.,20.);
        yawRate=std::clamp(yawRate+yawDegrees,-20.,20.);
        rollRate=std::clamp(rollRate+rollDegrees,-20.,20.);
    } else {
        if (sas==SAS::prograde && (pitchDegrees!=0 || yawDegrees!=0)) setSAS(SAS::hold);
        pitchTarget=std::clamp(pitchTarget+pitchDegrees,-180.,180.);
        yawTarget=std::clamp(yawTarget+yawDegrees,-90.,90.);
        rollTarget=std::remainder(rollTarget+rollDegrees,360.);
    }
    thrust=commandedThrust();
}

void Ascent::abort() {
    if (!done() && phase!=Phase::ready) fail(Failure::aborted);
}

void Ascent::setGimbal(bool enabled) {
    if (!done()) gimbalEnabled=enabled;
}

RocketLoads Ascent::loads() const {
    if (!design.valid()) return {};
    return loadDetails(body(),nullptr);
}

RocketLoads Ascent::loadDetails(const RocketBody& b,RocketBody::Reactions* details) const {
    Vec3 shift{};
    for (int i=active;i+1<int(design.stages.size());++i)
        if (joints[i].angle()>0) shift=shift+flexShift(joints[i],design.body(i+1,1,rcsUsed()),b.mass);
    return bodyLoads(b,attitude,thrust,atmosphere::density(altitude()),state.velocity,deflection,
                     atmosphere::dragFactor(mach()),shift,details);
}

void Ascent::refreshLoads(double elapsed) {
    const auto b=body();
    RocketBody::Reactions details;
    const auto f=loadDetails(b,&details);
    load=norm(f.thrustForce+f.aeroForce+jets.force)/(mass()*g0);
    if (done()) return;
    stress=parts.evaluate(*this,b,f,details,elapsed);
    if (joint.ratio()>stress.ratio) stress={Member::stage,joint.ratio()};
    if (stress.failed()) {
        fail(Failure::structure);
        debris.fracture(*this);
        // A manual separation may expose an overloaded joint between steps.
        if (steps%hz) path.push_back(state.position);
    }
}

Attitude Ascent::turn(RocketBody body,Vec3 midV,double density,double dragFactor,
                      double pressureAtm,Deflection& midDeflection,Vec3& jetImpulse) {
    constexpr int substeps=8;
    constexpr double h=dt/substeps;
    const auto rated=design.stageThrust(active);
    const double authority=gimbalEnabled?(body.center.x-RocketBody::pivot)*thrust*body.corePower/rated:0.;
    const double transverse=authority*std::sin(rad*gimbalLimit);
    const Backbone spine(*this,body);
    auto target=[&](double future) {
        if (sas==SAS::prograde) {
            // Hold vertical on the pad until a velocity direction exists.
            const auto v=state.velocity+(2*future/dt)*(midV-state.velocity);
            return horizon(speed()>2?v:state.position)*Quaternion::fromRotation({rad*rollTarget,0,0});
        }
        const double degrees=autopilot?pitch(seconds()+future,planeDegrees):pitchTarget;
        return horizon(state.position+future*state.velocity)
              *Quaternion::fromRotation({0,0,rad*degrees})
              *Quaternion::fromRotation({0,-rad*yawTarget,0})
              *Quaternion::fromRotation({rad*rollTarget,0,0});
    };
    auto command=target(0);
    Attitude mid{};
    for (int i=0;i<substeps;++i) {
        const auto error=attitude.orientation.conjugate()*command;
        const auto next=target((i+1)*h);
        const auto refRate=(1/h)*(command.conjugate()*next).rotation();
        const auto rateError=error.rotate(refRate)-attitude.omega;
        const auto request=sas==SAS::free?
            7.*(rad*Vec3{rollRate,-yawRate,pitchRate}-attitude.omega):
            7.*(rateError+2.*error.rotation());
        // In direct mode each actuator receives its own fraction of travel.
        // Including wheel authority in the nozzle request would count that
        // torque twice, especially at very low throttle.
        const auto torque=sas==SAS::direct?rotation::product(stick,{0,transverse,transverse})
                                          :body.momentum(request);
        // Prefer TVC where available. Wheels and RCS supply the remaining
        // request at low thrust, during coasts, and with a locked gimbal.
        const double demand=std::hypot(torque.y,torque.z);
        const double residual=demand>0?std::max(0.,1-transverse/demand):0.;
        auto effort=Vec3{torque.x,residual*torque.y,residual*torque.z};
        if (sas==SAS::direct) effort=rotation::product(stick,jets.authority());
        const auto v=state.velocity+((2*i+1.)/substeps)*(midV-state.velocity);
        Vec3 shift{};
        for (int j=spine.first;j<spine.end;++j)
            shift=shift+flexShift(joints[j],spine.section[j].upper,body.mass);
        const auto initial=bodyLoads(body,attitude,thrust,density,v,deflection,dragFactor,shift);
        // The hull generator feeds a common bus. At depletion, apply
        // only the funded share of a control interval. The engine is
        // mechanically driven and its gimbal holds the last angle.
        const double demandW=320.+(jets.wheels?280.:0.)+(jets.rcs?100.:0.)+(thrust>0.?150.:0.);
        const auto powered=resources.power.advance(h,750.+1200.*thrust/body.power,demandW);
        PowerBus::actuate(jets,effort,attitude.omega,pressureAtm,h,powered);
        const auto angular=body.acceleration(jets.torque+initial.thrustMoment+initial.aeroMoment,attitude.omega);
        const auto q=attitude.orientation;
        Attitude half{q*Quaternion::fromRotation((.5*h)*attitude.omega),
                      attitude.omega+(.5*h)*angular,jets.torque};
        jetImpulse=jetImpulse+h*half.orientation.rotate(jets.force);
        slew(deflection,torque,authority,.5*h*powered);
        const auto applied=bodyLoads(body,half,thrust,density,v,deflection,dragFactor,shift);
        const auto alpha=body.acceleration(jets.torque+applied.thrustMoment+applied.aeroMoment,half.omega);
        const auto specific=(1/body.mass)*(applied.thrustForce+applied.aeroForce+jets.force);
        if (spine.end>spine.first && !joint.failed()) {
            spine.bend(joints,h,half.orientation.conjugate().rotate(v),half.omega,alpha,
                       specific,jets.torque,density,dragFactor);
            joint=joints[criticalJoint()];
        }
        const auto turn=Quaternion::fromRotation(h*half.omega);
        attitude.orientation=(q*turn).normalized();
        attitude.omega=attitude.omega+h*alpha;
        // The rigid update includes external torque and gyroscopic drift.
        // Exchange angular momentum with the liquid internally. Moving fuel
        // can rotate the bus but cannot accelerate the system's mass center.
        const auto total=body.momentum(attitude.omega)+turn.conjugate().rotate(body.liquidMomentum);
        if (body.advanceSlosh(slosh,h,specific,half.omega,alpha) || body.liquidMomentum!=Vec3{})
            attitude.omega=body.acceleration(total-body.liquidMomentum,{});
        attitude.torque=jets.torque; // gimbal included in thrustMoment
        slew(deflection,torque,authority,.5*h*powered);
        // A half-radian sweep per translation step already gives about
        // 1% midpoint impulse error for steady rotation, 1-sinc(0.25).
        if (!(dt*norm(attitude.omega)<=.5)) {
            fail(Failure::spin);
            return {};
        }
        if (i+1==substeps/2) { mid=attitude; midDeflection=deflection; }
        command=next;
    }
    return mid;
}

bool Ascent::separate() {
    if ((phase!=Phase::booster && phase!=Phase::upper) ||
        active+1>=int(design.stages.size())) return false;
    debris.detach(*this,active);
    if (recovery && !active) {
        // Use the ordinary separation recoil exactly once. Ownership of
        // the departing mass passes from passive debris to the pilot.
        booster.separate(debris.pieces.back(),design,seconds(),planeDegrees,terrain);
        booster.damage.inherit(parts);
        debris.pieces.pop_back();
    }
    // Drop both the spent core tanks and any radial tanks attached there.
    // The surviving cells retain their original ordering within each bank.
    if (!slosh.cells.empty()) {
        const auto attached=tanks();
        Slosh retained;
        for (std::size_t i=0;i<attached.size();++i)
            if (attached[i].stage>active)
                retained.cells.push_back({slosh.offset(i),slosh.velocity(i)});
        slosh=std::move(retained);
    }
    // Release the upper member with its current elastic deflection and spin.
    const auto& released=joints[active];
    const auto bend=Quaternion::fromRotation({0,-released.yaw,released.pitch});
    attitude.orientation=(attitude.orientation*bend).normalized();
    attitude.omega=bend.conjugate().rotate(attitude.omega+Vec3{0,-released.yawRate,released.pitchRate});
    resources.separate(stageFuel());
    attach(active+1);
    readAngles();
    lastSeparationTime=seconds();
    phase=Phase::upper;
    waiting=false;
    thrust=commandedThrust();
    dynamicPressure=atmosphere::pressure(altitude(),speed());
    peakQ=std::max(peakQ,dynamicPressure);
    heatRate=atmosphere::heating(altitude(),speed(),1.);
    peakHeatRate=std::max(peakHeatRate,heatRate);
    refreshLoads();
    return true;
}

void Ascent::fail(Failure code) {
    static constexpr std::array messages{
        "", "Ascent aborted", "Invalid stage or payload", "Too little thrust for liftoff",
        "Vehicle hit the ground", "No insertion within one hour", "Out of propellant",
        "Insufficient transverse speed", "Below 200 km at insertion", "Above 500 km at insertion",
        "Insertion needs over 500 m/s", "Too little fuel for insertion",
        "Spin exceeds the 4 rad/s solver limit", "Structural load limit exceeded",
        "No reachable propellant", "No power for insertion"
    };
    static_assert(messages.size()==int(Failure::count));
    phase=Phase::failed;
    thrust=0;
    waiting=false;
    failure=code;
    reason=messages[int(code)];
    if (code==Failure::structure) {
        if (stress.member==Member::fin) reason="Fin root bending limit exceeded";
        if (stress.member==Member::mount) reason="Side mount bending limit exceeded";
        if (stress.member==Member::stage) reason=joint.failed()?"Interstage joint failed":"Stage drag limit exceeded";
        if (stress.member==Member::engine) reason="Gimbal frame overload";
        const auto* part=parts.critical();
        if (!joint.failed() && part && part->usage()>=1.) {
            if (part->temperature>=part->limit) reason="Part temperature limit exceeded";
            else if (part->kind==PartReading::Kind::joint) reason="Interstage joint failed";
            else if (part->kind==PartReading::Kind::tank) reason="Tank wall overloaded";
            else if (part->kind==PartReading::Kind::module) reason="Payload structure overloaded";
        }
    }
}

double Ascent::radialSpeed() const {
    return dot(state.position,state.velocity)/norm(state.position);
}

void Ascent::launch() {
    if (phase!=Phase::ready) return;
    if (!design.valid()) return fail(Failure::badDesign);
    if (!resources.valve) return fail(Failure::feed);
    if (throttle*design.twr()<=1) return fail(Failure::liftoff);
    attach(0);
    phase=Phase::booster;
    paused=false;
    thrust=commandedThrust();
    refreshLoads();
    peakLoad=load;
}

double Ascent::displayRemainder() const {
    if (phase==Phase::ready || success() || (done() && !booster.active() && !debris.moving())) return 0.;
    // fraction contains nanoseconds multiplied by the physics frequency.
    // Pausing and rewinding preserve this residue just like normal playback.
    return double(fraction)/(1.e9*hz);
}

Ascent::DisplayPose Ascent::displayPose() const {
    const double h=displayRemainder();
    if (!h || done()) return {state,attitude.orientation};
    // Continue the position with the same midpoint rule as step(), holding
    // present mass and force for at most 1/8 s. No future stage, fuel,
    // terrain or guidance decisions are needed to draw between samples.
    const auto& [r,v]=state;
    const auto q=attitude.orientation;
    const auto f=loads();
    const auto a=earth::rotatingAcceleration(r,v,planeDegrees)+
                 (1./mass())*q.rotate(f.thrustForce+f.aeroForce+jets.force);
    return {{r+h*(v+(.5*h)*a),v+h*a},
            (q*Quaternion::fromRotation(h*attitude.omega)).normalized()};
}

Booster Ascent::displayBooster() const {
    return booster.displaySample(displayRemainder(),design,planeDegrees,terrain);
}

DebrisField Ascent::displayDebris() const {
    auto sample=debris;
    sample.advance(displayRemainder(),*this);
    return sample;
}

void Ascent::advance(std::chrono::nanoseconds wallTime) {
    const auto running=[&] { return !done() || (!success() && (booster.active() || debris.moving())); };
    if (paused || phase==Phase::ready || !running() || wallTime.count()<=0) return;
    constexpr std::uint64_t nanos=1'000'000'000;
    const auto elapsed=std::min<std::uint64_t>(wallTime.count(),3600*nanos);
    fraction+=elapsed*hz*rates[std::clamp(rate,0,int(rates.size())-1)];
    while (fraction>=nanos && running()) {
        fraction-=nanos;
        if (done()) {
            if (booster.active()) booster.advance(dt,design,planeDegrees,terrain);
            if (debris.moving()) debris.advance(dt,*this);
        }
        else step();
    }
}

void Ascent::step() {
    auto& [r,v]=state;
    const double m=mass();
    const double exhaust=design.stageExhaustSpeed(active,atmosphere::sample(altitude()).pressure);
    thrust=commandedThrust();
    const double used=thrust*dt/exhaust;
    // Freeze the geometry at mean fill for one translation step. The fuel
    // change and any separation are reflected on the next step.
    auto half=resources;
    if (half.layout()) half.draw(design,active,stageFuel(),recoveryReserve(),.5*used);
    const auto body=design.body(active,(stageFuel()-.5*used)/design.stageCapacity(active),
                                rcsUsed(),slosh,half.layout());
    // Explicit midpoint for position, velocity and the decreasing burn mass.
    const auto acceleration=earth::rotatingAcceleration(r,v,planeDegrees)+specificForce(r,v,m,thrust,attitude,body,deflection);
    const auto midR=r+(.5*dt)*v, midV=v+(.5*dt)*acceleration;
    const auto before=attitude;
    const auto oldDeflection=deflection;
    const auto oldJoint=joint;
    const auto oldJoints=joints;
    const auto previousJets=jets;
    const auto previousPower=resources.power;
    const auto previousSlosh=slosh;
    Vec3 jetImpulse{};
    Deflection midDeflection;
    const auto air=atmosphere::sample(norm(midR)-earthRadius);
    const auto midPose=turn(body,midV,air.density,atmosphere::dragFactor(norm(midV)/air.soundSpeed),
                            air.pressure/atmosphere::seaPressure,midDeflection,jetImpulse);
    if (done()) {
        attitude=before;
        deflection=oldDeflection;
        joint=oldJoint;
        joints=oldJoints;
        jets=previousJets;
        resources.power=previousPower;
        slosh=previousSlosh;
        if (steps%hz) path.push_back(r);
        load=norm(loads().aeroForce)/(mass()*g0);
        return;
    }
    const double meanMass=.5*(m+mass()-used);
    const auto force=specificForce(midR,midV,meanMass,thrust,midPose,body,midDeflection)
                    +(1/(dt*meanMass))*jetImpulse;
    if (debris.moving()) debris.advance(dt,*this);
    if (booster.active()) booster.advance(dt,design,planeDegrees,terrain);
    r=r+dt*midV+(.5*dt/meanMass)*jetImpulse;
    v=v+dt*(earth::rotatingAcceleration(midR,midV,planeDegrees)+force);
    const double consumed=resources.draw(design,active,stageFuel(),recoveryReserve(),used);
    fuel=std::max(reserve,fuel-consumed);
    ++steps;
    readAngles();
    peakLoad=std::max(peakLoad,norm(force)/g0);
    dynamicPressure=atmosphere::pressure(altitude(),speed());
    peakQ=std::max(peakQ,dynamicPressure);
    const auto flux=atmosphere::heating(altitude(),speed(),1.);
    const double meanFlux=.5*(heatRate+flux);
    heatLoad+=meanFlux*dt;
    const bool overheated=parts.heat(dt,meanFlux,air.temperature,air.density,
                                     midPose.orientation.conjugate().rotate(midV),thrust/body.power);
    heatRate=flux;
    peakHeatRate=std::max(peakHeatRate,heatRate);

    const auto radius=norm(r);
    const auto transverse=norm(earth::inertialVelocity(state,planeDegrees)-(radialSpeed()/radius)*r);
    const auto mu=initial[earthIndex].state.mu;
    const double elevation=terrain && altitude()<15000 ?
        terrain(launchFrame((1/radius)*r,planeDegrees)):0;
    // A joint failure was already observed during the attitude substeps.
    // Preserve that event even if the same tick reaches burnout or impact.
    if (joint.failed()) {
        stress={Member::stage,joint.ratio()};
        const int broken=criticalJoint();
        for (auto& p:parts.nodes)
            if (p.kind==PartReading::Kind::joint && p.stage==broken)
                p.ratio=joint.ratio()/p.strength();
        fail(Failure::structure);
        debris.fracture(*this);
        if (steps%hz) path.push_back(r);
    }
    else if (overheated) {
        // Check the outgoing hardware before automatic staging can discard it.
        refreshLoads();
    }
    else if (altitude()<=elevation) {
        r=((earthRadius+elevation)/radius)*r;
        fail(Failure::impact);
    }
    else if (seconds()>=3600) fail(Failure::timeout);
    else if (!waiting && stageFuel()-recoveryReserve()<1e-8) {
        fuel=reserve+recoveryReserve();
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
    refreshLoads(dt);
    if (steps%hz==0 || (done() && failure!=Failure::structure)) path.push_back(r);
}

void Ascent::circularize() {
    const auto radius=norm(state.position);
    // Burn in the inertial frame. The velocity increment can be applied
    // directly to the rotating state since position does not change.
    const auto inertial=earth::inertialVelocity(state,planeDegrees);
    const auto tangent=inertial-(radialSpeed()/radius)*state.position;
    if (norm(tangent)<1) return fail(Failure::transverse);
    const auto target=(std::sqrt(initial[earthIndex].state.mu/radius)/norm(tangent))*tangent;
    const auto impulse=target-inertial;
    const auto dv=norm(impulse);
    const auto exhaust=design.stageExhaustSpeed(active,atmosphere::sample(altitude()).pressure);
    const auto needed=-mass()*std::expm1(-dv/exhaust);
    if (altitude()<200000) return fail(Failure::low);
    if (altitude()>500000) return fail(Failure::high);
    if (dv>500) return fail(Failure::impulse);
    if (!resources.power.online()) return fail(Failure::power);
    if (needed>stageFuel()) return fail(Failure::insufficientFuel);
    if (needed>availableFuel()) return fail(Failure::feed);
    fuel-=resources.draw(design,active,stageFuel(),recoveryReserve(),needed);
    insertionDv=dv;
    state.velocity=state.velocity+impulse;
    phase=Phase::orbit;
}
} // namespace solar
