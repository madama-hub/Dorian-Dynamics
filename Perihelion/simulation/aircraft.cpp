#include "aircraft.hpp"
#include "atmosphere.hpp"
#include "polar.hpp"
#include "relief.hpp"
#include "stability.hpp"

#include <algorithm>
#include <numbers>

namespace solar {
namespace {
constexpr double gravity=9.81,rad=std::numbers::pi/180.,dt=1./PlaneFlight::hz;
constexpr std::uint64_t nanos=1'000'000'000;
constexpr double zeroLiftBias=.21;

double moveToward(double from,double to,double maxChange) {
    return from+std::clamp(to-from,-maxChange,maxChange);
}
bool gentleTouchdown(const PlaneFlight& f,bool legacy=false) {
    const bool paved=legacy ? f.x>=-100 && f.x<=2100 && std::abs(f.z)<=30 : f.onRunway();
    return paved && std::abs(f.vy)<=landingGears[f.design.gear].maxSink &&
           std::abs(f.vz)<=5 && std::abs(f.pitch)<=15 && std::abs(f.bank)<=10 && f.speed()<=95;
}

struct AirLoad {
    double dry=0,fuel=0,area=0,thrust=0;
};
AirLoad mounted(const Aircraft& plane) {
    AirLoad a;
    for (const auto& p:plane.parts) {
        a.dry+=p.copies*(partMass(p.kind)-partFuel(p.kind));
        a.fuel+=p.copies*partFuel(p.kind);
        a.thrust+=p.copies*partThrust(p.kind);
        if (p.kind==PartKind::wing) {
            const double c=std::cos(p.angle),surface=6.*p.copies;
            a.area+=surface*c*c;
        }
    }
    return a;
}
}

double wheelRadius(const Aircraft& d,int index) {
    const double tire=d.gear==2?.31:d.gear==0?.24:.19;
    return index==0?.81*tire:tire;
}

perihelion::Vec3 wheelHub(const Aircraft& d,int index,double extension,double compression) {
    const double length=airframes[d.airframe].length,h=landingGears[d.gear].height+.1;
    const double angle=(1.-extension)*.5*std::numbers::pi;
    const double y=std::lerp(h-.12,wheelRadius(d,index)-.06+compression,std::cos(angle));
    if (!index) return {.32*length-.7*h*std::sin(angle),y,0};
    const double track=std::lerp(1.16+.11*d.gear,.23,std::sin(angle));
    return {(d.gearStation-.5)*length,y,index==1?track:-track};
}

double aircraftRadius(const Aircraft& d,double station,double angle) {
    // Interpolate the same elliptical sections as the hull loft. The aft
    // centerline rises above the mounting axis, so some rays miss the hull.
    const double r=.054*airframes[d.airframe].length;
    struct Section { double x,y,ry,rz; };
    const Section skin[]{
        {-.50,.31,.01,.01},{-.44,.24,.29*r,.23*r},{-.25,.11,.72*r,.69*r},
        {-.07,0,r,r},{.19,0,r,r},{.29,0,.88*r,.90*r},
        {.39,-.035,.65*r,.61*r},{.47,-.12,.23*r,.22*r},{.50,-.14,.005,.005}
    };
    const double x=station-.5;
    for (size_t i=1;i<std::size(skin);++i) if (x<=skin[i].x) {
        const auto& a=skin[i-1];
        const auto& b=skin[i];
        const double t=std::clamp((x-a.x)/(b.x-a.x),0.,1.);
        const double ry=std::lerp(a.ry,b.ry,t),rz=std::lerp(a.rz,b.rz,t);
        const double c=std::lerp(a.y,b.y,t)/ry,s=std::sin(angle)/ry,h=std::cos(angle)/rz;
        const double den=s*s+h*h;
        return std::max(.08,(s*c+std::sqrt(std::max(0.,den-h*h*c*c)))/den);
    }
    return .08;
}

namespace {
using V=perihelion::Vec3;
double dot(V a,V b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
V cross(V a,V b) { return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x}; }
V square(V r) { return {r.x*r.x,r.y*r.y,r.z*r.z}; }
V products(V r) { return {r.x*r.y,r.x*r.z,r.y*r.z}; }
double limit(double x,double m) { return std::clamp(x,-m,m); }

Quaternion pose(double pitch,double bank,double heading) {
    return (Quaternion::fromRotation({0,-heading*rad,0})*
            Quaternion::fromRotation({0,0,pitch*rad})*
            Quaternion::fromRotation({bank*rad,0,0})).normalized();
}

void readout(Quaternion q,double& pitch,double& bank,double& heading) {
    const V nose=q.rotate({1,0,0}),up=q.rotate({0,1,0}),right=q.rotate({0,0,1});
    const double horizontal=std::hypot(nose.x,nose.z);
    pitch=std::atan2(nose.y,horizontal)/rad;
    // At a pole retain the previous meridian for the two display angles.
    if (horizontal>1.e-10) heading=std::atan2(nose.z,nose.x)/rad;
    const V starboard{-std::sin(heading*rad),0,std::cos(heading*rad)};
    bank=std::atan2(dot(up,starboard),dot(right,starboard))/rad;
}

double contents(const std::vector<PlaneTank>& tanks) {
    double kg=0;
    for (const auto& t:tanks) kg+=t.kg;
    return kg;
}

// Each manifold drains in proportion to its remaining inventory. Pods
// supply the engines first, then the two built-in wing tanks.
void drain(std::vector<PlaneTank>& tanks,double kg) {
    for (bool pods:{true,false}) {
        if (!(kg>0)) return;
        double available=0;
        for (const auto& t:tanks) if ((t.group>=0)==pods) available+=t.kg;
        if (!(available>0)) continue;
        const double ratio=std::min(1.,kg/available);
        for (auto& t:tanks) if ((t.group>=0)==pods) t.kg-=ratio*t.kg;
        kg-=available;
    }
}

// For chord c(u)=root*(1-(1-taper)*u), integrate u*c(u) and c(u)^2
// over the semispan. The aerodynamic center is a quarter chord ahead
// of the mass centroid (the model's +X direction is forward).
constexpr double centroid(double taper) { return (1+2*taper)/(3*(1+taper)); }
constexpr double quarter(double root,double taper) {
    return root*(1+taper+taper*taper)/(6*(1+taper));
}
struct Mount {
    PartKind kind;
    V at,span,root;
    int group,copy;
    double mass;
};
struct Geometry {
    Centers c;
    V inertia{},offDiagonal{},wing{},tail{},gear{},body{},liquidMomentum{};
    std::array<Mount,2*maxAttachments> mounts{};
    int count=0;
    double mass=0,gearExtension=1;

    Geometry(const Aircraft& d,double fill,const std::vector<PlaneTank>* tanks=nullptr,
             const PlaneFlight* flight=nullptr) {
        const auto& hull=airframes[d.airframe];
        const auto& main=wings[d.wing];
        const auto& wheels=landingGears[d.gear];
        const auto& tank=airTanks[d.tank];
        const double h=wheels.height+.1,L=hull.length,b=.5*main.span;
        const double sweep=d.wing==2?.45:d.wing==1?.075:.21;
        const double jetRadius=d.engine==2?.46:d.engine==1?.32:.38;
        auto x=[&](double station){return (station-.5)*L;};
        V second{};
        double area=main.area;
        // Distributed stock components and mounted point masses. Retain
        // products of inertia from displaced masses, including the fuel.
        auto add=[&](double m,V at,V variance=V{}) {
            mass+=m;
            c.mass=c.mass+m*at;
            second=second+m*(square(at)+variance);
            offDiagonal=offDiagonal-m*products(at);
        };
        body={.045*L,h,0};
        add(hull.mass,body,{L*L/12,.00073*L*L,.00073*L*L});
        constexpr double u=centroid(.38);
        const double chord=main.area/(.69*main.span);
        wing={x(d.wingStation)-b*sweep*u,h-.12+.30*u,0};
        add(main.mass,wing,{chord*chord/12,0,b*b*(1+3*.38)/(6*(1+.38))});
        wing.x+=quarter(chord,.38);
        c.lift=area*wing;
        c.hasLift=true;
        c.power=jets[d.engine].thrust;
        const V jet{x(d.jetStation),h+.21,0};
        const double spread=.63*L*.054+jetRadius;
        add(jets[d.engine].mass,jet,{.25,0,spread*spread});
        c.thrust=c.power*jet;
        gearExtension=flight?flight->gearExtension:1.;
        for (int i=0;i<3;++i) {
            const auto hub=wheelHub(d,i,gearExtension,flight?flight->wheels[i].compression:.06);
            add((i?.4:.2)*wheels.mass,hub);
            if (i) gear=gear+.5*hub;
        }
        size_t next=0;
        V relative{};
        auto fuel=[&](double capacity,V anchor,V variance=V{}) {
            const size_t i=next++;
            const double kg=tanks?tanks->at(i).kg:fill*capacity;
            const auto at=flight?anchor+flight->slosh.offset(i):anchor;
            add(kg,at,variance);
            if (flight) {
                const V momentum=kg*flight->slosh.velocity(i);
                relative=relative+momentum;
                liquidMomentum=liquidMomentum+cross(at,momentum);
            }
            return kg;
        };
        for (double side:{1.,-1.}) {
            const V at{x(d.tankStation)-.57*b*sweep,h-.24,side*.57*b};
            add(.5*tank.mass,at,{.25,0,0});
            fuel(.5*tank.capacity,at,{.25,0,0});
        }
        tail={x(d.tailStation)-.04*L,h+(d.tail==1?.96:.44),0};
        add(tails[d.tail].mass,tail,{.2,.25,1.3});
        for (int group=0;group<int(d.parts.size());++group) {
            const auto& a=d.parts[group];
            const double skin=aircraftRadius(d,a.station,a.angle),radius=skin+a.offset;
            const bool panel=a.kind==PartKind::wing;
            const double reach=panel?centroid(1.1/2.6)*12/3.7:a.kind==PartKind::jet?.56:.41;
            for (int i=0;i<a.copies;++i) {
                const V ray{0,std::sin(a.angle),(i?-1:1)*std::cos(a.angle)};
                V at=V{x(a.station),h,0}+(radius+reach)*ray;
                if (panel) at.x-=1.12*centroid(1.1/2.6);
                const double capacity=partFuel(a.kind);
                const double part=partMass(a.kind)-capacity+(capacity?fuel(capacity,at):0.);
                add(partMass(a.kind)-capacity,at);
                if (panel) {
                    at.x+=quarter(2.6,1.1/2.6);
                    const double verticalArea=6*ray.z*ray.z;
                    c.lift=c.lift+verticalArea*at;
                    area+=verticalArea;
                }
                c.power+=partThrust(a.kind);
                c.thrust=c.thrust+partThrust(a.kind)*at;
                mounts[count++]={a.kind,at,i?-1.*ray:ray,V{x(a.station),h,0}+skin*ray,
                                 group,i,part};
            }
        }
        c.mass=(1/mass)*c.mass;
        liquidMomentum=liquidMomentum-cross(c.mass,relative);
        c.lift=(1/area)*c.lift;
        c.thrust=(1/c.power)*c.thrust;
        second=second-mass*square(c.mass);
        offDiagonal=offDiagonal+mass*products(c.mass);
        inertia={second.y+second.z,second.x+second.z,second.x+second.y};
    }

    V momentum(V w) const {
        const auto [xy,xz,yz]=offDiagonal;
        return rotation::product(inertia,w)+V{xy*w.y+xz*w.z,xy*w.x+yz*w.z,xz*w.x+yz*w.y};
    }
    // Symmetric elimination for (I + diagonal damping) x = rhs.
    V solve(V rhs,V damping) const {
        const auto [a,b,c]=inertia+damping;
        const auto [xy,xz,yz]=offDiagonal;
        const double d=b-xy*xy/a,e=yz-xz*xy/a;
        const double y=rhs.y-xy*rhs.x/a;
        const double rz=(rhs.z-xz*rhs.x/a-e*y/d)/(c-xz*xz/a-e*e/d);
        const double ry=(y-e*rz)/d;
        return {(rhs.x-xy*ry-xz*rz)/a,ry,rz};
    }
};
} // namespace

Centers centers(const Aircraft& d,double fill) {
    if (!d.valid() || !std::isfinite(fill)) throw std::invalid_argument("Invalid aircraft layout.");
    return Geometry(d,std::clamp(fill,0.,1.)).c;
}

bool Aircraft::valid() const {
    for (double station:{wingStation,jetStation,tailStation,gearStation,tankStation})
        if (!(station>=0 && station<=1)) return false;
    return airframe>=0 && airframe<int(airframes.size()) && wing>=0 && wing<int(wings.size()) &&
           engine>=0 && engine<int(jets.size()) && gear>=0 && gear<int(landingGears.size()) &&
           tank>=0 && tank<int(airTanks.size()) && tail>=0 && tail<int(tails.size()) &&
           validAttachments(parts,0);
}

double Aircraft::dryMass() const {
    if (!valid()) return 0;
    return airframes[airframe].mass+wings[wing].mass+jets[engine].mass+
           landingGears[gear].mass+airTanks[tank].mass+tails[tail].mass+mounted(*this).dry;
}
double Aircraft::capacity() const { return valid()?airTanks[tank].capacity+mounted(*this).fuel:0.; }
double Aircraft::area() const { return valid()?wings[wing].area+mounted(*this).area:0.; }
double Aircraft::thrust() const { return valid()?jets[engine].thrust+mounted(*this).thrust:0.; }
double Aircraft::stallSpeed() const {
    if (!valid()) return 0;
    return std::sqrt(2*mass()*gravity/(atmosphere::seaLevel*area()*wings[wing].maxLift));
}

PlaneFlight::PlaneFlight(Aircraft a) : design(a),fuel(a.capacity()) {
    if (!design.valid()) throw std::invalid_argument("Unknown aircraft part.");
    auto add=[&](int group,int copy,double capacity){tanks.push_back({group,copy,capacity,capacity});};
    for (int i=0;i<2;++i) add(-1,i,.5*airTanks[design.tank].capacity);
    for (int i=0;i<int(design.parts.size());++i) {
        const auto& p=design.parts[i];
        if (p.kind==PartKind::pod)
            for (int j=0;j<p.copies;++j) add(i,j,partFuel(p.kind));
    }
    slosh.resize(tanks.size());
}

double PlaneFlight::height() const {
    return y-relief::aircraftFloor(x,z);
}

namespace {
using runway::slope;
using runway::aimPoint;
double finalSpeed(const Aircraft& d) { return std::max(48.,1.26*d.stallSpeed()); }
}

PlaneFlight PlaneFlight::finalApproach(Aircraft design) {
    PlaneFlight f(design);
    f.phase=Phase::flying;
    f.fromApproach=f.landingGuide=true;
    f.x=runway::first-1250.;
    f.y=(aimPoint-f.x)*slope;
    f.vx=finalSpeed(design);
    f.vy=-slope*f.vx;
    f.deflection.flap=f.flapTarget=15;
    for (auto& wheel:f.wheels) {
        wheel.contact=false;
        wheel.compression=0;
    }
    f.guide();
    f.setOrientation(pose(f.pitchTarget,0,0));
    f.hold=f.orientation;
    return f;
}

void PlaneFlight::toggleGear() {
    if (done() || (gearDown && (phase!=Phase::flying || onWheels()))) return;
    gearDown=!gearDown;
}

perihelion::Vec3 PlaneFlight::tankPosition(std::size_t index) const {
    const auto& t=tanks.at(index);
    const double length=airframes[design.airframe].length,h=landingGears[design.gear].height+.1;
    const double side=t.copy?-1.:1.;
    if (t.group<0) {
        const double z=.57*.5*wings[design.wing].span;
        const double sweep=design.wing==2?.45:design.wing==1?.075:.21;
        return {(design.tankStation-.5)*length-z*sweep,h-.24,side*z};
    }
    const auto& a=design.parts[t.group];
    const double distance=aircraftRadius(design,a.station,a.angle)+a.offset+.41;
    return {(a.station-.5)*length,h+distance*std::sin(a.angle),side*distance*std::cos(a.angle)};
}

void PlaneFlight::setTank(int index,double kg) {
    if (index<0 || index>=int(tanks.size()) || !std::isfinite(kg)) return;
    auto& t=tanks[index];
    t.kg=std::clamp(kg,0.,t.capacity);
    if (t.kg==0 || t.kg==t.capacity) slosh.cells[index]={};
    fuel=contents(tanks);
}

Centers PlaneFlight::centers() const {
    return Geometry(design,0,&tanks,this).c;
}

perihelion::Vec3 PlaneFlight::angularMomentum() const {
    const Geometry g(design,0,&tanks,this);
    return orientation.rotate(g.momentum({rollRate,-yawRate,pitchRate})+g.liquidMomentum+jets.momentum);
}

void PlaneFlight::setOrientation(Quaternion value) {
    const auto length=std::hypot(value.w,norm(value.v));
    if (!(length>0 && std::isfinite(length))) throw std::invalid_argument("Invalid attitude.");
    orientation=value.normalized();
    readout(orientation,pitch,bank,heading);
}

void PlaneFlight::setStick(double pitchUp,double rollRight,double yawRight) {
    if (done() || !std::isfinite(pitchUp) || !std::isfinite(rollRight) || !std::isfinite(yawRight)) return;
    const V command{limit(pitchUp,1),limit(rollRight,1),limit(yawRight,1)};
    if (command==stick) return;
    setAutopilot(false);
    if (sas) {
        hold=orientation;
        pitchTarget=pitch;
        bankTarget=bank;
    } else {
        // A held axis overrides incremental trim. Release centers that
        // surface without changing the others.
        if (command.x!=0 || stick.x!=0) pitchTarget=0;
        if (command.y!=0 || stick.y!=0) bankTarget=0;
    }
    if (command.z!=0 || stick.z!=0) rudderTarget=0;
    stick=command;
}

void PlaneFlight::launch() {
    if (phase!=Phase::ready) return;
    phase=Phase::roll;
    paused=false;
    thrust=throttle*design.thrust();
}

void PlaneFlight::setAutopilot(bool enabled) {
    if (done() || enabled==automatic) return;
    automatic=enabled;
    hold=orientation;
    pitchTarget=pitch;
    bankTarget=bank;
    if (enabled) {
        stick={};
        sas=true;
        rudderTarget=0;
        guide();
    }
}

void PlaneFlight::setSas(bool enabled) {
    if (done() || enabled==sas) return;
    // Avoid a step in the command when disconnecting attitude hold.
    // Re-engagement captures the present attitude, including inverted.
    automatic=false;
    sas=enabled;
    hold=orientation;
    pitchTarget=enabled?pitch:deflection.elevator;
    bankTarget=enabled?bank:deflection.aileron;
    rudderTarget=enabled?0.:deflection.rudder;
}

void PlaneFlight::setFlaps(int degrees) {
    if (!done() && (degrees==0 || degrees==15 || degrees==30)) flapTarget=degrees;
}

void PlaneFlight::rudder(double deltaDegrees) {
    if (done() || !std::isfinite(deltaDegrees)) return;
    setAutopilot(false);
    rudderTarget=limit(rudderTarget+deltaDegrees,25.);
}

void PlaneFlight::adjust(double power,double pitchDegrees,double bankDegrees) {
    if (done()) return;
    setAutopilot(false);
    throttle=std::clamp(throttle+power,0.,1.);
    if (sas) {
        hold=(hold*Quaternion::fromRotation({bankDegrees*rad,0,pitchDegrees*rad})).normalized();
        double meridian=heading;
        readout(hold,pitchTarget,bankTarget,meridian);
    } else {
        pitchTarget=limit(pitchTarget+pitchDegrees,25.);
        bankTarget=limit(bankTarget+bankDegrees,20.);
    }
}

void PlaneFlight::guide() {
    bankTarget=0;
    const double v=speed();
    if (phase==Phase::rollout) {
        throttle=0;
        pitchTarget=0;
        return;
    }
    if (phase!=Phase::flying) {
        throttle=1;
        pitchTarget=v>1.10*design.stallSpeed()?11.:0.;
        return;
    }

    // Invert the small-angle lift curve to trim close to weight support.
    // Flight-path angle plus trim incidence gives the desired pitch.
    const auto& wing=wings[design.wing];
    const double qS=atmosphere::pressure(y,v)*design.area();
    const double cl=std::min(.89*wing.maxLift,mass()*gravity/std::max(qS,1.));
    const double trim=(cl-zeroLiftBias-.014*deflection.flap*wing.area/design.area())/wing.slope/rad;
    if (landingGuide) {
        // Follow a 3 degree descent, then progressively reduce the sink
        // rate near the runway. The same actuators and wheel contacts as
        // a manual approach decide whether the aircraft actually lands.
        const double path=(aimPoint-x)*slope;
        const double limit=std::max(.65,.62*y);
        const double descent=std::clamp(-slope*vx+.4*(path-y),-limit,3.);
        pitchTarget=std::clamp(trim+std::atan2(descent,std::max(v,20.))/rad+
                               .85*(descent-vy),-10.,12.);
        const double needed=drag+mass()*gravity*descent/std::max(v,20.);
        throttle=y<2.?0.:std::clamp(needed/design.thrust()+.04*(finalSpeed(design)-v),0.,1.);
        return;
    }
    const double climb=std::clamp(.10*(250-y),-6.,8.);
    pitchTarget=std::clamp(trim+std::atan2(climb,std::max(v,20.))/rad,-12.,18.);
    // Supply climb power and profile losses, with feedback on airspeed.
    const double needed=drag+mass()*gravity*climb/std::max(v,20.);
    const double target=std::max(75.,1.35*design.stallSpeed());
    const double cruise=std::clamp(needed/design.thrust()+.035*(target-v),0.,1.);
    // Blend out takeoff power over the first 5 m. An abrupt reduction at
    // wheel unloading can erase the small initial vertical thrust margin.
    throttle=std::lerp(1.,cruise,std::clamp(y/5.,0.,1.));
}

namespace {
// Body axes match the mesh: +X forward, +Y up, +Z right. The velocity
// direction need not follow the nose. Use it for incidence and drag.
struct Axes {
    V x,y,z;
    explicit Axes(const PlaneFlight& f)
        :x(f.orientation.rotate({1,0,0})),y(f.orientation.rotate({0,1,0})),
         z(f.orientation.rotate({0,0,1})) {}
    V body(V v) const { return {dot(v,x),dot(v,y),dot(v,z)}; }
    V world(V v) const { return v.x*x+v.y*y+v.z*z; }
};

// Tricycle gear. The support forces act at three distinct patches and
// enter the same translational and rotational equations as airborne loads.
// All coefficients here are illustrative, not airframe certification data.
void undercarriage(PlaneFlight& f,const Geometry& g,const Axes& axes,V& force,double h) {
    const auto& d=f.design;
    const auto& gear=landingGears[d.gear];
    const V up=axes.body({0,1,0}),omega{f.rollRate,-f.yawRate,f.pitchRate};
    const V velocity{f.vx,f.vy,f.vz},origin=V{f.x,f.y,f.z}+g.c.mass;
    const V freeAcceleration=(1/g.mass)*force;
    const double speed=std::hypot(f.vx,f.vz);
    const double steering=rad*std::lerp(26.,3.,std::clamp((speed-6.)/34.,0.,1.));
    const double steeringInput=f.automatic?
        limit(-.11*f.heading-.055*f.z-.36*f.yawRate,1.):
        limit(f.stick.z+f.rudderTarget/25.,1.);
    const bool brake=f.brakes || (f.automatic && f.phase==PlaneFlight::Phase::rollout);
    const double travel=d.gear==1?.17:d.gear==2?.30:.24;
    const double reference=3260*gravity*(gear.mass/190.);
    f.gearLoad=0;
    for (int i=0;i<3;++i) {
        auto& wheel=f.wheels[i];
        const bool nose=i==0,previous=wheel.contact;
        wheel.steer=moveToward(wheel.steer,nose && f.gearExtension==1?steeringInput*steering:0.,
                               58*rad*h);
        const double radius=wheelRadius(d,i);
        const auto freeHub=wheelHub(d,i,f.gearExtension,0.);
        const V hubWorld=origin+axes.world(freeHub-g.c.mass);
        const V hubVelocity=velocity+axes.world(cross(omega,freeHub-g.c.mass));
        // Evaluate penetration at the middle of the step. The oleo slides
        // along body Y. A tilted strut needs more stroke per vertical metre.
        const double floor=relief::aircraftFloor(hubWorld.x,hubWorld.z);
        const double depth=floor+radius-hubWorld.y-.5*h*hubVelocity.y;
        const double compression=std::max(0.,depth/std::max(.35,up.y));
        wheel.compression=std::min(travel,compression);
        wheel.load=wheel.slip=0;
        wheel.contact=false;
        const double rimMass=gear.mass*(nose?.026:.057); // I_wheel / radius²
        const double rimSpeed=wheel.spin*radius;
        const bool mainBrake=brake && !nose;
        // A free wheel coasts on its bearings. Retraction and braking
        // dissipate angular momentum without applying a force in the air.
        double brakeImpulse=h*rimMass*(mainBrake || !f.gearDown?36.:.12);
        double traction=0;
        if (compression>0) {
            const V hub=wheelHub(d,i,f.gearExtension,wheel.compression);
            const V arm=hub-g.c.mass-radius*up;
            auto inverseMass=[&](V direction) {
                const auto lever=cross(arm,direction);
                return 1/g.mass+dot(lever,g.solve(lever,{}));
            };
            const double nominal=(nose?.14:.43)*reference;
            const double spring=nominal/.06;
            const double damping=1.3*std::sqrt(spring/inverseMass(up));
            const double normal=std::max(0.,spring*compression-damping*hubVelocity.y);
            const double sink=std::max(0.,-hubVelocity.y);
            const double ultimate=spring*travel+damping*gear.maxSink;
            wheel.load=normal;
            wheel.contact=normal>0;
            f.gearLoad=std::max({f.gearLoad,normal/ultimate,compression/travel});
            if (f.gearExtension<1.) f.gearLoad=std::max(1.,f.gearLoad);
            if (!previous && wheel.contact && f.phase!=PlaneFlight::Phase::roll) {
                f.touchdownSpeed=std::max(f.touchdownSpeed,sink);
                f.gearLoad=std::max(f.gearLoad,sink/gear.maxSink);
            }
            const auto hubPoint=origin+axes.world(hub-g.c.mass);
            const bool paved=runway::paved(hubPoint.x,hubPoint.z);
            const auto ground=std::cos(wheel.steer)*axes.x+std::sin(wheel.steer)*axes.z;
            const double projected=std::hypot(ground.x,ground.z);
            if (normal>0 && projected>1.e-8) {
                const V along{ground.x/projected,0,ground.z/projected};
                const V lateral{-along.z,0,along.x};
                const V patch=velocity+axes.world(cross(omega,arm));
                const double vf=dot(patch,along),vs=dot(patch,lateral);
                wheel.slip=std::hypot(vf-rimSpeed,vs);
                // Combine spin and translation in the longitudinal slip
                // equation. The implicit force remains bounded near rest.
                // A locked brake is used only if its available impulse
                // can actually stop the wheel during this integration step.
                const double rolling=(paved?gear.rolling:.105)*normal;
                // Differential braking helps the nose wheel keep an
                // asymmetric aircraft straight. Braking authority shares
                // each tire's friction budget with lateral cornering.
                const bool corrective=!nose && f.automatic && f.phase==PlaneFlight::Phase::roll;
                const double bias=corrective?std::clamp((i==1?1.:-1.)*steeringInput,0.,1.):0.;
                const double control=corrective?bias*std::clamp((1.10*f.design.stallSpeed()-speed)/5.,0.,1.):0.;
                brakeImpulse+=h*(rolling+.74*(mainBrake?1.:control)*nominal);
                const double invX=inverseMass(axes.body(along)),invZ=inverseMass(axes.body(lateral));
                const double tireSpeed=std::max(1.,std::abs(vf));
                const double trial=vf+h*dot(freeAcceleration,along);
                const double locked=-trial/(3*h*invX+tireSpeed/(18*normal));
                const double drag=std::copysign(brakeImpulse,std::abs(rimSpeed)>.01?rimSpeed:trial);
                traction=std::abs(rimMass*rimSpeed-h*locked)<=brakeImpulse?locked:
                    -(trial-rimSpeed+drag/rimMass)/(h*(invX+1/rimMass)+tireSpeed/(16*normal));
                double corner=-vs/(3*h*invZ+tireSpeed/(10*normal));
                // One friction budget for braking and lateral cornering.
                const double grip=(paved?.84:.40)*normal;
                const double scale=std::min(1.,grip/std::max(1.e-9,std::hypot(traction,corner)));
                traction*=scale;
                corner*=scale;
                const V reaction=V{0,normal,0}+traction*along+corner*lateral;
                force=force+reaction;
                f.moment=f.moment+cross(arm,axes.body(reaction));
            }
        }
        const double next=moveToward(rimMass*rimSpeed-h*traction,0.,brakeImpulse)/(rimMass*radius);
        wheel.angle=std::remainder(wheel.angle+.5*h*(next+wheel.spin),2*std::numbers::pi);
        wheel.spin=next;
    }
}

// One baffled free surface per physical tank. The horizontal cell radius
// is an effective span of a bay, not the length of the entire wing tank.
// Integrating the relative angular momentum accounts for the opposite
// reaction on the airframe, without adding a spurious net force to its CM.
void moveLiquid(PlaneFlight& f,const Geometry& g,V specific,const std::vector<PlaneTank>& fuel,double h) {
    const V omega{f.rollRate,-f.yawRate,f.pitchRate};
    const V spinRate=g.solve(f.moment-cross(omega,g.momentum(omega)),{});
    V reaction{};
    for (size_t i=0;i<fuel.size();++i) {
        const auto& tank=fuel[i];
        const double radius=tank.group>=0?.25:f.design.tank==2?.233:f.design.tank==0?.17:.11;
        const V arm=f.tankPosition(i)-g.c.mass;
        const V before=arm+f.slosh.offset(i),velocity=f.slosh.velocity(i);
        const V local=specific+cross(spinRate,before)+cross(omega,cross(omega,before))+
                      2.*cross(omega,velocity);
        f.slosh.advance(i,h,f.tanks[i].kg/tank.capacity,radius,2*radius,local,{0,1,0});
        const V after=arm+f.slosh.offset(i),next=f.slosh.velocity(i);
        const V first=cross(before,cross(omega,before)+velocity);
        const V last=cross(after,cross(omega,after)+next);
        const V moving=.5*(cross(before,velocity)+cross(after,next));
        reaction=reaction-tank.kg*((1/h)*(last-first)+cross(omega,moving));
    }
    f.moment=f.moment+reaction;
}

// Test exposed parts against the runway and surrounding ground.
// The lowest point on a ring is its projected center minus the radius
// projected onto the local vertical. Older saves used the gear datum.
// For linearly tapered surfaces it suffices to check root and tip sections.
using Strike=PlaneFlight::Strike;
Strike groundStrike(const PlaneFlight& f,const V* center=nullptr,bool legacy=false) {
    if ((legacy?f.y:f.height())>18.) return Strike::none; // outside even the longest mount's reach
    const auto& d=f.design;
    const V up=Axes(f).body({0,1,0});
    const double datum=landingGears[d.gear].height+.1;
    const double pivot=center?center->y+dot(up,V{0,datum,0}-*center):datum;
    const double length=airframes[d.airframe].length;
    const auto station=[&](double u){return (u-.5)*length;};
    const double scale=std::hypot(up.y,up.z);
    auto touches=[&](V at,double radius=0.) {
        const V origin=center?*center:V{0,datum,0};
        const auto d=f.orientation.rotate(at+V{0,datum,0}-origin)+origin;
        const double floor=legacy?0.:relief::aircraftFloor(f.x+d.x,f.z+d.z);
        return f.y+pivot+dot(up,at)-radius*scale<=floor;
    };
    if (center) {
        // A belly strike is possible with retracted or collapsed legs.
        // These are the same hull stations as the fuselage loft.
        const double r=.054*length;
        if (touches({-.44*length,.24,0},.29*r) ||
            touches({-.25*length,.11,0},.72*r) ||
            touches({-.07*length,0,0},r) || touches({.19*length,0,0},r) ||
            touches({.39*length,-.035,0},.65*r) ||
            touches({.50*length,-.14,0},.005)) return Strike::gear;
    }
    auto foil=[&](V p,V normal,double width) {
        const double thick=std::abs(dot(up,normal))*width;
        const auto h=f.y+pivot+dot(up,p);
        return h-.50*std::abs(up.x)*width<=.008*thick ||
               h-.29*up.x*width<=.033*thick || h+.18*up.x*width<=.053*thick ||
               h+.43*up.x*width<=.035*thick;
    };
    const double b=.5*wings[d.wing].span, sweep=d.wing==2?.45:d.wing==1?.075:.21;
    const double root=station(d.wingStation),chord=wings[d.wing].area/(1.38*b);
    const double engine=d.engine==2?.46:d.engine==1?.32:.38;
    const double tank=d.tank==2?.233:d.tank==0?.17:.11;
    for (double s:{-1.,1.}) {
        if (foil({root,-.12,0},{0,1,0},chord) ||
            foil({root-b*sweep,.18,s*b},{0,1,0},.38*chord)) return Strike::wing;
        const double tail=station(d.tailStation);
        if (d.tail==1 ? foil({tail-.105*length,1.94,s*2.02},{0,.76,-s*.65},1.63*.37) :
            foil({tail-.089*length,.42,s*2.35},{0,1,0},1.58*.4)) return Strike::tail;
        const double jet=station(d.jetStation),z=s*(.63*length*.054+engine);
        if (touches({jet-1.85*engine,.21,z},engine) || touches({jet+2.1*engine,.21,z},engine) ||
            touches({jet-3*engine,.21,z},.72*engine)) return Strike::jet;
        const double x=station(d.tankStation)-.57*b*sweep;
        if (touches({x-2*tank,-.24,s*.57*b},tank) ||
            touches({x+3*tank,-.24,s*.57*b},tank)) return Strike::tank;
    }
    for (const auto& a:d.parts) {
        const double r=aircraftRadius(d,a.station,a.angle)+a.offset;
        for (int i=0;i<a.copies;++i) {
            const V ray{0,std::sin(a.angle),(i?-1:1)*std::cos(a.angle)};
            const V origin=V{station(a.station),0,0}+r*ray;
            if (a.kind==PartKind::wing) {
                const V normal{0,ray.z,-ray.y};
                if (foil(origin,normal,2.6) ||
                    foil(origin+V{-1.12,0,0}+(12/3.7)*ray,normal,1.1)) return Strike::wing;
            } else if (a.kind==PartKind::jet) {
                const V p=origin+.56*ray;
                if (touches(p+V{-1.29,0,0},.31) || touches(p+V{-.74,0,0},.46) ||
                    touches(p+V{.95,0,0},.46)) return Strike::jet;
            } else {
                const V p=origin+.41*ray;
                if (touches(p+V{-.74,0,0},.25) || touches(p+V{.68,0,0},.25) ||
                    touches(p+V{-1.49,0,0}) || touches(p+V{1.33,0,0})) return Strike::tank;
            }
        }
    }
    return Strike::none;
}

// Effective surface areas (m²) times coefficient slope per radian.
// Each actuator has finite travel and speed. Both manual and guided flight
// command the same hardware, and only the actual angles produce forces.
constexpr double elevatorSlope=12.,rudderSlope=3.2,aileronSlope=.25;
constexpr double elevatorRate=80., elevatorLimit=25.;
constexpr double aileronStation=.38; // fraction of full span
double tailScale(const Aircraft& d) { return d.tail==1?.8:d.tail==2?1.35:1.; }

struct Loads {
    V force{},torque{};
    double lift=0,drag=0;
    bool stalled=false;
    Stress stress{};
    Loads(const Aircraft& d,const Geometry& g,double q,V wind,double thrust,Deflection u,double mach,
          PlaneFlight::LoadResponse* live=nullptr) {
        const auto& wing=wings[d.wing];
        auto apply=[&](V at,V f) {
            force=force+f;
            torque=torque+cross(at-g.c.mass,f);
        };
        auto resistance=[&](V at,double dragArea) {
            drag+=q*dragArea;
            apply(at,(-q*dragArea)*wind);
        };
        // Fictional ultimate loads. Return the single most loaded member.
        auto load=[&](Member m,double ratio,int group=-1,int copy=0) {
            // Static analysis and trim probes use the steady demand. Only the
            // live physics tick advances the response of each individual root.
            if (live) {
                const int slot=m==Member::wing?copy:m==Member::tail?2:m==Member::airframe?3:4+2*group+copy;
                auto& value=(*live)[slot];
                value=structure::response(value,ratio,1./PlaneFlight::hz,structure::aircraftTau);
                ratio=value;
            }
            if (ratio>stress.ratio) stress={m,ratio,group,copy};
        };
        apply(g.c.thrust,{thrust,0,0});
        resistance(g.body,airframes[d.airframe].dragArea);
        resistance(g.gear,landingGears[d.gear].dragArea*g.gearExtension);
        const V normal=cross({0,0,1},wind);
        const double incidence=std::atan2(-wind.y,wind.x);
        // Passive stabilizer lift increases with incidence. Elevator up
        // unloads the tail. Rudder right pushes the tail toward port.
        const double k=tailScale(d);
        const double horizontal=limit(19.*incidence-elevatorSlope*u.elevator*rad,6.5);
        const double lateral=limit(-6.8*wind.z-rudderSlope*u.rudder*rad,3.8);
        const V tailForce=(q*k)*(horizontal*normal+lateral*cross(wind,{0,1,0}));
        apply(g.tail,tailForce);
        lift+=dot(tailForce,normal);
        resistance(g.tail,tails[d.tail].dragArea+k*(.014*horizontal*horizontal+.028*lateral*lateral));
        load(Member::tail,norm(cross(g.tail-g.body,tailForce))/(110000*k));
        auto panel=[&](V at,V span,double area,double aspect,double flap) {
            const auto n=cross(span,wind);
            const auto alpha=std::atan2(n.x,wind.x);
            const auto linear=zeroLiftBias*span.z+wing.slope*alpha+.014*flap;
            const double maxLift=wing.maxLift+.011*flap;
            const aero::Polar polar{.018,aspect};
            const double flow=dot(n,n);
            const auto response=aero::section(alpha,linear,maxLift,mach*std::sqrt(flow));
            const double cl=response.lift;
            const double cd=polar.drag(cl,flow,response.dragRise+.00008*flap*flap);
            // |span × wind|² accounts for the velocity component across
            // the span. The lift vector stays perpendicular to the flow.
            const auto f=(q*area*cl*std::sqrt(flow))*n;
            apply(at,f);
            lift+=dot(f,normal);
            resistance(at,area*cd);
            stalled|=response.stalled && q*flow>0;
            return f;
        };
        const V main=panel(g.wing,{0,0,1},wing.area,wing.span*wing.span/wing.area,u.flap);
        // The extra flap loading acts aft of the clean quarter chord.
        const double chord=wing.area/wing.span;
        const double flapLoad=.014*u.flap*q*wing.area*norm(normal);
        torque=torque+cross({-.32*chord,0,0},flapLoad*normal);
        // Equal and opposite outboard increments roll the aircraft. Track
        // each half-wing root separately, including the aileron moment.
        const double outboard=aileronStation*wing.span;
        const double delta=aileronSlope*u.aileron*rad;
        for (int i=0;i<2;++i) {
            const double side=i?-1.:1.;
            const V at=g.wing+V{-.3*chord,0,side*outboard};
            const V f=(-side*.5*q*wing.area*delta)*normal;
            apply(at,f);
            resistance(at,.1*wing.area*delta*delta);
            const double bending=std::abs(.25*centroid(.38)*wing.span*main.y+outboard*f.y);
            load(Member::wing,bending/(205000*wing.mass/460.),-1,i);
        }
        std::array<V,2*maxAttachments> local;
        for (int i=0;i<g.count;++i) {
            const auto& p=g.mounts[i];
            const V before=force;
            if (p.kind==PartKind::wing) {
                // Treat the fuselage as a reflection plane for one tapered
                // half-wing. Its span is 12/(2.6+1.1) m and area is 6 m².
                constexpr double b=12./3.7;
                panel(p.at,p.span,6.,2*b*b/6.,0.);
            }
            resistance(p.at,p.kind==PartKind::wing?.03:p.kind==PartKind::jet?.095:.055);
            // Jet thrust is already in the aggregate thrust above.
            local[i]=force-before+V{partThrust(p.kind)*thrust/g.c.power,0,0};
        }
        // Approximate mount reaction including inertial relief from the
        // shared translational acceleration. Ignore beam flex and torsion.
        const V specific=(1/g.mass)*force;
        for (int i=0;i<g.count;++i) {
            const auto& p=g.mounts[i];
            const auto reaction=local[i]-p.mass*specific;
            const auto root=cross(p.at-p.root,reaction);
            load(Member::mount,structure::mountLoad(norm(reaction),norm(root),55000.,35000.),p.group,p.copy);
        }
        load(Member::airframe,norm(specific)/(6.5*gravity));
    }
};

double pitchGoal(const Aircraft& d,double error) {
    return limit(5*error,tails[d.tail].pitchRate*rad);
}
double elevatorRequest(double inertia,double rateError,double trim,double tail) {
    return (10*inertia*rateError-trim)/(tail*elevatorSlope);
}

void actuate(PlaneFlight& f,const Geometry& g,double q,V wind,double fill,double h) {
    auto& u=f.deflection;
    auto slew=[&](double elevator,double rudder,double aileron) {
        u.elevator=moveToward(u.elevator,limit(elevator,elevatorLimit),elevatorRate*h);
        u.rudder=moveToward(u.rudder,limit(rudder,25.),90*h);
        u.aileron=moveToward(u.aileron,limit(aileron,20.),110*h);
        u.flap=moveToward(u.flap,f.flapTarget,10*h);
    };
    const V w{f.rollRate,-f.yawRate,f.pitchRate};
    const auto stick=f.stick;
    auto wheels=[&](V request) {
        f.jets.advance(request,w,1.,h); // sealed wheel unit, no propellant
        f.moment=f.moment+f.jets.torque;
    };
    if (!f.sas) {
        const double elevator=stick.x?25*stick.x:f.pitchTarget;
        const double rudder=stick.z?25*stick.z:f.rudderTarget;
        const double aileron=stick.y?20*stick.y:f.bankTarget;
        slew(elevator,rudder,aileron);
        wheels((f.jets.scale*Actuators::wheelLimit)*V{aileron/20,-rudder/25,elevator/25});
        return;
    }
    const auto& d=f.design;
    const auto& wing=wings[d.wing];
    const auto I=g.inertia;
    const double arm=std::max(.25,std::abs(g.c.mass.x-g.tail.x));
    // Feed-forward trim uses stock neutral surfaces at the present flap
    // setting. In guided mode compensate 60% of the layout-induced change.
    Aircraft stock;
    stock.airframe=d.airframe; stock.wing=d.wing; stock.engine=d.engine;
    stock.gear=d.gear; stock.tank=d.tank; stock.tail=d.tail;
    const Geometry ref(stock,fill);
    Deflection neutral{};
    neutral.flap=f.deflection.flap;
    const double mach=f.speed()/atmosphere::sample(f.y).soundSpeed;
    const double trim=Loads(stock,ref,q,wind,f.thrust*ref.c.power/g.c.power,neutral,mach).torque.z;
    const double correction=f.automatic && d!=stock?
        std::lerp(trim,Loads(d,g,q,wind,f.thrust,neutral,mach).torque.z,.6):trim;
    // Held commands are independent rates about the current body axes.
    // Releasing captures the pose. With no input, use the short rotation
    // into the target frame. No heading or pitch derivatives are needed.
    V goal,feedback=w;
    if (stick!=V{}) {
        // Taper SAS pitch commands into high incidence before lift breaks
        // away. The pilot can still unload immediately, or fly direct.
        const double raw=35*stick.x;
        const double a=std::copysign(1.,raw)*f.alpha;
        const double onset=(wing.maxLift+.011*u.flap-std::copysign(zeroLiftBias+.014*u.flap,raw))
                            /wing.slope/rad;
        const double pitchLimit=std::max(0.,35.-4.*std::max(0.,a-.70*onset));
        goal=rad*V{100*stick.y,-30*stick.z,limit(raw,pitchLimit)};
        f.hold=f.orientation;
        f.pitchTarget=f.pitch; f.bankTarget=f.bank;
    } else {
        if (f.automatic) {
            // Use rudder as well as nose-wheel steering to hold the line
            // when unequal thrust unloads the steerable nose strut.
            const bool aligned=f.phase==PlaneFlight::Phase::roll || f.landingGuide;
            const double heading=aligned ? limit(-.5*f.z,7.) : f.heading;
            f.hold=pose(f.pitchTarget,0,heading);
        }
        auto error=(f.orientation.conjugate()*f.hold).rotation();
        if (!f.automatic) {
            // Hold the pilot's tilt while leaving the turn about local
            // vertical free. Actual lift and sideslip determine the track.
            const auto up=f.orientation.conjugate().rotate({0,1,0});
            const auto reference=f.hold.conjugate().rotate({0,1,0});
            const auto axis=cross(reference,up);
            const double n=norm(axis);
            if (n>1.e-10) error=(std::atan2(n,dot(reference,up))/n)*axis;
            else if (dot(reference,up)>0) error={};
            feedback=w-dot(w,up)*up;
        }
        goal={limit(4*error.x,60*rad),limit(3*error.y,25*rad),pitchGoal(d,error.z)};
    }
    const V demand{7*I.x*(goal.x-feedback.x),5*I.y*(goal.y-feedback.y),10*I.z*(goal.z-feedback.z)};
    wheels(demand);
    // Convert rate errors into desired deflections via the estimated
    // control derivatives at small incidence. Floor q in this inverse
    // only. Real authority still goes to zero with dynamic pressure.
    const double pressure=std::max(q,250.);
    const double tail=pressure*tailScale(d)*arm*rad;
    const double elevator=elevatorRequest(I.z,goal.z-feedback.z,correction,tail);
    const double rudder=f.rudderTarget-demand.y/(tail*rudderSlope);
    const double aileron=demand.x/
        (pressure*wing.area*wing.span*aileronStation*aileronSlope*rad);
    slew(elevator,rudder,aileron);
}

void rotate(PlaneFlight& f,const Geometry& g,double q,double h) {
    const auto& wing=wings[f.design.wing];
    const double arm=std::abs(g.c.mass.x-g.tail.x),speed=std::max(8.,f.speed());
    const V w{f.rollRate,-f.yawRate,f.pitchRate};
    const double tail=q*arm*arm/speed;
    const V damp{q*wing.slope*wing.area*wing.span*wing.span/(16*speed),6.8*tail,16*tail};
    // Euler rigid-body dynamics in the body frame. Midpoint prediction
    // for the gyroscopic term, implicit midpoint for linear rate damping.
    // Fuel drawn during this interval leaves with its local angular momentum.
    const V rhs=f.moment-rotation::product(damp,w);
    const V half=(.5*h)*damp;
    const V mid=w+(.5*h)*g.solve(rhs-cross(w,g.momentum(w)),half);
    const V next=w+h*g.solve(rhs-cross(mid,g.momentum(mid)),half);
    f.setOrientation(f.orientation*Quaternion::fromRotation((.5*h)*(w+next)));
    f.rollRate=next.x; f.pitchRate=next.z; f.yawRate=-next.y;
}
} // namespace

PitchRig pitchRig(const Aircraft& d,double fill,double speed,Deflection u) {
    if (!d.valid() || !std::isfinite(fill) || !std::isfinite(speed) || speed<0 ||
        !std::isfinite(u.elevator) || !std::isfinite(u.aileron) ||
        !std::isfinite(u.rudder) || !std::isfinite(u.flap))
        throw std::invalid_argument("Invalid aircraft test condition.");
    const Geometry g(d,std::clamp(fill,0.,1.));
    const double q=atmosphere::pressure(0,speed);
    const double arm=std::abs(g.c.mass.x-g.tail.x);
    const double damping=16*q*arm*arm/std::max(8.,speed);
    const double tail=std::max(q,250.)*tailScale(d)*std::max(.25,arm)*rad;
    const double inertia=g.inertia.z;
    u.elevator=limit(u.elevator,elevatorLimit);
    u.aileron=limit(u.aileron,20.);
    u.rudder=limit(u.rudder,25.);
    u.flap=std::clamp(u.flap,0.,30.);
    return {inertia,u.elevator,elevatorLimit,elevatorRate,
        [=](double angle,double rate,double actual) {
            auto controls=u;
            controls.elevator=actual;
            const Loads l(d,g,q,{std::cos(angle),-std::sin(angle),0},g.c.power,controls,speed/atmosphere::sample(0).soundSpeed);
            return PitchLoad{l.torque.z-damping*rate,l.stress};
        },
        [=](double error,double rate) {
            // Same pitch rate loop as flight. The rig supplies steady trim.
            return u.elevator+elevatorRequest(inertia,pitchGoal(d,error)-rate,0.,tail);
        }};
}

Stability analyze(const Aircraft& d,double fill,double speed,double alphaDeg,Deflection u) {
    if (!d.valid() || !std::isfinite(fill) || !std::isfinite(speed) || speed<0 ||
        !std::isfinite(alphaDeg) || !std::isfinite(u.elevator) || !std::isfinite(u.aileron) ||
        !std::isfinite(u.rudder) || !std::isfinite(u.flap))
        throw std::invalid_argument("Invalid aircraft test condition.");
    u.elevator=limit(u.elevator,25.);
    u.aileron=limit(u.aileron,20.);
    u.rudder=limit(u.rudder,25.);
    u.flap=std::clamp(u.flap,0.,30.);
    const Geometry g(d,std::clamp(fill,0.,1.));
    const double q=atmosphere::pressure(0,speed);
    auto sample=[&](double angle) {
        return Loads(d,g,q,{std::cos(angle),-std::sin(angle),0},g.c.power,u,speed/atmosphere::sample(0).soundSpeed);
    };
    constexpr double eps=1e-4; // radians, centered about zero incidence
    const auto value=sample(alphaDeg*rad);
    return {(sample(eps).torque.z-sample(-eps).torque.z)/(2*eps),value.torque.z,value.stress};
}

void PlaneFlight::step() {
    // Support initial conditions authored with the former scalar API.
    // After initialization all physical attitude updates are quaternion based.
    if (!steps) {
        if (orientation.w==1 && orientation.v==V{} && (pitch || bank || heading))
            orientation=pose(pitch,bank,heading);
        if (!automatic && sas && hold.w==1 && hold.v==V{})
            hold=pose(pitchTarget,bankTarget,heading);
        if (std::abs(contents(tanks)-fuel)>1e-8)
            for (auto& t:tanks) t.kg=t.capacity*(fuel/design.capacity());
    }
    if (!steps && phase==Phase::flying) {
        for (auto& wheel:wheels) {
            wheel.contact=false;
            wheel.compression=0;
        }
    }
    if (automatic) guide();
    gearExtension=moveToward(gearExtension,gearDown?1.:0.,dt/2.8);
    const auto& engine=solar::jets[design.engine];
    const auto extra=mounted(design);
    const double rated=engine.thrust+extra.thrust;
    const double rate=extra.thrust>0?
        (engine.thrust*engine.fuelRate+extra.thrust*2.8e-5)/rated:engine.fuelRate;
    const double spent=std::min(fuel,throttle*rated*rate*dt);
    const double fill=(fuel-.5*spent)/(airTanks[design.tank].capacity+extra.fuel);
    const double m=mass()-.5*spent;
    thrust=spent/(dt*rate);
    auto halfFuel=tanks;
    drain(halfFuel,.5*spent);
    const double v=speed(),q=atmosphere::pressure(y,v);
    const Geometry geometry(design,fill,&halfFuel,this);
    const Axes axes(*this);
    const V wind=v>0?axes.body((1/v)*V{vx,vy,vz}):V{1,0,0};
    // Sample the held deflections first. Servo motion over this interval
    // becomes available at the next 120 Hz force evaluation.
    const Loads loads(design,geometry,q,wind,thrust,deflection,v/atmosphere::sample(y).soundSpeed,
                      &loadResponse);
    alpha=std::atan2(-wind.y,wind.x)/rad;
    stalled=loads.stalled && phase==Phase::flying;
    moment=loads.torque;
    stress=loads.stress;
    lift=loads.lift;
    drag=loads.drag;
    auto force=axes.world(loads.force);
    undercarriage(*this,geometry,axes,force,dt);
    drain(tanks,spent);
    fuel=contents(tanks);
    actuate(*this,geometry,q,wind,fill,dt);
    moveLiquid(*this,geometry,(1/m)*axes.body(force),halfFuel,dt);
    // Wheels now provide support, steering and braking through their
    // individual reactions. No kinematic runway lock or pitch command.
    rotate(*this,geometry,q,dt);
    const V acceleration=(1/m)*force-V{0,gravity,0};
    x+=dt*(vx+.5*dt*acceleration.x);
    y+=dt*(vy+.5*dt*acceleration.y);
    z+=dt*(vz+.5*dt*acceleration.z);
    vx+=dt*acceleration.x; vy+=dt*acceleration.y; vz+=dt*acceleration.z;
    ++steps;
    if (height()<=18.) {
        const auto center=centers().mass;
        strike=groundStrike(*this,&center);
    }
    if (strike==Strike::none && gearLoad>=1.) strike=Strike::gear;
    if (stress.failed() || strike!=Strike::none) {
        phase=Phase::crashed;
    } else if (phase==Phase::flying && onWheels()) {
        phase=Phase::rollout;
    } else if (!onWheels() && ((phase==Phase::roll && height()>.10 && vy>.1) ||
                                (phase==Phase::rollout && height()>.35))) {
        // A short bounce stays in rollout. A real climb can go around.
        phase=Phase::flying;
    } else if (phase==Phase::rollout && wheels[1].contact && wheels[2].contact &&
               throttle<.08 && speed()<.35 && std::abs(rollRate)+std::abs(pitchRate)<.1) {
        phase=gentleTouchdown(*this)?Phase::landed:Phase::crashed;
        vx=vy=vz=rollRate=pitchRate=yawRate=0;
        for (auto& wheel:wheels) wheel.spin=wheel.slip=0;
    } else if (phase==Phase::roll && (!onRunway() || (fuel==0 && speed()<.01))) {
        phase=Phase::crashed;
    }
    if (done() || fuel==0) thrust=throttle=0;
}

void PlaneFlight::advance(std::chrono::nanoseconds elapsed) {
    if (paused || phase==Phase::ready || done() || elapsed.count()<=0) return;
    const auto scale=std::uint64_t(hz*rates[std::clamp(rate,0,int(rates.size())-1)]);
    fraction+=std::min<std::uint64_t>(elapsed.count(),3600*nanos)*scale;
    while (fraction>=nanos && !done()) {
        fraction-=nanos;
        step();
    }
    if (done()) fraction=0;
}

namespace aircraftState {
namespace {
constexpr std::uint64_t designVersion=2,flightVersion=7;
void require(bool ok) {
    if (!ok) throw std::invalid_argument("Invalid aircraft or flight record.");
}
double bounded(StateReader& r,double lo,double hi) {
    const auto value=r.number();
    require(value>=lo && value<=hi);
    return value;
}
}

void write(StateWriter& w,const Aircraft& a) {
    require(a.valid());
    w.word(designVersion);
    for (int i:{a.airframe,a.wing,a.engine,a.gear,a.tank,a.tail}) w.word(i);
    for (double station:{a.wingStation,a.jetStation,a.tailStation,a.gearStation,a.tankStation})
        w.number(station);
    writeAttachments(w,a.parts);
}
Aircraft readAircraft(StateReader& r) {
    const int version=r.integer(1,designVersion);
    Aircraft a;
    for (auto part:{&a.airframe,&a.wing,&a.engine,&a.gear,&a.tank,&a.tail}) *part=r.integer(0,2);
    if (version>=2) {
        for (auto station:{&a.wingStation,&a.jetStation,&a.tailStation,&a.gearStation,&a.tankStation})
            *station=bounded(r,0,1);
        a.parts=readAttachments(r,0);
    }
    require(a.valid());
    return a;
}

void write(StateWriter& w,const PlaneFlight& f) {
    w.word(flightVersion);
    write(w,f.design);
    w.word(int(f.phase)); w.word(f.rate);
    // The old automatic flag becomes a three-way mode without moving
    // any following fields. Earlier manual flights had attitude hold.
    w.word(f.automatic?1:f.sas?0:2); w.flag(f.stalled);
    w.word(f.steps); w.word(f.fraction);
    w.vector({f.x,f.y,f.z}); w.vector({f.vx,f.vy,f.vz});
    w.number(f.pitch); w.number(f.bank); w.number(f.heading);
    w.number(f.pitchTarget); w.number(f.bankTarget);
    w.number(f.throttle); w.number(f.fuel); w.number(f.thrust);
    w.number(f.lift); w.number(f.drag); w.number(f.alpha);
    w.vector({f.rollRate,f.pitchRate,f.yawRate});
    w.vector(f.moment);
    w.word(int(f.strike));
    w.number(f.deflection.elevator); w.number(f.deflection.aileron);
    w.number(f.deflection.rudder); w.number(f.deflection.flap);
    w.number(f.rudderTarget); w.word(f.flapTarget);
    w.word(int(f.stress.member)); w.number(f.stress.ratio);
    w.word(f.stress.group+1); w.word(f.stress.copy);
    // Key-down events are local to the window. Resume at neutral input.
    w.number(f.orientation.w); w.vector(f.orientation.v);
    w.number(f.hold.w); w.vector(f.hold.v);
    w.flag(f.jets.wheels); w.vector(f.jets.momentum);
    w.word(f.tanks.size());
    for (const auto& t:f.tanks) w.number(t.kg);
    w.flag(f.gearDown); w.number(f.gearExtension);
    w.number(f.gearLoad); w.number(f.touchdownSpeed);
    for (const auto& wheel:f.wheels) {
        w.number(wheel.compression); w.number(wheel.spin); w.number(wheel.angle);
        w.number(wheel.steer); w.number(wheel.load); w.number(wheel.slip);
        w.flag(wheel.contact);
    }
    f.slosh.write(w);
    w.flag(f.landingGuide); w.flag(f.fromApproach);
    for (double load:f.loadResponse) w.number(load);
}

PlaneFlight readFlight(StateReader& r) {
    using Phase=PlaneFlight::Phase;
    const int version=r.integer(1,flightVersion);
    PlaneFlight f(readAircraft(r));
    f.phase=Phase(r.integer(0,int(version>=6?Phase::rollout:Phase::crashed)));
    f.rate=r.integer(0,int(f.rates.size())-1);
    const int mode=r.integer(0,version>=4?2:1);
    f.automatic=mode==1; f.sas=mode!=2; f.stalled=r.flag();
    f.steps=r.word(); f.fraction=r.word();
    require(f.steps<365*86400ULL*f.hz && f.fraction<nanos);
    f.paused=f.phase==Phase::roll || f.phase==Phase::flying || f.phase==Phase::rollout;
    const auto p=r.vector(),v=r.vector();
    require(norm(p)<1e8 && p.y>=(version>=6?-20.:0.) && p.y<2e5 && norm(v)<2000);
    f.x=p.x; f.y=p.y; f.z=p.z; f.vx=v.x; f.vy=v.y; f.vz=v.z;
    f.pitch=bounded(r,version==1?-30:version>=5?-90:-80,version==1?35:version>=5?90:80);
    f.bank=bounded(r,version==1?-70:-180,version==1?70:180);
    f.heading=bounded(r,-180,180);
    f.pitchTarget=bounded(r,version>=5?-90:-30,version>=5?90:35);
    f.bankTarget=bounded(r,version>=5?-180:-70,version>=5?180:70);
    if (!f.sas) require(std::abs(f.pitchTarget)<=25 && std::abs(f.bankTarget)<=20);
    f.throttle=bounded(r,0,1); f.fuel=bounded(r,0,f.design.capacity());
    f.thrust=bounded(r,0,f.design.thrust()+1e-6);
    f.lift=bounded(r,-1e9,1e9); f.drag=bounded(r,0,1e9);
    f.alpha=bounded(r,version==1?-120:-180,version==1?125:180);
    if (version>=2) {
        f.rollRate=bounded(r,-100,100);
        f.pitchRate=bounded(r,-100,100);
        f.yawRate=bounded(r,-100,100);
        f.moment=r.vector();
        f.strike=Strike(r.integer(0,int(version>=6?Strike::gear:Strike::tail)));
        require(norm(f.moment)<1e10);
        if (f.phase==Phase::ready || (version<6 && f.phase==Phase::roll))
            require(!f.rollRate && !f.pitchRate && !f.yawRate);
    }
    if (version>=3) {
        auto& u=f.deflection;
        u.elevator=bounded(r,-25,25); u.aileron=bounded(r,-20,20);
        u.rudder=bounded(r,-25,25); u.flap=bounded(r,0,30);
        f.rudderTarget=bounded(r,-25,25);
        f.flapTarget=r.integer(0,30);
        require(f.flapTarget%15==0 && (!f.automatic || f.rudderTarget==0));
        auto& s=f.stress;
        s.member=Member(r.integer(0,int(Member::airframe)));
        s.ratio=bounded(r,0,1e8);
        s.group=r.integer(0,int(f.design.parts.size()))-1;
        s.copy=r.integer(0,1);
        require((s.member==Member::none)==(s.ratio==0));
        require((s.member==Member::mount)==(s.group>=0));
        if (s.group>=0) require(s.copy<f.design.parts[s.group].copies);
        else require(s.copy==0 || s.member==Member::wing);
        if (s.failed()) require(f.phase==Phase::crashed);
    }
    if (version>=5) {
        auto quaternion=[&] {
            const Quaternion q{r.number(),r.vector()};
            require(std::abs(std::hypot(q.w,norm(q.v))-1)<1e-10);
            return q;
        };
        f.orientation=quaternion();
        f.hold=quaternion();
        const auto expected=pose(f.pitch,f.bank,f.heading);
        require(norm((expected.conjugate()*f.orientation).rotation())<1.e-8);
        f.jets.wheels=r.flag();
        f.jets.momentum=r.vector();
        require(f.jets.valid());
        require(r.word()==f.tanks.size());
        for (auto& t:f.tanks) t.kg=bounded(r,0,t.capacity);
        require(std::abs(contents(f.tanks)-f.fuel)<1.e-8);
    } else {
        f.orientation=pose(f.pitch,f.bank,f.heading);
        f.hold=pose(f.pitchTarget,f.bankTarget,f.heading);
        // Prior records distributed aggregate fuel uniformly by capacity.
        for (auto& t:f.tanks) t.kg=t.capacity*(f.fuel/f.design.capacity());
    }
    if (version>=6) {
        f.gearDown=r.flag();
        f.gearExtension=bounded(r,0,1);
        f.gearLoad=bounded(r,0,1.e8);
        f.touchdownSpeed=bounded(r,0,1.e5);
        for (auto& wheel:f.wheels) {
            wheel.compression=bounded(r,0,.30);
            wheel.spin=bounded(r,-1.e5,1.e5);
            wheel.angle=bounded(r,-std::numbers::pi,std::numbers::pi);
            wheel.steer=bounded(r,-.5,.5);
            wheel.load=bounded(r,0,1.e10);
            wheel.slip=bounded(r,0,1.e5);
            wheel.contact=r.flag();
        }
        f.slosh.read(r,f.tanks.size());
        if (version>=7) {
            f.landingGuide=r.flag(); f.fromApproach=r.flag();
            for (auto& load:f.loadResponse) {
                load=bounded(r,0,1e8);
                require(load<1 || f.stress.failed());
            }
        }
        require(f.slosh.cells.size()==f.tanks.size());
        if (f.gearLoad>=1) require(f.phase==Phase::crashed);
        if (f.phase==Phase::ready) require(f.gearDown && f.gearExtension==1.);
    } else {
        for (int i=0;i<3;++i) {
            auto& wheel=f.wheels[i];
            wheel.contact=f.phase!=Phase::flying;
            wheel.compression=wheel.contact?.06:0.;
            if (f.phase==Phase::roll) wheel.spin=f.vx/wheelRadius(f.design,i);
        }
    }
    if (f.phase==Phase::ready) require(!f.steps && !f.fraction && f.thrust==0);
    if (!f.steps && f.fromApproach) {
        const auto approach=PlaneFlight::finalApproach(f.design);
        require(f.phase==Phase::flying && p==V{approach.x,approach.y,0} &&
                v==V{approach.vx,approach.vy,0});
    } else if (!f.steps) require(p==perihelion::Vec3{} && v==perihelion::Vec3{} &&
                          (version>=5 || f.fuel==f.design.capacity()));
    if (version<6 && f.phase==Phase::roll)
        require(f.x>=-100 && f.x<=2100 && f.z==0 && f.vx>=0 && f.vy==0 && f.vz==0 && f.bank==0 && f.heading==0);
    if (version==1 && std::hypot(f.vx,f.vz)>1e-8)
        require(std::abs(f.heading-std::atan2(f.vz,f.vx)/rad)<1e-8);
    if (f.strike!=Strike::none) {
        require(f.phase==Phase::crashed);
        const auto center=f.centers().mass;
        require((f.strike==Strike::gear && f.gearLoad>=1.) || groundStrike(f,nullptr,version<7)==f.strike ||
                (version>=6 && groundStrike(f,&center,version<7)==f.strike));
    } else if (version<6 && !f.stress.failed()) require((f.phase==Phase::flying)==(f.y>0));
    if (f.done()) require(f.steps && !f.fraction && f.thrust==0 && f.throttle==0);
    if (f.success()) require(gentleTouchdown(f,version<7));
    return f;
}
} // namespace aircraftState
} // namespace solar
