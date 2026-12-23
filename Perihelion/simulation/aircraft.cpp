#include "aircraft.hpp"
#include "atmosphere.hpp"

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
bool gentleTouchdown(const PlaneFlight& f) {
    return f.onRunway() && std::abs(f.vy)<=landingGears[f.design.gear].maxSink &&
           std::abs(f.vz)<=5 && std::abs(f.pitch)<=15 && std::abs(f.bank)<=10 && f.speed()<=95;
}

// Point-mass model. Paired and single panels contribute the same amount
// per copy. Resolve the incident flow and the resulting force into the
// lift plane, so a vertical panel adds profile drag but no vertical lift.
struct AirLoad {
    double dry=0,fuel=0,area=0,thrust=0,dragArea=0;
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
            // The projected area already receives profile drag in step().
            a.dragArea+=.018*surface*(1-c*c)+.03*p.copies;
        } else a.dragArea+=(p.kind==PartKind::jet?.095:.055)*p.copies;
    }
    return a;
}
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
    pitchTarget=pitch;
    bankTarget=bank;
    if (enabled) guide();
}

void PlaneFlight::adjust(double power,double pitchDegrees,double bankDegrees) {
    if (done()) return;
    setAutopilot(false);
    throttle=std::clamp(throttle+power,0.,1.);
    pitchTarget=std::clamp(pitchTarget+pitchDegrees,-30.,35.);
    bankTarget=std::clamp(bankTarget+bankDegrees,-70.,70.);
}

void PlaneFlight::guide() {
    bankTarget=0;
    const double v=speed();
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
    const double trim=(cl-zeroLiftBias)/wing.slope/rad;
    const double climb=std::clamp(.10*(250-y),-6.,8.);
    pitchTarget=std::clamp(trim+std::atan2(climb,std::max(v,20.))/rad,-12.,18.);
    // Supply climb power and profile losses, with feedback on airspeed.
    const double needed=drag+mass()*gravity*climb/std::max(v,20.);
    const double target=std::max(75.,1.35*design.stallSpeed());
    throttle=std::clamp(needed/design.thrust()+.035*(target-v),0.,1.);
}

void PlaneFlight::step() {
    if (automatic) guide();
    const auto& wing=wings[design.wing];
    const auto& gear=landingGears[design.gear];
    const auto& engine=jets[design.engine];
    const auto& tail=tails[design.tail];
    const auto extra=mounted(design);
    // Approximate pitch authority by the tail arm relative to the wing.
    // No rigid-body yaw or ground-wheel moments in this model.
    const auto arm=std::clamp((design.wingStation-design.tailStation)/(.485-.143),.25,2.);
    pitch=moveToward(pitch,pitchTarget,tail.pitchRate*arm*dt);
    bank=moveToward(bank,phase==Phase::flying?bankTarget:0.,35.*dt);
    const double rated=engine.thrust+extra.thrust;
    const double rate=extra.thrust>0?
        (engine.thrust*engine.fuelRate+extra.thrust*2.8e-5)/rated:engine.fuelRate;
    const double spent=std::min(fuel,throttle*rated*rate*dt);
    const double m=mass()-.5*spent;
    thrust=spent/(dt*rate);
    fuel-=spent;

    // In a coordinated turn the horizontal track defines the forward axis.
    // Lift is perpendicular to velocity, tilted toward the lowered wing.
    const double v=speed(),gamma=std::atan2(vy,std::hypot(vx,vz));
    alpha=pitch-gamma/rad;
    const double linear=zeroLiftBias+wing.slope*alpha*rad;
    const double excess=std::max(0.,std::abs(linear)-wing.maxLift);
    stalled=excess>0 && phase==Phase::flying;
    // Continuous post-stall loss of lift and additional separated-flow drag.
    const double cl=std::clamp(linear,-wing.maxLift,wing.maxLift)/(1.+.8*excess);
    const double induced=wing.area/(std::numbers::pi*.8*wing.span*wing.span);
    const double cd=.018+induced*cl*cl+.16*std::min(excess,5.);
    const double q=atmosphere::pressure(y,v);
    const double area=wing.area+extra.area;
    lift=q*area*cl;
    drag=q*(airframes[design.airframe].dragArea+gear.dragArea+tail.dragArea+extra.dragArea+area*cd);
    const double verticalLift=lift*std::cos(bank*rad);
    const double side=lift*std::sin(bank*rad);
    const double vertical=thrust*std::sin(pitch*rad)+verticalLift*std::cos(gamma)-drag*std::sin(gamma);
    double forward=thrust*std::cos(pitch*rad)-drag*std::cos(gamma)-verticalLift*std::sin(gamma);
    if (phase==Phase::roll) {
        const double normal=m*gravity-vertical;
        if (normal<0) phase=Phase::flying;
        else forward=std::max(-m*v/dt,forward-gear.rolling*normal);
    }
    const double c=std::cos(heading*rad),s=std::sin(heading*rad);
    const double ax=(forward*c-side*s)/m,az=(forward*s+side*c)/m;
    const double ay=phase==Phase::roll?0.:vertical/m-gravity;
    // Constant force over one short step. Resolve the first ground crossing
    // on that same segment so touchdown velocity excludes time underground.
    double h=dt;
    const bool contact=phase==Phase::flying && y+dt*(vy+.5*dt*ay)<=0;
    if (contact) {
        double lo=0,hi=dt;
        for (int i=0;i<24;++i) {
            const double mid=.5*(lo+hi);
            if (y+mid*(vy+.5*mid*ay)>0) lo=mid;
            else hi=mid;
        }
        h=hi;
        fuel+=(1-h/dt)*spent;
    }
    x+=h*(vx+.5*h*ax); y+=h*(vy+.5*h*ay); z+=h*(vz+.5*h*az);
    vx+=h*ax; vy+=h*ay; vz+=h*az;
    if (phase==Phase::roll) vx=std::max(0.,vx);
    if (std::hypot(vx,vz)>1e-8) heading=std::atan2(vz,vx)/rad;
    ++steps;
    if (contact) {
        y=0;
        phase=gentleTouchdown(*this)?Phase::landed:Phase::crashed;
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
constexpr std::uint64_t designVersion=2,flightVersion=1;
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
    w.flag(f.automatic); w.flag(f.stalled);
    w.word(f.steps); w.word(f.fraction);
    w.vector({f.x,f.y,f.z}); w.vector({f.vx,f.vy,f.vz});
    w.number(f.pitch); w.number(f.bank); w.number(f.heading);
    w.number(f.pitchTarget); w.number(f.bankTarget);
    w.number(f.throttle); w.number(f.fuel); w.number(f.thrust);
    w.number(f.lift); w.number(f.drag); w.number(f.alpha);
}

PlaneFlight readFlight(StateReader& r) {
    using Phase=PlaneFlight::Phase;
    require(r.word()==flightVersion);
    PlaneFlight f(readAircraft(r));
    f.phase=Phase(r.integer(0,int(Phase::crashed)));
    f.rate=r.integer(0,int(f.rates.size())-1);
    f.automatic=r.flag(); f.stalled=r.flag();
    f.steps=r.word(); f.fraction=r.word();
    require(f.steps<365*86400ULL*f.hz && f.fraction<nanos);
    f.paused=f.phase==Phase::roll || f.phase==Phase::flying;
    const auto p=r.vector(),v=r.vector();
    require(norm(p)<1e8 && p.y>=0 && p.y<2e5 && norm(v)<2000);
    f.x=p.x; f.y=p.y; f.z=p.z; f.vx=v.x; f.vy=v.y; f.vz=v.z;
    f.pitch=bounded(r,-30,35); f.bank=bounded(r,-70,70); f.heading=bounded(r,-180,180);
    f.pitchTarget=bounded(r,-30,35); f.bankTarget=bounded(r,-70,70);
    f.throttle=bounded(r,0,1); f.fuel=bounded(r,0,f.design.capacity());
    f.thrust=bounded(r,0,f.design.thrust()+1e-6);
    f.lift=bounded(r,-1e9,1e9); f.drag=bounded(r,0,1e9); f.alpha=bounded(r,-120,125);
    if (f.phase==Phase::ready) require(!f.steps && !f.fraction && f.thrust==0);
    if (!f.steps) require(p==perihelion::Vec3{} && v==perihelion::Vec3{} && f.fuel==f.design.capacity());
    if (f.phase==Phase::roll)
        require(f.onRunway() && f.z==0 && f.vx>=0 && f.vy==0 && f.vz==0 && f.bank==0 && f.heading==0);
    if (std::hypot(f.vx,f.vz)>1e-8)
        require(std::abs(f.heading-std::atan2(f.vz,f.vx)/rad)<1e-8);
    require((f.phase==Phase::flying)==(f.y>0));
    if (f.done()) require(f.steps && !f.fraction && f.thrust==0 && f.throttle==0);
    if (f.success()) require(gentleTouchdown(f));
    return f;
}
} // namespace aircraftState
} // namespace solar
