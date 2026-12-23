#include "aircraft.hpp"
#include "atmosphere.hpp"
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
bool gentleTouchdown(const PlaneFlight& f) {
    return f.onRunway() && std::abs(f.vy)<=landingGears[f.design.gear].maxSink &&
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
double limit(double x,double m) { return std::clamp(x,-m,m); }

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
    V inertia{},wing{},tail{},gear{},body{};
    std::array<Mount,2*maxAttachments> mounts{};
    int count=0;
    double mass=0;

    Geometry(const Aircraft& d,double fill) {
        const auto& hull=airframes[d.airframe];
        const auto& main=wings[d.wing];
        const auto& wheels=landingGears[d.gear];
        const auto& tank=airTanks[d.tank];
        const double h=wheels.height+.1,L=hull.length,b=.5*main.span;
        const double sweep=d.wing==2?.45:d.wing==1?.075:.21;
        const double jetRadius=d.engine==2?.46:d.engine==1?.32:.38;
        const double tire=d.gear==2?.31:d.gear==0?.24:.19;
        auto x=[&](double station){return (station-.5)*L;};
        V second{};
        double area=main.area;
        // A diagonal inertia estimate from symmetric distributed stock parts
        // and mounted point masses. The final shift uses the parallel-axis law.
        auto add=[&](double m,V at,V variance=V{}) {
            mass+=m;
            c.mass=c.mass+m*at;
            second=second+m*(square(at)+variance);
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
        gear={x(d.gearStation),tire,0};
        const double axle=1.16+.11*d.gear;
        add(.8*wheels.mass,gear,{0,0,axle*axle});
        add(.2*wheels.mass,{.32*L,.81*tire,0});
        add(tank.mass+fill*tank.capacity,{x(d.tankStation)-.57*b*sweep,h-.24,0},
            {.25,0,.57*.57*b*b});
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
                const double part=partMass(a.kind)-(1-fill)*partFuel(a.kind);
                add(part,at);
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
        c.lift=(1/area)*c.lift;
        c.thrust=(1/c.power)*c.thrust;
        second=second-mass*square(c.mass);
        inertia={second.y+second.z,second.x+second.z,second.x+second.y};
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
    pitchTarget=std::clamp(pitch,-30.,35.);
    bankTarget=std::clamp(bank,-70.,70.);
    if (enabled) {
        sas=true;
        rudderTarget=0;
        guide();
    }
}

void PlaneFlight::setSas(bool enabled) {
    if (done() || enabled==sas) return;
    // Avoid a step in the command when disconnecting attitude hold.
    // Re-engagement captures the present attitude inside the pilot envelope.
    automatic=false;
    sas=enabled;
    pitchTarget=enabled?std::clamp(pitch,-30.,35.):deflection.elevator;
    bankTarget=enabled?limit(bank,70.):deflection.aileron;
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
    pitchTarget=std::clamp(pitchTarget+pitchDegrees,sas?-30.:-25.,sas?35.:25.);
    bankTarget=limit(bankTarget+bankDegrees,sas?70.:20.);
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
    const double trim=(cl-zeroLiftBias-.014*deflection.flap*wing.area/design.area())/wing.slope/rad;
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
    explicit Axes(const PlaneFlight& f) {
        const double yaw=f.heading*rad,p=f.pitch*rad,b=f.bank*rad;
        const V front{std::cos(yaw),0,std::sin(yaw)},right{-std::sin(yaw),0,std::cos(yaw)};
        const V up{0,1,0},vertical=std::cos(p)*up-std::sin(p)*front;
        x=std::cos(p)*front+std::sin(p)*up;
        y=std::cos(b)*vertical+std::sin(b)*right;
        z=std::cos(b)*right-std::sin(b)*vertical;
    }
    V body(V v) const { return {dot(v,x),dot(v,y),dot(v,z)}; }
    V world(V v) const { return v.x*x+v.y*y+v.z*z; }
};

// Test exposed parts against the flat runway and surrounding ground.
// Relative to the gear-height pivot the lowest point on a ring is its
// projected center minus its radius projected onto the local vertical.
// For linearly tapered surfaces it suffices to check root and tip sections.
using Strike=PlaneFlight::Strike;
Strike groundStrike(const PlaneFlight& f) {
    if (f.y>18.) return Strike::none; // outside even the longest mount's reach
    const auto& d=f.design;
    const V up=Axes(f).body({0,1,0});
    const double pivot=landingGears[d.gear].height+.1;
    const double length=airframes[d.airframe].length;
    const auto station=[&](double u){return (u-.5)*length;};
    const double scale=std::hypot(up.y,up.z);
    auto touches=[&](V at,double radius=0.) {
        return f.y+pivot+dot(up,at)-radius*scale<=0;
    };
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
    Loads(const Aircraft& d,const Geometry& g,double q,V wind,double thrust,Deflection u) {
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
            if (ratio>stress.ratio) stress={m,ratio,group,copy};
        };
        apply(g.c.thrust,{thrust,0,0});
        resistance(g.body,airframes[d.airframe].dragArea);
        resistance(g.gear,landingGears[d.gear].dragArea);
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
        auto panel=[&](V at,V span,double area,double flap) {
            const auto n=cross(span,wind);
            const auto alpha=std::atan2(n.x,wind.x);
            const auto linear=zeroLiftBias*span.z+wing.slope*alpha+.014*flap;
            const double maxLift=wing.maxLift+.011*flap;
            const double excess=std::max(0.,std::abs(linear)-maxLift);
            const double cl=limit(linear,maxLift)/(1.+.8*excess);
            const double induced=wing.area/(std::numbers::pi*.8*wing.span*wing.span);
            const double cd=.018+induced*cl*cl+.16*std::min(excess,5.)+.00008*flap*flap;
            // |span × wind|² accounts for the velocity component across
            // the span. The lift vector stays perpendicular to the flow.
            const auto f=(q*area*cl*norm(n))*n;
            apply(at,f);
            lift+=dot(f,normal);
            resistance(at,area*cd);
            stalled|=excess>0;
            return f;
        };
        const V main=panel(g.wing,{0,0,1},wing.area,u.flap);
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
            if (p.kind==PartKind::wing) panel(p.at,p.span,6.,0.);
            resistance(p.at,p.kind==PartKind::wing?.03:p.kind==PartKind::jet?.095:.055);
            // Jet thrust is already in the aggregate thrust above.
            local[i]=force-before+V{partThrust(p.kind)*thrust/g.c.power,0,0};
        }
        // Approximate mount reaction including inertial relief from the
        // shared translational acceleration. Ignore beam flex and torsion.
        const V specific=(1/g.mass)*force;
        for (int i=0;i<g.count;++i) {
            const auto& p=g.mounts[i];
            const auto root=cross(p.at-p.root,local[i]-p.mass*specific);
            load(Member::mount,norm(root)/35000.,p.group,p.copy);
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
    if (!f.sas) {
        slew(f.pitchTarget,f.rudderTarget,f.bankTarget);
        return;
    }
    const auto& d=f.design;
    const auto& wing=wings[d.wing];
    const auto I=g.inertia;
    const double arm=std::max(.25,std::abs(g.c.mass.x-g.tail.x));
    const double speed=std::max(8.,f.speed());
    const double b=f.bank*rad,p=f.pitch*rad;
    // Feed-forward trim uses stock neutral surfaces at the present flap
    // setting. In guided mode compensate 60% of the layout-induced change.
    Aircraft stock;
    stock.airframe=d.airframe; stock.wing=d.wing; stock.engine=d.engine;
    stock.gear=d.gear; stock.tank=d.tank; stock.tail=d.tail;
    const Geometry ref(stock,fill);
    Deflection neutral{};
    neutral.flap=f.deflection.flap;
    const double trim=Loads(stock,ref,q,wind,f.thrust*ref.c.power/g.c.power,neutral).torque.z;
    const double correction=f.automatic && d!=stock?
        std::lerp(trim,Loads(d,g,q,wind,f.thrust,neutral).torque.z,.6):trim;
    const double pitchCmd=pitchGoal(d,(f.pitchTarget-f.pitch)*rad);
    const double bankCmd=limit(4*(f.bankTarget-f.bank)*rad,35*rad);
    const double turn=limit(f.lift*std::sin(b)/(f.mass()*speed),.8);
    const V goal{bankCmd-turn*std::sin(p),
                 pitchCmd*std::sin(b)-turn*std::cos(p)*std::cos(b),
                 pitchCmd*std::cos(b)+turn*std::cos(p)*std::sin(b)};
    const V w{f.rollRate,-f.yawRate,f.pitchRate};
    // Convert rate errors into desired deflections via the estimated
    // control derivatives at small incidence. Floor q in this inverse
    // only. Real authority still goes to zero with dynamic pressure.
    const double pressure=std::max(q,250.);
    const double tail=pressure*tailScale(d)*arm*rad;
    const double elevator=elevatorRequest(I.z,goal.z-w.z,correction,tail);
    const double rudder=f.rudderTarget-5*I.y*(goal.y-w.y)/(tail*rudderSlope);
    const double aileron=7*I.x*(goal.x-w.x)/
        (pressure*wing.area*wing.span*aileronStation*aileronSlope*rad);
    slew(elevator,rudder,aileron);
}

void rotate(PlaneFlight& f,const Geometry& g,double q,double h) {
    const auto& wing=wings[f.design.wing];
    const auto I=g.inertia;
    const double arm=std::abs(g.c.mass.x-g.tail.x),speed=std::max(8.,f.speed());
    const double b=f.bank*rad,p=f.pitch*rad;
    const V w{f.rollRate,-f.yawRate,f.pitchRate};
    // Diagonal Euler equations. Passive aerodynamic damping, proportional
    // to the local rate-induced incidence, is integrated implicitly.
    const auto torque=f.moment-cross(w,{I.x*w.x,I.y*w.y,I.z*w.z});
    const double tailDamping=q*arm*arm/speed;
    const double rollDamping=q*wing.slope*wing.area*wing.span*wing.span/(16*speed);
    const V next{(I.x*w.x+h*torque.x)/(I.x+h*rollDamping),
                 (I.y*w.y+h*torque.y)/(I.y+h*6.8*tailDamping),
                 (I.z*w.z+h*torque.z)/(I.z+h*16*tailDamping)};
    const V mean=.5*(w+next);
    const double headingRate=(mean.z*std::sin(b)-mean.y*std::cos(b))/std::cos(p);
    f.heading=std::remainder(f.heading+h*headingRate/rad,360.);
    f.bank=std::remainder(f.bank+h*(mean.x+headingRate*std::sin(p))/rad,360.);
    // This small-aircraft approximation excludes the Euler pole.
    f.pitch=limit(f.pitch+h*(mean.z*std::cos(b)+mean.y*std::sin(b))/rad,80.);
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
            const Loads l(d,g,q,{std::cos(angle),-std::sin(angle),0},g.c.power,controls);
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
        return Loads(d,g,q,{std::cos(angle),-std::sin(angle),0},g.c.power,u);
    };
    constexpr double eps=1e-4; // radians, centered about zero incidence
    const auto value=sample(alphaDeg*rad);
    return {(sample(eps).torque.z-sample(-eps).torque.z)/(2*eps),value.torque.z,value.stress};
}

void PlaneFlight::step() {
    if (automatic) guide();
    const auto& gear=landingGears[design.gear];
    const auto& engine=jets[design.engine];
    const auto extra=mounted(design);
    const double rated=engine.thrust+extra.thrust;
    const double rate=extra.thrust>0?
        (engine.thrust*engine.fuelRate+extra.thrust*2.8e-5)/rated:engine.fuelRate;
    const double spent=std::min(fuel,throttle*rated*rate*dt);
    const double fill=(fuel-.5*spent)/(airTanks[design.tank].capacity+extra.fuel);
    const double m=mass()-.5*spent;
    thrust=spent/(dt*rate);
    fuel-=spent;

    const double v=speed(),q=atmosphere::pressure(y,v);
    const Geometry geometry(design,fill);
    const Axes axes(*this);
    const V wind=v>0?axes.body((1/v)*V{vx,vy,vz}):V{1,0,0};
    // Sample the held deflections first. Servo motion over this interval
    // becomes available at the next 120 Hz force evaluation.
    const Loads loads(design,geometry,q,wind,thrust,deflection);
    alpha=std::atan2(-wind.y,wind.x)/rad;
    stalled=loads.stalled && phase==Phase::flying;
    moment=loads.torque;
    stress=loads.stress;
    lift=loads.lift;
    drag=loads.drag;
    auto force=axes.world(loads.force);
    if (phase==Phase::roll) {
        const double normal=m*gravity-force.y;
        if (normal<0) phase=Phase::flying;
        else {
            force.x=std::max(-m*v/dt,force.x-gear.rolling*normal);
            force.z=0;
        }
    }
    const double ax=force.x/m,az=force.z/m;
    const double ay=phase==Phase::roll?0.:force.y/m-gravity;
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
    actuate(*this,geometry,q,wind,fill,h);
    if (phase==Phase::flying) rotate(*this,geometry,q,h);
    else {
        // Wheels constrain roll and yaw. Model pitch rotation about the
        // wheels as strongly damped, bounded by actual aerodynamic torque.
        // A stopped airplane cannot rotate by commanding a stick angle.
        const double response=moment.z/(8*geometry.inertia.z*rad);
        const double rate=limit(response,tails[design.tail].pitchRate);
        if (!sas) pitch=std::clamp(pitch+rate*h,0.,80.);
        else if ((pitchTarget-pitch)*rate>0) pitch=moveToward(pitch,pitchTarget,std::abs(rate)*h);
    }
    x+=h*(vx+.5*h*ax); y+=h*(vy+.5*h*ay); z+=h*(vz+.5*h*az);
    vx+=h*ax; vy+=h*ay; vz+=h*az;
    if (phase==Phase::roll) vx=std::max(0.,vx);
    ++steps;
    if (contact) y=0;
    strike=groundStrike(*this);
    if (stress.failed() || strike!=Strike::none) {
        phase=Phase::crashed;
    } else if (contact) {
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
constexpr std::uint64_t designVersion=2,flightVersion=4;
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
}

PlaneFlight readFlight(StateReader& r) {
    using Phase=PlaneFlight::Phase;
    const int version=r.integer(1,flightVersion);
    PlaneFlight f(readAircraft(r));
    f.phase=Phase(r.integer(0,int(Phase::crashed)));
    f.rate=r.integer(0,int(f.rates.size())-1);
    const int mode=r.integer(0,version>=4?2:1);
    f.automatic=mode==1; f.sas=mode!=2; f.stalled=r.flag();
    f.steps=r.word(); f.fraction=r.word();
    require(f.steps<365*86400ULL*f.hz && f.fraction<nanos);
    f.paused=f.phase==Phase::roll || f.phase==Phase::flying;
    const auto p=r.vector(),v=r.vector();
    require(norm(p)<1e8 && p.y>=0 && p.y<2e5 && norm(v)<2000);
    f.x=p.x; f.y=p.y; f.z=p.z; f.vx=v.x; f.vy=v.y; f.vz=v.z;
    f.pitch=bounded(r,version==1?-30:-80,version==1?35:80);
    f.bank=bounded(r,version==1?-70:-180,version==1?70:180);
    f.heading=bounded(r,-180,180);
    f.pitchTarget=bounded(r,-30,35); f.bankTarget=bounded(r,-70,70);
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
        f.strike=Strike(r.integer(0,int(Strike::tail)));
        require(norm(f.moment)<1e10);
        if (f.phase==Phase::ready || f.phase==Phase::roll)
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
    if (f.phase==Phase::ready) require(!f.steps && !f.fraction && f.thrust==0);
    if (!f.steps) require(p==perihelion::Vec3{} && v==perihelion::Vec3{} && f.fuel==f.design.capacity());
    if (f.phase==Phase::roll)
        require(f.onRunway() && f.z==0 && f.vx>=0 && f.vy==0 && f.vz==0 && f.bank==0 && f.heading==0);
    if (version==1 && std::hypot(f.vx,f.vz)>1e-8)
        require(std::abs(f.heading-std::atan2(f.vz,f.vx)/rad)<1e-8);
    if (f.strike!=Strike::none) require(f.phase==Phase::crashed && groundStrike(f)==f.strike);
    else if (!f.stress.failed()) require((f.phase==Phase::flying)==(f.y>0));
    if (f.done()) require(f.steps && !f.fraction && f.thrust==0 && f.throttle==0);
    if (f.success()) require(gentleTouchdown(f));
    return f;
}
} // namespace aircraftState
} // namespace solar
