#include "part_health.hpp"
#include "damage.hpp"
#include "ascent.hpp"
#include "atmosphere.hpp"
#include <algorithm>
#include <array>
#include <cmath>

namespace solar {
namespace {
using Kind=PartReading::Kind;
using perihelion::Vec3;
using rotation::cross;
constexpr double sigma=5.670374419e-8, emissivity=.79;
constexpr double radius=2.2, circumference=2*std::numbers::pi*radius;
double fourth(double t) { const double s=t*t; return s*s; }

// Illustrative exterior area, areal heat capacity, temperature limit.
// Thermal masses describe skins, rather than a well-mixed fuel inventory.
struct Skin { double area,capacity,limit; };
Skin skin(Kind kind,double length) {
    switch (kind) {
        case Kind::engine:   return {8.,18000.,1390.};
        case Kind::tank:     return {circumference*length,9700.,625.};
        case Kind::joint:    return {circumference*.8,8200.,720.};
        case Kind::module:   return {.72*circumference*length,14700.,1050.};
        case Kind::fin:      return {17.748,4800.,955.};
        case Kind::booster:  return {50.,9200.,760.};
        case Kind::dropTank: return {41.,7800.,590.};
    }
    throw std::invalid_argument("Unknown skin material.");
}
}

double PartReading::strength() const {
    // Full cold strength to 60% of the limit, then linear derating.
    return 1.-.75*std::clamp((temperature/limit-.60)/.40,0.,1.);
}

std::string PartReading::name() const {
    constexpr std::array labels{"Engine","Tank","Joint","Module","Fin","Booster","Side tank"};
    auto text="S"+std::to_string(stage+1)+" "+labels[int(kind)];
    if (kind!=Kind::joint && kind!=Kind::module)
        text+=" "+std::to_string(index+1);
    if (kind>=Kind::fin) text+="."+std::to_string(copy+1);
    return text;
}

const PartReading* PartHealth::hottest() const {
    if (nodes.empty()) return nullptr;
    return &*std::max_element(nodes.begin(),nodes.end(),[](auto& a,auto& b){
        return a.temperature<b.temperature;
    });
}
const PartReading* PartHealth::critical() const {
    if (nodes.empty()) return nullptr;
    return &*std::max_element(nodes.begin(),nodes.end(),[](auto& a,auto& b){
        return a.usage()<b.usage();
    });
}

void PartHealth::reset(const Rocket& d,int active) {
    nodes.clear();
    if (!d.valid() || active<0 || active>=int(d.stages.size())) return;
    auto add=[&](Kind kind,int stage,int id,int copy,double x,int contact,double length=0.) {
        const auto m=skin(kind,length);
        nodes.push_back({kind,stage,id,copy,atmosphere::seaTemperature,m.limit,0.,
                         m.area,m.area*m.capacity,contact,x});
        return int(nodes.size()-1);
    };
    double base=0;
    int last=-1;
    std::array<int,4> firstTank{};
    std::array<double,4> bases{};
    for (int i=active;i<int(d.stages.size());++i) {
        const auto& s=d.stages[i];
        const double length=tanks[s.tank].height;
        bases[i]=base;
        firstTank[i]=int(nodes.size())+s.engines;
        for (int j=0;j<s.engines;++j)
            add(Kind::engine,i,j,0,base+1.5,firstTank[i]);
        for (int j=0;j<s.tanks;++j)
            last=add(Kind::tank,i,j,0,base+3+j*length,last,length);
        base+=s.height();
        if (i+1<int(d.stages.size())) last=add(Kind::joint,i,0,0,base,last);
    }
    add(Kind::module,int(d.stages.size())-1,0,0,base,last,modules[d.module].height);
    for (int k=0;k<int(d.parts.size());++k) {
        const auto& a=d.parts[k];
        if (a.stage<active) continue;
        const auto& s=d.stages[a.stage];
        const auto x=a.station*s.height();
        const int tank=std::clamp(int((x-3.)/tanks[s.tank].height),0,s.tanks-1);
        const auto kind=a.kind==PartKind::fin?Kind::fin:
                        a.kind==PartKind::booster?Kind::booster:Kind::dropTank;
        for (int c=0;c<a.copies;++c) {
            add(kind,a.stage,k,c,bases[a.stage]+x,firstTank[a.stage]+tank);
            const double angle=a.angle+2*std::numbers::pi*c/a.copies;
            nodes.back().radialY=std::sin(angle);
            nodes.back().radialZ=-std::cos(angle);
        }
    }
}

void PartHealth::retain(const Rocket& d,int active) {
    // Staging deletes a subsequence. Rebuild the contact graph and axial
    // positions, preserving surviving temperatures and radial reactions.
    auto before=std::move(nodes);
    reset(d,active);
    auto it=before.begin();
    for (auto& p:nodes) {
        while (it!=before.end() && it->stage<active) ++it;
        if (it==before.end()) break;
        p.temperature=it->temperature;
        p.ratio=it->ratio;
        ++it;
    }
}

bool PartHealth::heat(double dt,double flux,double ambient,double density,Vec3 flow,double throttle) {
    if (nodes.empty()) return false;
    const double speed=norm(flow);
    const double nose=speed>0?std::clamp(flow.x/speed,-1.,1.):1.;
    const double side=std::sqrt(1.-nose*nose);
    const double cooling=17.*std::sqrt(density/atmosphere::seaLevel);
    const double bath=fourth(ambient);
    const int active=nodes.front().stage;
    std::array<double,maxNodes> initial,mid,power,source;
    const auto n=nodes.size();
    for (size_t i=0;i<n;++i) {
        const auto& p=nodes[i];
        initial[i]=p.temperature;
        // The nose flux is an incident-power scale. Shadowed skins see
        // a smaller share. Engines also receive wall heat while firing.
        const double firing=p.stage==active?throttle:0.;
        const double windward=speed>0?std::max(0.,(flow.y*p.radialY+flow.z*p.radialZ)/speed):0.;
        switch (p.kind) {
            case Kind::module:   source[i]=flux*(.12+.70*std::max(nose,0.)+.20*side); break;
            case Kind::tank:     source[i]=flux*(.055+.42*side); break;
            case Kind::joint:    source[i]=flux*(.10+.47*side); break;
            case Kind::engine:   source[i]=flux*(.035+.59*std::max(-nose,0.))+14800.*firing; break;
            case Kind::booster:  source[i]=flux*(.28+.12*side+.29*windward)+3100.*firing; break;
            case Kind::dropTank: source[i]=flux*(.26+.13*side+.31*windward); break;
            case Kind::fin:      source[i]=flux*(.35+.38*side+.30*windward); break;
        }
    }
    auto balance=[&](const auto& temperature) {
        for (size_t i=0;i<n;++i) {
            const double t=temperature[i];
            power[i]=nodes[i].area*(source[i]+cooling*(ambient-t)+emissivity*sigma*(bath-fourth(t)));
        }
        // Each edge is traversed once. Internal conduction redistributes
        // heat without creating or removing energy from the assembly.
        for (size_t i=0;i<n;++i) {
            const int j=nodes[i].contact;
            if (j<0) continue;
            const double watts=190.*(temperature[j]-temperature[i]);
            power[i]+=watts;
            power[j]-=watts;
        }
    };
    balance(initial);
    for (size_t i=0;i<n;++i)
        mid[i]=std::clamp(initial[i]+.5*dt*power[i]/nodes[i].capacity,0.,nodes[i].limit);
    balance(mid);
    bool failed=false;
    for (size_t i=0;i<n;++i) {
        auto& p=nodes[i];
        // Saturate on the first failure tick. No intact material model
        // is extrapolated beyond the declared temperature limit.
        p.temperature=std::min(p.limit,initial[i]+dt*power[i]/p.capacity);
        failed|=p.temperature>=p.limit;
    }
    return failed;
}

Stress PartHealth::evaluate(const Ascent& a,const RocketBody& body,const RocketLoads& loads,
                            const RocketBody::Reactions& reactions,double elapsed) {
    const auto& d=a.design;
    const int active=a.stage()-1;
    const Vec3 acceleration=(1./body.mass)*(loads.thrustForce+loads.aeroForce+a.jets.force);
    const auto omega=a.attitude.omega;
    const auto alpha=body.acceleration(loads.thrustMoment+loads.aeroMoment+a.jets.torque,omega);
    const double throttle=a.thrust/body.power;
    // Force and its moment about the vehicle origin for the stack
    // above each cut, evaluated in the accelerating body frame.
    Vec3 force=a.jets.force,moment=a.jets.torque+cross(body.center,force);
    auto apply=[&](Vec3 x,Vec3 f) { force=force+f; moment=moment+cross(x,f); };
    // Include angular acceleration. During a pitch manoeuvre the nose and
    // the engine cluster have substantially different lateral accelerations.
    auto inertia=[&](Vec3 x,double mass,double r,double length) {
        const auto arm=x-body.center;
        apply(x,-mass*(acceleration+cross(alpha,arm)+cross(omega,cross(omega,arm))));
        const double transverse=mass*(3*r*r+length*length)/12.;
        const Vec3 diagonal{.5*mass*r*r,transverse,transverse};
        moment=moment-rotation::product(diagonal,alpha)-cross(omega,rotation::product(diagonal,omega));
    };
    const auto core=body.surfaces.front().point;
    bool includeCore=false;
    size_t mounted=1;
    for (auto& p:nodes) if (p.kind>=Kind::fin) {
        const double demand=reactions.surfaces[mounted++].ratio/p.strength();
        p.ratio=structure::response(p.ratio,demand,elapsed,structure::radialTau);
    }
    size_t tank=0;
    while (tank<body.propellant.size() && body.propellant[tank].group<0) ++tank;
    for (auto it=nodes.rbegin();it!=nodes.rend();++it) {
        auto& p=*it;
        if (p.kind>=Kind::fin) continue;
        const auto& s=d.stages[p.stage];
        if (p.kind==Kind::engine) {
            inertia({p.x,0,0},engines[s.engine].mass,radius,3.);
            p.ratio=p.stage==active?std::max(reactions.gimbal,throttle/1.6)/p.strength():0.;
            continue;
        }
        if (p.kind==Kind::module) {
            const auto payload=d.payload+modules[d.module].addedMass-a.rcsUsed();
            inertia({p.x+.5*modules[d.module].height,0,0},payload,radius,modules[d.module].height);
        } else if (p.kind==Kind::tank) {
            const auto& liquid=body.propellant[--tank];
            const auto& shell=tanks[s.tank];
            inertia({p.x+.5*shell.height,0,0},shell.dryMass,radius,shell.height);
            inertia(liquid.center,liquid.fuel,liquid.radius,liquid.length*liquid.fuel/liquid.capacity);
        }
        if (!includeCore && core.x>=p.x) {
            apply(core,reactions.surfaces[0].aero);
            includeCore=true;
        }
        // A mount contributes to the first structural cut below its
        // attachment, even when its centre of mass lies below that cut.
        for (size_t j=1;j<body.surfaces.size();++j) {
            const auto& surface=body.surfaces[j];
            if (d.parts[surface.group].stage!=p.stage || p.kind!=Kind::tank) continue;
            const double upper=p.x+tanks[s.tank].height;
            if (p.index>0 && surface.joint.x<p.x) continue;
            if (p.index+1<s.tanks && surface.joint.x>=upper) continue;
            apply(surface.point,reactions.surfaces[j].aero);
            apply(surface.centroid,{throttle*surface.rated,0,0});
            inertia(surface.centroid,surface.kg,0.,0.);
        }
        const Vec3 bending=moment-cross({p.x,0,0},force);
        // Thin annular section, area 2 pi R t and section modulus pi R² t.
        // Equivalent skin plus stringers sized for 16.32 MN core thrust
        // plus the 30 MN m joint limit with a nominal factor of 1.5.
        constexpr double thickness=.019,allowable=250.e6;
        const double sigmaMax=(std::abs(force.x)+2.*std::hypot(bending.y,bending.z)/radius)
                             /(circumference*thickness);
        double ratio=sigmaMax/allowable;
        if (p.kind==Kind::joint) ratio=std::max(ratio,a.joints[p.stage].ratio());
        if (p.kind==Kind::module) ratio=std::max(ratio,reactions.surfaces[0].ratio);
        p.ratio=ratio/p.strength();
    }
    const auto* p=critical();
    if (!p || p->usage()==0) return {};
    if (p->kind>=Kind::fin)
        return {p->kind==Kind::fin?Member::fin:Member::mount,p->usage(),p->index,p->copy};
    return {p->kind==Kind::engine && p->stage==active?Member::engine:Member::stage,p->usage()};
}

void PartHealth::write(StateWriter& out) const {
    out.word(1);
    out.word(nodes.size());
    for (const auto& p:nodes) { out.number(p.temperature); out.number(p.ratio); }
}

void PartHealth::read(StateReader& in,const Rocket& d,int active) {
    PartHealth next;
    next.reset(d,active);
    if (in.word()!=1 || in.word()!=next.nodes.size())
        throw std::invalid_argument("Part layout mismatch.");
    for (auto& p:next.nodes) {
        p.temperature=in.number();
        p.ratio=in.number();
        if (!(p.temperature>0 && p.temperature<=p.limit && p.ratio>=0 && p.ratio<=1e9))
            throw std::invalid_argument("Invalid part temperature or load.");
    }
    *this=std::move(next);
}
} // namespace solar

namespace solar {
void BoosterHeat::inherit(const PartHealth& stack) {
    *this={};
    // The deployable fins are folded against the upper first-stage tank
    // during ascent. Optional mount surfaces remain separate hardware.
    for (const auto& p:stack.nodes)
        if (!p.stage && p.kind==PartReading::Kind::tank) support=p.temperature;
    temperature.fill(support);
}

void BoosterHeat::advance(double dt,double flux,double ambient,double density,Vec3 flow,
                          double throttle,double dynamicPressure) {
    const double speed=norm(flow);
    const auto v=speed>0?(1./speed)*flow:Vec3{};
    const std::array<double,4> incidence{v.y,-v.z,-v.y,v.z};
    const double side=std::hypot(v.y,v.z);
    const double convection=17.*std::sqrt(density/atmosphere::seaLevel);
    auto loss=[&](double t) {
        return convection*(t-ambient)+emissivity*sigma*(fourth(t)-fourth(ambient));
    };
    // Two midpoint evaluations. Report temperature at the surviving material
    // limit if the last step would leave the validated integration interval.
    const auto t0=temperature;
    const auto base=support;
    for (double h:{.5*dt,dt}) {
        double power=12.*(flux*(.055+.42*side)+500.*throttle-loss(support));
        for (int i=0;i<4;++i) {
            if (failedFin(i)) continue;
            const double watts=190.*(support-temperature[i]);
            power-=watts;
            const double fraction=.35+.38*side+.30*std::max(0.,incidence[i]);
            temperature[i]=std::clamp(t0[i]+h*(flux*fraction+watts-loss(temperature[i]))/4800.,1.,limit);
        }
        support=std::clamp(base+h*power/(12.*9700.),1.,4000.);
    }
    for (int i=0;i<4;++i) {
        const double strength=1.-.75*std::clamp((temperature[i]/limit-.60)/.40,0.,1.);
        const auto demand=dynamicPressure*(.25+std::max(0.,incidence[i]));
        if (temperature[i]>=limit || demand>=400000.*strength) lost|=1<<i;
    }
}

void BoosterHeat::write(StateWriter& out) const {
    for (auto t:temperature) out.number(t);
    out.number(support);
    out.word(lost);
}
void BoosterHeat::read(StateReader& in) {
    for (auto& t:temperature) t=in.number();
    support=in.number();
    lost=in.integer(0,15);
    if (support<1. || support>4000.) throw std::invalid_argument("Invalid booster support temperature.");
    for (int i=0;i<4;++i)
        if (temperature[i]<1. || temperature[i]>limit || (temperature[i]>=limit && !failedFin(i)))
            throw std::invalid_argument("Invalid booster fin temperature.");
}

void Shield::inherit(const PartHealth& stack) {
    *this={};
    for (const auto& p:stack.nodes)
        if (p.kind==PartReading::Kind::module) temperature=p.temperature;
}

void Shield::advance(double dt,double flux,double ambient,double density) {
    if (failed || dt<=0.) return;
    auto power=[&](double t) {
        return flux+17.*std::sqrt(density/atmosphere::seaLevel)*(ambient-t)
               +emissivity*sigma*(fourth(ambient)-fourth(t));
    };
    // Heat the skin to pyrolysis, spend excess energy on ablation, then
    // heat the unprotected substrate if the coating runs out mid-step.
    const double mid=std::clamp(temperature+.5*dt*power(temperature)/capacity,
                                1.,ablator>0.?pyrolysis:limit);
    const double energy=dt*power(mid);
    const double excess=energy-capacity*std::max(0.,pyrolysis-temperature);
    const double loss=std::clamp(excess/latent,0.,ablator);
    ablator-=loss;
    temperature=std::clamp(temperature+(energy-latent*loss)/capacity,1.,ablator>0.?pyrolysis:limit);
    failed=temperature>=limit;
}

void Shield::write(StateWriter& out) const {
    out.number(temperature); out.number(ablator); out.flag(failed);
}
void Shield::read(StateReader& in) {
    temperature=in.number(); ablator=in.number(); failed=in.flag();
    if (temperature<1. || temperature>(ablator>0.?pyrolysis:limit) ||
        ablator<0. || ablator>fresh || failed!=(temperature>=limit))
        throw std::invalid_argument("Invalid heat shield.");
}
} // namespace solar
