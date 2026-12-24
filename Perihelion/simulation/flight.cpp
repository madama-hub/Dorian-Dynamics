#include "solar.hpp"
#include "earth.hpp"

#include <algorithm>
#include <numbers>
#include <stdexcept>

namespace solar {
perihelion::Vec3 launchFrame(perihelion::Vec3 v,double degrees) {
    const double angle=degrees*std::numbers::pi/180.;
    return {v.x,v.y*std::cos(angle)-v.z*std::sin(angle),v.y*std::sin(angle)+v.z*std::cos(angle)};
}

bool Orbit::valid() const {
    return altitudeKm>=200 && altitudeKm<=36000 && inclinationTenths>=0 && inclinationTenths<=1800;
}

perihelion::Tracer Orbit::insert() const {
    if (!valid() || initial[earthIndex].id!=399) throw std::invalid_argument("Invalid Earth insertion");
    return perihelion::circularOrbit(initial[earthIndex].state.mu,radius(),
                                      inclinationTenths*std::numbers::pi/1800.);
}

double Orbit::period() const {
    return 2*std::numbers::pi*radius()/norm(insert().velocity);
}

std::uint64_t Burn::ticks() const { return step*Timeline::ticksPerStep+fraction; }

void Flight::applyBurns(std::uint64_t step) {
    if (burns.empty() || burns.back().step<step || burns.front().step>step) return;
    auto it=std::lower_bound(burns.begin(),burns.end(),step,
        [](const Burn& b,std::uint64_t t) { return b.step<t; });
    for (;it!=burns.end() && it->step==step && !it->fraction;++it) {
        state.velocity=state.velocity+it->deltaV;
        state.position=state.position+it->shift;
    }
}

namespace {
using perihelion::Vec3;
using Ticks=Timeline::Ticks;

// RK4 drifts the gravity sources from the start of each sample. When an
// impulse splits a step, start the next segment at the same offset in that
// drift. Use relative coordinates to avoid adding metres to SSB distances.
perihelion::Tracer segment(perihelion::Tracer probe,const perihelion::Simulation& world,
                            double offset,double seconds,bool zonal) {
    if (seconds==0 || norm(probe.position)<=earthRadius) return probe;
    if (!offset) return coast(probe,world.bodies(),earthIndex,seconds,flightSubsteps,earthRadius,zonal?earth::figure:perihelion::ZonalGravity{});
    auto sources=world.bodies();
    const auto earth=sources[earthIndex];
    for (auto& b:sources)
        b.position=(b.position-earth.position)+offset*(b.velocity-earth.velocity);
    return coast(probe,sources,earthIndex,seconds,flightSubsteps,earthRadius,zonal?earth::figure:perihelion::ZonalGravity{});
}

auto after(const std::vector<Burn>& burns,Ticks time) {
    return std::upper_bound(burns.begin(),burns.end(),time,
        [](Ticks t,const Burn& b){return t<b.ticks();});
}

Vec3 cross(Vec3 a, Vec3 b) {
    return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};
}

bool impulse(Prediction& result, Maneuver m, double mu) {
    const auto& [r,v]=result.before;
    const auto h=cross(r,v);
    if (!(norm(h)>0 && norm(r)>earthRadius)) return false;
    const auto outward=(1/norm(r))*r;
    const auto normal=(1/norm(h))*h;
    const auto forward=cross(normal,outward);
    result.deltaV=m.prograde*forward+m.radial*outward+m.normal*normal;
    result.after={r,v+result.deltaV};
    const auto speed=norm(result.after.velocity);
    if (!(speed<1e6) || result.after.velocity==v) return false;

    // At fixed radius a change in speed changes specific orbital energy.
    // The eccentricity vector gives periapsis even for unbound trajectories.
    const auto momentum=cross(r,result.after.velocity);
    const auto eccentricity=norm((1/mu)*cross(result.after.velocity,momentum)-outward);
    const double p=norm(momentum)*norm(momentum)/mu;
    const double periapsis=p/(1+eccentricity);
    result.perigeeKm=(periapsis-earthRadius)/1000;
    const double inverseA=2/norm(r)-speed*speed/mu;
    result.escape=inverseA<=0;
    if (!result.escape) {
        const double a=1/inverseA;
        result.apogeeKm=(2*a-periapsis-earthRadius)/1000;
        result.periodSeconds=2*std::numbers::pi*a*std::sqrt(a/mu);
    }
    return true;
}
} // namespace

perihelion::Tracer Flight::sample(const perihelion::Simulation& world,Ticks through,Ticks cutoff) const {
    constexpr auto full=Timeline::ticksPerStep;
    const auto dt=world.step_seconds();
    auto seconds=[&](Ticks t){return t==full?dt:dt*double(t)/full;};
    auto probe=state;
    Ticks cursor=0;
    if (!burns.empty() && burns.back().step>=world.steps() && burns.front().step<=world.steps()) {
        // Whole-step events already belong to state. Never consume events
        // at the far boundary before its pre-impulse checkpoint is written.
        auto it=after(burns,world.steps()*full);
        for (;it!=burns.end() && it->step==world.steps() &&
             it->fraction<=through && it->fraction<=cutoff;++it) {
            probe=segment(probe,world,seconds(cursor),seconds(it->fraction-cursor),zonal);
            if (norm(probe.position)<=earthRadius) return probe;
            probe.velocity=probe.velocity+it->deltaV;
            probe.position=probe.position+it->shift;
            cursor=it->fraction;
        }
    }
    return segment(probe,world,seconds(cursor),seconds(through-cursor),zonal);
}

namespace {
CoastArc trace(perihelion::Simulation world,perihelion::Tracer probe,
               const Flight* history,Timeline::Ticks fraction) {
    CoastArc result;
    const auto dt=world.step_seconds(),mu=world.bodies()[earthIndex].mu;
    const auto r=norm(probe.position),v=norm(probe.velocity);
    if (r<=earthRadius) return result;
    // Use the osculating period only to bound work. Never close the line
    // artificially or force either apsis to lie on a fitted ellipse.
    const double invA=2/r-v*v/mu;
    const double duration=invA>0?std::min(double(day),2*std::numbers::pi/
        std::sqrt(mu*invA*invA*invA)):double(day);
    const auto n=std::min<unsigned>(Timeline::perDay,
        unsigned(std::ceil(duration/dt+double(fraction)/Timeline::ticksPerStep)));
    result.path.reserve(n+1);
    result.path.push_back(probe.position);
    double previous=r;
    for (unsigned i=0;i<n;++i) {
        // Resume from the authoritative pre-fraction anchor. Restarting RK4
        // at the displayed state would introduce an extra step subdivision.
        if (i==0 && history && fraction)
            probe=history->sample(world,Timeline::ticksPerStep,fraction);
        else probe=segment(probe,world,0,dt,!history || history->zonal);
        world.step();
        const auto radius=norm(probe.position);
        if (i>0) {
            const double last=norm(result.path[i-1]);
            if (previous>last && previous>=radius && !result.ap) result.ap=result.path.back();
            if (previous<last && previous<=radius && !result.pe) result.pe=result.path.back();
        }
        result.path.push_back(probe.position);
        previous=radius;
        if (radius<=earthRadius) { result.impact=true; break; }
    }
    return result;
}
}

CoastArc coastArc(perihelion::Tracer state,const perihelion::Bodies& bodies) {
    return trace(perihelion::Simulation(bodies,double(day)/Timeline::perDay),state,nullptr,0);
}

CoastArc Timeline::forecast() const {
    if (!run_.inFlight() || run_.flight_->landed()) return {};
    return trace(run_.current_,displayCraft(),&*run_.flight_,now_%ticksPerStep);
}

void Timeline::branchFlight() {
    const auto step=run_.current_.steps();
    auto& flight=*run_.flight_;
    flight.burns.erase(after(flight.burns,now_),flight.burns.end());
    flight.checkpoints.resize(1+step/perDay-flight.insertion/perDay);
    run_.daily_.resize(1+step/perDay);
    latest_=now_;
}

bool Timeline::pulse(Vec3 dv,Vec3 shift) {
    if (!run_.inFlight() || !((norm(dv)>0 || norm(shift)>0) && norm(shift)<=200 && norm(dv)<=3000*std::sqrt(3.)+1e-8)) return false;
    auto& flight=*run_.flight_;
    if (flight.burns.size()>=maxBurns && flight.burns.back().ticks()<=now_) return false;
    const auto before=displayCraft();
    const auto velocity=before.velocity+dv;
    if (!(norm(before.position+shift)>earthRadius && norm(velocity)<1e6) ||
        (velocity==before.velocity && before.position+shift==before.position))
        return false;
    branchFlight();
    const auto fraction=now_%ticksPerStep;
    flight.burns.push_back({run_.current_.steps(),dv,fraction,shift});
    if (!fraction) flight.state={before.position+shift,velocity};
    return true;
}

Timeline::Ticks Timeline::planningFraction() const {
    // Keep the existing whole-step planner unless rounding down would
    // place a new maneuver before an impulse the pilot already fired.
    const auto& events=run_.flight_->burns;
    const auto next=after(events,now_);
    if (next==events.begin()) return 0;
    const auto& last=*(next-1);
    return last.step==run_.current_.steps() && last.fraction?now_%ticksPerStep:0;
}

std::optional<perihelion::Tracer> burnNow(perihelion::Tracer before, Maneuver burn) {
    Prediction trial;
    trial.before=before;
    if (burn.delaySteps!=0 || !impulse(trial,burn,initial[earthIndex].state.mu)) return {};
    return trial.after;
}

Prediction Timeline::predict(Maneuver m) const {
    Prediction result;
    if (!run_.inFlight() || run_.flight_->landed() || m.delaySteps<0 ||
        m.delaySteps>int(perDay) || !(std::abs(m.prograde)<=3000 &&
        std::abs(m.radial)<=3000 && std::abs(m.normal)<=3000)) return result;

    const auto step=run_.current_.steps();
    const auto& burns=run_.flight_->burns;
    if (step+m.delaySteps>limit/ticksPerStep ||
        (burns.size()>=maxBurns && burns.back().ticks()<=now_)) return result;

    // Fork only the current ten-body state and tracer. A new plan replaces
    // all later events, so the approach is a free coast from the playhead.
    auto world=run_.current_;
    const auto part=planningFraction();
    auto probe=part?displayCraft():run_.flight_->state;
    if (norm(probe.position)<=earthRadius) return result;
    const auto dt=world.step_seconds();
    result.approach.reserve(1+m.delaySteps);
    result.approach.push_back(probe.position);
    for (int i=0;i<m.delaySteps;++i) {
        probe=i==0 && part?run_.flight_->sample(world,ticksPerStep,part):segment(probe,world,0,dt,run_.flight_->zonal);
        world.step();
        result.approach.push_back(probe.position);
        if (norm(probe.position)<=earthRadius) {
            result.impact=true;
            return result;
        }
    }
    result.before=probe;
    if (!impulse(result,m,world.bodies()[earthIndex].mu)) return result;
    probe=result.after;
    const double horizon=result.escape ? double(day) : std::min(double(day),result.periodSeconds);
    result.path.reserve(1+std::size_t(std::ceil(horizon/dt)));
    result.path.push_back(probe.position);
    auto cursor=m.delaySteps?Ticks{0}:part;
    for (double t=0;t<horizon;) {
        // Match the exact tick interval arithmetic used in Flight::sample.
        // Subtracting two rounded seconds values can differ by one ulp.
        const double offset=dt*double(cursor)/ticksPerStep;
        const double remaining=cursor?dt*double(ticksPerStep-cursor)/ticksPerStep:dt;
        const double seconds=std::min(remaining,horizon-t);
        probe=segment(probe,world,offset,seconds,run_.flight_->zonal);
        if (seconds==remaining) world.step();
        t+=seconds;
        cursor=0;
        result.path.push_back(probe.position);
        if (norm(probe.position)<=earthRadius) {
            result.impact=true;
            break;
        }
    }
    result.valid=true;
    return result;
}

std::optional<Maneuver> Timeline::circularizeAtApsis(bool apogee) const {
    if (!run_.inFlight() || run_.flight_->landed()) return {};
    auto world=run_.current_;
    const auto part=planningFraction();
    auto state=part?displayCraft():run_.flight_->state;
    if (norm(state.position)<=earthRadius) return {};
    const auto mu=world.bodies()[earthIndex].mu;
    auto radial=[](const perihelion::Tracer& s) {
        const auto& [r,v]=s;
        return (r.x*v.x+r.y*v.y+r.z*v.z)/norm(r);
    };
    const auto limitSteps=std::min<Ticks>(perDay,limit/ticksPerStep-world.steps());
    // An apsis reverses radial velocity. Choose the closer of the two
    // whole world samples and explicitly remove its residual radial speed.
    for (int k=1;k<=int(limitSteps);++k) {
        const auto previous=state;
        state=k==1 && part?run_.flight_->sample(world,ticksPerStep,part):
                            segment(state,world,0,world.step_seconds(),run_.flight_->zonal);
        if (norm(state.position)<=earthRadius) break;
        const double a=radial(previous), b=radial(state);
        if (apogee ? a>=0 && b<0 : a<=0 && b>0) {
            const bool earlier=std::abs(a)<std::abs(b);
            const auto& node=earlier?previous:state;
            const double r=norm(node.position), vr=radial(node);
            const double vt=norm(cross(node.position,node.velocity))/r;
            const double dv=std::sqrt(mu/r)-vt;
            if (std::abs(dv)>3000 || std::abs(vr)>3000 || std::hypot(dv,vr)<.01) return {};
            return Maneuver{k-int(earlier),dv,-vr,0};
        }
        world.step();
    }
    return {};
}

bool Timeline::execute(Maneuver maneuver) {
    const auto trial=predict(maneuver);
    if (!trial.valid) return false;

    if (!maneuver.delaySteps && planningFraction()) {
        if (!pulse(trial.deltaV)) return false;
        paused_=true;
        reverse_=false;
        return true;
    }
    auto& flight=*run_.flight_;
    const auto step=run_.current_.steps();
    branchFlight();

    // First generate any intervening checkpoints. The new event must be
    // applied once after arrival, including on an insertion or day boundary.
    const auto target=step+maneuver.delaySteps;
    run_.advanceTo(target);
    flight.burns.push_back({target,trial.deltaV});
    flight.state.velocity=flight.state.velocity+trial.deltaV;
    now_=latest_=target*ticksPerStep;
    paused_=true;
    reverse_=false;
    return true;
}
} // namespace solar
