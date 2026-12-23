#include "solar.hpp"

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

void Flight::applyBurns(std::uint64_t step) {
    if (burns.empty() || burns.back().step<step || burns.front().step>step) return;
    auto it=std::lower_bound(burns.begin(),burns.end(),step,
        [](const Burn& b,std::uint64_t t) { return b.step<t; });
    for (;it!=burns.end() && it->step==step;++it)
        state.velocity=state.velocity+it->deltaV;
}

namespace {
using perihelion::Vec3;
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
        (burns.size()>=maxBurns && burns.back().step<=step)) return result;

    // Fork only the current ten-body state and tracer. A new plan replaces
    // all later events, so the approach is a free coast from the playhead.
    auto world=run_.current_;
    auto probe=run_.flight_->state;
    const auto dt=world.step_seconds();
    auto advanceTrial=[&](double seconds) {
        probe=coast(probe,world.bodies(),earthIndex,seconds,flightSubsteps,earthRadius);
        if (seconds==dt) world.step();
    };
    result.approach.reserve(1+m.delaySteps);
    result.approach.push_back(probe.position);
    for (int i=0;i<m.delaySteps;++i) {
        advanceTrial(dt);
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
    for (double t=0;t<horizon;t+=dt) {
        advanceTrial(std::min(dt,horizon-t));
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
    auto state=run_.flight_->state;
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
        state=coast(state,world.bodies(),earthIndex,world.step_seconds(),flightSubsteps,earthRadius);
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

    auto& flight=*run_.flight_;
    const auto step=run_.current_.steps();
    while (!flight.burns.empty() && flight.burns.back().step>step)
        flight.burns.pop_back();
    flight.checkpoints.resize(1+step/perDay-flight.insertion/perDay);
    run_.daily_.resize(1+step/perDay);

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
