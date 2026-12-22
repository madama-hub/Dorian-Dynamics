#include "ascent.hpp"
#include "solar.hpp"

#include <algorithm>
#include <numbers>

namespace solar {
namespace {
using perihelion::Vec3;
static_assert(Ascent::stepsPerWorld*Timeline::perDay==Ascent::hz*day);
constexpr double dt=1./Ascent::hz;
constexpr double firstThrust=6e6, secondThrust=1.15e6; // N
constexpr double firstExhaust=3000, secondExhaust=3550; // m/s
constexpr double firstTime=Ascent::boosterFuel*firstExhaust/firstThrust;
constexpr double g0=9.81, turn=71.; // m/s², degrees

Vec3 tangent(Vec3 up) { return {-up.y,up.x,0}; }
double dot(Vec3 a, Vec3 b) { return a.x*b.x+a.y*b.y; }
double density(double h) {
    // Illustrative exponential atmosphere at rest in these axes, kg/m³.
    return 1.225*std::exp(-std::max(0.,h)/7800.);
}
double pitch(double t) {
    if (t<=firstTime) return turn*std::clamp((t-12)/(firstTime-12),0.,1.);
    return turn+(90.-turn)*std::min(1.,(t-firstTime)/180.);
}

// Specific force is what an onboard accelerometer measures. Gravity
// contributes to the trajectory, but drops out of the measured g load.
Vec3 specificForce(Vec3 r, Vec3 v, double mass, double thrust, double degrees) {
    const auto up=(1/norm(r))*r;
    const auto angle=degrees*std::numbers::pi/180.;
    const auto direction=std::cos(angle)*up+std::sin(angle)*tangent(up);
    constexpr double cdArea=9.; // drag coefficient times area in m²
    const auto drag=(.5*density(norm(r)-earthRadius)*cdArea*norm(v))*v;
    return (1/mass)*(thrust*direction-drag);
}
Vec3 gravity(Vec3 position) {
    const auto r=norm(position);
    return (-initial[earthIndex].state.mu/(r*r*r))*position;
}
} // namespace

double Ascent::radialSpeed() const {
    return dot(state.position,state.velocity)/norm(state.position);
}

void Ascent::launch() {
    if (phase!=Phase::ready) return;
    phase=Phase::booster;
    paused=false;
    thrust=firstThrust;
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
    const double exhaust=separated ? secondExhaust : firstExhaust;
    const double demand=phase==Phase::booster ? firstThrust :
        phase==Phase::upper ? std::min(secondThrust,4*g0*m) : 0.;
    thrust=std::min(demand,fuel*exhaust/dt);
    const double used=thrust*dt/exhaust;
    // Explicit midpoint for position, velocity and the decreasing burn mass.
    const auto acceleration=gravity(r)+specificForce(r,v,m,thrust,pitch(seconds()));
    const auto midR=r+(.5*dt)*v, midV=v+(.5*dt)*acceleration;
    tilt=pitch(seconds()+.5*dt);
    const auto force=specificForce(midR,midV,m-.5*used,thrust,tilt);
    r=r+dt*midV;
    v=v+dt*(gravity(midR)+force);
    fuel=std::max(0.,fuel-used);
    ++steps;
    peakLoad=std::max(peakLoad,norm(force)/g0);
    dynamicPressure=.5*density(altitude())*dot(v,v);
    peakQ=std::max(peakQ,dynamicPressure);

    const auto radius=norm(r);
    const auto transverse=dot(tangent((1/radius)*r),v);
    const auto mu=initial[earthIndex].state.mu;
    if (altitude()<=0 || seconds()>=3600 || fuel<=0) {
        phase=Phase::failed;
        thrust=0;
    } else if (phase==Phase::booster && fuel<=upperFuel) {
        separated=true; // discard dry mass at unchanged position and velocity
        phase=Phase::upper;
        thrust=secondThrust;
    } else if (phase==Phase::upper && transverse>=.982*std::sqrt(mu/radius)) {
        phase=Phase::coast;
        thrust=0;
    } else if (phase==Phase::coast && steps%stepsPerWorld==0) {
        // Choose the closest solar tick to apogee using the local radial
        // deceleration. The insertion impulse also cancels residual climb.
        const auto deceleration=mu/(radius*radius)-transverse*transverse/radius;
        if (radialSpeed()<=.5*stepsPerWorld*dt*deceleration) circularize();
    }
    load=norm(specificForce(r,v,mass(),thrust,tilt))/g0;
    if (steps%hz==0 || done()) path.push_back(r);
}

void Ascent::circularize() {
    const auto radius=norm(state.position);
    const auto direction=tangent((1/radius)*state.position);
    const auto target=std::sqrt(initial[earthIndex].state.mu/radius)*direction;
    const auto impulse=target-state.velocity;
    const auto dv=norm(impulse);
    const auto needed=-mass()*std::expm1(-dv/secondExhaust);
    if (needed>fuel || dv>500 || altitude()<200000 || altitude()>500000) {
        phase=Phase::failed;
        return;
    }
    fuel-=needed;
    insertionDv=dv;
    state.velocity=state.velocity+impulse;
    phase=Phase::orbit;
}
} // namespace solar
