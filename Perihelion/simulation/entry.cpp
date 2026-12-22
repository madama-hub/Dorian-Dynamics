#include "entry.hpp"

namespace solar {
namespace {
using perihelion::Vec3;
using perihelion::Tracer;

constexpr std::int64_t tick=62'500'000; // 1/16 s in nanoseconds
constexpr double dt=1./16;
constexpr double standardGravity=9.80665;
// Synthetic capsule and canopy ballistic coefficients m/(Cd A), kg/m².
constexpr double capsuleBeta=300, canopyBeta=3.2, openingTime=25;

double dot(Vec3 a, Vec3 b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
double mu() { return initial[earthIndex].state.mu; }

double transferSpeed(double r) {
    const double rp=earthRadius+EntryFlight::targetPerigee;
    return std::sqrt(mu()*(2/r-2/(r+rp)));
}

double density(double radius) {
    // Idealized stationary air on a spherical, nonrotating Earth.
    return 1.225*std::exp(-std::max(0.,radius-earthRadius)/7200.);
}

double beta(double t,double deployedAt) {
    if (deployedAt<0) return capsuleBeta;
    const double u=std::clamp((t-deployedAt)/openingTime,0.,1.);
    // Increase effective area gradually to avoid instantaneous opening loads.
    return capsuleBeta*std::pow(canopyBeta/capsuleBeta,u);
}
} // namespace

EntryFlight::EntryFlight(Tracer initialState) : state(initialState) {
    const double r=norm(state.position), v=speed();
    if (!(r>=earthRadius+180000 && r<=earthRadius+2000000 && v*v<2*mu()/r)) return;
    const double radial=radialSpeed();
    const double transverse=norm(state.velocity-(radial/r)*state.position);
    // Remove radial motion. Setting the remaining transverse speed by
    // vis-viva makes this point the apogee of the new ellipse in vacuum.
    const double dv=transferSpeed(r)-transverse;
    if (!(dv<0 && dv>=-3000 && std::abs(radial)<=3000)) return;
    burn={0,dv,-radial,0};
    valid=true;
    telemetry();
}

double EntryFlight::radialSpeed() const {
    const double r=norm(state.position);
    return r>0?dot(state.position,state.velocity)/r:0.;
}

void EntryFlight::launch(Tracer postBurn) {
    if (!valid || phase!=Phase::ready) return;
    // Accept only the planned state at this exact burn location. This also
    // bounds the coast and prevents an unrelated trajectory running forever.
    const double r=norm(state.position);
    if (!(postBurn.position==state.position &&
          std::abs(norm(postBurn.velocity)-transferSpeed(r))<1e-5 &&
          std::abs(dot(postBurn.position,postBurn.velocity)/r)<1e-5)) return;
    state=postBurn;
    phase=Phase::coast;
    paused=false;
    telemetry();
}

void EntryFlight::telemetry() {
    dynamicPressure=.5*density(norm(state.position))*dot(state.velocity,state.velocity);
    load=dynamicPressure/(beta(t,deployedAt)*standardGravity);
    peakQ=std::max(peakQ,dynamicPressure);
    peakLoad=std::max(peakLoad,load);
}

void EntryFlight::step() {
    // Classical RK4 with drag opposite the full 3D air-relative velocity.
    auto acceleration=[&](Vec3 x, Vec3 v, double time) {
        const double r=norm(x);
        return (-mu()/(r*r*r))*x-(.5*density(r)*norm(v)/beta(time,deployedAt))*v;
    };
    const double h=altitude();
    const auto x=state.position, v=state.velocity;
    const auto a1=acceleration(x,v,t);
    const auto v2=v+(.5*dt)*a1, a2=acceleration(x+(.5*dt)*v,v2,t+.5*dt);
    const auto v3=v+(.5*dt)*a2, a3=acceleration(x+(.5*dt)*v2,v3,t+.5*dt);
    const auto v4=v+dt*a3, a4=acceleration(x+dt*v3,v4,t+dt);
    const auto dx=(dt/6)*(v+2*v2+2*v3+v4);
    const auto dv=(dt/6)*(a1+2*a2+2*a3+a4);
    const double nextHeight=norm(x+dx)-earthRadius;
    if (nextHeight<=0) {
        // Stop at first contact. The final velocity is the impact velocity.
        const double u=h/(h-nextHeight);
        const auto contact=x+u*dx;
        state={(earthRadius/norm(contact))*contact,v+u*dv};
        t+=u*dt;
        phase=phase==Phase::chute && speed()<=landingSpeed?Phase::landed:Phase::crashed;
        paused=true;
    } else {
        state={x+dx,v+dv};
        t+=dt;
        if (phase==Phase::coast && nextHeight<=entryHeight) {
            phase=Phase::entry;
            rate=std::min(rate,32);
        }
        if (phase==Phase::entry && nextHeight<=chuteHeight && speed()<=chuteSpeed) {
            phase=Phase::chute;
            deployedAt=t;
            rate=std::min(rate,16);
        }
        if (h>250 && nextHeight<=250) rate=std::min(rate,4);
        if (h>30 && nextHeight<=30) rate=1;
    }
    telemetry();
}

void EntryFlight::advance(std::chrono::nanoseconds wallTime) {
    if (paused || phase==Phase::ready || done()) return;
    auto remaining=wallTime.count();
    while (remaining>0 && !done()) {
        // A rate change mid-callback is effective from the next full step.
        const int scale=std::clamp(rate,rates.front(),rates.back());
        const auto charge=(tick-fraction+scale-1)/scale;
        if (remaining<charge) {
            fraction+=remaining*scale;
            break;
        }
        remaining-=charge;
        fraction+=charge*scale-tick;
        step();
    }
}
} // namespace solar
