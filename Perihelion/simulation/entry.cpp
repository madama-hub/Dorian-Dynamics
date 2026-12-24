#include "entry.hpp"
#include "atmosphere.hpp"

namespace solar {
namespace {
using perihelion::Vec3;
using perihelion::Tracer;

constexpr std::int64_t tick=62'500'000; // 1/16 s in nanoseconds
constexpr double standardGravity=9.80665;
// Synthetic capsule and canopy ballistic coefficients m/(Cd A), kg/m².
constexpr double capsuleBeta=300, canopyBeta=3.2, openingTime=25;

double dot(Vec3 a, Vec3 b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
double mu() { return initial[earthIndex].state.mu; }

double transferSpeed(double r) {
    const double rp=earthRadius+EntryFlight::targetPerigee;
    return std::sqrt(mu()*(2/r-2/(r+rp)));
}

double beta(double t,double deployedAt,const Shield& shield) {
    // Unit capsule Cd, projected area equal to the ablating reference area.
    // Keep the parachute area schedule fixed as mass is lost.
    const double betaNow=capsuleBeta+(shield.ablator-Shield::fresh);
    if (deployedAt<0) return betaNow;
    const double u=std::clamp((t-deployedAt)/openingTime,0.,1.);
    // Increase effective area gradually to avoid instantaneous opening loads.
    return betaNow*std::pow(canopyBeta/capsuleBeta,u);
}
} // namespace

EntryFlight::EntryFlight(Tracer initialState) : state(initialState) {
    const double r=norm(state.position), v=norm(state.velocity);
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

double EntryFlight::surface(Vec3 position,double ahead) const {
    if (!terrain) return 0.;
    const auto elevation=terrain(earth::rotate((1/norm(position))*position,-(epoch+t+ahead)));
    return std::isfinite(elevation) ? elevation : 0.;
}

void EntryFlight::telemetry(double elapsed) {
    dynamicPressure=atmosphere::pressure(altitude(),speed());
    const double flux=atmosphere::heating(altitude(),speed(),1.5);
    const double mean=.5*(heatRate+flux);
    const auto air=atmosphere::sample(altitude());
    shield.advance(elapsed,mean,air.temperature,air.density);
    heatLoad+=mean*elapsed;
    heatRate=flux;
    peakHeatRate=std::max(peakHeatRate,heatRate);
    load=dynamicPressure/(beta(t,deployedAt,shield)*standardGravity);
    peakQ=std::max(peakQ,dynamicPressure);
    peakLoad=std::max(peakLoad,load);
}

EntryFlight EntryFlight::displaySample() const {
    auto sample=*this;
    if (fraction && phase!=Phase::ready && !done()) {
        sample.fraction=0;
        sample.step(fraction*1.e-9);
    }
    return sample;
}

void EntryFlight::step(double dt) {
    // Classical RK4 with drag opposite the full 3D air-relative velocity.
    auto acceleration=[&](Vec3 x, Vec3 v, double time) {
        const double r=norm(x);
        return earth::gravity(x)+atmosphere::drag(r-earthRadius,v-earth::spin(x),beta(time,deployedAt,shield));
    };
    const double oldTime=t, h=height();
    const auto x=state.position, v=state.velocity;
    const auto a1=acceleration(x,v,t);
    const auto v2=v+(.5*dt)*a1, a2=acceleration(x+(.5*dt)*v,v2,t+.5*dt);
    const auto v3=v+(.5*dt)*a2, a3=acceleration(x+(.5*dt)*v2,v3,t+.5*dt);
    const auto v4=v+dt*a3, a4=acceleration(x+dt*v3,v4,t+dt);
    const auto dx=(dt/6)*(v+2*v2+2*v3+v4);
    const auto dv=(dt/6)*(a1+2*a2+2*a3+a4);
    const double radialAltitude=norm(x+dx)-earthRadius;
    const double nextHeight=radialAltitude-surface(x+dx,dt);
    if (nextHeight<=0) {
        // Bisect the crossing along this short RK4 segment. Resample terrain
        // at each candidate direction rather than assuming a flat landing site.
        double lo=0,hi=1;
        for (int i=0;i<24;++i) {
            const double mid=.5*(lo+hi);
            const auto candidate=x+mid*dx;
            if (norm(candidate)>earthRadius+surface(candidate,mid*dt)) lo=mid;
            else hi=mid;
        }
        const double u=.5*(lo+hi);
        const auto contact=x+u*dx;
        state={((earthRadius+surface(contact,u*dt))/norm(contact))*contact,v+u*dv};
        t+=u*dt;
        phase=phase==Phase::chute && speed()<=landingSpeed?Phase::landed:Phase::crashed;
        paused=true;
    } else {
        state={x+dx,v+dv};
        t+=dt;
        if (phase==Phase::coast && radialAltitude<=entryHeight) {
            phase=Phase::entry;
            rate=std::min(rate,32);
        }
        if (!shield.failed && phase==Phase::entry && nextHeight<=chuteHeight && speed()<=chuteSpeed) {
            phase=Phase::chute;
            deployedAt=t;
            rate=std::min(rate,16);
        }
        if (h>250 && nextHeight<=250) rate=std::min(rate,4);
        if (h>30 && nextHeight<=30) rate=1;
    }
    telemetry(t-oldTime);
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
        step(tick*1.e-9);
    }
}
} // namespace solar
