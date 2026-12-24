#pragma once

#include "earth.hpp"
#include "damage.hpp"
#include <algorithm>
#include <chrono>

namespace solar {
namespace flightState { struct Private; }
// A separate Earth-relative exercise, starting at an instantaneous impulse
// from a low Earth orbit. SI units throughout, except for load in standard g.
struct EntryFlight {
    enum class Phase { ready, coast, entry, chute, landed, crashed };
    static constexpr std::array rates{1,2,4,8,16,32,64,128,256};
    static constexpr double targetPerigee=20000, entryHeight=120000;
    static constexpr double chuteHeight=2500, chuteSpeed=150, landingSpeed=10;

    explicit EntryFlight(perihelion::Tracer initialState);
    bool valid=false, paused=true;
    int rate=128; // simulated seconds per wall second
    Phase phase=Phase::ready;
    Maneuver burn{0,0,0,0};
    perihelion::Tracer state;
    Shield shield{};
    double epoch=0; // inertial seconds at the deorbit burn
    double load=0, peakLoad=0, dynamicPressure=0, peakQ=0;
    double heatRate=0, peakHeatRate=0, heatLoad=0; // W/m², W/m², J/m²
    double (*terrain)(perihelion::Vec3 unitUp)=nullptr; // signed elevation in m

    void launch(perihelion::Tracer postBurn);
    void advance(std::chrono::nanoseconds wallTime);
    bool done() const { return phase==Phase::landed || phase==Phase::crashed; }
    bool success() const { return phase==Phase::landed; }
    double altitude() const { return norm(state.position)-earthRadius; }
    double height() const { return done()?0.:std::max(0.,altitude()-surface(state.position)); }
    perihelion::Vec3 airVelocity() const { return state.velocity-earth::spin(state.position); }
    double speed() const { return norm(airVelocity()); }
    double radialSpeed() const; // outward positive
    double seconds() const { return t; }
    // Disposable RK4 sample at the display playhead, including substep time.
    EntryFlight displaySample() const;
    std::int64_t elapsedNs() const { return std::int64_t(t*1.e9+.5)+fraction; }
    double canopyFraction() const {
        return deployedAt<0?0:std::clamp((t-deployedAt)/25.,0.,1.);
    }

private:
    friend struct flightState::Private;
    std::int64_t fraction=0;
    double t=0, deployedAt=-1;
    void step(double duration);
    double surface(perihelion::Vec3 position,double ahead=0) const;
    void telemetry(double elapsed=0);
};
} // namespace solar
