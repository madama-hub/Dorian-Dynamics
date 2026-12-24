#include "orbital_flight.hpp"
#include "earth.hpp"
#include "spacecraft.hpp"
#include "world.hpp"

#include <numbers>

namespace viewer::orbitalFlight {
namespace {
using Ns=std::chrono::nanoseconds;
using Pilot=solar::OrbitControl;

// Keep the orbital clock continuous, splitting it only at the physical
// instants of a translation pulse. Pure rotations do not subdivide a
// gravitational integration step or alter the saved orbital trajectory.
void coast(Atlas::OrbitalView& view,Ns duration,bool replaying=false) {
    auto& time=view.time;
    const auto ns=std::clamp<std::int64_t>(duration.count(),0,86'400'000'000'000);
    if (!ns || time.finished() || time.run().flight()->landed()) return;
    std::int64_t elapsed=0;
    if (view.vehicle) {
        auto& p=view.pilot;
        const auto start=p.remainder;
        p.remainder=(start+ns)%Pilot::tick;
        const auto plane=time.run().flight()->orbit.inclinationTenths/10;
        auto terrain=[](perihelion::Vec3 up) { return world::height(solar::earthIndex,up); };
        for (auto next=Pilot::tick-start;p.booster.active() && next<=ns;next+=Pilot::tick)
            p.booster.advance(Pilot::tick*1.e-9,*view.vehicle,plane,terrain);
        solar::RocketBody body;
        double propellant=-1.;
        for (auto next=Pilot::tick-start;next<=ns;next+=Pilot::tick) {
            if (p.settled()) {
                p.clearOutput();
                break;
            }
            const bool movingFuel=p.slosh.active();
            if (p.jets.propellant!=propellant || movingFuel) {
                body=p.body(*view.vehicle,view.active);
                // Refresh once more on the first fully settled sample.
                propellant=movingFuel?-1.:p.jets.propellant;
            }
            const auto prior=p;
            const auto dv=p.step(body);
            // Replay runs the same hardware and liquid dynamics. The
            // accepted impulses are already in the trajectory history.
            if (replaying || dv==perihelion::Vec3{}) continue;
            time.advanceFlight(Ns(next-elapsed),view.fraction);
            elapsed=next;
            if (time.finished() || time.run().flight()->landed() || !time.pulse(dv)) {
                // A rejected impulse (e.g. event capacity reached) must
                // neither spend fuel nor leave a fictitious jet plume.
                p=prior;
                p.remainder=0;
                p.jets.translation={};
                p.clearOutput();
                view.paused=true;
                return;
            }
        }
    }
    time.advanceFlight(Ns(ns-elapsed),view.fraction);
}

void accept(Atlas& a) {
    history::park(a);
    auto& flight=*a.orbital;
    a.mapVehicle=std::move(flight.vehicle);
    a.mapStage=flight.active;
    if (a.mapVehicle) {
        a.mapPilot=flight.pilot;
        a.mapPilot->stick=a.mapPilot->jets.translation={};
    } else a.mapPilot.reset();
    a.time=std::move(flight.time);
    if (!a.time.paused()) a.time.toggle();
    a.orbital.reset();
    a.ground.reset();
    a.guides=true;
    spacecraft::focus(a);
}
}

solar::OrbitControl legacyPilot(const solar::Timeline& time,const solar::Rocket& vehicle,int active) {
    // Older files retained only the design. Reconstruct the old visible
    // local-horizontal attitude at this instant. Remaining fuel is unknown.
    using V=perihelion::Vec3;
    using Q=solar::Quaternion;
    solar::OrbitControl p;
    p.fuel=vehicle.fuel(active);
    if (!time.run().inFlight()) return p;
    const auto [r,v]=time.displayCraft();
    const V down=(-1./norm(r))*r;
    const V along=solar::rotation::cross(solar::rotation::cross(down,v),down);
    if (norm(along)<1.e-10) return p;
    const double azimuth=std::atan2(along.y,along.x);
    const double elevation=std::atan2(along.z,std::hypot(along.x,along.y));
    const auto forward=Q::fromRotation({0,0,azimuth})*Q::fromRotation({0,-elevation,0});
    const auto axis=forward.conjugate().rotate(down);
    p.attitude.orientation=(forward*Q::fromRotation({std::atan2(axis.z,axis.y),0,0})).normalized();
    return p;
}

bool insert(Atlas& a) {
    const auto& s=*a.ascent;
    if (!s.success()) return false;
    auto& o=a.orbital.emplace(a.time);
    if (a.tape.data) o.time.seekTicksExact(a.tape.data->launchTicks);
    if (!o.time.insertLaunch(s.state,s.worldSteps(),a.launchInclination,true)) {
        a.orbital.reset();
        return false;
    }
    o.vehicle=s.design;
    o.active=s.stage()-1;
    auto& p=o.pilot;
    p.jets=s.jets;
    p.booster=s.booster;
    p.attitude=s.attitude;
    p.slosh=s.slosh;
    p.fuel=s.fuel;
    p.sas=s.sas!=solar::Ascent::SAS::direct;
    const auto plane=solar::Quaternion::fromRotation({a.launchInclination*std::numbers::pi/180.,0,0});
    const auto spin=solar::Quaternion::fromRotation({0,0,solar::earth::omega*o.time.flightSeconds()});
    p.attitude.orientation=(spin*plane*s.attitude.orientation).normalized();
    p.attitude.omega=p.attitude.omega+
        p.attitude.orientation.conjugate().rotate({0,0,solar::earth::omega});
    o.provisional=true;
    o.startTime=o.time.flightSeconds()-s.seconds();
    o.rateIndex=s.rate;
    const auto remaining=s.coastRemainder();
    a.ascent.reset();
    history::inserted(a,remaining);
    coast(o,remaining);
    return true;
}

void resume(Atlas& a) {
    if (!a.time.run().inFlight() || a.time.run().flight()->landed()) return;
    auto& o=a.orbital.emplace(a.time);
    o.startTime=o.time.run().flight()->insertion*o.time.run().state().step_seconds();
    if (o.time.run().flight()->launched) {
        o.vehicle=a.mapVehicle;
        o.active=a.mapStage;
        if (o.vehicle) {
            a.launchInclination=o.time.run().flight()->orbit.inclinationTenths/10;
            a.boosterFocus=false;
            o.pilot=a.mapPilot?*a.mapPilot:legacyPilot(o.time,*o.vehicle,o.active);
            // Flight time has 8 units/ns and 225 units/world tick. Each
            // pilot sample is exactly 10^9 units. Reconcile both remainders
            // on an immediate return, preserving sub-tick impulse timing.
            constexpr auto cycle=solar::Timeline::ticksPerStep;
            static_assert(Pilot::tick*8==cycle);
            const auto used=(o.time.currentTicks()%cycle)*225%cycle;
            const auto fraction=(cycle+8*o.pilot.remainder-used)%cycle;
            if (fraction<225) o.fraction=fraction;
        }
    }
    if (!o.time.paused()) o.time.toggle();
    o.paused=a.time.paused();
    history::resume(a);
}

void beginEntry(Atlas& a) {
    const auto& t=a.orbital?a.orbital->time:a.time;
    auto& entry=a.entry.emplace(t.displayCraft());
    entry.epoch=t.flightSeconds();
    entry.terrain=[](perihelion::Vec3 up) { return world::height(solar::earthIndex,up); };
}

void advance(Atlas& a,std::chrono::nanoseconds elapsed,bool replaying) {
    auto& o=*a.orbital;
    if (o.paused || elapsed.count()<=0) return;
    coast(o,elapsed*o.rate(),replaying);
    if (o.time.finished() || o.time.run().flight()->landed()) o.paused=true;
}

void perform(Atlas& a, Action action) {
    auto& o=*a.orbital;
    switch (action) {
        case Action::exitGround: a.orbital.reset(); break;
        case Action::returnMission: beginEntry(a); break;
        case Action::planBurn: accept(a); a.perform(Action::planBurn); break;
        case Action::groundLaunch: case Action::keepOrbit: accept(a); break;
        case Action::faster: o.rateIndex=std::min(int(o.rates.size()-1),o.rateIndex+1); break;
        case Action::slower: o.rateIndex=std::max(0,o.rateIndex-1); break;
        case Action::play: o.paused=!o.paused; break;
        case Action::insertionTime:
            o.time.seekInsertion();
            o.fraction=0;
            o.pilot.remainder=0;
            o.pilot.clearOutput();
            o.paused=true;
            break;
        default: break;
    }
}

NSString* description(const Atlas& a) {
    const auto [r,v]=a.orbital->time.displayCraft();
    return [NSString stringWithFormat:@"Orbital flight, %.1f km, %.1f m/s, %d times speed",
            (norm(r)-solar::earthRadius)/1000,norm(v),a.orbital->rate()];
}
} // namespace viewer::orbitalFlight
