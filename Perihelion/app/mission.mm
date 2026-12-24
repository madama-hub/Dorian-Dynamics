#include "mission.hpp"
#include "fleet.hpp"
#include "cockpit.hpp"
#include "landscape.hpp"
#include "orbital_flight.hpp"
#include "world.hpp"
#include "lab.hpp"
#include "atmosphere.hpp"

#include <numbers>

namespace viewer::missionView {

namespace {
using Up=solar::Ascent::Phase;
using SAS=solar::Ascent::SAS;
using Down=solar::EntryFlight::Phase;
NSString* partName(const solar::Fragment& piece) {
    using K=solar::Fragment::Kind;
    switch (piece.kind) {
        case K::spent: return [NSString stringWithFormat:@"Spent stage %d",piece.stage+1];
        case K::attachment: return [NSString stringWithFormat:@"Part %d.%d",piece.group+1,piece.copy+1];
        case K::engines: return @"Engine cluster";
        case K::upper: return @"Upper stack";
        case K::core: return @"Broken core";
    }
}

struct Presentation {
    bool ready, done, success, paused;
    int rate;
    double seconds, altitude, speed, vertical, pressure, load, peakQ;
    NSString* phase;
};

Presentation read(const Atlas& a) {
    if (a.ascent) {
        const auto& f=*a.ascent;
        NSString* name=@[@"On the pad",@"First stage",@"Upper stage",@"Coast to apogee",@"Orbit achieved",@"Ascent failed"][int(f.phase)];
        if (f.phase==Up::booster || f.phase==Up::upper)
            name=f.waiting?@"Coasting  ·  Stage empty":[NSString stringWithFormat:@"Stage %d of %zu",f.stage(),f.design.stages.size()];
        if (const auto* part=a.followedPiece()) {
            const auto v=part->state.velocity,r=part->state.position;
            const double vertical=(r.x*v.x+r.y*v.y+r.z*v.z)/norm(r);
            return {false,f.done(),f.success(),f.paused,f.rates[f.rate],f.seconds()+f.debris.elapsed,
                    part->altitude(),part->speed(),vertical,solar::atmosphere::pressure(part->altitude(),part->speed()),
                    0,0,partName(*part)};
        }
        return {f.phase==Up::ready,f.done(),f.success(),f.paused,f.rates[f.rate],f.seconds()+f.debris.elapsed,f.altitude(),
                f.speed(),f.radialSpeed(),f.dynamicPressure,f.load,f.peakQ,name};
    }
    const auto& f=*a.entry;
    NSString* name=@[@"Deorbit plan",@"Coast to entry",@"Atmospheric entry",@"Parachute descent",@"Touchdown",@"Hard landing"][int(f.phase)];
    return {f.phase==Down::ready,f.done(),f.success(),f.paused,f.rate,f.seconds(),f.height(),
            f.speed(),f.radialSpeed(),f.dynamicPressure,f.load,f.peakQ,name};
}

bool allowed(const Atlas& a) {
    const auto& clock=a.orbital?a.orbital->time:a.time;
    const auto remaining=solar::Timeline::limit/solar::Timeline::ticksPerStep-clock.run().state().steps();
    if (a.ascent) return a.ascent->done() ? remaining>=a.ascent->worldSteps() : remaining>=128;
    return a.entry->valid && remaining>=solar::Timeline::perDay;
}

} // namespace

void draw(const Atlas& a, NSSize size, Action hovered) {
    landscape::draw(a,size);
    cockpit::draw(a,size,hovered);
}

Action pick(const Atlas& a, NSPoint point, NSSize size) {
    return cockpit::pick(a,point,size);
}

void advance(Atlas& a, std::chrono::nanoseconds elapsed) {
    history::advance(a,elapsed);
}

void practiceRecovery(Atlas& a) {
    // Startup shortcut only. Fly the stock mission through the ordinary
    // recorder, keeping every earlier phase available in the scrubber.
    if (a.editing()) return;
    a.perform(Action::orbitMission);
    if (!a.ascent || !a.ascent->recovery) return;
    a.ascent->rate=0;
    a.perform(Action::groundLaunch);
    advance(a,std::chrono::seconds(490));
    if (a.recoveryStage()) a.perform(Action::switchStage);
    if (a.ascent && !a.ascent->paused) a.perform(Action::play);
}

void integrate(Atlas& a, std::chrono::nanoseconds elapsed) {
    if (a.ascent) {
        const bool failed=a.ascent->done();
        a.ascent->advance(elapsed);
        if (a.ascent->success()) {
            const bool focus=a.pilotingBooster();
            a.resetInstruments();
            a.boosterFocus=focus;
            orbitalFlight::insert(a);
        }
        else if (a.ascent->done() && !failed) {
            a.debrisFocus=-1;
            a.cinematic=false;
        }
    } else if (a.entry) {
        a.entry->advance(elapsed);
        if (a.entry->done()) a.cinematic=false;
    }
    else if (a.orbital) orbitalFlight::advance(a,elapsed);
}

void perform(Atlas& a, Action action) {
    if (a.orbital && !a.entry) return orbitalFlight::perform(a,action);
    if (action==Action::reset) a.cinematic=false;
    // Surface missions are provisional. Back restores the exact original
    // orbit and playhead, even after a complete ascent or descent.
    if (action==Action::exitGround) {
        a.resetInstruments();
        a.entry.reset();
        a.ascent.reset();
        return;
    }
    const auto p=read(a);
    if (a.ascent && action==Action::cycleDebris) {
        const auto& d=a.ascent->debris;
        if (!d.pieces.empty()) {
            const int count=int(d.pieces.size());
            const int current=a.debrisFocus<0?d.coreIndex():a.debrisFocus;
            a.debrisFocus=d.broken()?(current+1)%count:current+1<count?current+1:-1;
        }
        return;
    }
    if (a.ascent && action==Action::cycleSas && !p.done) {
        auto& f=*a.ascent;
        f.setSAS(f.autopilot?SAS::hold:f.sas==SAS::hold?SAS::prograde:f.sas==SAS::prograde?SAS::free:
                 f.sas==SAS::free?SAS::direct:SAS::hold);
        return;
    }
    if (a.ascent && action==Action::centerStick) {
        auto& f=*a.ascent;
        if (f.sas==SAS::free || f.sas==SAS::direct) f.setSAS(f.sas);
        return;
    }
    if (a.ascent && p.ready && action==Action::groundAuto) {
        a.ascent->setAutopilot(!a.ascent->autopilot);
        return;
    }
    if (a.ascent && action==Action::toggleGimbal) {
        a.ascent->setGimbal(!a.ascent->gimbalEnabled);
        return;
    }
    if (a.ascent && action==Action::separate) {
        a.ascent->separate();
        return;
    }
    if (a.ascent && p.ready && (action==Action::bankLeft || action==Action::bankRight)) {
        a.launchInclination=std::clamp(a.launchInclination+(action==Action::bankLeft?-5:5),0,180);
        return;
    }
    if (a.ascent && !p.ready && !p.done) {
        auto& f=*a.ascent;
        switch (action) {
            case Action::steerLeft:  return f.adjust(0,-2);
            case Action::steerRight: return f.adjust(0,2);
            case Action::bankLeft:   return f.adjust(0,0,-2);
            case Action::bankRight:  return f.adjust(0,0,2);
            case Action::rollLeft:   return f.adjust(0,0,0,-5);
            case Action::rollRight:  return f.adjust(0,0,0,5);
            case Action::throttleUp: return f.adjust(.05,0);
            case Action::throttleDown: return f.adjust(-.05,0);
            case Action::groundAuto: return f.setAutopilot(!f.autopilot);
            case Action::abortAscent: return f.abort();
            default: break;
        }
    }
    if (action==Action::reset) {
        a.resetInstruments();
        if (a.ascent) a.ascent.emplace(a.design);
        else orbitalFlight::beginEntry(a);
        return;
    }
    if (action==Action::slower || action==Action::faster) {
        const int sign=action==Action::faster?1:-1;
        if (a.ascent) {
            auto& f=*a.ascent;
            f.rate=std::clamp(f.rate+sign,0,int(f.rates.size()-1));
        } else {
            auto& f=*a.entry;
            f.rate=std::clamp(sign==1?f.rate*2:f.rate/2,f.rates.front(),f.rates.back());
        }
        return;
    }
    if (action==Action::play && !p.ready && (!p.done || a.debrisRunning())) {
        if (a.ascent) a.ascent->paused=!p.paused;
        else a.entry->paused=!p.paused;
        return;
    }
    if (action!=Action::groundLaunch || !allowed(a)) return;
    if (p.ready) {
        if (a.ascent) {
            fleet::prepareLaunch(a);
            a.ascent->planeDegrees=a.launchInclination;
            a.ascent->terrain=[](perihelion::Vec3 up) { return world::height(solar::earthIndex,up); };
            a.ascent->launch();
        } else {
            const auto state=solar::burnNow(a.entry->state,a.entry->burn);
            if (state) a.entry->launch(*state);
        }
    } else if (p.done && a.ascent) {
        if (!p.success) { a.resetInstruments(); a.ascent.emplace(a.design); return; }
        if (orbitalFlight::insert(a)) orbitalFlight::perform(a,Action::keepOrbit);
    } else if (p.done && a.entry) {
        auto& world=a.orbital?a.orbital->time:a.time;
        if (!world.finishReturn(p.seconds)) return;
        a.retainStation();
        if (a.orbital) a.time=std::move(a.orbital->time);
        a.orbital.reset();
        a.mapVehicle.reset();
        a.mapPilot.reset();
        a.shipId=0;
        a.kept={};
        a.ground.reset();
        a.entry.reset();
        a.perform(Action::lunar);
    }
}

NSString* description(const Atlas& a) {
    if (a.pilotingBooster()) {
        const auto& b=*a.recoveryStage();
        return [NSString stringWithFormat:@"Booster, %.1f metres above terrain, vertical %.1f m/s, %.0f kg fuel, %@",
            b.clearance(),b.radialSpeed(),b.fuel,b.done()?(b.success()?@"landed":@"crashed"):b.automatic?@"guided":@"manual"];
    }
    if (a.orbital && !a.entry) return orbitalFlight::description(a);
    const auto p=read(a);
    return [NSString stringWithFormat:@"%@, %@, altitude %.1f m, speed %.1f m/s, %.1f seconds, %d times speed",
            a.ascent?@"Launch":@"Return",p.phase,p.altitude,p.speed,p.seconds,p.rate];
}
} // namespace viewer::missionView
