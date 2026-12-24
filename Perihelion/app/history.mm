#include "history.hpp"
#include "checkpoint.hpp"
#include "ground.hpp"
#include "mission.hpp"
#include "orbital_flight.hpp"
#include "tracking.hpp"
#include "station.hpp"
#include <algorithm>
#include <stdexcept>

namespace viewer::history {
namespace {
using Ns=std::chrono::nanoseconds;

Kind kind(const Atlas& a) {
    if (a.plane) return Kind::plane;
    if (a.ascent) return Kind::ascent;
    if (a.entry) return Kind::entry;
    if (a.orbital) return Kind::orbit;
    if (a.ground) return Kind::ground;
    return Kind::none;
}

int scale(const Atlas& a) {
    if (a.plane) return int(4*a.plane->rates[a.plane->rate]);
    if (a.ascent) return 4*a.ascent->rates[a.ascent->rate];
    if (a.entry) return 4*a.entry->rate;
    if (a.orbital) return 4*a.orbital->rate();
    if (a.ground) return int(4*a.ground->rates[a.ground->rate]);
    return 4;
}

bool& paused(Atlas& a) {
    if (a.plane) return a.plane->paused;
    if (a.ascent) return a.ascent->paused;
    if (a.entry) return a.entry->paused;
    if (a.orbital) return a.orbital->paused;
    return a.ground->paused;
}

bool moving(const Atlas& a) {
    if (a.plane) return a.plane->phase!=solar::PlaneFlight::Phase::ready && !a.plane->done();
    if (a.ascent) return a.ascent->phase!=solar::Ascent::Phase::ready && (!a.ascent->done() || a.debrisRunning());
    if (a.entry) return a.entry->phase!=solar::EntryFlight::Phase::ready && !a.entry->done();
    if (a.orbital) return !a.orbital->time.finished() && !a.orbital->time.run().flight()->landed();
    return a.ground && a.ground->phase==solar::Ground::Phase::flying;
}

void release(Atlas& a) {
    if (a.recoveryStage()) a.boosterControls().stick={};
    if (a.plane) {
        a.plane->setStick(0,0,0);
        a.plane->brakes=false;
    }
    if (a.ascent) {
        a.ascent->setStick(0,0,0);
        a.ascent->jets.translation={};
    }
    if (a.orbital) {
        a.orbital->pilot.dock.spinInput=a.orbital->pilot.dock.jets.translation={};
        a.orbital->pilot.stick={};
        a.orbital->pilot.jets.translation={};
    }
}

void clearPanels(Atlas& a) {
    a.showFuel=a.flightSettings=a.flightData=false;
}

Tick interval(Kind k) {
    // Limit the number of fixed steps between restart points, independently
    // of display cadence and warp. Pilot events always get their own record.
    switch (k) {
        case Kind::plane: case Kind::ground: return 2*second;
        case Kind::ascent: return 8*second;
        case Kind::entry: return 16*second;
        case Kind::orbit: return 60*second;
        default: return second;
    }
}

void anchor(Atlas& a) {
    auto& t=a.tape;
    const auto k=kind(a);
    if (k==Kind::none) return;
    if (!t.data) t.write().launchTicks=a.time.currentTicks();
    auto& records=t.write().frames;
    auto f=std::make_shared<Frame>(checkpoint::frame(a,k,scale(a)));
    if (!records.empty() && records.back()->at==t.now) records.back()=std::move(f);
    else records.push_back(std::move(f));
    t.dirty=false;
}

void freeze(Atlas& a) {
    auto& t=a.tape;
    if (!t.end) return;
    if (t.now==t.end && (t.dirty || t.data->frames.back()->at!=t.now)) anchor(a);
    if (a.orbital && !t.data->coast)
        t.write().coast=std::make_shared<solar::Timeline>(a.orbital->time);
}

void integrate(Atlas& a,Ns wall,bool replay) {
    if (a.plane) {
        a.plane->advance(wall);
        if (a.plane->done()) a.cinematic=false;
    } else if (a.orbital && !a.entry) {
        orbitalFlight::advance(a,wall,replay);
    } else if (a.mission()) missionView::integrate(a,wall);
    else groundView::advance(a,wall);
}

void restore(Atlas& a,Tick target) {
    auto& t=a.tape;
    const auto& frames=t.data->frames;
    auto it=std::upper_bound(frames.begin(),frames.end(),target,
        [](Tick x,const auto& f){return x<f->at;});
    if (it==frames.begin()) throw std::invalid_argument("Flight has no initial record.");
    const auto& f=**std::prev(it);
    const Tick dt=target-f.at;
    if (dt>interval(f.kind)) throw std::invalid_argument("Gap in recorded flight.");
    checkpoint::restoreFrame(a,f);
    if (scale(a)!=f.scale) throw std::invalid_argument("Incompatible flight clock.");
    if (dt) {
        paused(a)=false;
        // Entry changes warp at pressure and altitude thresholds. Replay
        // physical time at 1x so crossing a threshold cannot count twice.
        if (a.entry) {
            const auto prior=a.entry->rate;
            a.entry->rate=1;
            a.entry->advance(Ns(dt/4));
            a.entry->rate=prior;
        } else if (a.orbital) {
            auto& o=*a.orbital;
            const auto prior=o.rateIndex;
            o.rateIndex=0;
            orbitalFlight::advance(a,Ns(dt/4),true);
            o.rateIndex=prior;
        } else integrate(a,Ns(dt/f.scale),true);
    }
    t.now=target;
    paused(a)=true;
    if (target==t.end) release(a);
}

void review(Atlas& a,Tick target,int direction) {
    auto& t=a.tape;
    if (!t.end || !a.flyingView()) return;
    freeze(a);
    const Tick at=std::min(target,t.end);
    try {
        restore(a,at);
        t.play=(direction<0 && at>0) || (direction>0 && at<t.end)?direction:0;
        t.dirty=at==t.end;
    } catch (const std::invalid_argument&) {
        // A bad embedded frame cannot be allowed to drive the simulation.
        t.play=0;
        paused(a)=true;
        NSBeep();
    }
}

bool vehicleInput(Action v) {
    switch (v) {
        case Action::steerLeft: case Action::steerRight:
        case Action::bankLeft: case Action::bankRight: case Action::rollLeft: case Action::rollRight:
        case Action::pitchUp: case Action::pitchDown: case Action::centerStick:
        case Action::rudderLeft: case Action::rudderRight: case Action::rudderCenter:
        case Action::landRunway: case Action::cycleFlaps: case Action::toggleGear: case Action::toggleLegs: case Action::cycleSas:
        case Action::toggleGimbal: case Action::toggleRcs: case Action::toggleWheels:
        case Action::throttleUp: case Action::throttleDown: case Action::fullThrottle:
        case Action::groundCut: case Action::groundAuto: case Action::separate: case Action::abortAscent:
        case Action::serviceModule: case Action::flyModule: case Action::endService:
        case Action::openFeed: case Action::crossfeed: case Action::generator: case Action::serviceLink:
        case Action::transferLeft: case Action::transferRight: case Action::tankLess: case Action::tankMore:
            return true;
        default: return false;
    }
}

void trim(Tape& t) {
    auto& d=t.write();
    const auto next=std::upper_bound(d.frames.begin(),d.frames.end(),t.now,
        [](Tick x,const auto& f){return x<f->at;});
    d.frames.erase(next,d.frames.end());
    d.coast.reset();
    t.end=t.now;
    t.play=t.reviewScale=0;
    t.dirty=true;
}
} // namespace

void seek(Atlas& a,Tick target) {
    review(a,target,0);
}

void edit(Atlas& a) {
    if (!a.flyingView()) return;
    auto& t=a.tape;
    a.stationNotice=nil;
    if (t.now<t.end || t.play) {
        trim(t);
        if (a.orbital) a.orbital->time.discardFuture();
        release(a);
        if (moving(a)) paused(a)=false;
    }
    t.dirty=true;
}

void inserted(Atlas& a,Ns remaining) {
    // A display callback may cross the ascent/orbit boundary. Record the
    // actual instant of insertion before coasting its residual time.
    auto& t=a.tape;
    if (!t.data || t.now!=t.end || !t.now) return;
    const Tick remainder=Tick(remaining.count())*4;
    if (t.now<remainder) return;
    t.now-=remainder;
    anchor(a);
    t.now+=remainder;
}

bool advance(Atlas& a,Ns elapsed) {
    if (a.controlOpen || !a.flyingView() || elapsed.count()<=0) return false;
    auto& t=a.tape;
    Tick left=std::min<Tick>(elapsed.count(),3600ULL*1000000000);
    if (t.play) {
        const auto speed=t.reviewScale?t.reviewScale:scale(a);
        const auto dt=left*speed;
        review(a,t.play<0?t.now-std::min(t.now,dt):t.now+std::min(t.end-t.now,dt),t.play);
        return true;
    }
    if (t.now<t.end || paused(a) || !moving(a)) return false;
    while (left && !paused(a) && moving(a)) {
        const auto k=kind(a);
        const int speed=scale(a);
        if (t.data && t.data->coast) t.write().coast.reset();
        if (!t.data || t.dirty || t.data->frames.empty() ||
            t.data->frames.back()->kind!=k || t.data->frames.back()->scale!=speed ||
            t.now-t.data->frames.back()->at+speed>interval(k)) anchor(a);
        const auto room=interval(k)-(t.now-t.data->frames.back()->at);
        const auto ns=std::min<Tick>(left,room/speed);
        const auto start=t.now;
        const auto entryStart=a.entry?a.entry->elapsedNs():0;
        const Tick available=a.transferActive()?4*a.orbital->pilot.transfer.remaining:ns*speed;
        t.end=t.now=start+std::min(ns*speed,available);
        integrate(a,Ns(ns),false);
        if (a.entry) {
            const auto used=std::max<std::int64_t>(0,a.entry->elapsedNs()-entryStart);
            t.end=t.now=start+4*Tick(used);
        }
        left-=ns;
        if (kind(a)!=k || speed!=scale(a) || !moving(a) || paused(a)) anchor(a);
    }
    return true;
}

// The map can move independently of the cockpit, or sit beneath a new
// provisional launch. Keep its last accepted set of hardware records
// separately. The map already owns the corresponding orbital trajectory.
void park(Atlas& a) {
    auto& t=a.tape;
    if (t.end && t.now==t.end) anchor(a);
    a.kept=std::move(t);
    a.tape={};
    a.kept.visible=false;
    a.kept.play=a.kept.reviewScale=0;
    if (a.kept.data) a.kept.write().coast.reset();
}

namespace {
void joinMap(Atlas& a,Tick mapTick,bool cut) {
    if (!a.kept.end || !a.orbital || !a.kept.data) return;
    auto& t=a.tape;
    auto& o=*a.orbital;
    const auto& frames=a.kept.data->frames;
    const Frame* prior=nullptr;
    for (const auto& ptr:frames) {
        if (ptr->kind==Kind::orbit && ptr->orbitTicks<=mapTick) prior=ptr.get();
    }
    if (!prior) return;
    t=a.kept;
    t.write().coast=std::make_shared<solar::Timeline>(o.time);
    const bool stopped=o.paused;
    // 225/8 ns per solar tick. Round up to the first physical nanosecond
    // reaching this map tick, accounting for the sub-tick carry.
    try {
        restore(a,prior->at);
        const Tick units=(mapTick-prior->orbitTicks)*225;
        const Tick ns=units>o.fraction?(units-o.fraction+7)/8:0;
        const Tick delta=4*ns;
        if (delta<=t.end-prior->at && delta<=interval(Kind::orbit)) {
            restore(a,prior->at+delta);
        } else {
            // Map-only coasts have no live attitude solver. Preserve the
            // last hardware at the cut, without fabricating a flight log.
            t.now=prior->at;
            trim(t);
            o.time.seekTicksExact(mapTick);
            o.fraction=0;
            ++t.now;
            t.end=t.now;
            anchor(a);
        }
        o.time.seekTicksExact(mapTick);
        o.provisional=false;
        o.paused=stopped;
        if (cut) {
            trim(t);
            release(a);
            anchor(a);
        } else if (t.now<t.end) {
            t.play=stopped?0:1;
            t.visible=true;
            o.paused=true;
        }
    } catch (const std::invalid_argument&) {
        t={};
        o.time.seekTicksExact(mapTick);
        o.paused=true;
        NSBeep();
    }
}
} // namespace

void resume(Atlas& a) {
    joinMap(a,a.time.currentTicks(),false);
}

void mapBurn(Atlas& a,Tick before) {
    if (!a.kept.end || !a.time.run().inFlight() || a.orbital) return;
    a.orbital.emplace(a.time);
    joinMap(a,before,true);
    if (a.tape.data) {
        auto& o=*a.orbital;
        if (o.vehicle) a.mapPilot=o.pilot;
        if (a.time.currentTicks()!=before) {
            o.time.seekTicksExact(a.time.currentTicks());
            o.fraction=0;
            a.tape.end=++a.tape.now;
            anchor(a);
        }
        park(a);
    }
    a.orbital.reset();
}

void perform(Atlas& a,Action action) {
    if (stationOps::handle(a,action)) return;
    const bool live=a.flyingView();
    const auto prior=kind(a);
    auto& t=a.tape;
    if (live) {
        // A two-vehicle encounter stays on the live timeline. The M map
        // is safe throughout. End the encounter before parking one craft.
        if (a.orbitalPilot() && a.orbital->pilot.dock.active &&
            (action==Action::keepOrbit || action==Action::groundLaunch ||
             action==Action::planBurn || action==Action::returnMission)) return;
        if (action==Action::recovery) {
            if (a.ascent && a.ascent->phase==solar::Ascent::Phase::ready)
                a.ascent->setRecovery(!a.ascent->recovery);
            return;
        }
        if (action==Action::switchStage && a.recoveryStage()) {
            // Focusing a body changes neither the mission clock nor its
            // history. Only a subsequent control input starts a new branch.
            a.boosterFocus=!a.boosterFocus;
            if (a.flightMap && (a.flightTracking.target==11 || a.flightTracking.target==12))
                tracking::focus(a,a.pilotingBooster()?Action::mapBooster:Action::mapCraft);
            a.debrisFocus=-1;
            a.fuelTank=0;
            clearPanels(a);
            a.chase={};
            return;
        }
        if (a.pilotingBooster()) {
            auto& b=a.boosterControls();
            switch (action) {
                case Action::groundAuto: case Action::toggleLegs:
                case Action::fullThrottle: case Action::groundCut:
                case Action::throttleUp: case Action::throttleDown:
                case Action::pitchUp: case Action::pitchDown:
                case Action::steerLeft: case Action::steerRight:
                    if (!b.active()) return;
                    edit(a);
                    if (action==Action::groundAuto) return b.setAutomatic(!b.automatic);
                    if (action==Action::toggleLegs) return b.toggleLegs();
                    return b.adjust(action==Action::fullThrottle?1.:action==Action::groundCut?-1.:
                                    action==Action::throttleUp?.05:action==Action::throttleDown?-.05:0.,
                                    action==Action::pitchUp?2.:action==Action::pitchDown?-2.:0.,
                                    action==Action::steerLeft?-2.:action==Action::steerRight?2.:0.);
                // Never route a booster key into an upper-stage actuator.
                case Action::returnMission: case Action::planBurn: case Action::keepOrbit:
                case Action::groundLaunch: case Action::fuelPanel: case Action::cycleDebris:
                    return;
                default: if (vehicleInput(action)) return;
            }
        }
        switch (action) {
            case Action::flightHistory:
                t.visible=!t.visible;
                if (t.visible) clearPanels(a);
                return;
            case Action::flightData: case Action::flightSettings: case Action::fuelPanel:
                t.visible=false;
                break;
            case Action::takeControl:
                edit(a);
                if (moving(a)) paused(a)=false;
                t.visible=false;
                return;
            case Action::rewind:
                if (!t.end) return;
                clearPanels(a);
                t.visible=true;
                if (t.play<0) { t.play=0; return; }
                freeze(a);
                paused(a)=true;
                t.reviewScale=scale(a);
                t.play=t.now?-1:0;
                return;
            case Action::forward: case Action::play:
                if (t.play) { t.play=0; return; }
                if (t.now<t.end) {
                    t.play=1;
                    return;
                }
                if (action==Action::forward && !paused(a)) return;
                if (action==Action::forward) action=Action::play;
                break;
            case Action::start: return seek(a,0);
            case Action::back: return seek(a,t.now-std::min(t.now,second));
            case Action::step: return seek(a,t.now+std::min(t.end-t.now,second));
            case Action::latest: return seek(a,t.end);
            case Action::insertionTime:
                if (a.orbital && t.data) {
                    for (const auto& f:t.data->frames)
                        if (f->kind==Kind::orbit) return seek(a,f->at);
                }
                break;
            case Action::slower: case Action::faster:
                if (t.play || t.now<t.end) {
                    const auto speed=t.reviewScale?t.reviewScale:scale(a);
                    t.reviewScale=action==Action::slower?std::max(1,speed/2):std::min(4096,2*speed);
                    return;
                }
                t.dirty=true;
                break;
            default: break;
        }
        if (vehicleInput(action) && moving(a)) edit(a);
        if (action==Action::toggleGear) {
            if (a.plane) a.plane->toggleGear();
            return;
        }
        if (action==Action::returnMission && prior==Kind::orbit) {
            if (t.now<t.end) edit(a);
            if (t.end) anchor(a);
        }
        if (action==Action::groundLaunch && prior==Kind::entry &&
            a.entry->phase==solar::EntryFlight::Phase::ready) {
            a.dispatch(action);
            if (moving(a)) {
                // Preserve both sides of the instantaneous deorbit impulse.
                if (t.end) t.end=++t.now;
                anchor(a);
            }
            return;
        }
    }
    const bool retainRecovery=a.ascent && a.ascent->recovery;
    a.dispatch(action);

    if (a.assembling()) return;
    const auto next=kind(a);
    if (a.ascent && a.ascent->phase==solar::Ascent::Phase::ready) {
        if (action==Action::buildLaunch || action==Action::orbitMission)
            a.ascent->setRecovery(a.ascent->design.stages.size()>1);
        else if (action==Action::reset || action==Action::groundLaunch)
            a.ascent->setRecovery(retainRecovery);
    }
    if (next==Kind::none) { t={}; return; }
    if (prior==Kind::entry && (next==Kind::orbit ||
        (next==Kind::entry && a.orbital && action==Action::reset))) {
        // Cancel return restores the parked orbit. Remove only entry records.
        if (t.data) {
            auto& records=t.write().frames;
            while (!records.empty() && records.back()->kind==Kind::entry) records.pop_back();
            if (records.empty()) t={};
            else {
                t.now=t.end=records.back()->at;
                t.play=0;
                if (next==Kind::orbit) anchor(a);
            }
        }
    } else if (action==Action::buildLaunch || action==Action::practiceLanding || (live && action==Action::reset && next!=Kind::orbit)) {
        t={};
    } else if (next!=prior && next!=Kind::orbit && !(prior==Kind::orbit && next==Kind::entry)) {
        t={};
    } else if (live && action==Action::groundLaunch && next==prior && !moving(a) &&
               (a.ascent && a.ascent->phase==solar::Ascent::Phase::ready)) {
        t={};
    }
    if (a.flyingView() && moving(a) && !t.end && !t.data) anchor(a);
}
} // namespace viewer::history

