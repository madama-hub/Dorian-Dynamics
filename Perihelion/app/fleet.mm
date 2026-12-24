#include "fleet.hpp"
#include "drawing.hpp"
#include "flight_map.hpp"
#include "orbital_flight.hpp"
#include "tracking.hpp"

#include <algorithm>
#include <cmath>

namespace viewer::fleet {
namespace {
using Clock=solar::Timeline;
using Ship=Atlas::Ship;
using Orbit=Atlas::OrbitalView;
using Pilot=solar::OrbitControl;
constexpr int page=5;
constexpr auto step=Clock::ticksPerStep;
bool attached(const Pilot& p) { return p.dock.station && p.dock.joined; }
NSString* callsign(int id,const solar::Rocket& vehicle) {
    return [NSString stringWithFormat:@"%s %02d",solar::modules[vehicle.module].name,id];
}
int currentId(const Atlas& a) { return a.shipId?a.shipId:a.nextShip; }

NSString* lockReason(const Atlas& a) {
    if (a.ascent || a.entry || a.ground || a.plane || a.assembling() || a.draft || a.plan || a.exploring)
        return @"Finish the current flight phase first";
    if (a.tape.play || a.tape.now<a.tape.end) return @"Return to the latest flight record";
    if (a.transferActive()) return @"Finish or cancel the transfer first";
    if (a.orbitalPilot()) {
        const auto& p=a.orbital->pilot;
        if (p.dock.active && (!attached(p) || p.dock.release))
            return @"Dock or end the encounter first";
    }
    const auto t=epoch(a);
    for (const auto& s:a.fleet) if (s.since>t) return @"Return to the latest world time";
    return nil;
}

// The pilot leaves controls centered. Standby uses the same unpowered
// trajectory as active flight, without integrating another attitude solver
// for every inactive ship on every display callback.
void park(Atlas& a) {
    const bool live=a.orbitalPilot();
    if (!live && !(a.mapVehicle && a.time.run().inFlight())) return;
    a.retainStation();
    Orbit o=live?std::move(*a.orbital):Orbit(a.time);
    if (!live) {
        o.vehicle=a.mapVehicle;
        o.active=a.mapStage;
        o.pilot=a.mapPilot?*a.mapPilot:orbitalFlight::legacyPilot(o.time,*o.vehicle,o.active);
        o.startTime=o.time.run().flight()->insertion*o.time.run().state().step_seconds();
    }
    auto& p=o.pilot;
    p.stick=p.jets.translation=p.booster.stick={};
    p.dock.spinInput=p.dock.jets.translation={};
    p.released.reset(); // the independent station owns the latest release
    p.clearOutput();
    o.provisional=false;
    o.paused=true;
    o.time.discardFuture();
    const auto now=o.time.currentTicks();
    o.time.sampleAt(now);
    if (live) a.time=o.time;
    a.time.removeFlight();
    a.time.sampleAt(now);
    const int id=a.shipId?a.shipId:a.nextShip++;
    a.fleet.push_back({id,now,std::move(o)});
    a.shipId=0;
    a.orbital.reset();
    a.mapPilot.reset(); a.mapVehicle.reset(); a.mapStage=0;
    a.kept={}; a.tape={};
    a.craftView=false;
    a.relativeToEarth=a.relativeToSun=a.sunFacing=a.lunar=false;
    a.inner=true;
    a.selected=int(solar::earthIndex);
}

void resetView(Atlas& a) {
    a.controlOpen=a.flightMap=a.cinematic=false;
    a.tracking={}; a.flightTracking={};
    a.flightSelection=int(solar::earthIndex);
    a.flightCamera={1.13,.37,0,4.9*solar::earthRadius};
    a.chase={};
    a.stationNotice=a.controlNotice=nil;
    a.resetInstruments();
}

void home(Atlas& a) {
    park(a);
    resetView(a);
    a.centerOpen=true;
    a.design={};
    a.launchInclination=0;
}

// Account for elapsed electrical demand once, when control returns.
// A free vehicle holds its stored pose in standby. No hidden RCS burns
// or fuel transfers are allowed to change the precomputed orbit.
void wake(Orbit& o,Clock::Ticks since,Clock::Ticks t) {
    o.time.sampleAt(t);
    o.time.discardFuture();
    auto& p=o.pilot;
    const auto elapsed=t-since;
    const auto seconds=double(elapsed)*225.e-9/8.;
    p.resources.power.advance(seconds,750.,320.+(p.jets.wheels?280.:0.)+(p.jets.rcs?100.:0.));
    if (attached(p)) {
        p.dock.bus.advance(seconds,1450.,180.);
        p.dock.anchor=o.time.displayCraft().position;
    }
    if (elapsed) {
        // Reduce modulo one control interval before converting world ticks
        // to ns, so even the full 200-year world cannot overflow.
        p.remainder=(p.remainder+(elapsed%step)*225/8)%Pilot::tick;
        o.fraction=0;
    }
}

void fly(Atlas& a,const Row& row) {
    if (row.active) {
        a.controlOpen=false;
        if (!a.orbital && a.mapVehicle) {
            a.centerOpen=false;
            orbitalFlight::resume(a);
        }
        a.flightMap=false;
        return;
    }
    if (!canLeave(a) || !row.flyable) {
        a.controlNotice=lockReason(a)?:@"Vehicle unavailable at this time";
        return;
    }
    const auto t=epoch(a);
    if (row.station) {
        home(a);
        a.perform(Action::mapStation);
        return;
    }
    // Park may reallocate the vector. Find the selected identity afterwards.
    park(a);
    auto it=std::find_if(a.fleet.begin(),a.fleet.end(),[&](const Ship& s){return s.id==row.id;});
    if (it==a.fleet.end()) return;
    resetView(a);
    a.centerOpen=false;
    a.shipId=it->id;
    auto& o=a.orbital.emplace(std::move(it->flight));
    wake(o,it->since,t);
    a.fleet.erase(it);
    a.time=o.time;
    a.mapVehicle=o.vehicle;
    a.mapPilot=o.pilot;
    a.mapStage=o.active;
    a.design=*o.vehicle;
    a.launchInclination=o.time.run().flight()->orbit.inclinationTenths/10;
    // The handoff is a new history boundary. A rewind in the selected
    // vehicle cannot undo another vehicle's launch or spend its fuel.
    a.kept={}; a.tape={};
    o.paused=true;
    o.rateIndex=0;
}
} // namespace

Clock::Ticks epoch(const Atlas& a) {
    if (a.orbital && !a.entry) return a.orbital->time.currentTicks();
    if (!a.ascent && !a.entry && !a.plane && !a.ground) return a.time.currentTicks();
    return std::min(Clock::limit,Clock::Ticks(std::llround(flightMap::earthTime(a)*step/
                                                          a.time.run().state().step_seconds())));
}

const Ship* docked(const Atlas& a) {
    for (const auto& s:a.fleet) if (attached(s.flight.pilot) && s.since<=epoch(a)) return &s;
    return nullptr;
}

std::optional<perihelion::Tracer> sample(const Atlas& a,const Ship& s) {
    const auto at=epoch(a);
    if (at<s.since) return {};
    auto& t=s.flight.time;
    if (t.currentTicks()!=at) t.sampleAt(at);
    if (!t.run().inFlight() || t.run().flight()->landed()) return {};
    return t.displayCraft();
}

bool canLeave(const Atlas& a) { return !lockReason(a); }
NSString* activeName(const Atlas& a) {
    if (a.orbitalPilot()) return callsign(currentId(a),*a.orbital->vehicle);
    if (a.mapVehicle) return callsign(currentId(a),*a.mapVehicle);
    return @"Spacecraft";
}

std::vector<Row> roster(const Atlas& a) {
    std::vector<Row> result;
    const bool ready=canLeave(a);
    const auto append=[&](int id,const solar::Rocket& design,const Pilot& p,
                          std::optional<perihelion::Tracer> state,bool active) {
        NSString* status=!state?@"Unavailable":attached(p)?@"Docked":p.transfer.remaining?@"Transfer":
                         p.dock.active?@"Approach":active?@"In flight":@"Coasting";
        result.push_back({id,callsign(id,design),status,state?norm(state->position)-solar::earthRadius:-1.,
                          p.fuel,active,bool(state) && (active || ready),false,state.value_or(perihelion::Tracer{})});
    };
    for (const auto& s:a.fleet)
        append(s.id,*s.flight.vehicle,s.flight.pilot,sample(a,s),false);
    if (a.orbitalPilot())
        append(currentId(a),*a.orbital->vehicle,a.orbital->pilot,a.orbital->time.displayCraft(),true);
    else if (a.mapVehicle && a.mapPilot && a.time.run().inFlight() && !a.time.run().flight()->landed())
        append(currentId(a),*a.mapVehicle,*a.mapPilot,a.time.displayCraft(),true);
    std::sort(result.begin(),result.end(),[](const Row& x,const Row& y){return x.id<y.id;});
    if (a.station && !a.stationJoined() && !docked(a)) {
        if (const auto state=a.stationState())
            result.push_back({0,@"Station",@"On orbit",norm(state->position)-solar::earthRadius,
                              -1.,false,ready,true,*state});
    }
    return result;
}

void prepareLaunch(Atlas& a) {
    if (a.mapVehicle && a.time.run().inFlight()) park(a);
    if (a.fleet.empty() && !a.station) return;
    // Launch starts from a whole world state. Wait for the next boundary
    // instead of moving a previously parked ship backwards in time.
    auto t=a.time.currentTicks();
    for (const auto& s:a.fleet) t=std::max(t,s.since);
    if (a.station) t=std::max(t,a.station->origin.at);
    a.time.sampleAt(((t+step-1)/step)*step);
}

bool handle(Atlas& a,Action action) {
    if (action==Action::missionControl) {
        if (a.assembling() || a.ascent || a.plane || a.entry || a.ground || a.draft || a.plan || a.exploring)
            return true;
        a.controlOpen=!a.controlOpen;
        if (a.controlOpen) {
            const auto ships=roster(a);
            a.controlNotice=lockReason(a);
            a.controlSelection=0;
            for (int i=0;i<int(ships.size());++i) if (ships[i].active) a.controlSelection=i;
        }
        return true;
    }
    if (action==Action::previousPort || action==Action::nextPort)
        return false; // stationOps also serves the Mission Control port picker
    if (!a.controlOpen) {
        if (a.orbitalPilot() && (action==Action::spaceCenter ||
            (action==Action::exitGround && (a.shipId || a.orbital->provisional) && !a.flightMap))) {
            if (a.carryingStation() && !a.station && action==Action::spaceCenter) return false;
            if (canLeave(a)) home(a);
            else { a.controlOpen=true; a.controlSelection=0; a.controlNotice=lockReason(a); }
            return true;
        }
        if (action==Action::insertionTime && a.orbital && a.shipId) {
            history::seek(a,0);
            return true;
        }
        return false;
    }
    if (action==Action::cancel || action==Action::exitGround) { a.controlOpen=false; return true; }
    if (action==Action::fleetHome || action==Action::spaceCenter || action==Action::buildRocket) {
        if (!canLeave(a)) { a.controlNotice=lockReason(a); return true; }
        home(a);
        if (action==Action::buildRocket) a.perform(action);
        return true;
    }
    const auto rows=roster(a);
    const int count=int(rows.size());
    if (!count) return true;
    auto& i=a.controlSelection;
    if (action>=Action::fleetRow1 && action<=Action::fleetRow5) {
        const int chosen=page*(i/page)+int(action)-int(Action::fleetRow1);
        if (chosen<count) i=chosen;
    } else if (action==Action::fleetNext) i=std::min(count-1,i+page);
    else if (action==Action::fleetPrevious) i=std::max(0,i-page);
    else if (action==Action::fleetFly && i>=0 && i<count) fly(a,rows[i]);
    return true;
}

void practice(Atlas& a) {
    using namespace std::chrono;
    for (const auto module:{Action::crewModule,Action::surveyModule,Action::cargoModule}) {
        a.perform(Action::buildRocket);
        a.perform(module);
        a.perform(Action::buildLaunch);
        const int angle=module==Action::crewModule?0:module==Action::surveyModule?30:60;
        for (int n=0;n<angle;n+=5) a.perform(Action::bankRight);
        a.perform(Action::groundLaunch);
        history::advance(a,seconds(280));
        if (!a.orbitalPilot()) return;
        a.perform(Action::missionControl);
        a.perform(Action::fleetHome);
    }
    a.perform(Action::missionControl);
}

void markers(const Atlas& a,const View& v,NSSize size,std::vector<NSRect>& occupied) {
    if (a.fleet.empty() || a.draft || a.plan) return;
    using namespace drawing;
    const auto earth=a.mapBodies()[solar::earthIndex].position;
    for (const auto& ship:a.fleet) {
        if (attached(ship.flight.pilot)) continue; // station already has a marker
        const auto state=sample(a,ship);
        if (!state) continue;
        const auto q=v.project(earth+state->position);
        if (q.depth<=0 || v.focal*solar::earthRadius/q.depth<10 || q.x<0 ||
            q.x>size.width || q.y<125 || q.y>size.height-80) continue;
        constexpr Color blue=0x8dd3ff;
        dotAt(q.x,q.y,5,sky,1);
        dotAt(q.x,q.y,3.3,blue,1);
        occupied.push_back(NSMakeRect(q.x-9,q.y-9,18,18));
        if (!a.mapTracking().labels) continue;
        for (double offset:{14.,-35.,38.,-59.}) {
            const auto rect=NSMakeRect(std::clamp(q.x-45.,4.,size.width-94.),q.y+offset,90,21);
            if (NSMinY(rect)<110 || NSMaxY(rect)>size.height-75 ||
                std::any_of(occupied.begin(),occupied.end(),[&](NSRect b){return NSIntersectsRect(rect,b);})) continue;
            occupied.push_back(rect);
            line(q.x,q.y,NSMidX(rect),NSMidY(rect),blue,.6);
            box(rect,7,sky,.9);
            text(callsign(ship.id,*ship.flight.vehicle),NSMidX(rect),NSMidY(rect),11,blue,.5,false,0,true);
            break;
        }
    }
}
} // namespace viewer::fleet
