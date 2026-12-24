#include "station.hpp"
#include "flight_map.hpp"
#include "fleet.hpp"
#include "manifold.hpp"
#include "rendezvous.hpp"
#include "tracking.hpp"

namespace viewer {
namespace {
using Clock=solar::Timeline;
using Origin=solar::OrbitControl::StationOrigin;
using State=perihelion::Tracer;
using Dock=solar::Docking;
constexpr auto grid=Clock::ticksPerStep;

Clock::Ticks now(const Atlas& a) { return fleet::epoch(a); }

const Origin& source(const Atlas& a) {
    auto* p=a.orbitalPilot()?&a.orbital->pilot:a.mapPilot?&*a.mapPilot:nullptr;
    return p && p->released && p->released->at<=now(a)?*p->released:a.station->origin;
}

// The gravity solver keeps full world steps. A release usually falls between
// steps. Find the boundary state whose forward sample equals the measured
// position and velocity at release, without shifting the release epoch.
Origin seed(const Clock& clock,State state,solar::Quaternion orientation,double fuel,solar::PowerBus bus) {
    const auto at=clock.currentTicks(),frac=at%grid;
    const auto& world=clock.run().state();
    const double dt=world.step_seconds()*frac/grid;
    solar::Flight f;
    f.state={state.position-dt*state.velocity,state.velocity};
    for (int i=0;frac && i<6;++i) {
        const auto actual=f.sample(world,frac,frac);
        const auto dv=state.velocity-actual.velocity;
        f.state.position=f.state.position+((state.position-actual.position)-dt*dv);
        f.state.velocity=f.state.velocity+dv;
    }
    return {at,f.state,orientation,fuel,bus};
}

std::optional<State> sample(const Atlas& a) {
    if (!a.station) return {};
    auto& s=*a.station;
    const auto t=now(a);
    const auto& key=source(a);
    if (t<key.at) return {};
    if (!s.cached || s.cached->at!=key.at || s.cached->base!=key.base) {
        s.time=flightMap::clock(a);
        s.time.removeFlight();
        s.time.sampleAt(key.at);
        if (!s.time.insertLaunch(key.base,0)) return {};
        s.cached=key;
        s.arc.reset();
    }
    if (s.time.currentTicks()!=t) s.time.sampleAt(t);
    if (!s.time.run().inFlight() || s.time.run().flight()->landed()) return {};
    return s.time.displayCraft();
}

int nextFree(const solar::Assembly& assembly,int socket,int direction=1) {
    for (int i=0;i<solar::Assembly::ports;++i) {
        socket=(socket+direction+solar::Assembly::ports)%solar::Assembly::ports;
        if (const int open=assembly.tip(socket);open>=0) return open;
    }
    return -1;
}

// A construction flight ends at the physical handoff. Keep the fleet and
// world clock. No past frame of the retired carrier may install it twice.
void finishConstruction(Atlas& a) {
    auto& o=*a.orbital;
    auto& s=*a.station;
    s.cached.reset();
    s.arc.reset();
    o.time.discardFuture();
    a.time=std::move(o.time);
    a.time.removeFlight();
    // Pad launches start on whole world steps. Wait up to one step rather
    // than rounding the clock back through the moment of deployment.
    a.time.sampleAt(((s.origin.at+grid-1)/grid)*grid);
    a.orbital.reset(); a.ground.reset();
    a.mapVehicle.reset(); a.mapPilot.reset(); a.mapStage=0; a.shipId=0;
    a.tape={}; a.kept={};
    a.design={}; a.selectedStage=0;
    a.craftView=a.cinematic=a.flightMap=a.lunar=false;
    a.relativeToEarth=a.relativeToSun=a.sunFacing=false;
    a.inner=true;
    a.tracking={}; a.flightTracking={}; a.chase={};
    a.selected=a.flightSelection=int(solar::earthIndex);
    a.resetInstruments();
    a.centerOpen=true;
    a.stationNotice=nil;
}

void deploy(Atlas& a) {
    auto& o=*a.orbital;
    if (a.station) { a.stationNotice=@"A station is already in orbit"; return; }
    const auto ship=o.time.displayCraft();
    if (o.time.forecast().impact || norm(ship.position)<solar::earthRadius+140000 ||
        norm(ship.position)>solar::earthRadius+35.9e6 || norm(ship.velocity)>=12000) {
        a.stationNotice=@"Reach a stable orbit above 140 km"; return;
    }
    const auto& p=o.pilot;
    // Zero separation speed. The carrier is retired. The station retains
    // the actual orbit, RCS reserve and battery of the launch payload.
    auto& s=a.station.emplace();
    s.origin=seed(o.time,ship,p.displayOrientation(),
                  p.jets.propellant,p.resources.power);
    finishConstruction(a);
}

void install(Atlas& a) {
    auto& o=*a.orbital;
    const auto& p=o.pilot;
    const auto& d=p.dock;
    if (!a.stationJoined() || !a.station || d.release || !o.vehicle->module) return;
    if (a.tape.play || a.tape.now<a.tape.end) {
        a.stationNotice=@"Return to the latest flight record";
        return;
    }
    auto& s=*a.station;
    const auto state=a.stationState();
    const auto layout=a.stationLayout();
    if (!state || d.assembly!=layout || !layout.free(d.socket)) return;
    const auto& r=*o.vehicle;
    const double dry=r.payload+solar::modules[r.module].addedMass-solar::Actuators::capacity;
    const auto old=layout.body(d.jets.propellant);
    // Transfer only what fits in the core tank. The balance stays with
    // the installed cylinder. Retire the carrier and its main propellant.
    const double moved=std::min(p.jets.propellant,solar::Actuators::capacity-d.jets.propellant);
    const double fuel=d.jets.propellant+moved;
    if (!s.assembly.install(d.socket,r.module,dry+(p.jets.propellant-moved))) return;
    const auto expanded=a.stationLayout();
    const auto built=expanded.body(fuel);
    const auto q=d.target.orientation;
    const auto delta=built.center-old.center;
    const auto position=state->position+q.rotate(delta);
    const auto velocity=state->velocity+q.rotate(solar::rotation::cross(d.target.omega,delta));
    s.origin=seed(o.time,{position,velocity},q,fuel,d.bus);
    s.selected=nextFree(expanded,d.socket);
    finishConstruction(a);
    // Show the updated mass properties and the next open port. A new
    // carrier can be built directly from this Mission Control view.
    a.perform(Action::missionControl);
    const auto list=fleet::roster(a);
    for (int i=0;i<int(list.size());++i) if (list[i].station) a.controlSelection=i;
}

double fuelCost(const Atlas::OrbitalView& o,double dv) {
    const auto ve=o.vehicle->stageExhaustSpeed(o.active,0.);
    return -o.pilot.mass(*o.vehicle,o.active)*std::expm1(-dv/ve);
}

bool burn(Atlas::OrbitalView& o,Vec3 dv,bool replaying) {
    auto& p=o.pilot;
    const auto reserve=o.vehicle->fuel(o.active+1);
    const auto kg=fuelCost(o,norm(dv));
    if (!p.resources.power.online() || kg>p.resources.available(p.fuel,reserve) ||
        (!replaying && !o.time.pulse(dv))) return false;
    p.fuel-=p.resources.draw(*o.vehicle,o.active,p.fuel,reserve,kg);
    return true;
}

void approach(Atlas& a,State target,int socket) {
    auto& o=*a.orbital;
    auto& p=o.pilot;
    const auto ship=o.time.displayCraft();
    const auto& base=source(a);
    auto& d=p.dock;
    d={};
    d.active=d.station=d.assist=true;
    d.socket=socket;
    d.assembly=a.stationLayout();
    d.jets.rcs=true;
    d.jets.wheels=false;
    d.anchor=ship.position;
    d.d=target.position-ship.position;
    d.u=target.velocity-ship.velocity;
    d.target.orientation=base.orientation;
    d.jets.propellant=base.fuel;
    d.bus=base.bus;
    d.bus.advance(double(o.time.currentTicks()-base.at)*225.e-9/8.,1450.,420.);
    p.sas=p.jets.rcs=true;
    p.stick=p.jets.translation={};
    o.rateIndex=0;
    o.paused=true;
    a.flightMap=a.cinematic=false;
    a.flightTracking={}; a.chase={};
    a.resetInstruments();
}

void start(Atlas& a) {
    const auto& station=*a.station;
    const int socket=station.selected;
    const auto layout=a.stationLayout();
    if (!layout.free(socket)) {
        a.stationNotice=@"All four ports are occupied";
        return;
    }
    auto& o=*a.orbital;
    auto& p=o.pilot;
    const auto actual=sample(a);
    if (!actual) { a.stationNotice=@"Station unavailable at this time"; return; }
    const auto ship=o.time.displayCraft();
    if (norm(actual->position-ship.position)<120 && norm(actual->velocity-ship.velocity)<2) {
        history::edit(a);
        return approach(a,*actual,socket);
    }
    if (!p.resources.power.online()) { a.stationNotice=@"Restore power for rendezvous"; return; }
    const auto nose=Dock::port(p.body(*o.vehicle,o.active),o.vehicle->height(o.active));
    // Plan for the selected hatch, with the station facing the incoming
    // nose after its slew. Both propagated positions refer to mass centers.
    const bool turn=layout.chaserTurns();
    const auto facing=turn?source(a).orientation:
        p.attitude.orientation*Dock::faceBack*solar::Assembly::frame(socket).conjugate();
    const auto chaser=turn?facing*solar::Assembly::visitorFrame(socket):p.attitude.orientation;
    const auto gap=turn?std::max(Dock::initialGap,o.vehicle->height(o.active)+1.):Dock::initialGap;
    const auto lever=layout.mount(socket)-layout.body(source(a).fuel).center;
    const auto offset=facing.rotate(lever)-chaser.rotate(nose+Vec3{gap,0,0});
    const auto plan=solar::rendezvous(o.time,a.station->time,offset);
    const auto dv=norm(plan.departure)+norm(plan.arrival);
    if (!plan.valid) { a.stationNotice=@"No safe intercept · coast and retry"; return; }
    if (fuelCost(o,dv)>p.resources.available(p.fuel,o.vehicle->fuel(o.active+1))) {
        a.stationNotice=[NSString stringWithFormat:@"Insufficient fuel · %.0f m/s needed",dv]; return;
    }
    history::edit(a);
    if (!burn(o,plan.departure,false)) { a.stationNotice=@"Departure burn unavailable"; return; }
    p.dock.socket=socket; // freeze the choice through transfer and rewind
    p.transfer={std::uint64_t(std::llround(plan.seconds*1.e9)),plan.arrival};
    p.stick=p.jets.translation={};
    p.jets.rcs=false;
    p.jets.wheels=p.sas=true;
    o.rateIndex=int(o.rates.size()-1);
    o.paused=false;
    a.tape.visible=false;
    a.stationNotice=nil;
    a.flightData=a.flightSettings=a.showFuel=false;
}
} // namespace

solar::Assembly Atlas::stationLayout(int exceptId) const {
    if (!station) return {};
    auto result=station->assembly;
    for (const auto& ship:fleet) {
        const auto& o=ship.flight;
        const auto& p=o.pilot;
        if (ship.id==exceptId || !p.dock.station || !p.dock.joined) continue;
        if (!result.berth(p.dock.socket,ship.id,p.body(*o.vehicle,o.active),o.vehicle->height(o.active)))
            throw std::invalid_argument("Multiple visitors or an invalid station berth.");
    }
    return result;
}

int Atlas::freePorts() const {
    if (!station) return 0;
    const auto layout=stationLayout();
    int n=0;
    for (int i=0;i<solar::Assembly::ports;++i)
        if (layout.tip(i)>=0 && (!stationJoined() || orbital->pilot.dock.socket%4!=i)) ++n;
    return n;
}

solar::Quaternion Atlas::stationOrientation() const {
    if (!station) return {};
    if (orbitalPilot() && orbital->pilot.dock.station) return orbital->pilot.dock.target.orientation;
    return source(*this).orientation;
}

solar::RocketBody Atlas::stationBody() const {
    if (!station) return {};
    if (orbitalPilot() && orbital->pilot.dock.station) return orbital->pilot.dock.targetBody();
    return stationLayout().body(source(*this).fuel);
}

bool Atlas::stationJoined() const {
    return orbitalPilot() && orbital->pilot.dock.station && orbital->pilot.dock.joined;
}
bool Atlas::transferActive() const {
    return orbitalPilot() && orbital->pilot.transfer.remaining!=0;
}
std::optional<State> Atlas::stationState() const {
    if (orbitalPilot()) {
        const auto& p=orbital->pilot;
        const auto& d=p.dock;
        if (d.active && d.station) {
            const auto ship=orbital->time.displayCraft();
            const auto m=p.mass(*orbital->vehicle,orbital->active);
            const double scale=d.joined?m/(m+d.mass()):1.;
            return State{ship.position+scale*d.d,ship.velocity+scale*d.u};
        }
    }
    return sample(*this);
}
const solar::CoastArc& Atlas::stationArc() const {
    static const solar::CoastArc empty;
    const auto state=stationState();
    if (!station || !state) return empty;
    auto& s=*station;
    const bool local=orbitalPilot() && orbital->pilot.dock.active;
    if (!s.arc || s.arcEpoch!=now(*this)/grid || local) {
        s.arc=local?solar::coastArc(*state,flightMap::clock(*this).run().state().bodies()):s.time.forecast();
        s.arcEpoch=now(*this)/grid;
    }
    return *s.arc;
}

namespace stationOps {
void selectFree(Atlas& a) {
    if (!a.station) return;
    auto& s=*a.station;
    const auto layout=a.stationLayout();
    if (!layout.free(s.selected)) s.selected=nextFree(layout,s.selected);
    a.inspectedArm=a.removePending=-1;
}

// A parked visitor has one hardware record in the fleet. Only the common
// center of mass continues orbiting. Handing control back to a docked
// pilot splits out that ship's tensor and restores the rigid constraint.
void parkVisitor(Atlas& a,const Atlas::OrbitalView& o) {
    const auto& d=o.pilot.dock;
    auto& s=*a.station;
    s.origin=seed(o.time,o.time.displayCraft(),d.target.orientation,d.jets.propellant,d.bus);
    s.cached.reset();
    s.arc.reset();
}

void resumeVisitor(Atlas& a) {
    auto& o=*a.orbital;
    auto& p=o.pilot;
    auto& d=p.dock;
    auto& s=*a.station;
    o.time=s.time; // sampled at the handoff while this ship was still parked
    o.time.discardFuture();
    o.startTime=o.time.run().flight()->insertion*o.time.run().state().step_seconds();
    o.fraction=p.remainder=0;
    d.assembly=a.stationLayout();
    d.bus=s.origin.bus;
    d.bus.advance(double(o.time.currentTicks()-s.origin.at)*225.e-9/8.,1450.,180.);
    d.jets.propellant=s.origin.fuel;
    d.transferred=d.sharedJ=0; // start the live service counters for this handoff
    d.anchor=o.time.displayCraft().position;
    const auto q=solar::Assembly::visitorFrame(d.socket);
    d.alignment=q.conjugate();
    p.attitude.orientation=(s.origin.orientation*q).normalized();
    p.attitude.omega={};
    const auto nose=Dock::port(p.body(*o.vehicle,o.active),o.vehicle->height(o.active));
    d.lever=nose-d.alignment.rotate(d.targetPort());
    d.attachPose(p.attitude);
    s.selected=d.socket;
    a.inspectedArm=a.removePending=-1;
}

void arrive(Atlas& a,bool replaying) {
    auto& o=*a.orbital;
    auto& p=o.pilot;
    const auto dv=p.transfer.arrival;
    p.transfer={};
    o.rateIndex=0;
    o.paused=true;
    const auto target=sample(a);
    if (!target || !burn(o,dv,replaying)) { a.stationNotice=@"Velocity match failed"; return; }
    const auto ship=o.time.displayCraft();
    if (norm(target->position-ship.position)>300 || norm(target->velocity-ship.velocity)>1.) {
        a.stationNotice=@"Missed approach · retry rendezvous"; return;
    }
    approach(a,*target,p.dock.socket);
}

void release(Atlas::OrbitalView& o) {
    auto& p=o.pilot;
    const auto& d=p.dock;
    const auto ship=o.time.displayCraft();
    p.released=seed(o.time,{ship.position+d.d,ship.velocity+d.u},d.target.orientation,d.jets.propellant,d.bus);
    p.dock={};
}

// Hardware changes run at a committed world boundary, so replay can
// never debit a second ship twice. The orbits of free ships are untouched.
void service(Atlas& a,int priority) {
    if (!a.atCenter() || !a.station || !fleet::canLeave(a)) return;
    auto& s=*a.station;
    const auto state=sample(a);
    if (!state) return;
    const auto t=now(a);
    auto& key=s.origin;
    const auto seconds=[&](Clock::Ticks since) { return double(t-since)*225.e-9/8.; };
    key.bus.advance(seconds(key.at),1450.,180.);
    solar::Manifold lines;
    for (auto& ship:a.fleet) {
        auto& o=ship.flight;
        auto& p=o.pilot;
        if (!p.dock.station || !p.dock.joined) continue;
        const double demand=320.+(p.jets.wheels?280.:0.)+(p.jets.rcs?100.:0.);
        p.resources.power.advance(seconds(ship.since),750.,demand);
        ship.since=t;
        o.time=s.time;
        o.startTime=o.time.run().flight()->insertion*o.time.run().state().step_seconds();
        lines.connect(ship.id,p,*o.vehicle,o.active);
    }
    const bool changed=lines.balance(key.fuel,key.bus,priority);
    // Internal transfers move the hulls relative to the common center.
    // The total center and inertial velocity cannot jump.
    key=seed(a.time,*state,key.orientation,key.fuel,key.bus);
    s.cached.reset();
    for (auto& ship:a.fleet) {
        auto& d=ship.flight.pilot.dock;
        if (!d.station || !d.joined) continue;
        d.assembly=a.stationLayout(ship.id);
        d.bus=key.bus;
        d.jets.propellant=key.fuel;
        d.transferred=d.sharedJ=0;
    }
    a.controlNotice=priority?(changed?@"Fuel transferred from linked ships":@"No usable transfer"):
        (changed?@"Main fuel, RCS and batteries balanced":@"No transfer needed");
}

void detachModule(Atlas& a,int arm,bool confirm) {
    if (!a.atCenter() || !a.station || !fleet::canLeave(a) || arm<0 || arm>=4) return;
    auto& s=*a.station;
    const auto layout=a.stationLayout();
    const int level=layout.depth(arm);
    if (!level || layout.visitors[arm].id) return;
    const int i=arm+(level-1)*solar::Assembly::ports;
    if (!confirm) {
        a.removePending=i;
        a.controlNotice=@"The detached module will be retired";
        return;
    }
    if (a.removePending!=i) return;
    a.removePending=-1;
    const auto state=sample(a);
    if (!state || !s.assembly.remove(i)) return;
    const auto after=a.stationLayout();
    auto& origin=s.origin;
    origin.bus.advance(double(now(a)-origin.at)*225.e-9/8.,1450.,180.);
    const auto shift=after.body(origin.fuel).center-layout.body(origin.fuel).center;
    origin=seed(a.time,{state->position+origin.orientation.rotate(shift),state->velocity},
                origin.orientation,origin.fuel,origin.bus);
    s.cached.reset();
    s.arc.reset();
    s.selected=i;
    a.controlNotice=[NSString stringWithFormat:@"%s removed   ·   %.1f kg retired",
        solar::Assembly::label(layout.slots[i].module),layout.slots[i].mass];
}

bool handle(Atlas& a,Action action) {
    if (action>=Action::armFore && action<=Action::confirmRemoval) {
        if (!a.station || !a.controlOpen || a.transferActive() ||
            (a.orbitalPilot() && a.orbital->pilot.dock.active)) return true;
        const auto rows=fleet::roster(a);
        if (a.controlSelection>=int(rows.size()) || !rows[a.controlSelection].station) return true;
        if (action<=Action::armNadir) {
            a.inspectedArm=int(action)-int(Action::armFore);
            const int tip=a.stationLayout().tip(a.inspectedArm);
            if (tip>=0) a.station->selected=tip;
            a.controlNotice=nil;
        } else detachModule(a,a.inspectedArm>=0?a.inspectedArm:a.station->selected%4,
                            action==Action::confirmRemoval);
        return true;
    }
    if (action==Action::previousPort || action==Action::nextPort) {
        if (!a.station || a.transferActive() ||
            (a.orbitalPilot() && a.orbital->pilot.dock.active)) return true;
        if (a.controlOpen) {
            const auto ships=fleet::roster(a);
            if (a.controlSelection<0 || a.controlSelection>=int(ships.size()) ||
                !ships[a.controlSelection].station) return true;
        } else if (!a.orbitalPilot() || a.pilotingBooster()) return true;
        auto& s=*a.station;
        s.selected=nextFree(a.stationLayout(),s.selected,action==Action::previousPort?-1:1);
        a.inspectedArm=a.removePending=-1;
        a.controlNotice=a.stationNotice=nil;
        return true;
    }
    if (a.atCenter() && action==Action::mapStation && a.station) {
        a.perform(Action::orbitalMap);
        tracking::focus(a,Action::mapStation);
        return true;
    }
    if (!a.orbitalPilot() || a.pilotingBooster()) return false;
    if (action==Action::groundLaunch || action==Action::returnMission || action==Action::exitGround ||
        action==Action::keepOrbit || action==Action::rewind || action==Action::play)
        a.stationNotice=nil;
    auto& o=*a.orbital;
    auto& p=o.pilot;
    if (action==Action::installModule) {
        install(a);
        return true;
    }
    if (a.transferActive()) {
        if (action==Action::exitGround && a.flightMap) return false;
        switch (action) {
            case Action::cancelTransfer: case Action::serviceModule:
                history::edit(a);
                p.transfer={}; o.paused=true; o.rateIndex=0;
                a.stationNotice=@"Coasting · departure fuel spent";
                return true;
            case Action::stationTransfer: case Action::keepOrbit: case Action::groundLaunch:
            case Action::returnMission: case Action::planBurn: case Action::switchStage:
            case Action::toggleRcs: case Action::toggleWheels: case Action::cycleSas:
            case Action::generator: case Action::exitGround: case Action::spaceCenter:
            case Action::reset: case Action::buildRocket: case Action::buildPlane:
                return true;
            default: return false;
        }
    }
    if (p.dock.active) {
        if (p.dock.station && !p.dock.joined && action==Action::endService) {
            history::edit(a);
            release(o);
            return true;
        }
        return false;
    }
    if (a.carryingStation() && !a.station &&
        (action==Action::deployStation || action==Action::serviceModule ||
         action==Action::spaceCenter || action==Action::groundLaunch || action==Action::keepOrbit)) {
        a.flightMap=false;
        deploy(a);
        return true;
    }
    if (a.station && (action==Action::stationTransfer || action==Action::serviceModule)) {
        start(a);
        if (a.stationNotice) a.flightMap=false;
        return true;
    }
    return false;
}

void practice(Atlas& a,bool close) {
    using namespace std::chrono;
    for (bool first:{true,false}) {
        a.perform(Action::buildRocket);
        if (first) a.perform(Action::stationPreset);
        a.perform(Action::buildLaunch);
        a.perform(Action::groundLaunch);
        history::advance(a,seconds(first?240:280));
        if (!a.orbitalPilot()) return;
        a.perform(first?Action::deployStation:Action::stationTransfer);
    }
    if (a.transferActive()) {
        if (close) history::advance(a,seconds(90));
        else {
            a.orbital->paused=true;
            a.perform(Action::orbitalMap);
        }
    }
}

// Build the practice flight through the same controls as the player. The
// third visitor arrives with the two earlier flights physically installed.
void practiceAssembly(Atlas& a) {
    using namespace std::chrono_literals;
    for (auto payload:{Action::stationPreset,Action::surveyModule,Action::cargoModule,Action::stationPreset}) {
        a.perform(Action::buildRocket);
        a.perform(payload);
        a.perform(Action::buildLaunch);
        a.perform(Action::groundLaunch);
        // Coast the final delivery longer so its capture is on the day side.
        history::advance(a,!a.station?240s:payload==Action::stationPreset?1120s:280s);
        if (!a.orbitalPilot()) return;
        if (!a.station) {
            a.perform(Action::deployStation);
            if (!a.station) return;
            continue;
        }
        if (payload==Action::cargoModule) a.perform(Action::nextPort);
        a.perform(Action::stationTransfer);
        if (!a.transferActive()) return;
        history::advance(a,90s);
        if (!a.orbital->pilot.dock.station) return;
        if (payload==Action::stationPreset) {
            a.chase={-.84,-.35,.81,.01};
            return;
        }
        a.perform(Action::play);
        for (int i=0;i<200 && !a.stationJoined();++i) history::advance(a,1s);
        if (!a.stationJoined()) return;
        a.perform(Action::installModule);
        if (!a.atCenter()) return;
    }
}
// Seven guided flights, including a second module on the fore arm and
// two independently pilotable ships. No fabricated orbital states.
void practiceOutpost(Atlas& a) {
    using namespace std::chrono_literals;
    practiceAssembly(a);
    for (int n=0;n<4;++n) {
        if (n) {
            a.perform(n==1?Action::armFore:n==2?Action::armAft:Action::armZenith);
            a.perform(Action::buildRocket);
            a.perform(n==1?Action::surveyModule:n==2?Action::crewModule:Action::cargoModule);
            a.perform(Action::buildLaunch);
            a.perform(Action::groundLaunch);
            history::advance(a,280s);
            if (!a.orbitalPilot()) return;
            a.perform(Action::stationTransfer);
            if (!a.transferActive()) return;
            history::advance(a,90s);
        }
        if (!a.orbitalPilot() || !a.orbital->pilot.dock.station) return;
        a.perform(Action::play);
        for (int i=0;i<240 && !a.stationJoined();++i) history::advance(a,1s);
        if (!a.stationJoined()) return;
        if (n<2) a.perform(Action::installModule);
        else {
            a.perform(Action::missionControl);
            a.perform(Action::fleetHome);
            a.perform(Action::missionControl);
            a.perform(Action::fleetRow2);
        }
        if (!a.atCenter()) return;
    }
    a.perform(Action::fleetRow3);
}
} // namespace stationOps
} // namespace viewer
