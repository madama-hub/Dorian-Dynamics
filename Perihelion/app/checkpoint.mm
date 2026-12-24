#include "checkpoint.hpp"
#include "station.hpp"
#include "orbital_flight.hpp"
#include "flight_state.hpp"
#include "state_io.hpp"
#include "world.hpp"

#include <numbers>
#include <set>
#include <stdexcept>

namespace viewer::checkpoint {
namespace {
using solar::StateReader;
using solar::StateWriter;
using solar::Rocket;

void check(bool valid) {
    if (!valid) throw std::invalid_argument("Damaged or incompatible flight or vehicle file.");
}
std::string finish(StateWriter& out,std::size_t limit) {
    out.word(snapshotChecksum(out.bytes));
    if (out.bytes.size()>limit) throw std::length_error("This save exceeds the file size limit.");
    return std::move(out.bytes);
}
StateReader unpack(std::string_view bytes,std::string_view tag,std::size_t limit) {
    check(bytes.starts_with(tag) && bytes.size()>=tag.size()+8 && bytes.size()<=limit);
    const auto body=bytes.substr(0,bytes.size()-8);
    check(StateReader{bytes.substr(body.size())}.word()==snapshotChecksum(body));
    return {body.substr(tag.size())};
}

// Names are the stable IDs of our fictional parts. Reordering the catalogue
// does not reinterpret existing vehicles. A changed part needs a migration.
template<class Parts>
int part(const Parts& parts,std::string_view id) {
    for (std::size_t i=0;i<parts.size();++i) if (parts[i].name==id) return int(i);
    throw std::invalid_argument("The rocket references an unknown part.");
}
void writeRocket(StateWriter& w,const Rocket& r) {
    check(r.valid());
    w.number(r.payload);
    w.flag(r.automatic);
    const auto& module=solar::modules[r.module];
    w.block(module.name);
    w.number(module.addedMass);
    w.number(module.height);
    w.word(r.stages.size());
    for (const auto& s:r.stages) {
        const auto& engine=solar::engines[s.engine];
        const auto& tank=solar::tanks[s.tank];
        w.block(engine.name);
        w.word(s.engines);
        for (double n:{engine.thrust,engine.exhaustSpeed,engine.mass}) w.number(n);
        w.block(tank.name);
        w.word(s.tanks);
        for (double n:{tank.capacity,tank.dryMass,tank.height}) w.number(n);
    }
    solar::writeAttachments(w,r.parts);
}
Rocket readRocket(StateReader& r,int version) {
    Rocket result;
    result.payload=r.number();
    result.automatic=r.flag();
    // Both rocket 1 and mission 8 included the original 5 m capsule in
    // the stage budget. Crew adds zero mass and retains that exact height.
    result.module=part(solar::modules,version==1?std::string_view("Crew"):r.block(64));
    const auto& module=solar::modules[result.module];
    if (version==1) check(module.addedMass==0 && module.height==5);
    else check(r.number()==module.addedMass && r.number()==module.height);
    result.stages.resize(r.integer(1,4));
    for (auto& s:result.stages) {
        s.engine=part(solar::engines,r.block(64));
        s.engines=r.integer(1,5);
        const auto& engine=solar::engines[s.engine];
        check(r.number()==engine.thrust && r.number()==engine.exhaustSpeed && r.number()==engine.mass);
        s.tank=part(solar::tanks,r.block(64));
        s.tanks=r.integer(1,5);
        const auto& tank=solar::tanks[s.tank];
        check(r.number()==tank.capacity && r.number()==tank.dryMass && r.number()==tank.height);
    }
    if (version>=3) result.parts=solar::readAttachments(r,int(result.stages.size()));
    check(result.valid());
    return result;
}

void writeVehicle(StateWriter& w,const std::optional<Rocket>& vehicle,int stage) {
    w.flag(vehicle.has_value());
    if (vehicle) {
        check(stage>=0 && stage<int(vehicle->stages.size()));
        writeRocket(w,*vehicle);
        w.word(stage);
    }
}
void readVehicle(StateReader& r,std::optional<Rocket>& vehicle,int& stage,const solar::Timeline& time,int version) {
    if (!r.flag()) return; // Pre-0.26 orbital saves may lack an assembly.
    check(time.run().flight() && time.run().flight()->launched);
    vehicle=readRocket(r,version);
    stage=r.integer(0,int(vehicle->stages.size())-1);
}

using StationOrigin=solar::OrbitControl::StationOrigin;
void writeStation(StateWriter& out,const StationOrigin& s) {
    out.word(s.at);
    out.vector(s.base.position); out.vector(s.base.velocity);
    out.number(s.orientation.w); out.vector(s.orientation.v);
    out.number(s.fuel); s.bus.write(out);
}
StationOrigin readStation(StateReader& in) {
    StationOrigin s;
    s.at=in.word();
    s.base={in.vector(),in.vector()};
    s.orientation={in.number(),in.vector()};
    s.fuel=in.number(); s.bus.read(in);
    const auto altitude=norm(s.base.position)-solar::earthRadius;
    check(s.at<=solar::Timeline::limit && altitude>=100000 && altitude<=36000000 &&
          norm(s.base.velocity)<12000 && std::abs(std::hypot(s.orientation.w,norm(s.orientation.v))-1.)<1.e-8 &&
          s.fuel>=0 && s.fuel<=solar::Actuators::capacity);
    return s;
}

// A pilot is bound to an upper stage. Keys describe the live keyboard,
// so the checkpoint only carries hardware and controller state.
void writePilot(StateWriter& w,const solar::OrbitControl& p) {
    const auto& q=p.attitude.orientation;
    w.number(q.w); w.vector(q.v);
    w.vector(p.attitude.omega); w.vector(p.attitude.torque);
    w.flag(p.sas); w.number(p.fuel); w.word(p.remainder);
    const auto& j=p.jets;
    w.flag(j.wheels); w.flag(j.rcs); w.number(j.propellant);
    w.vector(j.momentum); w.vector(j.force); w.vector(j.torque); w.vector(j.wheelTorque);
    p.slosh.write(w);
    p.booster.write(w);
    w.number(p.fuelExchange);
    p.resources.write(w); p.shield.write(w); p.dock.write(w);
    w.word(p.transfer.remaining);
    if (p.transfer.remaining) w.vector(p.transfer.arrival);
    w.flag(p.released.has_value());
    if (p.released) writeStation(w,*p.released);
    if (p.dock.station || p.transfer.remaining) w.word(p.dock.socket);
}

// A module installation commits the current flight. All frames within
// the next flight share one immutable layout, but may target different ports.
void bindStation(const Atlas& a,solar::OrbitControl& p) {
    if (!p.dock.station && !p.transfer.remaining) return;
    p.dock.assembly=a.stationLayout();
    check(a.station && p.dock.assembly.free(p.dock.socket));
}
solar::OrbitControl readPilot(StateReader& r,const Rocket& rocket,int stage,bool sloshing,bool recovery,bool systems,bool persistent,bool modular,bool expanded) {
    solar::OrbitControl p;
    auto& q=p.attitude.orientation;
    q.w=r.number(); q.v=r.vector();
    p.attitude.omega=r.vector(); p.attitude.torque=r.vector();
    p.sas=r.flag(); p.fuel=r.number(); p.remainder=r.integer(0,124999999);
    auto& j=p.jets;
    j.wheels=r.flag(); j.rcs=r.flag(); j.propellant=r.number();
    j.momentum=r.vector(); j.force=r.vector(); j.torque=r.vector(); j.wheelTorque=r.vector();
    check(std::abs(std::hypot(q.w,norm(q.v))-1.)<1.e-8 && norm(p.attitude.omega)<=4.000001 &&
          p.fuel>=rocket.fuel(stage+1) && p.fuel<=rocket.fuel(stage) && j.valid() &&
          norm(j.torque-j.wheelTorque)<=norm(solar::Actuators::jetMoment)+1.e-8);
    if (sloshing) p.slosh.read(r,p.body(rocket,stage).propellant.size());
    if (recovery) p.booster.read(r,rocket);
    if (systems) {
        if (expanded) p.fuelExchange=r.number();
        check(p.fuelExchange>=-rocket.fuel() && p.fuelExchange<1.e12);
        p.resources.read(r,rocket,stage,std::max(0.,p.fuel-rocket.fuel(stage+1)),p.fuelExchange);
        p.shield.read(r); p.dock.read(r,persistent);
    }
    if (persistent) {
        p.transfer.remaining=r.word();
        if (p.transfer.remaining) {
            p.transfer.arrival=r.vector();
            check(!p.dock.active && p.transfer.remaining<=86400000000000ULL &&
                  norm(p.transfer.arrival)>0 && norm(p.transfer.arrival)<5200);
        }
        if (r.flag()) p.released=readStation(r);
        if (modular && (p.dock.station || p.transfer.remaining))
            p.dock.socket=r.integer(0,(expanded?solar::Assembly::capacity:solar::Assembly::ports)-1);
    }
    return p;
}

void saveOrbit(StateWriter& w,const Atlas::OrbitalView& view) {
    // Use an ordinary Earth map as the envelope for this separate timeline.
    // No copy of the large daily history is required for serialization.
    w.block(SolarSnapshot{}.encodeTimeline(view.time));
    writeVehicle(w,view.vehicle,view.active);
    w.flag(view.provisional);
    w.word(view.rateIndex);
    w.number(view.startTime);
    w.word(view.fraction);
    if (view.vehicle) writePilot(w,view.pilot);
}
Atlas::OrbitalView readOrbit(StateReader& r,int rocketVersion,bool pilot,bool sloshing,bool recovery,bool systems,bool persistent,bool modular,bool expanded) {
    auto state=SolarSnapshot::decode(r.block(Snapshot::maxBytes));
    check(state.time.run().inFlight());
    Atlas::OrbitalView view(std::move(state.time));
    readVehicle(r,view.vehicle,view.active,view.time,rocketVersion);
    view.provisional=r.flag();
    view.rateIndex=r.integer(0,int(view.rates.size()-1));
    view.startTime=r.number();
    view.fraction=r.word();
    if (view.vehicle) view.pilot=pilot?readPilot(r,*view.vehicle,view.active,sloshing,recovery,systems,persistent,modular,expanded):
        orbitalFlight::legacyPilot(view.time,*view.vehicle,view.active);
    view.paused=true;
    const auto& flight=*view.time.run().flight();
    const double inserted=flight.insertion*view.time.run().state().step_seconds();
    check(view.fraction<225 && view.startTime>=0 && view.startTime<=inserted &&
          inserted-view.startTime<=3600);
    return view;
}
void loadOrbit(StateReader& r,Atlas& a,int rocketVersion,bool pilot,bool sloshing,bool recovery,bool systems,bool persistent,bool modular,bool expanded) {
    auto& view=a.orbital.emplace(readOrbit(r,rocketVersion,pilot,sloshing,recovery,systems,persistent,modular,expanded));
    const auto& flight=*view.time.run().flight();
    if (view.provisional) {
        check(view.vehicle && *view.vehicle==a.design && flight.launched);
        if (!sloshing)
            check(flight.insertion>=a.time.run().state().steps() &&
                  flight.insertion-a.time.run().state().steps()<=128);
    } else {
        check(a.time.run().inFlight() && flight.insertion==a.time.run().flight()->insertion);
    }
}

double terrain(perihelion::Vec3 up) { return world::height(solar::earthIndex,up); }
}

namespace {
constexpr int frameLimit=250000;
constexpr std::size_t recordLimit=1024*1024;
void writeTape(StateWriter& w,const history::Tape& tape,bool trajectoryInFile) {
    w.flag(tape.end!=0);
    if (!tape.end) return;
    const auto& d=*tape.data;
    const bool separate=d.coast && !trajectoryInFile;
    w.word(d.launchTicks);
    w.word(tape.now);
    w.word(tape.end);
    w.flag(tape.visible);
    w.flag(separate);
    if (separate) w.block(SolarSnapshot{}.encodeTimeline(*d.coast));
    if (d.frames.size()>frameLimit) throw std::length_error("Too many flight records to save.");
    w.word(d.frames.size());
    for (const auto& f:d.frames) {
        w.word(f->at); w.word(f->orbitTicks);
        w.word(f->scale); w.word(int(f->kind));
        w.flag(f->recoveryFields);
        w.flag(f->physics36); w.flag(f->systems); w.flag(f->persistent); w.flag(f->modular); w.flag(f->expanded);
        check(f->bytes.size()<=recordLimit);
        w.block(f->bytes);
        if (w.bytes.size()>maxBytes) throw std::length_error("Flight history exceeds the save limit.");
    }
}

history::Tape readTape(StateReader& r,bool recovery,bool physics36,bool systems,bool persistent,bool modular,bool expanded) {
    history::Tape result;
    if (!r.flag()) return result;
    auto& d=result.write();
    d.launchTicks=r.word();
    result.now=r.word();
    result.end=r.word();
    result.visible=r.flag();
    check(d.launchTicks<=solar::Timeline::limit && result.now<=result.end && result.end &&
          result.end<=history::second*86400*365*100);
    if (r.flag()) {
        auto coast=SolarSnapshot::decode(r.block(Snapshot::maxBytes));
        check(coast.time.run().inFlight());
        d.coast=std::make_shared<solar::Timeline>(std::move(coast.time));
    }
    const auto count=r.integer(1,frameLimit);
    for (int i=0;i<count;++i) {
        auto f=std::make_shared<history::Frame>();
        f->at=r.word(); f->orbitTicks=r.word();
        f->scale=r.integer(1,4096);
        f->kind=history::Kind(r.integer(int(history::Kind::plane),int(history::Kind::ground)));
        check((i?d.frames.back()->at<f->at:f->at==0) && f->at<=result.end &&
              f->orbitTicks<=solar::Timeline::limit && !(f->scale&(f->scale-1)));
        f->recoveryFields=recovery && r.flag();
        f->physics36=physics36 && r.flag();
        f->systems=systems && r.flag();
        f->persistent=persistent && r.flag();
        f->modular=modular && r.flag();
        f->expanded=expanded && r.flag();
        f->bytes=r.block(recordLimit);
        check(!f->bytes.empty());
        d.frames.push_back(std::move(f));
    }
    // A review always retains an exact endpoint to return to.
    check(result.now==result.end || d.frames.back()->at==result.end);
    return result;
}

perihelion::Vec3 input(StateReader& r) {
    const auto v=r.vector();
    check(std::max({std::abs(v.x),std::abs(v.y),std::abs(v.z)})<=1.);
    return v;
}
}

// Reuse the mission vehicle codecs. A record adds the held input for
// deterministic replay, but never a second copy of the ephemeris.
history::Frame frame(const Atlas& a,history::Kind kind,int scale) {
    using history::Kind;
    history::Frame f{a.tape.now,0,scale,kind,{}};
    StateWriter w;
    if (kind==Kind::plane) {
        solar::aircraftState::write(w,*a.plane);
        w.vector(a.plane->stick);
        w.flag(a.plane->brakes);
    } else if (kind==Kind::ascent) {
        writeRocket(w,a.ascent->design);
        solar::flightState::write(w,*a.ascent);
        w.vector(a.ascent->stick);
        w.vector(a.ascent->jets.translation);
    } else if (kind==Kind::ground) {
        solar::flightState::write(w,*a.ground);
    } else {
        w.flag(a.orbital.has_value());
        if (a.orbital) {
            const auto& o=*a.orbital;
            f.orbitTicks=o.time.currentTicks();
            writeVehicle(w,o.vehicle,o.active);
            w.flag(o.provisional); w.word(o.rateIndex);
            w.number(o.startTime); w.word(o.fraction);
            if (o.vehicle) {
                writePilot(w,o.pilot);
                w.vector(o.pilot.stick);
                w.vector(o.pilot.jets.translation);
                w.vector(o.pilot.dock.spinInput); w.vector(o.pilot.dock.jets.translation);
            }
        }
        if (kind==Kind::entry) solar::flightState::write(w,*a.entry);
    }
    f.bytes=std::move(w.bytes);
    return f;
}

void restoreFrame(Atlas& a,const history::Frame& f) {
    using history::Kind;
    StateReader r{f.bytes};
    std::optional<solar::PlaneFlight> plane;
    std::optional<solar::Ascent> ascent;
    std::optional<solar::EntryFlight> entry;
    std::optional<solar::Ground> ground;
    const auto& d=*a.tape.data;
    bool keepOrbit=false;
    if (f.kind==Kind::plane) {
        plane=solar::aircraftState::readFlight(r);
        plane->stick=input(r);
        plane->brakes=r.flag();
    } else if (f.kind==Kind::ascent) {
        const auto rocket=readRocket(r,3);
        ascent=solar::flightState::readAscent(r,rocket,true,true,true,true,f.recoveryFields,f.physics36,f.systems);
        ascent->stick=input(r);
        ascent->jets.translation=input(r);
        ascent->terrain=terrain;
    } else if (f.kind==Kind::ground) {
        ground=solar::flightState::readGround(r);
    } else {
        keepOrbit=r.flag();
        check(keepOrbit || f.kind==Kind::entry);
        if (keepOrbit) {
            check(d.coast && f.orbitTicks<=d.coast->latestTicks());
            std::optional<Rocket> vehicle;
            int stage=0;
            readVehicle(r,vehicle,stage,*d.coast,3);
            const bool provisional=r.flag();
            const auto rate=r.integer(0,int(Atlas::OrbitalView::rates.size()-1));
            const auto start=r.number();
            const auto fraction=r.integer(0,224);
            solar::OrbitControl pilot;
            if (vehicle) {
                pilot=readPilot(r,*vehicle,stage,true,f.recoveryFields,f.systems,f.persistent,f.modular,f.expanded);
                bindStation(a,pilot);
                pilot.stick=input(r);
                pilot.jets.translation=input(r);
                if (f.systems) { pilot.dock.spinInput=input(r); pilot.dock.jets.translation=input(r); }
            }
            if (f.kind==Kind::entry) entry=solar::flightState::readEntry(r,true,f.physics36,f.systems);
            r.finish();
            // The original map may have accepted the insertion since this
            // frame was captured. A return to that map must still be safe.
            if (!a.orbital) a.orbital.emplace(*d.coast);
            auto& o=*a.orbital;
            o.time.seekTicksExact(f.orbitTicks);
            check(o.time.run().inFlight());
            o.vehicle=std::move(vehicle);
            o.active=stage; o.rateIndex=rate; o.startTime=start;
            o.fraction=fraction; o.pilot=std::move(pilot);
            o.provisional=provisional && !(a.time.run().inFlight() &&
                a.time.run().flight()->insertion==o.time.run().flight()->insertion && a.kept.end);
            o.paused=true;
            if (o.vehicle) a.design=*o.vehicle;
        } else entry=solar::flightState::readEntry(r,true,f.physics36,f.systems);
        if (entry) {
            entry->terrain=terrain;
            entry->epoch=(keepOrbit?a.orbital->time:a.time).flightSeconds();
        }
    }
    r.finish();
    if (!keepOrbit) a.orbital.reset();
    if (plane) a.planeDesign=plane->design;
    if (ascent) {
        a.design=ascent->design;
        a.launchInclination=ascent->planeDegrees;
    }
    a.ascent=std::move(ascent);
    a.plane=std::move(plane);
    a.entry=std::move(entry);
    if (ground) a.ground=std::move(ground);
    if (!a.ascent || a.debrisFocus>=int(a.ascent->debris.pieces.size())) a.debrisFocus=-1;
    const int count=a.plane?int(a.plane->tanks.size()):a.ascent?int(a.ascent->tanks().size()):
        a.orbitalPilot()?int(a.orbital->pilot.body(*a.orbital->vehicle,a.orbital->active).propellant.size()):0;
    if (a.fuelTank>=count) a.fuelTank=0;
}

std::string encodeRocket(const Rocket& rocket) {
    StateWriter w{std::string(rocketHeader)};
    writeRocket(w,rocket);
    return finish(w,maxRocketBytes);
}
Rocket decodeRocket(std::string_view bytes) {
    const int version=bytes.starts_with(legacyRocketHeader)?1:bytes.starts_with(v2RocketHeader)?2:3;
    auto r=unpack(bytes,version==1?legacyRocketHeader:version==2?v2RocketHeader:rocketHeader,maxRocketBytes);
    auto rocket=readRocket(r,version);
    r.finish();
    return rocket;
}

std::string encodePlane(const solar::Aircraft& design) {
    StateWriter w{std::string(planeHeader)};
    solar::aircraftState::write(w,design);
    return finish(w,maxPlaneBytes);
}
solar::Aircraft decodePlane(std::string_view bytes) {
    auto r=unpack(bytes,planeHeader,maxPlaneBytes);
    auto design=solar::aircraftState::readAircraft(r);
    r.finish();
    return design;
}

std::string encode(const Atlas& a) {
    if (a.draft || a.plan || a.exploring || a.assembling())
        throw std::invalid_argument("Close the preview before saving this flight.");
    if (a.fleet.empty() && !a.shipId && a.nextShip==1 && !a.controlOpen && !a.station && !a.surface() && !a.kept.end && !a.mapVehicle && a.design==Rocket{} &&
        a.planeDesign==solar::Aircraft{} && a.launchInclination==0)
        return a.SolarSnapshot::encode();

    StateWriter w{std::string(header)};
    w.word(solar::Ascent::hz);
    w.word(solar::Ground::hz);
    w.word(solar::PlaneFlight::hz);
    w.block(a.SolarSnapshot::encode());
    writeRocket(w,a.design);
    w.word(a.launchInclination);
    for (double x:{a.chase.yaw,a.chase.elevation,a.chase.zoom,a.chase.lift}) w.number(x);
    writeVehicle(w,a.mapVehicle,a.mapStage);
    if (a.mapVehicle) writePilot(w,a.mapPilot?*a.mapPilot:
        orbitalFlight::legacyPilot(a.time,*a.mapVehicle,a.mapStage));

    // Range may be parked underneath another flight. The original orbit
    // remains available beneath an uncommitted return for Esc and reset.
    w.flag(a.ground.has_value());
    if (a.ground) solar::flightState::write(w,*a.ground);
    w.flag(a.ascent.has_value());
    if (a.ascent) {
        check(a.ascent->design==a.design);
        solar::flightState::write(w,*a.ascent);
        check(a.debrisFocus>=-1 && a.debrisFocus<int(a.ascent->debris.pieces.size()));
        w.word(a.debrisFocus+1);
        w.flag(a.flightData);
    }
    w.flag(a.orbital.has_value());
    if (a.orbital) saveOrbit(w,*a.orbital);
    w.flag(a.entry.has_value());
    if (a.entry) solar::flightState::write(w,*a.entry);
    solar::aircraftState::write(w,a.planeDesign);
    w.flag(a.plane.has_value());
    if (a.plane) {
        check(!a.ground && !a.mission());
        solar::aircraftState::write(w,*a.plane);
    }
    w.flag(a.flyingView() && a.flightMap);
    w.flag(a.pilotingBooster());
    writeTape(w,a.tape,a.orbital.has_value());
    writeTape(w,a.kept,true);
    w.flag(a.station.has_value());
    if (a.station) {
        writeStation(w,a.station->origin);
        a.station->assembly.write(w);
        w.word(a.station->selected+1);
    }
    w.flag(a.centerOpen);
    w.word(a.nextShip); w.word(a.shipId);
    w.word(a.fleet.size());
    for (const auto& s:a.fleet) {
        w.word(s.id); w.word(s.since);
        saveOrbit(w,s.flight);
        if (w.bytes.size()>maxBytes) throw std::length_error("Fleet exceeds the mission save limit.");
    }
    w.flag(a.controlOpen);
    w.word(a.controlSelection);
    return finish(w,maxBytes);
}

Atlas decode(std::string_view bytes) {
    // Missions 8, 9 and 10 stored rocket formats 1, 2 and 3 respectively,
    // including the assemblies in both potential orbital histories.
    const int rocketVersion=bytes.starts_with(legacyHeader)?1:bytes.starts_with(v9Header)?2:3;
    const auto tag=rocketVersion==1?legacyHeader:rocketVersion==2?v9Header:
        bytes.starts_with(v10Header)?v10Header:bytes.starts_with(v11Header)?v11Header:bytes.starts_with(v12Header)?v12Header:
        bytes.starts_with(v13Header)?v13Header:bytes.starts_with(v14Header)?v14Header:
        bytes.starts_with(v15Header)?v15Header:bytes.starts_with(v16Header)?v16Header:
        bytes.starts_with(v17Header)?v17Header:bytes.starts_with(v18Header)?v18Header:
        bytes.starts_with(v19Header)?v19Header:bytes.starts_with(v20Header)?v20Header:header;
    const bool expanded=tag==header;
    const bool modular=expanded || tag==v20Header;
    const bool fleet=modular || tag==v19Header;
    const bool persistent=fleet || tag==v18Header;
    const bool systems=persistent || tag==v17Header;
    const bool physics36=tag==v16Header || systems;
    const bool recovery=tag==v15Header || physics36;
    const bool sloshing=tag==v14Header || recovery;
    const bool pilot=tag==v13Header || sloshing;
    const bool dynamics=tag==v12Header || pilot;
    auto r=unpack(bytes,tag,maxBytes);
    check(r.word()==solar::Ascent::hz && r.word()==solar::Ground::hz);
    if (rocketVersion>=2) check(r.word()==solar::PlaneFlight::hz);
    Atlas a{SolarSnapshot::decode(r.block(Snapshot::maxBytes))};
    a.design=readRocket(r,rocketVersion);
    a.launchInclination=r.integer(0,180);
    a.chase={r.number(),r.number(),r.number(),r.number()};
    check(std::abs(a.chase.yaw)<=std::numbers::pi && a.chase.elevation>=-1.46 &&
          a.chase.elevation<=1.52 && a.chase.zoom>=.17 && a.chase.zoom<=50000 &&
          std::abs(a.chase.lift)<=1);
    readVehicle(r,a.mapVehicle,a.mapStage,a.time,rocketVersion);
    if (a.mapVehicle) a.mapPilot=pilot?readPilot(r,*a.mapVehicle,a.mapStage,sloshing,recovery,systems,persistent,modular,expanded):
        orbitalFlight::legacyPilot(a.time,*a.mapVehicle,a.mapStage);
    if (r.flag()) a.ground=solar::flightState::readGround(r);
    if (r.flag()) {
        a.ascent=solar::flightState::readAscent(r,a.design,tag==v11Header || dynamics,dynamics,pilot,sloshing,recovery,physics36,systems);
        if (dynamics) {
            a.debrisFocus=r.integer(0,int(a.ascent->debris.pieces.size()))-1;
            a.flightData=r.flag();
        }
        a.ascent->terrain=terrain;
        check(a.ascent->phase==solar::Ascent::Phase::ready || a.ascent->planeDegrees==a.launchInclination);
    }
    if (r.flag()) {
        check(!a.ascent);
        loadOrbit(r,a,rocketVersion,pilot,sloshing,recovery,systems,persistent,modular,expanded);
    }
    if (r.flag()) {
        const auto& clock=a.orbital?a.orbital->time:a.time;
        check(!a.ascent && clock.run().inFlight());
        a.entry=solar::flightState::readEntry(r,dynamics,physics36,systems);
        a.entry->epoch=clock.flightSeconds();
        a.entry->terrain=terrain;
        if (a.entry->phase==solar::EntryFlight::Phase::ready) check(a.entry->state==clock.displayCraft());
    }
    if (rocketVersion>=2) {
        a.planeDesign=solar::aircraftState::readAircraft(r);
        if (r.flag()) {
            check(!a.ground && !a.mission());
            a.plane=solar::aircraftState::readFlight(r);
        }
        a.flightMap=r.flag();
        check(!a.flightMap || a.flyingView());
    }
    if (sloshing) {
        a.boosterFocus=recovery && r.flag();
        check(!a.boosterFocus || a.recoveryStage());
        if (a.recoveryStage()) a.boosterControls().stick={};
        a.tape=readTape(r,recovery,physics36,systems,persistent,modular,expanded);
        a.kept=readTape(r,recovery,physics36,systems,persistent,modular,expanded);
        check(!a.tape.end || a.flyingView());
        check(!a.kept.end || a.time.run().flight());
        if (a.orbital && a.orbital->provisional) {
            const auto start=a.tape.data?a.tape.data->launchTicks/solar::Timeline::ticksPerStep:
                a.time.run().state().steps();
            const auto insertion=a.orbital->time.run().flight()->insertion;
            check(insertion>=start && insertion-start<=128);
        }
    }
    if (persistent) {
        if (r.flag()) {
            auto& station=a.station.emplace();
            station.origin=readStation(r);
            if (modular) {
                station.assembly.read(r,expanded);
                station.selected=r.integer(0,expanded?solar::Assembly::capacity:solar::Assembly::ports)-1;
                check(station.selected<0 || station.assembly.free(station.selected));
            }
        }
        a.centerOpen=r.flag();
        if (a.orbital) {
            const auto& p=a.orbital->pilot;
            check(a.station || !(p.dock.station || p.transfer.remaining || p.released));
        }
        if (a.mapPilot) check(!a.mapPilot->transfer.remaining && (a.station || !a.mapPilot->released));
    }
    if (fleet) {
        a.nextShip=r.integer(1,INT_MAX-1);
        a.shipId=r.integer(0,a.nextShip-1);
        check(!a.shipId || a.mapVehicle || a.orbitalPilot());
        std::set<int> ids{a.shipId};
        int visitors=0;
        const int n=r.integer(0,a.nextShip-1);
        for (int i=0;i<n;++i) {
            const int id=r.integer(1,a.nextShip-1);
            const auto since=r.word();
            check(ids.insert(id).second);
            auto view=readOrbit(r,3,true,true,true,true,true,modular,expanded);
            const auto& flight=*view.time.run().flight();
            const auto& p=view.pilot;
            check(!view.provisional && view.vehicle && !p.transfer.remaining && !p.released &&
                  since<=view.time.currentTicks() && since>=flight.insertion*solar::Timeline::ticksPerStep &&
                  (flight.burns.empty() || flight.burns.back().ticks()<=since));
            if (p.dock.active) {
                check(a.station && p.dock.station && p.dock.joined && !p.dock.release &&
                      ++visitors<=(expanded?solar::Assembly::ports:1));
                // 0.43 kept the common orbit only in the sole visitor's record.
                if (!expanded) {
                    view.time.sampleAt(since);
                    stationOps::parkVisitor(a,view);
                }
            }
            a.fleet.push_back({id,since,std::move(view)});
        }
        a.controlOpen=r.flag();
        a.controlSelection=r.integer(0,INT_MAX-1);
        check(!a.controlOpen || !(a.ascent || a.entry || a.ground || a.plane));
        if (a.controlSelection>n+1) a.controlSelection=0;
    }
    if (a.station) {
        const auto all=a.stationLayout(); // rejects duplicate or disconnected berths
        if (!expanded) stationOps::selectFree(a);
        check(a.station->selected<0?a.freePorts()==0:all.free(a.station->selected));
        for (auto& ship:a.fleet) if (ship.flight.pilot.dock.station)
            ship.flight.pilot.dock.assembly=a.stationLayout(ship.id);
    }
    if (a.orbital) bindStation(a,a.orbital->pilot);
    if (a.mapPilot) bindStation(a,*a.mapPilot);
    r.finish();
    return a;
}
} // namespace viewer::checkpoint
