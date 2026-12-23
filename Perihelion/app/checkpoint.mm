#include "checkpoint.hpp"
#include "orbital_flight.hpp"
#include "flight_state.hpp"
#include "state_io.hpp"
#include "world.hpp"

#include <numbers>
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
}
solar::OrbitControl readPilot(StateReader& r,const Rocket& rocket,int stage) {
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
void loadOrbit(StateReader& r,Atlas& a,int rocketVersion,bool pilot) {
    auto state=SolarSnapshot::decode(r.block(Snapshot::maxBytes));
    check(state.time.run().inFlight());
    auto& view=a.orbital.emplace(std::move(state.time));
    readVehicle(r,view.vehicle,view.active,view.time,rocketVersion);
    view.provisional=r.flag();
    view.rateIndex=r.integer(0,int(view.rates.size()-1));
    view.startTime=r.number();
    view.fraction=r.word();
    if (view.vehicle) view.pilot=pilot?readPilot(r,*view.vehicle,view.active):
        orbitalFlight::legacyPilot(view.time,*view.vehicle,view.active);
    view.paused=true;
    const auto& flight=*view.time.run().flight();
    const double inserted=flight.insertion*view.time.run().state().step_seconds();
    check(view.fraction<225 && view.startTime>=0 && view.startTime<=inserted &&
          inserted-view.startTime<=3600);
    if (view.provisional) {
        check(view.vehicle && *view.vehicle==a.design && flight.launched);
        check(flight.insertion>=a.time.run().state().steps() &&
              flight.insertion-a.time.run().state().steps()<=128);
    } else {
        check(a.time.run().inFlight() && flight.insertion==a.time.run().flight()->insertion);
    }
}

double terrain(perihelion::Vec3 up) { return world::height(solar::earthIndex,up); }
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
    if (!a.surface() && !a.mapVehicle && a.design==Rocket{} &&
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
    return finish(w,maxBytes);
}

Atlas decode(std::string_view bytes) {
    // Missions 8, 9 and 10 stored rocket formats 1, 2 and 3 respectively,
    // including the assemblies in both potential orbital histories.
    const int rocketVersion=bytes.starts_with(legacyHeader)?1:bytes.starts_with(v9Header)?2:3;
    const auto tag=rocketVersion==1?legacyHeader:rocketVersion==2?v9Header:
        bytes.starts_with(v10Header)?v10Header:bytes.starts_with(v11Header)?v11Header:bytes.starts_with(v12Header)?v12Header:header;
    const bool dynamics=tag==v12Header || tag==header;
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
    if (a.mapVehicle) a.mapPilot=tag==header?readPilot(r,*a.mapVehicle,a.mapStage):
        orbitalFlight::legacyPilot(a.time,*a.mapVehicle,a.mapStage);
    if (r.flag()) a.ground=solar::flightState::readGround(r);
    if (r.flag()) {
        a.ascent=solar::flightState::readAscent(r,a.design,tag==v11Header || dynamics,dynamics,tag==header);
        if (dynamics) {
            a.debrisFocus=r.integer(0,int(a.ascent->debris.pieces.size()))-1;
            a.flightData=r.flag();
        }
        a.ascent->terrain=terrain;
        check(a.ascent->phase==solar::Ascent::Phase::ready || a.ascent->planeDegrees==a.launchInclination);
    }
    if (r.flag()) {
        check(!a.ascent);
        loadOrbit(r,a,rocketVersion,tag==header);
    }
    if (r.flag()) {
        const auto& clock=a.orbital?a.orbital->time:a.time;
        check(!a.ascent && clock.run().inFlight());
        a.entry=solar::flightState::readEntry(r,dynamics);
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
    r.finish();
    return a;
}
} // namespace viewer::checkpoint
