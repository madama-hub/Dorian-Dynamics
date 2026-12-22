#include "solar_snapshot.hpp"

#include <chrono>
#include <iomanip>
#include <iostream>
#include <stdexcept>

using namespace std::chrono;
using namespace perihelion;
using namespace solar;

static void check(bool valid,const char* message) {
    if (!valid) throw std::runtime_error(message);
}

static void kepler() {
    const double mu=initial[earthIndex].state.mu;
    Bodies earth{{mu,{},{}}};
    for (Orbit orbit:{Orbit{},Orbit{200,1800},Orbit{800,900},Orbit{35786,0}}) {
        const auto start=orbit.insert();
        const double period=orbit.period();
        std::cout << "h_alt=" << orbit.altitudeKm << " km, i=" << orbit.inclinationTenths/10.
                  << " deg, period=" << period << " s, speed=" << norm(start.velocity) << " m/s\n";
        check(std::abs(norm(start.position)-orbit.radius())<1e-8 &&
              std::abs(norm(start.velocity)-std::sqrt(mu/orbit.radius()))<1e-9 &&
              std::abs(std::atan2(start.velocity.z,start.velocity.y)*180/std::acos(-1.)-
                       orbit.inclinationTenths/10.)<1e-10,"Wrong initial orbit");
        double last=0;
        for (unsigned n:{200u,400u,800u}) {
            const auto closed=coast(start,earth,0,period,n);
            const double error=norm(closed.position-start.position);
            const double order=std::log2(last/error);
            std::cout << "  N=" << n << " miss_m=" << error;
            if (last>0) {
                std::cout << " order=" << order;
                check(order>3.9 && order<4.4,"Unexpected RK4 convergence");
            }
            std::cout << '\n';
            if (n==800) check(error<1,"One-period miss exceeds 1 m");
            last=error;
        }
    }
    const Bodies pair{{1e12,{},{}},{1e14,{1e8,0,0},{}}};
    const double expected=-1+1e14/(99e6*99e6)-.01;
    check(std::abs(relativeGravity(pair,0,{1e6,0,0}).x-expected)<1e-14,"Third-body subtraction");
}

static void sample(unsigned perDay) {
    Simulation world(initialState(),double(solar::day)/perDay);
    auto craft=Orbit{}.insert();
    std::cout << std::setprecision(17);
    for (unsigned k=0;k<=perDay;++k) {
        if (k%(perDay/24)==0) {
            const auto& [r,v]=craft;
            std::cout << world.time_seconds() << ',' << r.x << ',' << r.y << ',' << r.z
                      << ',' << v.x << ',' << v.y << ',' << v.z << '\n';
        }
        if (k==perDay) break;
        craft=coast(craft,world.bodies(),earthIndex,world.step_seconds(),flightSubsteps,earthRadius);
        world.step();
    }
}

static void replay() {
    viewer::SolarSnapshot saved;
    auto& t=saved.time;
    t.advance(3456ms);
    const auto world=t.run().state();
    t.place({});
    const auto launch=t.run().state().steps();
    check(world.bodies()==t.run().state().bodies() && t.run().inFlight(),"Placement disturbed the world");
    saved.inner=false;
    saved.craftView=true;
    t.changeSpeed(6);
    t.advance(21687ms);
    const auto future=t.run().state();
    const auto end=t.run().flight()->state;
    Run control(Timeline::perDay);
    control.advanceTo(future.steps());
    check(control.state().bodies()==future.bodies() && control.state().acceleration()==future.acceleration(),
          "Spacecraft changed the planets");
    t.rewind();
    t.advance(6789ms);
    const auto encoded=saved.encode();
    auto loaded=viewer::SolarSnapshot::decode(encoded);
    auto& replay=loaded.time;
    check(loaded.encode()==encoded && replay.paused() && loaded.craftView &&
          replay.displayCraft()==t.displayCraft(),"Flight did not round-trip");
    replay.seekInsertion();
    check(replay.run().state().steps()==launch && replay.run().flight()->state==Orbit{}.insert(),
          "Missing insertion state");
    replay.singleStep(-1);
    check(!replay.run().inFlight(),"Spacecraft before insertion");
    loaded=viewer::SolarSnapshot::decode(loaded.encode());
    check(!replay.run().inFlight(),"Reopening created a spacecraft early");
    replay.singleStep(1);
    check(replay.run().inFlight(),"Missing spacecraft after forward step");
    replay.seek(1);
    check(replay.run().flight()->state==end && replay.run().state().bodies()==future.bodies(),
          "Rewind lost later flight");
    replay.seekInsertion();
    replay.place({800,900});
    check(replay.latestTicks()==replay.currentTicks() && replay.run().flight()->state==Orbit{800,900}.insert(),
          "Replacement failed");
    replay.removeFlight();
    check(!replay.run().flight() && replay.run().state().bodies()==world.bodies(),"Removal moved planets");
    std::cout << "Flight replay and all ten massive states matched at step " << future.steps() << '\n';
}

static void checkFiles() {
    viewer::SolarSnapshot saved;
    auto& t=saved.time;
    t.place({});
    t.advance(21345ms);
    const auto file=saved.encode();
    check(file.starts_with(viewer::SolarSnapshot::flightHeader),"Missing flight header");
    check(viewer::SolarSnapshot::decode(file).time.displayCraft()==t.displayCraft(),"Epoch insertion");
    // At this time there is just one six-component checkpoint. Repair the
    // checksum so these checks exercise the format and the replay itself.
    auto reject=[&](std::string bytes) {
        const auto checksum=viewer::snapshotChecksum(std::string_view(bytes).substr(0,bytes.size()-8));
        for (int i=0;i<8;++i) bytes[bytes.size()-8+i]=char((checksum>>(8*i))&255);
        try { viewer::SolarSnapshot::decode(bytes); }
        catch (const std::invalid_argument&) { return; }
        throw std::runtime_error("Accepted malformed flight");
    };
    for (auto offset:{56,104,112,120,128,136,144,152}) {
        auto wrong=file;
        wrong[wrong.size()-offset]^=1;
        reject(wrong);
    }
    reject(file.substr(0,file.size()-48));
    t.removeFlight();
    check(saved.encode().starts_with(viewer::SolarSnapshot::header),"Did not return to solar format");
}

int main(int argc,char** argv) {
    if (argc==2) {
        const auto n=std::stoul(argv[1]);
        if (n!=1536 && n!=3072 && n!=6144) return 2;
        sample(n);
        return 0;
    }
    std::cout << std::setprecision(10);
    kepler();
    replay();
    checkFiles();
}
