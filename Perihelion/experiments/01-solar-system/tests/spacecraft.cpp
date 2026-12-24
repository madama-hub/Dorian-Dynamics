#include "ascent.hpp"
#include "atmosphere.hpp"
#include "entry.hpp"
#include "ground.hpp"
#include "solar_snapshot.hpp"

#include <chrono>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <stdexcept>
#include <string_view>

using namespace std::chrono;
using namespace perihelion;
using namespace solar;

static void check(bool valid,const char* message) {
    if (!valid) throw std::runtime_error(message);
}

static void rotationAndAir() {
    // Constant torque about a principal axis gives theta = torque * t² / (2 I).
    Attitude spin;
    spin.advance({2,0,0},{2,3,3},1);
    check(spin.omega.x==1 &&
          norm(spin.orientation.rotate({0,1,0})-Vec3{0,std::cos(.5),std::sin(.5)})<1e-12,
          "Constant roll torque");

    // Free symmetric top, I=(2,3,3). With omega_x=3, Euler's equations
    // reduce to omega_y' = omega_z and omega_z' = -omega_y.
    double previous=0;
    for (int n:{16,32,64}) {
        Attitude top;
        top.omega={3,1,0};
        for (int i=0;i<n;++i) top.advance({},{2,3,3},1./n);
        const auto error=norm(top.omega-Vec3{3,std::cos(1.),-std::sin(1.)});
        std::cout << "Free top dt 1/" << n << " s, rate error " << error << " rad/s\n";
        check(error<.17/(n*n) && (!previous || std::abs(previous/error-4)<.05),
              "Free top midpoint convergence");
        previous=error;
    }

    check(std::abs(atmosphere::pressure(0,100)-6125)<1e-9 &&
          norm(atmosphere::drag(0,{60,0,80},100)-Vec3{-36.75,0,-49})<1e-10,
          "Sea-level dynamic pressure and drag");
    check(atmosphere::heating(0,200,1)==8*atmosphere::heating(0,100,1) &&
          atmosphere::heating(0,100,0)==0 && atmosphere::heating(0,1e300,1)==0,
          "Convective flux scaling and finite guards");
}

static void launchAndHop() {
    rotationAndAir();
    // Independent mass ledger in tonnes. The booster stays attached until
    // after its burn, so the first denominator includes its 30 t dry mass.
    Rocket design;
    const double ideal=3000*std::log(422./122)+3550*std::log(92./12);
    check(design.mass()==422000 && design.mass(1)==92000,"Loaded stack masses");
    check(std::abs(design.deltaV()-ideal)<1e-8,"Staged ideal delta-v");

    // 6 MN / (3000 m/s) empties 300 t of booster tanks in 150 seconds.
    Ascent guided(design);
    design.automatic=false;
    Ascent manual(design);
    guided.rate=manual.rate=0; // 1x
    guided.launch();
    manual.launch();
    auto steer=guided;
    steer.adjust(-.1,4,5,10);
    check(!steer.autopilot && steer.angularRate()==0 && steer.thrust==5400000,
          "Control should change thrust without teleporting attitude");
    steer.advance(3s);
    const auto axes=steer.localBasis();
    // At launch Ixx is about 10^6 kg m². Even full 15 kN m wheel
    // torque cannot turn this stack through 10 degrees in three seconds.
    check(steer.state.position.z>2 && steer.tilt>3 && steer.yaw>4 &&
          steer.roll>3 && steer.roll<4 && steer.jets.saturation()>.99 &&
          axes[1].z<0 && norm(rotation::cross(axes[0],axes[1])-axes[2])<1e-12,
          "Manual attitude and lateral acceleration");
    steer.setAutopilot(true);
    steer.advance(12s);
    check(steer.throttle==1 && std::abs(steer.yaw)+std::abs(steer.roll)<1e-3,
          "Return to guided flight");
    steer.abort();
    check(steer.done() && !steer.success() && steer.thrust==0,"Ascent abort");
    guided.advance(150s);
    manual.advance(150s);
    check(manual.waiting && manual.stage()==1 && manual.mass()==122000 &&
          manual.stageFuel()==0 && manual.thrust==0,"Manual burnout");
    auto hold=manual;
    hold.advance(1s);
    check(hold.waiting && hold.mass()==122000 && hold.state!=manual.state,"Unpowered staging coast");
    check(guided.stage()==2 && guided.lastSeparationTime==150 && guided.mass()==92000 &&
          manual.separate() && manual.mass()==92000 && manual.state==guided.state,"Stage separation");
    guided.advance(1200s);
    manual.advance(1200s);
    check(guided.success() && manual.success() && manual.state==guided.state &&
          guided.seconds()==1265.625 && std::abs(guided.altitude()-445764)<2,
          "Pressure-dependent reference ascent changed");
    check(guided.heatLoad>0 && guided.peakHeatRate>guided.heatRate,"Ascent heating");

    const auto injected=solar::earth::inertial(guided.state,guided.seconds());
    EntryFlight entry(injected);
    auto post=injected;
    post.velocity=(1+entry.burn.prograde/norm(post.velocity))*post.velocity;
    entry.terrain=[](Vec3){ return 350.; };
    entry.launch(post);
    entry.advance(5000s);
    check(entry.success() && std::abs(entry.altitude()-350)<1e-6 && entry.height()==0,
          "Entry did not land on elevated terrain");
    check(entry.peakHeatRate>guided.peakHeatRate && entry.heatLoad>guided.heatLoad &&
          std::isfinite(entry.heatLoad),"Entry heating");
    std::cout << "Heat exposure in J/m², ascent " << guided.heatLoad
              << ", entry " << entry.heatLoad << ", touchdown " << entry.speed() << " m/s\n";

    // Isotropic drag scales both horizontal components equally. At fixed
    // angles their velocity ratio equals the thrust ratio, even as mass falls.
    Ground hop;
    hop.adjust(0,6,8);
    hop.launch();
    hop.advance(1s);
    const double rad=std::numbers::pi/180;
    const double lateral=std::sin(8*rad)/std::tan(6*rad);
    check(hop.z>0 && hop.vx>0 && std::abs(hop.vz/hop.vx-lateral)<1e-10,"Lateral thrust direction");
    Ground arrival;
    arrival.phase=Ground::Phase::flying;
    arrival.automatic=false;
    arrival.throttle=0;
    arrival.x=Ground::target;
    arrival.y=.005;
    arrival.vy=-1;
    arrival.vx=arrival.vz=1.5;
    arrival.advance(10ms);
    check(arrival.phase==Ground::Phase::crashed,"Combined landing speed must exceed 2 m/s");
    std::cout << "Mass " << design.mass() << " kg, ideal delta-v " << design.deltaV()
              << " m/s, separation " << guided.lastSeparationTime << " s, insertion "
              << guided.altitude() << " m, bank velocity ratio error " << hop.vz/hop.vx-lateral << '\n';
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
        craft=coast(craft,world.bodies(),earthIndex,world.step_seconds(),flightSubsteps,earthRadius,solar::earth::figure);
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
    std::cout << std::setprecision(10);
    if (argc==2) {
        if (std::string_view(argv[1])=="launch") {
            launchAndHop();
            return 0;
        }
        const auto n=std::stoul(argv[1]);
        if (n!=1536 && n!=3072 && n!=6144) return 2;
        sample(n);
        return 0;
    }
    launchAndHop();
    kepler();
    replay();
    checkFiles();
}
