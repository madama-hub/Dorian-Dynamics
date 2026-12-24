#include "rendezvous.hpp"
#include "ascent.hpp"
#include "earth.hpp"

#include <chrono>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <stdexcept>

namespace {
using namespace solar;
using namespace std::chrono;
using perihelion::Vec3;
using perihelion::Tracer;
constexpr Vec3 offset{0,0,-40};

void check(bool valid,const char* why) {
    if (!valid) throw std::runtime_error(why);
}

void advanceBoth(Timeline& chaser,Timeline& station,nanoseconds time) {
    Timeline::Ticks a=0,b=0;
    chaser.advanceFlight(time,a);
    station.advanceFlight(time,b);
    check(a==0 && b==0 && chaser.currentTicks()==station.currentTicks(),"Clocks out of sync");
}

Rendezvous planAndReplay(Timeline chaser,Timeline station,double budget,Vec3 goal=offset) {
    const auto a=chaser.displayCraft(),b=station.displayCraft();
    const auto start=steady_clock::now();
    const auto plan=rendezvous(chaser,station,goal);
    const auto duration=duration_cast<milliseconds>(steady_clock::now()-start);
    check(plan.valid,"No transfer");
    check(chaser.displayCraft()==a && station.displayCraft()==b,"Plan mutated a live flight");
    const double dv=norm(plan.departure)+norm(plan.arrival);
    std::cout<<"Initial range "<<norm(a.position-b.position)<<" m, departure "
             <<norm(plan.departure)<<" m/s, arrival "<<norm(plan.arrival)
             <<" m/s, cost "<<dv<<" m/s over "<<plan.seconds
             <<" s, computed in "<<duration.count()<<" ms\n";
    check(dv<budget && plan.seconds>0 && std::fmod(plan.seconds,225)==0,"Infeasible transfer");
    chaser.discardFuture();
    station.discardFuture();
    check(chaser.pulse(plan.departure),"Cannot depart");
    advanceBoth(chaser,station,seconds(int(plan.seconds)));
    const auto before=chaser.displayCraft();
    check(chaser.pulse(plan.arrival),"Cannot brake");
    const auto c=chaser.displayCraft(),s=station.displayCraft();
    const double miss=norm(c.position-(s.position+goal)),speed=norm(c.velocity-s.velocity);
    std::cout<<"Replay miss "<<miss<<" m, velocity mismatch "<<speed<<" m/s\n";
    check(c.position==before.position && miss==plan.miss && miss<.001 && speed<1e-10,
          "Burn displaced craft, missed stand-off or failed to match velocity");
    return plan;
}

// Rerun the same commands with finer tracer steps, leaving the gravity
// sources on their original ephemeris and comparing the relative endpoint.
double refined(const Timeline& chaser,const Timeline& station,const Rendezvous& plan,unsigned n) {
    auto world=chaser.run().state();
    auto a=chaser.displayCraft(),b=station.displayCraft();
    a.velocity=a.velocity+plan.departure;
    const auto dt=world.step_seconds();
    for (int i=0;i<int(plan.seconds/dt);++i) {
        a=coast(a,world.bodies(),earthIndex,dt,n,earthRadius,earth::figure);
        b=coast(b,world.bodies(),earthIndex,dt,n,earthRadius,earth::figure);
        world.step();
    }
    const double miss=norm(a.position-(b.position+offset));
    std::cout<<n<<" substeps: miss "<<miss<<" m, velocity mismatch "
             <<norm(a.velocity+plan.arrival-b.velocity)<<" m/s\n";
    return miss;
}

// Isolate the same post-burn state in a point-mass field. From vis-viva
// and Kepler's third law it must return to the start after one period.
void kepler(Tracer state,Vec3 departure) {
    state.velocity=state.velocity+departure;
    const double mu=initial[earthIndex].state.mu;
    const double speed=norm(state.velocity);
    const double a=1/(2/norm(state.position)-speed*speed/mu);
    const double period=2*std::numbers::pi*a*std::sqrt(a/mu);
    const perihelion::Bodies sources{{mu,{},{}}};
    auto error=[&](unsigned steps) {
        const auto end=coast(state,sources,0,period,steps);
        return norm(end.position-state.position);
    };
    const auto coarse=error(800),fine=error(1600);
    std::cout<<"Point-mass period "<<period<<" s, closure at 800 and 1600 steps "
             <<coarse<<" and "<<fine<<" m\n";
    check(coarse<.1 && fine<.1*coarse,"Kepler period closure or step convergence");
}

Ascent launch(bool station) {
    Rocket design;
    if (station) design.module=stationModule;
    Ascent ascent(design);
    ascent.setRecovery(true);
    ascent.rate=0;
    ascent.launch();
    ascent.advance(3600s);
    check(ascent.success(),"Launch failed");
    return ascent;
}

void pair() {
    Timeline deployed;
    const auto first=launch(true);
    check(deployed.insertLaunch(first.state,first.worldSteps(),0,true),"Station insertion failed");
    const auto second=launch(false);
    Timeline station=deployed,chaser=deployed;
    check(chaser.insertLaunch(second.state,second.worldSteps(),0,true),"Chaser insertion failed");
    Timeline::Ticks rem=0;
    station.advanceFlight(nanoseconds(28125000000LL*second.worldSteps()),rem);
    std::cout<<"Station "<<first.altitude()<<" m, chaser "<<second.altitude()<<" m\n";
    const auto plan=planAndReplay(chaser,station,1570);
    kepler(chaser.displayCraft(),plan.departure);
    const auto fine=refined(chaser,station,plan,flightSubsteps*2);
    const auto finer=refined(chaser,station,plan,flightSubsteps*4);
    check(finer<1 && std::abs(fine-finer)<.1,"Unexpected integration sensitivity");

    // Let the station coast before the second rollout and give the pilot
    // time at insertion. Different inertial stand-offs model port pointing.
    struct Delay { int steps; milliseconds after; Vec3 direction; };
    for (Delay delay:{Delay{1,11250ms,{40,0,0}},Delay{8,137250ms,{0,-40,0}},
                      Delay{17,499500ms,{24,32,0}}}) {
        station=deployed;
        station.advanceFlight(nanoseconds(28125000000LL*delay.steps),rem);
        chaser=station;
        check(chaser.insertLaunch(second.state,second.worldSteps(),0,true),"Delayed insertion failed");
        station.advanceFlight(nanoseconds(28125000000LL*second.worldSteps()),rem);
        advanceBoth(chaser,station,delay.after);
        planAndReplay(chaser,station,1570,delay.direction);
    }
}

void fractional() {
    Timeline station,chaser;
    check(!rendezvous(chaser,station,offset).valid,"Planned without craft");
    station.place({400,516});
    chaser.place({380,516});
    station.singleStep(1);
    check(!rendezvous(chaser,station,offset).valid,"Planned across epochs");
    chaser.singleStep(1);
    advanceBoth(chaser,station,11250ms);
    const auto now=chaser.currentTicks();
    advanceBoth(chaser,station,225s);
    check(station.pulse({0,75,0}) && chaser.pulse({0,-75,0}),"Future burns");
    chaser.seekTicksExact(now);
    station.seekTicksExact(now);
    planAndReplay(chaser,station,500);
    check(station.run().flight()->burns.size()==1 && chaser.run().flight()->burns.size()==1,
          "Planning discarded future events");
    Timeline low;
    auto point=Orbit{}.insert();
    point.position={earthRadius+120000,0,0};
    check(low.insertLaunch(point,0),"Low injection");
    Timeline sameEpoch;
    sameEpoch.place({400,516});
    check(!rendezvous(low,sameEpoch,offset).valid,"Planned below clearance floor");
}
}
int main() {
    std::cout<<std::setprecision(10)<<std::unitbuf;
    pair();
    fractional();
}
