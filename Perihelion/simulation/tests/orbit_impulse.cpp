#include "solar_snapshot.hpp"
#include "earth.hpp"

#include <chrono>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
using namespace solar;
using namespace std::chrono;
using perihelion::Vec3;
using viewer::SolarSnapshot;

void check(bool ok,const char* why) {
    if (!ok) throw std::runtime_error(why);
}

Timeline reload(const Timeline& t) {
    const auto bytes=SolarSnapshot{}.encodeTimeline(t);
    check(bytes.starts_with(SolarSnapshot::pulseHeader),"Missing pulse format");
    const auto saved=SolarSnapshot::decode(bytes);
    check(saved.encode()==bytes && saved.time.paused() &&
          saved.time.displayCraft()==t.displayCraft(),"Fractional replay on load");
    return saved.time;
}

void pulseAndReplay() {
    Timeline t;
    Timeline::Ticks remainder=0;
    const Vec3 dv{.1,-.15,.05};
    check(!t.pulse(dv),"Pulse without a spacecraft");
    check(t.insertLaunch(Orbit{}.insert(),Timeline::perDay-1),"Insertion");
    auto untouched=t;
    t.advanceFlight(11250ms,remainder); // exactly 40% of the final step of day zero
    const auto tick=t.currentTicks();
    const auto start=t.run().flight()->state;
    const auto before=t.displayCraft();
    check(!t.pulse({}) && !t.pulse({std::numeric_limits<double>::quiet_NaN(),0,0}) &&
          !t.pulse({8000,0,0}) && t.run().flight()->burns.empty(),"Invalid pulse accepted");
    check(t.pulse(dv) && t.pulse(dv),"Same-tick pulses");
    const auto after=t.displayCraft();
    check(t.currentTicks()==tick && t.run().flight()->state==start &&
          after.position==before.position && after.velocity==before.velocity+dv+dv,
          "Resolved impulse displaced craft or changed anchor");
    const double energy=.5*(norm(after.velocity)*norm(after.velocity)-
                             norm(before.velocity)*norm(before.velocity));
    const auto v=before.velocity;
    const double expected=2*(v.x*dv.x+v.y*dv.y+v.z*dv.z)+2*norm(dv)*norm(dv);
    check(std::abs(energy-expected)<1e-7,"Impulse energy identity");
    auto restored=reload(t);
    check(restored.run().flight()->launched,"Lost launch provenance");
    // Independent fine RK4 coast from the impulse instant. Advance each
    // gravity source to the new origin of the within-step drift.
    auto sources=t.run().state().bodies();
    for (auto& b:sources) b.position=b.position+11.25*b.velocity;
    const auto reference=coast(after,sources,earthIndex,16.875,64,earthRadius,earth::figure);
    t.singleStep(1);
    restored.singleStep(1);
    untouched.singleStep(1);
    const auto boundary=t.displayCraft();
    const double error=norm(boundary.position-reference.position);
    check(error<1e-4 && restored.displayCraft()==boundary &&
          t.run().state().bodies()==untouched.run().state().bodies(),"Coast through day boundary");
    check(t.pulse(dv) && t.displayCraft().velocity==boundary.velocity+dv &&
          t.run().flight()->checkpoints.back()==boundary,"Pre-impulse day checkpoint");
    const auto daily=t.displayCraft();
    t.singleStep(1);
    const auto end=t.displayCraft();
    t.seekInsertion();
    auto replay=reload(t);
    check(replay.displayCraft()==start,"Future impulses applied early");
    replay.advanceFlight(11250ms,remainder);
    check(replay.displayCraft()==after,"Pulses missing after rewind");
    replay.singleStep(1);
    check(replay.displayCraft()==daily,"Day-boundary impulse applied twice");
    replay.seek(1);
    check(replay.displayCraft()==end,"Recorded future diverged");
    std::cout<<"Impulse energy error "<<energy-expected<<" J/kg, coast position error "
             <<error<<" m vs 64 subdivisions\n";
}

void plansAndBranches() {
    Timeline t;
    t.place({});
    Timeline::Ticks rem=0;
    t.advanceFlight(1125ms,rem);
    check(t.pulse({0,.02,0}),"First impulse");
    const auto now=t.currentTicks();
    const auto at=t.displayCraft();
    t.advanceFlight(1125ms,rem);
    check(t.pulse({0,-.02,0}),"Second impulse");
    t.seek(.5);
    check(t.currentTicks()==now && t.displayCraft()==at,"Rewind within a step");
    const Maneuver impulse{0,2,1,-1};
    const auto trial=t.predict(impulse);
    check(trial.valid && trial.before==at && t.execute(impulse) && t.displayCraft()==trial.after &&
          t.currentTicks()==now && t.latestTicks()==now && t.run().flight()->burns.size()==2,
          "Immediate plan lost fractional burn or recorded future");
    auto restored=reload(t);
    restored.singleStep(1);
    check(restored.displayCraft().position==trial.path.at(1),"Preview diverged at first boundary");
    t.advanceFlight(2250ms,rem);
    const Maneuver later{4,5,0,0};
    const auto preview=t.predict(later);
    check(preview.valid && t.execute(later) && t.displayCraft()==preview.after &&
          t.currentTicks()==4*Timeline::ticksPerStep,"Delayed plan changed on commit");
    t.seekInsertion();
    t.advanceFlight(1125ms,rem);
    check(t.pulse({1,0,0}) && t.run().flight()->burns.size()==3 && t.latestTicks()==now,
          "New impulse failed to replace future maneuver");
    check(!reload(t).run().flight()->launched,"Probe changed to launch");
}

void continuous() {
    Timeline t;
    t.place({});
    Timeline::Ticks rem=0;
    for (int i=0;i<230;++i) {
        t.advanceFlight(125ms,rem);
        check(t.pulse({.0001,0,0}),"Pulse train rejected");
    }
    const auto end=t.displayCraft();
    check(t.run().state().steps()==1 && t.run().flight()->burns.size()==230,
          "World cadence changed");
    t.seekInsertion();
    t.advanceFlight(28750ms,rem);
    check(t.displayCraft()==end && reload(t).displayCraft()==end,"Pulse train replay");
}
}

int main() {
    std::cout<<std::setprecision(12);
    pulseAndReplay();
    plansAndBranches();
    continuous();
}
