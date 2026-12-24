#include "flight_state.hpp"

#include <chrono>
#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace {
using namespace solar;
using namespace std::chrono;
using V=perihelion::Vec3;

void check(bool ok,const char* why) {
    if (!ok) throw std::runtime_error(why);
}

std::string bytes(const Ascent& a) {
    StateWriter out;
    flightState::write(out,a);
    return out.bytes;
}

Ascent resume(const Ascent& a) {
    const auto saved=bytes(a);
    StateReader r{saved};
    auto b=flightState::readAscent(r,a.design);
    r.finish();
    check(bytes(b)==saved,"Active recovery save changed on load");
    b.terrain=a.terrain;
    b.paused=false;
    return b;
}

Ascent launch(bool automatic=true) {
    Rocket r;
    r.automatic=automatic;
    Ascent a(r);
    a.rate=0;
    a.setRecovery(true);
    a.launch();
    // A flat 350 m shelf downrange, with the pad itself on the datum.
    a.terrain=[](V u){return u.y>.03?350.:0.;};
    a.advance(142500ms);
    return a;
}

double vacuumError(double h) {
    // At 300 km drag vanishes. A coast from exactly circular initial
    // conditions has a known position independent of the attitude servo.
    const Rocket d;
    Fragment p;
    p.mass=d.stageDryMass(0);
    p.length=d.stages[0].height();
    p.origin={14,0,0};
    constexpr double radius=earthRadius+300000,duration=300.;
    const double n=std::sqrt(initial[earthIndex].state.mu/(radius*radius*radius));
    p.state={{radius,0,0},{0,radius*n,0}};
    Booster b;
    b.separate(p,d,0,0,nullptr);
    b.setAutomatic(false);
    for (int i=0;i<int(duration/h);++i) b.advance(h,d,0,nullptr);
    const auto exact=radius*V{std::cos(n*duration),std::sin(n*duration),0};
    return norm(b.state.position-exact);
}

void release() {
    auto a=launch(false);
    check(a.waiting && a.stageFuel()==15000 && a.thrust==0 && !a.booster.launched(),
          "Manual staging did not honor reserved fuel");
    a=resume(a);
    const auto momentum=a.mass()*a.state.velocity;
    const auto mass=a.mass();
    check(a.separate() && a.booster.active() && a.debris.pieces.empty(),"Duplicate booster");
    const auto& b=a.booster;
    const auto error=norm(momentum-a.mass()*a.state.velocity-b.mass()*b.state.velocity);
    check(error<1e-6 && a.mass()+b.mass()==mass && b.fuel==15000 &&
          std::abs(norm(b.state.velocity-a.state.velocity)-DebrisField::separationSpeed)<1e-10,
          "Separation mass, momentum or spring speed");
    std::cout<<"Separation residual "<<error<<" kg m/s\n";
}

void recovery() {
    auto a=launch();
    check(a.stage()==2 && a.booster.active() && a.booster.separatedAt==142.5 &&
          a.booster.mass()==45000 && a.booster.fuel==15000,"Stock fuel allocation");
    a.advance(275s);
    check(a.booster.phase==Booster::Phase::braking && a.booster.thrust>0 &&
          a.booster.fuel<15000,"Missing powered entry brake");
    auto b=resume(a);
    auto aborted=a;
    aborted.abort();
    aborted.advance(240s);
    check(aborted.booster.success() && !aborted.success(),"Booster stopped at upper abort");
    a.advance(240s);
    for (int i=0;i<240;++i) b.advance(1s);
    const auto& s=a.booster;
    check(s.success() && !a.done() && s.legs && s.fuel>0 && s.fuel<5700 &&
          s.terrainHeight==350 && s.clearance()==0 && s.contactVertical<0 &&
          std::abs(s.contactVertical)<2 && s.contactHorizontal<.25 && bytes(a)==bytes(b),
          "Landing or frame-independent recovery replay");
    const auto fixed=s.state;
    a.advance(700s);
    check(a.success() && a.altitude()>200000 && a.altitude()<500000 &&
          s.state==fixed && s.seconds()+s.separatedAt<a.seconds(),"Missed simultaneous orbit");
    resume(a);
    std::cout<<"Touchdown T+"<<s.separatedAt+s.seconds()<<" s at "<<s.contactVertical
             <<" m/s vertical, "<<s.contactHorizontal<<" m/s lateral, "<<s.fuel
             <<" kg left. Orbit "<<a.altitude()<<" m at T+"<<a.seconds()<<" s\n";
}

void pilot() {
    auto a=launch();
    const auto first=a.booster;
    a.booster.setStick(.4,-.5,.4);
    a.booster.adjust(.1,0.);
    a.advance(500ms);
    check(a.booster.fuel<first.fuel && a.booster.tilt<first.tilt &&
          a.booster.roll<0 && a.booster.yaw<0 && !a.booster.automatic,
          "Manual booster throttle and steering");
    a=resume(a);
    a.booster.setStick(0,0,0);
    a.booster.adjust(-1.,0.);
    a.advance(750s);
    check(a.success() && !a.booster.legs && a.booster.phase==Booster::Phase::crashed,
          "Unpowered booster did not crash independently");
    resume(a);
}
}

int main() {
    std::cout<<std::setprecision(11);
    const double coarse=vacuumError(1./32),fine=vacuumError(1./64);
    check(coarse<.005 && fine<.30*coarse,"Booster vacuum midpoint convergence");
    std::cout<<"300 s vacuum position errors at 32 and 64 Hz "<<coarse<<" and "<<fine<<" m\n";
    release();
    recovery();
    pilot();
}
