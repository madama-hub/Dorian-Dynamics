#include "booster.hpp"
#include "earth.hpp"

#include <algorithm>
#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace {
using namespace solar;
using V=perihelion::Vec3;
const Rocket rocket;
void check(bool good,const char* why) {
    if (!good) throw std::runtime_error(why);
}
Booster drop(double height,V velocity={},Booster::Terrain terrain=nullptr) {
    Fragment p;
    p.mass=rocket.stageDryMass(0);
    p.length=rocket.stages.front().height();
    p.origin={14,0,0};
    p.state={{earthRadius+14.+Booster::legHeight+height,0,0},velocity};
    Booster b;
    b.separate(p,rocket,0.,0,terrain);
    b.toggleLegs();
    b.setAutomatic(false);
    return b;
}

double springError(int hz) {
    // At first contact the four equivalent springs are in parallel.
    // The local analytic solution freezes gravity at the initial radius.
    constexpr double duration=.125, depth=.0001, impact=1.5;
    auto b=drop(-depth,{-impact,0,0});
    const double g=-earth::rotatingAcceleration(b.state.position,{},0).x;
    const double x0=earthRadius-std::hypot(earthRadius-depth,Booster::legRadius);
    const double beta=2.*contact::damper/b.mass();
    const double k=4.*contact::spring/b.mass();
    const double w=std::sqrt(k-beta*beta);
    const double offset=x0-g/k;
    const double exact=g/k+std::exp(-beta*duration)*(offset*std::cos(w*duration)+
                       (impact+beta*offset)*std::sin(w*duration)/w);
    const auto start=b.state.position.x;
    for (int i=0;i<int(duration*hz);i++) b.advance(1./hz,rocket,0,nullptr);
    check(b.touchTime==0. && b.active() && b.peakStroke>0.,"Skipped the compression phase");
    for (auto f:b.normalLoad) check(f>0.,"Missing foot reaction");
    return std::abs((start-b.state.position.x)+x0-exact);
}

std::string bytes(const Booster& b) {
    StateWriter w;
    b.write(w);
    return w.bytes;
}

Booster reload(const Booster& b) {
    auto before=bytes(b);
    StateReader r{before};
    Booster saved;
    saved.read(r,rocket);
    r.finish();
    check(bytes(saved)==before,"Contact state changed on load");
    return saved;
}

void bounce() {
    auto b=drop(1.5);
    while (b.touchTime<0. && b.seconds()<2.) b.advance(contact::substep,rocket,0,nullptr);
    b.advance(.125,rocket,0,nullptr);
    check(b.active() && b.compression[0]>.25 && b.peakStroke<contact::travel,"Leg failed to compress");
    auto saved=reload(b);
    double rebound=0.;
    bool free=false;
    while (b.active() && b.seconds()<10.) {
        b.advance(contact::substep,rocket,0,nullptr);
        if (b.clearance()>.01 && b.normalLoad==contact::Pads{}) free=true;
        rebound=std::max(rebound,b.radialSpeed());
    }
    saved.advance(12.,rocket,0,nullptr);
    check(free && rebound>1. && rebound<3. && b.success(),"Missing rebound or dissipation");
    check(bytes(saved)==bytes(b),"Save during compression changed rebound");
    const auto equilibrium=b.mass()*9.78/(4.*contact::spring);
    for (auto x:b.compression) check(std::abs(x-equilibrium)<.002,"Incorrect static deflection");
    std::cout<<"1.5 m drop, touch "<<b.touchTime<<" s, vertical "<<b.contactVertical
             <<" m/s, peak stroke "<<b.peakStroke<<" m, rebound "<<rebound
             <<" m/s, settled "<<b.seconds()<<" s, stroke "<<b.compression[0]<<" m\n";
    auto hard=drop(8.);
    hard.advance(5.,rocket,0,nullptr);
    check(hard.done() && !hard.success() && hard.peakStroke>=contact::travel,
          "Landing beyond the suspension travel succeeded");
    reload(hard);
}

void slides() {
    const auto mild=[](V u){return .02*earthRadius*u.y;};
    auto b=drop(.8,{},mild);
    b.advance(40.,rocket,0,mild);
    check(b.success() && b.tilt<-.5 && b.tilt> -2. && b.compression[1]>b.compression[0],
          "Booster did not settle on the gentle ramp");
    const auto steep=[](V u){return .10*earthRadius*u.y;};
    auto tip=drop(.8,{},steep);
    tip.advance(20.,rocket,0,steep);
    check(tip.done() && !tip.success() && tip.tilt< -80.,"Booster should have tipped");
    reload(tip);
    const auto shear=contact::friction({},V{0,8,2},V{1,0,0},100.,.01);
    check(std::abs(norm(shear.force)-contact::grip*100)<1.e-10 &&
          shear.force.y<0 && shear.force.z<0,"Sliding pad exceeded the friction cone");
    auto skid=drop(.02,{0,1.5,0});
    skid.advance(.3,rocket,0,nullptr);
    check(skid.active() && skid.state.velocity.y<1.5 && skid.attitude.omega.z>0.,
          "Tangential contact force did not produce rotation");
    auto saved=reload(skid);
    saved.advance(50.,rocket,0,nullptr);
    skid.advance(50.,rocket,0,nullptr);
    check(skid.success() && bytes(skid)==bytes(saved),"Friction hysteresis changed on reload");
    std::cout<<"2% grade tilt "<<b.tilt<<" deg, 10% grade impact "<<tip.seconds()
             <<" s at "<<tip.tilt<<" deg, level skid final offset "<<skid.state.position.y<<" m\n";
}
}

int main() {
    std::cout<<std::setprecision(10);
    const double a=springError(256),b=springError(512),c=springError(1024);
    std::cout<<"Four-spring compression errors at 256, 512, 1024 Hz: "
             <<a<<" "<<b<<" "<<c<<" m\n";
    check(a<.001 && b<.35*a && c<.35*b,"Suspension midpoint refinement");
    bounce();
    slides();
}
