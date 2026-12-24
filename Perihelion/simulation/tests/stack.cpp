#include "flight_state.hpp"

#include <chrono>
#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace {
using namespace solar;
using namespace std::chrono;
using perihelion::Vec3;

void check(bool ok,const char* why) {
    if (!ok) throw std::runtime_error(why);
}

std::string save(const Ascent& a) {
    StateWriter w;
    flightState::write(w,a);
    return w.bytes;
}

Ascent restore(const Rocket& d,std::string_view bytes,bool stack=true) {
    StateReader r{bytes};
    auto a=flightState::readAscent(r,d,true,true,stack);
    r.finish();
    check(a.paused,"Live ascent restored running");
    a.paused=false;
    return a;
}

void tanksAndCenter() {
    Rocket r;
    // At 50% the three T-100 shells enclose the equivalent of one
    // continuous 16.5 m column of liquid, spanning x=3 through x=19.5.
    const auto b=r.body(0,.5);
    const auto& t=b.propellant;
    check(t.size()==5 && t[0].fuel==100000 && t[1].fuel==50000 && t[2].fuel==0 &&
          t[3].fuel==40000 && t[4].fuel==40000,"Incorrect tank feed order");
    const double expected=(6000*1.5+24000*19.5+150000*11.25+
                           2000*38.3+88000*44.5+2000*52.5)/272000;
    check(b.mass==272000 && std::abs(b.center.x-expected)<1e-12,"Incorrect settled center");
    const auto empty=r.body(0,0);
    const auto shift=empty.center.x-b.center.x,arm=11.25-b.center.x;
    const double inertia=empty.diagonal.y+empty.mass*shift*shift+
        150000*(arm*arm+(3*2.2*2.2+16.5*16.5)/12);
    check(std::abs(b.diagonal.y-inertia)<1e-6,"Settled tank inertia");
    std::cout<<"Half-fill CG "<<b.center.x<<" m, inertia error "<<b.diagonal.y-inertia<<" kg m^2\n";

    r.parts={{PartKind::booster,0,.4,0,1,2},{PartKind::dropTank,1,.6,0,1,2}};
    const auto sides=r.body(0,.25);
    double fuel=0;
    for (const auto& tank:sides.propellant) {
        if (tank.group==0) check(tank.fuel==4500,"Booster symmetry");
        if (tank.group==1) check(tank.fuel==16000,"Reserve side tank");
        fuel+=tank.fuel;
    }
    check(fuel==r.fuel()-.75*r.stageCapacity(0) && std::abs(sides.center.z)<1e-12,
          "Mount mass or symmetry");
}

void stack() {
    Rocket r;
    r.stages={{3,5,0,3},{1,1,1,2},{1,1,1,2},{1,1,1,1}};
    Ascent a(r);
    a.rate=0;
    a.launch();
    a.setStick(.2,.3,.2);
    a.advance(500ms);
    check(!a.done() && a.attitude.omega.x>0 && a.attitude.omega.y>0 &&
          a.attitude.omega.z<0,"Pilot body axes");
    for (const auto& j:a.joints)
        check(j.pitch!=0 && j.yaw!=0 && j.moment>0,"Unexcited interstage");
    check(a.joint==a.joints[a.criticalJoint()] && a.joints[1]!=a.joints[2],
          "Joint summary or independent motion");
    std::cout<<"Four-stage moments";
    for (const auto& j:a.joints) std::cout<<' '<<j.moment;
    std::cout<<" N m\n";
    const auto keep=a.joints;
    auto b=restore(r,save(a));
    check(a.separate() && b.separate() && a.joints[0]==FlexJoint{} &&
          a.joints[1]==keep[1] && a.joints[2]==keep[2],"Stage release lost upper joint motion");
    a.setStick(0,0,0);
    b.setStick(0,0,0);
    a.advance(250ms);
    b.advance(250ms);
    check(!a.done() && save(a)==save(b),"Stack continuation");

    // A prescribed failure at the second attached joint should leave two
    // lower stages together and eject only the final stage and payload.
    a.joints[2].moment=FlexJoint::limit;
    a.joint=a.joints[2];
    a.stress={Member::stage,1.};
    a.debris.fracture(a);
    const auto& core=a.debris.pieces[a.debris.coreIndex()];
    const auto& upper=a.debris.pieces.back();
    check(core.length==r.stages[1].height()+r.stages[2].height() && upper.stage==3 &&
          upper.mass==r.mass(3) && core.mass+upper.mass==a.mass(),"Incorrect upper break point");
}

void coast() {
    Ascent a;
    a.rate=0;
    a.launch();
    a.phase=Ascent::Phase::coast;
    a.state={{earthRadius+300000,0,0},{0,7700,0}};
    a.setSAS(Ascent::SAS::direct);
    a.jets.rcs=true;
    a.jets.translation={0,0,1};
    const auto initial=a.mass();
    a.advance(125ms);
    // No initial z gravity or z velocity. A pure +Z jet pulse through
    // the CG has a Tsiolkovsky velocity increment and no applied torque.
    constexpr double exhaust=9.80665*240;
    const double expected=exhaust*std::log(initial/a.mass());
    check(a.attitude.omega==Vec3{} && a.thrust==0 && std::abs(a.rcsUsed()-250/exhaust)<1e-10 &&
          std::abs(a.state.velocity.z-expected)<1e-12 &&
          std::abs(a.mass()-a.body().mass)<1e-8,"Translation-only RCS pulse");
    std::cout<<"Vacuum +Z impulse error "<<a.state.velocity.z-expected<<" m/s\n";
    auto b=restore(a.design,save(a));
    check(b.jets.translation==Vec3{} && save(a)==save(b),"RCS restore or stale keyboard input");
    a.jets.translation={};
    a.setStick(0,1,0);
    a.jets.rcs=false;
    a.advance(125ms);
    const auto error=norm(a.body().momentum(a.attitude.omega)+a.jets.momentum);
    check(a.attitude.omega.x>0 && error<1e-8 && a.state.velocity.z<=expected+1e-11,
          "Roll wheel angular momentum exchange");
    a.setStick(0,0,0);
    a.jets.wheels=false;
    const double rate=a.attitude.omega.x;
    a.advance(1s);
    check(a.attitude.omega.x==rate && a.attitude.torque==Vec3{},"Free spin with actuators disabled");
}

void legacy() {
    Ascent a;
    a.rate=0;
    a.launch();
    a.adjust(0,1);
    a.advance(250ms);
    // v12 ended after the debris record. Remove the disabled recovery
    // flag, the variable-length liquid record, then the v13 stack tail.
    auto bytes=save(a);
    StateWriter fluid;
    a.slosh.write(fluid);
    a.parts.write(fluid);
    a.resources.write(fluid);
    bytes.resize(bytes.size()-fluid.bytes.size()-(1+3*5+3+4*3)*8);
    auto b=restore(a.design,bytes,false);
    check(a.joint.angle()>0 && b.joints[0]==a.joint && b.state==a.state &&
          b.jets.momentum==Vec3{} && b.rcsUsed()==0,"Legacy active joint migration");
    b.advance(125ms);
    check(!b.done() && save(restore(b.design,save(b)))==save(b),"Legacy continuation");
}
}

int main() {
    std::cout<<std::setprecision(12);
    tanksAndCenter();
    stack();
    coast();
    legacy();
}
