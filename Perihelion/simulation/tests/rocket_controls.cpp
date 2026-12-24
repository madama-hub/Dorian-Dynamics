#include "flight_state.hpp"
#include <chrono>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <stdexcept>

namespace {
using namespace solar;
using namespace std::chrono;
constexpr double rad=std::numbers::pi/180.;

void check(bool ok,const char* why) {
    if (!ok) throw std::runtime_error(why);
}

std::string save(const Ascent& a) {
    StateWriter w;
    flightState::write(w,a);
    return w.bytes;
}

Ascent resume(std::string_view bytes,const Rocket& r,bool modern=true) {
    StateReader in{bytes};
    auto a=flightState::readAscent(in,r,modern,modern);
    in.finish();
    return a;
}

void moments() {
    Rocket design;
    const auto body=design.body();
    Deflection d;
    d.gimbalY=3;
    const auto f=body.loads(6e6,0,{},{},d);
    const double east=6e6*std::sin(3*rad);
    const double expected=(1.5-body.center.x)*east;
    check(std::abs(f.thrustForce.y-east)<1e-8 && std::abs(norm(f.thrustForce)-6e6)<1e-8 &&
          std::abs(f.thrustMoment.z-expected)<1e-7,"Core pivot force and moment");
    const auto straight=analyze(design,0,1,100,0,d);
    check(straight.slope==0 && std::abs(straight.moment-expected)<1e-7,
          "A constant torque must not create artificial pitch stability");

    design.parts={{PartKind::fin,0,0,0,0,2}};
    const auto low=design.body();
    // dFy/dalpha at zero is q CdA for profile drag, plus 2 q S
    // for the two fins perpendicular to a pitch perturbation.
    constexpr double q=.5*1.225*100*100,area=2.9*(4.4+1.72)/2;
    const double analytic=q*(9*(body.center.x-low.center.x)+
        2*(.08+2*area)*(low.finCenter.x-low.center.x));
    const auto aft=analyze(design,0,1,100,5,d);
    check(aft.slope<0 && std::abs(aft.slope/analytic-1)<1e-8 &&
          analyze(design,0,1,100,0,{}).slope==aft.slope,"Neutral pitch derivative");
    design.parts[0].stage=1;
    design.parts[0].station=1;
    check(analyze(design,0,1,100,0,d).slope>0,"Forward fins should be destabilizing");
    std::cout << "Core torque " << f.thrustMoment.z << " N m, error " << f.thrustMoment.z-expected
              << ", aft fin slope " << aft.slope << " N m/rad, relative error "
              << aft.slope/analytic-1 << '\n';
}

void steering() {
    Ascent a;
    a.rate=0;
    a.launch();
    a.adjust(0,15,15);
    auto locked=a;
    locked.setGimbal(false);
    auto wheels=locked;
    locked.jets.wheels=false;
    auto neutral=locked;
    neutral.adjust(0,-15,-15);
    neutral.advance(1s);
    locked.advance(1s);
    wheels.advance(1s);
    // Both runs experience the same small Coriolis drift and aero torque.
    check(locked.deflection.gimbalY==0 && locked.deflection.gimbalZ==0 &&
          locked.attitude.omega==neutral.attitude.omega && locked.state==neutral.state,"Powered steering bypassed the gimbal lock");
    check(wheels.angularRate()>0 && norm(wheels.jets.momentum)>0,
          "Locking the gimbal disabled independent reaction wheels");
    a.advance(125ms);
    auto angle=[](const Ascent& f){return std::hypot(f.deflection.gimbalY,f.deflection.gimbalZ);};
    std::cout << "First tick cone " << angle(a) << " degrees\n";
    check(angle(a)>2.99 && angle(a)<=3+1e-10 && a.tilt>0 && a.yaw>0 && a.state.velocity.y<0 &&
          a.state.velocity.z<0,"Slew rate or physical steering direction");
    auto bytes=save(a);
    auto b=resume(bytes,a.design);
    check(b.paused && save(b)==bytes,"Gimbal state changed at reload");
    b.paused=false;
    a.advance(125ms);
    b.advance(125ms);
    check(save(a)==save(b) && angle(a)>5.99 && angle(a)<=6+1e-10,"Gimbal cone or continuation");
    const double limit=angle(a);
    a.setGimbal(false);
    a.advance(125ms);
    check(std::abs(angle(a)-(limit-3))<1e-10,"Gimbal lock bypassed actuator slew");
    a.advance(125ms);
    check(angle(a)<1e-10,"Nozzle did not return to center");
    // The v10 pad record ends with the sole point of the path. Use the
    // pad so density and rated thrust are shared by both environments.
    constexpr size_t padWords=3+4+1+6+2+3+7+10+8+1+3;
    bytes=save(Ascent{a.design}).substr(0,padWords*8);
    const auto earlier=resume(bytes,a.design,false);
    check(earlier.gimbalEnabled && angle(earlier)==0,"Old flight did not default to centered steering");
}

void overload() {
    Rocket design;
    design.parts={{PartKind::fin,0,.05,0,6,2}};
    Ascent a(design);
    a.rate=0;
    a.launch();
    a.advance(46s);
    a.adjust(0,34);
    a.advance(8s);
    check(a.done() && !a.success() && a.stress.failed() && a.stress.member==Member::fin &&
          a.stress.group==0 && a.thrust==0,"Overloaded fin did not stop the flight");
    const auto b=resume(save(a),design);
    check(b.stress==a.stress && std::string_view(b.reason)==a.reason,"Failure report lost at reload");
    std::cout << "Fin failure at " << a.seconds() << " s, load ratio " << a.stress.ratio << '\n';
}
}

int main() {
    std::cout << std::setprecision(12);
    moments();
    steering();
    overload();
}
