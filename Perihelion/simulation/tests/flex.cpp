#include "flight_state.hpp"
#include "atmosphere.hpp"
#include <chrono>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <stdexcept>

namespace {
using namespace solar;
using namespace std::chrono;
constexpr double deg=180/std::numbers::pi;

void check(bool ok,const char* why) {
    if (!ok) throw std::runtime_error(why);
}

std::string save(const Ascent& a) {
    StateWriter w;
    flightState::write(w,a);
    return w.bytes;
}

Ascent resume(const Ascent& original) {
    const auto bytes=save(original);
    StateReader r{bytes};
    auto a=flightState::readAscent(r,original.design);
    r.finish();
    check(a.paused && save(a)==bytes,"Flight did not reopen paused and unchanged");
    a.paused=false;
    return a;
}

void oscillator() {
    // At equilibrium with the damper stationary, M = k * theta.
    FlexJoint held;
    for (int i=0;i<64*24;++i) held.advance(1./64.,1.2e7,0.,8.e6,8.e6);
    check(std::abs(held.pitch-.05)<1.e-12 && !held.failed(),"Interstage static compliance");
    std::cout<<"Held 12 MN m, bend "<<held.pitch<<" rad, error "<<std::abs(held.pitch-.05)<<" rad\n";
    // Independent forced response for M(t)=A sin(w t), from rest. Sum the
    // sinusoidal particular solution and the decaying homogeneous solution.
    constexpr double inertia=8e6,w=4.,amplitude=1e6,k=FlexJoint::stiffness;
    const double c=2*FlexJoint::damping*std::sqrt(k*inertia);
    const double d=k-inertia*w*w,denominator=d*d+c*c*w*w;
    const double a=amplitude*d/denominator,b=-amplitude*c*w/denominator;
    const double decay=c/(2*inertia),wd=std::sqrt(k/inertia-decay*decay);
    const double exact=a*std::sin(w)+b*std::cos(w)+
        std::exp(-decay)*(-b*std::cos(wd)-(w*a+decay*b)*std::sin(wd)/wd);
    double previous=0;
    for (int n:{32,64,128}) {
        FlexJoint joint;
        for (int i=0;i<n;++i) {
            const double moment=amplitude*std::sin(w*(i+.5)/n);
            joint.advance(1./n,moment,-moment,inertia,inertia);
        }
        const double error=std::abs(joint.pitch-exact);
        check(joint.pitch==-joint.yaw && error<1e-5 &&
              (!previous || std::abs(previous/error-4)<.05),"Flex response or convergence");
        std::cout << "Forced joint 1/" << n << " s, angle error " << error << " rad\n";
        previous=error;
    }
}

void steering() {
    Ascent a;
    a.rate=0;
    a.launch();
    auto direct=a;
    direct.setSAS(Ascent::SAS::direct);
    direct.adjust(0,2);
    direct.advance(250ms);
    auto restored=resume(direct);
    check(direct.stick.z==.1 && restored.stick==direct.stick && !direct.autopilot &&
          direct.deflection.gimbalY<-.5,"Open-loop gimbal or stick checkpoint");
    direct.setSAS(Ascent::SAS::direct);
    direct.advance(250ms);
    check(direct.deflection.gimbalY==0 && direct.angularRate()>.1,
          "Neutral direct stick must not counteract rotation");
    a.setSAS(Ascent::SAS::free);
    a.adjust(0,1.5,-.8,1);
    a.advance(3001ms);
    const auto w=deg*a.attitude.omega;
    check(norm(w-perihelion::Vec3{1,.8,1.5})<.01 && a.joint.angle()>0,"Rate steering");
    auto b=resume(a);
    a.advance(249ms);
    b.advance(249ms);
    check(save(a)==save(b),"Flexible ascent changed after resume");
    a.setSAS(Ascent::SAS::hold);
    a.advance(3s);
    check(std::abs(a.tilt-a.pitchTarget)<.1,"Local angle hold");
    a.setSAS(Ascent::SAS::prograde);
    a.advance(3s);
    const auto velocity=a.attitude.orientation.conjugate().rotate(a.state.velocity);
    check(velocity.x/a.speed()>.999,"Prograde tracking");
    const Rocket r;
    check(r.stageThrust(0,0)>r.stageThrust(0) &&
          std::abs(r.stageThrust(0,0)/r.stageExhaustSpeed(0,0)-2000)<1e-9,
          "Pressure gain changed rated propellant flow");
    const auto body=r.body();
    const auto drag=body.loads(0,1,{300,0,0},{},{},atmosphere::dragFactor(1.08));
    check(std::abs(drag.aeroForce.x+1.55*.5*9*300*300)<1e-7,"Mach profile drag");
}

void breakup() {
    Rocket r;
    r.stages={{3,5,0,3},{1,1,0,3},{1,1,0,3}};
    Ascent a(r);
    a.rate=0;
    a.launch();
    a.advance(5s);
    a.adjust(0,45);
    a.advance(8s);
    check(a.done() && a.joint.failed() && a.stress.member==Member::stage &&
          a.debris.broken() && a.debris.moving(),"Overloaded interstage did not break");
    auto b=resume(a);
    a.advance(1s);
    b.advance(1s);
    check(save(a)==save(b),"Fragment motion changed after resume");
    std::cout << "Interstage failure " << a.seconds() << " s, ratio " << a.joint.ratio()
              << ", bend " << a.joint.angle()*deg << " degrees\n";
    Ascent abort;
    abort.rate=0;
    abort.launch();
    abort.advance(151s);
    abort.abort();
    auto copy=resume(abort);
    copy.advance(2s);
    check(copy.debris.pieces.size()==1 && copy.debris.pieces[0].age==3 && copy.debris.elapsed==2 &&
          copy.state==abort.state,"Spent stage froze after abort");
    resume(copy);
}
}

int main() {
    std::cout << std::setprecision(12);
    oscillator();
    steering();
    breakup();
}
