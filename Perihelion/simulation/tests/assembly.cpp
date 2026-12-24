#include "docking.hpp"

#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace {
using namespace solar;
using V=perihelion::Vec3;
void check(bool ok,const char* why) { if (!ok) throw std::runtime_error(why); }

Assembly lab() {
    Assembly s;
    check(s.install(0,1,2500.),"Lab installation");
    return s;
}

void balance() {
    const auto bare=Assembly{}.body(120.);
    auto s=lab();
    const auto b=s.body(120.);
    const double separation=5.9;
    const double roll=6820.*2.2*2.2/2.;
    const double pitch=4320.*(3*2.2*2.2+36)/12.+2500.*(3*2.2*2.2+5.8*5.8)/12.
                        +(4320.*2500./6820.)*separation*separation;
    check(b.mass==6820 && norm(b.center-V{2500.*separation/6820.,0,0})<1.e-13 &&
          norm(b.diagonal-V{roll,pitch,pitch})<1.e-9 && b.offDiagonal==V{},"Axial balance");
    std::cout<<"Core then fore lab, mass (kg) "<<bare.mass<<", "<<b.mass<<", CM x (m) "<<b.center.x
             <<", Iyy (kg m2) "<<bare.diagonal.y<<", "<<b.diagonal.y
             <<", 1000 Nm pitch response (rad/s2) "<<bare.acceleration({0,1000,0},{}).y<<", "
             <<b.acceleration({0,1000,0},{}).y<<'\n';
    check(!s.install(0,3,4320.) && !s.install(2,0,2000.) && !s.install(4,1,2500.) &&
          !s.install(2,3,2000.) && !s.install(2,2,1.e6) && s.count()==1,"Bad slot accepted");
    check(s.install(2,2,3500.),"Depot installation");
    const auto c=s.body(120.);
    const double xz=2500.*5.9*3500.*6.6/10320.;
    check(norm(c.offDiagonal-V{0,xz,0})<1.e-9,"Cross inertia sign");
    const auto alpha=c.acceleration({1000,0,0},{});
    check(alpha.z<0 && norm(c.momentum(alpha)-V{1000,0,0})<1.e-9,"Uncoupled response");
    std::cout<<"Fore lab and zenith depot, Ixz (kg m2) "<<c.offDiagonal.y<<", 1000 Nm roll -> yaw (rad/s2) "
             <<alpha.z<<'\n';
    check(s.install(1,1,2500.) && s.install(3,2,3500.) && s.count()==4 &&
          s.body(120.).center==V{} && s.body(120.).offDiagonal==V{},"Opposed loads");
    StateWriter w;
    s.write(w);
    Assembly copy;
    StateReader in{w.bytes};
    copy.read(in); in.finish();
    check(copy==s,"Module state changed after reopening");
    w.bytes.resize(w.bytes.size()-8);
    w.number(0.);
    bool caught=false;
    try {
        StateReader bad{w.bytes};
        copy.read(bad);
    } catch (const std::invalid_argument&) { caught=true; }
    check(caught && copy==s,"Corrupt station accepted");
}

void spin() {
    // Axisymmetric Euler top. In body coordinates wx stays fixed while
    // the transverse angular velocity rotates at the known signed rate.
    const V w{.1,.07,-.04};
    const auto s=lab();
    const auto b=s.body(120.);
    const auto phase=30.*w.x*(b.diagonal.x-b.diagonal.y)/b.diagonal.y;
    const V exact{w.x,w.y*std::cos(phase)-w.z*std::sin(phase),w.y*std::sin(phase)+w.z*std::cos(phase)};
    double prev=1.;
    for (double step:{.25,.125,.0625}) {
        Docking d;
        d.station=true; d.assembly=s;
        d.jets.wheels=false;
        d.target.omega=w;
        for (int i=0;i<int(30./step);++i) d.advanceTarget(step,b,{});
        const auto err=norm(d.target.omega-exact);
        const auto drift=norm(d.target.orientation.rotate(b.momentum(d.target.omega))-b.momentum(w));
        std::cout<<"Free spin h "<<step<<" s, |dw| "<<err<<" rad/s, |dH| "<<drift<<" kg m2/s\n";
        check(err<.30*prev && err<1.e-5 && drift<1.e-7,"Euler top refinement");
        prev=err;
    }
}

void capture() {
    // Two independently moving, non-coaxial bodies. Resolve momentum
    // before and after capture in the incoming ship's translating frame.
    Rocket ship;
    auto r=ship.body(1,.2,60.);
    Attitude a;
    a.orientation=Quaternion::fromRotation({-.2,.3,.8});
    a.omega={.009,-.002,.003};
    Docking d;
    d.station=d.active=true;
    d.socket=3; d.assembly=lab();
    d.assembly.install(2,2,3500.);
    d.target.orientation=(a.orientation*Docking::faceBack*Assembly::frame(d.socket).conjugate()*
                         Quaternion::fromRotation({.008,.01,-.02})).normalized();
    d.target.omega={-.005,.004,.006};
    d.d=a.orientation.rotate(Docking::port(r,ship.height(1)))-d.target.orientation.rotate(d.targetPort());
    d.u={-.15,-.06,.08};
    const auto b=d.targetBody();
    const V linear=b.mass*d.u;
    const V before=a.orientation.rotate(r.momentum(a.omega))+d.target.orientation.rotate(b.momentum(d.target.omega))
                   +rotation::cross(d.d,linear);
    const auto e=d.latch(a,r);
    const auto joined=d.combined(r);
    const V after=a.orientation.rotate(joined.momentum(a.omega))+rotation::cross(e.shift,joined.mass*e.dv);
    const V components=a.orientation.rotate(r.momentum(a.omega))+d.target.orientation.rotate(b.momentum(d.target.omega))
                       +rotation::cross(d.d,b.mass*(e.dv+(r.mass/joined.mass)*d.u));
    std::cout<<"Side latch |dP| "<<norm(linear-joined.mass*e.dv)<<" kg m/s, |dH| "<<norm(before-after)
             <<" kg m2/s, tensor residual "<<norm(after-components)<<" kg m2/s\n";
    check(norm(linear-joined.mass*e.dv)<1.e-8 && norm(before-after)<1.e-7 &&
          norm(after-components)<1.e-7 && d.lostEnergy>0.,"Side latch momentum");
    Actuators jets;
    PowerBus bus;
    jets.propellant=60.;
    const auto angular=joined.momentum(a.omega);
    d.supply(40.,bus,jets);
    const auto next=ship.body(1,.2,120.-jets.propellant);
    d.redistribute(r.center,next.center,120.);
    a.omega=d.combined(next).acceleration(angular,{});
    d.attachPose(a);
    check(d.mass()+next.mass==joined.mass && norm(d.gap(a,next,ship.height(1)))<1.e-10 &&
          norm(d.portSpeed(a,next,ship.height(1)))<1.e-10 &&
          norm(d.combined(next).momentum(a.omega)-angular)<1.e-7,"Fuel transfer broke joint");
    const auto separate=d.detach(a,next);
    const V H=a.orientation.rotate(next.momentum(a.omega))+d.target.orientation.rotate(d.targetBody().momentum(d.target.omega))
             +rotation::cross(d.d,d.mass()*(separate.dv+d.u));
    check(norm(H-a.orientation.rotate(angular))<1.e-7 &&
          norm(joined.mass*separate.dv+d.mass()*d.u)<1.e-8,"Separation momentum");
}

void approach(int socket) {
    Rocket ship;
    Attitude a;
    Actuators jets;
    jets.rcs=true;
    const auto length=ship.height(1);
    Docking d;
    d.start(a,ship.body(1,.32),length,{earthRadius+400000.,0,0});
    d.socket=socket;
    d.station=d.assist=true;
    for (int i=0;i<4;++i) if (i!=socket)
        check(d.assembly.install(i,i%3+1,std::array{2500.,3500.,4320.}[i%3]),"Assembly fixture");
    check(norm(Assembly::frame(socket).rotate({1,0,0})-Assembly::axis(socket))<1.e-13,"Port orientation");
    const auto desired=Docking::faceBack*Assembly::frame(socket).conjugate();
    d.d=d.d-V{Docking::arm,0,0}-desired.rotate(d.targetPort());
    d.target.orientation=desired*Quaternion::fromRotation({1.8,-1.7,1.3});
    constexpr double dt=.125;
    int ticks=0;
    for (;ticks<1600 && !d.joined;++ticks) {
        const auto r=ship.body(1,.32,120.-jets.propellant);
        jets.translation=d.chaserCommand(a,r,length);
        jets.advance({},{},0.,dt);
        d.step(dt,a,r,length,(dt/r.mass)*jets.force);
    }
    const auto r=ship.body(1,.32,120.-jets.propellant);
    const auto gap=norm(d.gap(a,r,length));
    std::cout<<Assembly::name(socket)<<" after three installs, "<<dt*ticks<<" s, gap "<<gap
             <<" m, station used "<<120.-d.jets.propellant<<" kg\n";
    check(d.joined && gap<.19 && d.jets.propellant>0. && jets.propellant>0.,"Assisted approach");
}
}

int main() {
    std::cout<<std::setprecision(10)<<std::unitbuf;
    balance();
    spin();
    capture();
    for (int i=0;i<Assembly::ports;++i) approach(i);
}
