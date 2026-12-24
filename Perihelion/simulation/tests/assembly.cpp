#include "orbit_control.hpp"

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
    check(!s.install(0,3,4320.) && !s.install(2,0,2000.) && !s.install(8,1,2500.) &&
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
    w.flag(true);
    bool caught=false;
    try {
        StateReader bad{w.bytes};
        copy.read(bad);
    } catch (const std::invalid_argument&) { caught=true; }
    check(caught && copy==s,"Corrupt station accepted");
}

void arms() {
    auto s=lab();
    check(s.depth(0)==1 && s.tip(0)==4 && s.tip(3)==3 && !s.free(-1) && !s.free(12),"Tip indices");
    check(!s.install(8,1,2500.) && !s.remove(4),"Detached module");
    check(s.install(4,2,3500.) && s.tip(0)==8 && !s.remove(0) && s.chaserTurns(),"Fore extension");
    check(norm(s.mount(8)-V{16,0,0})<1.e-12 && norm(s.center(4)-V{12.4,0,0})<1.e-12,
          "Mount length");
    check(s.install(8,3,4320.) && s.tip(0)==-1 && s.depth(0)==3 && !s.install(12,1,2500.),
          "Arm limit");
    StateWriter w;
    s.write(w);
    Assembly copy;
    StateReader in{w.bytes};
    copy.read(in); in.finish();
    check(copy==s && copy.remove(8) && copy.remove(4) && copy==lab(),"Remove outboard first");
    for (int i=0;i<Assembly::capacity;++i)
        if (!s.slots[i].module) check(s.install(i,1,2500.),"Fill arms");
    check(s.count()==12 && s.tip(2)==-1,"Full station");
    for (int i=Assembly::capacity-1;i>=0;--i) check(s.remove(i),"Retract arms");
    check(s==Assembly{},"Removal left mass behind");

    StateWriter legacy;
    legacy.flag(true);
    legacy.block("Survey"); legacy.number(500.); legacy.number(5.8); legacy.number(2500.);
    for (int i=1;i<4;++i) legacy.flag(false);
    StateReader old{legacy.bytes};
    s.read(old,false); old.finish();
    check(s==lab() && s.tip(0)==4,"Legacy station conversion");
    // A corrupt record cannot suspend a module two layers above a gap.
    StateWriter invalid;
    for (int i=0;i<4;++i) invalid.flag(false);
    invalid.bytes+=legacy.bytes;
    bool caught=false;
    try {
        StateReader gap{invalid.bytes};
        s.read(gap);
    } catch (const std::invalid_argument&) { caught=true; }
    check(caught && s==lab(),"Disconnected layout accepted");
}

void visitors() {
    Assembly s;
    check(s.install(2,1,2500.),"Zenith lab");
    const auto fixed=s.body(120.);
    RocketBody ship;
    ship.mass=7000.;
    ship.center={4.,.2,-.8};
    ship.diagonal={18e3,62e3,64e3}; ship.offDiagonal={200.,-450.,600.};
    check(s.berth(6,23,ship,10.) && s.tip(2)==-1 && !s.remove(2) &&
          !s.install(6,1,2500.) && !s.berth(6,24,ship,10.) && !s.berth(1,23,ship,10.),
          "Visitor occupancy");
    const auto joined=s.body(120.);
    // The zenith approach maps ship coordinates (x,y,z) to (-z,-y,-x).
    // Compare the aggregate inertia by computing angular momentum for
    // both components in a frame translating with the joint mass center.
    const V guest{.8,-.2,3+5.8+10.+.24-4.};
    const auto center=(1./(fixed.mass+ship.mass))*(fixed.mass*fixed.center+ship.mass*guest);
    check(norm(center-joined.center)<1.e-12 && norm(guest-s.visitors[2].center)<1.e-12,"Visitor center");
    auto turn=[](V v) { return V{-v.z,-v.y,-v.x}; };
    double error=0;
    for (const V spin:{V{1,0,0},V{0,1,0},V{0,0,1}}) {
        auto offset=[&](V r,double m) {return rotation::cross(r-center,m*rotation::cross(spin,r-center));};
        const auto H=fixed.momentum(spin)+turn(ship.momentum(turn(spin)))+
                     offset(fixed.center,fixed.mass)+offset(guest,ship.mass);
        error=std::max(error,norm(H-joined.momentum(spin)));
    }
    check(error<1.e-7,"Rotated products of inertia");
    for (int i:{0,1,3}) check(s.berth(i,40+i,ship,10.),"Park all four visitors");
    check(s.mass(120.)==fixed.mass+4.*ship.mass && s.count()==1,"Visitors omitted or duplicated");
    std::cout<<"Four ships plus lab "<<s.mass(120.)<<" kg, zenith visitor tensor residual "<<error<<" kg m2/s\n";
    StateWriter w;
    s.write(w);
    Assembly copy;
    StateReader in{w.bytes};
    copy.read(in); in.finish();
    check(copy.count()==1 && copy.tip(2)==6 && copy.mass(120.)==fixed.mass,"Guest serialized twice");
}

void fourthShip(int socket) {
    // All four arms have two fitted segments and the other three host
    // parked upper stages. The fourth arrives at the remaining tip.
    Rocket ship;
    OrbitControl p;
    auto& d=p.dock;
    const auto length=ship.height(1);
    p.fuel=.32*ship.fuel(1);
    p.jets.rcs=true;
    const auto initial=p.body(ship,1);
    d.start(p.attitude,initial,length,{earthRadius+400000.,0,0});
    d.station=d.assist=true;
    d.socket=socket;
    for (int i=0;i<4;++i) {
        check(d.assembly.install(i,1,2500.) && d.assembly.install(i+4,2,3500.),"Two extended modules");
        if (i!=socket%4) check(d.assembly.berth(i+8,12+i,ship.body(1,.24+.06*i),length),"Park ship");
    }
    const auto facing=Quaternion::fromRotation({-.1,.3,.2});
    const auto desired=facing*Assembly::visitorFrame(socket);
    d.target.orientation=facing;
    p.attitude.orientation=desired*Quaternion::fromRotation({1.8,-1.7,1.3});
    d.d=desired.rotate(Docking::port(initial,length)+V{Docking::initialGap,0,0})-facing.rotate(d.targetPort());
    const double mass=d.mass();
    int ticks=0;
    for (;ticks<1600 && !d.joined;++ticks) {
        const auto r=p.body(ship,1);
        p.stick=d.chaserStick(p.attitude,r);
        p.jets.translation=d.chaserCommand(p.attitude,r,length);
        const auto dv=p.step(r);
        d.step(.125,p.attitude,p.body(ship,1),length,dv);
    }
    const auto final=p.body(ship,1);
    const auto gap=norm(d.gap(p.attitude,final,length));
    std::cout<<Assembly::name(socket)<<" layer 3 with three visitors, "<<.125*ticks<<" s, gap "<<gap
             <<" m, guest used "<<120.-p.jets.propellant<<" kg, core used "<<120.-d.jets.propellant<<" kg\n";
    check(d.joined && gap<.19 && p.jets.propellant>0. && d.jets.propellant==120. &&
          d.combined(final).mass==mass+final.mass,"Fourth ship capture");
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
    arms();
    visitors();
    spin();
    capture();
    for (int i=0;i<Assembly::ports;++i) approach(i);
    for (int i=8;i<Assembly::capacity;++i) fourthShip(i);
}
