#include "docking.hpp"
#include "solar_snapshot.hpp"
#include <iostream>
#include <stdexcept>

namespace {
using namespace solar;
using V=perihelion::Vec3;
using namespace std::chrono_literals;
void check(bool good,const char* why) { if (!good) throw std::runtime_error(why); }

void capture() {
    Rocket design;
    auto r=design.body(1,.32);
    Docking pair;
    Attitude a;
    a.orientation=Quaternion::fromRotation({-.2,.3,.8});
    a.omega={.009,-.002,.003};
    pair.start(a,r,design.height(1),Orbit{}.insert().position);
    pair.d=a.orientation.rotate({14,.11,-.03});
    pair.u={-.15,-.06,.08};
    pair.target.omega={-.005,.004,.006};
    const auto m=pair.mass(),M=m+r.mass;
    // Independent momentum balance in the incoming rocket's translating
    // inertial frame, about its instantaneous center.
    auto spin=[&] { return a.orientation.rotate(r.momentum(a.omega))
            +pair.inertia()*pair.target.orientation.rotate(pair.target.omega); };
    const V before=spin()+m*Docking::cross(pair.d,pair.u);
    const V linear=m*pair.u;
    const auto event=pair.latch(a,r);
    const V after=a.orientation.rotate(pair.combined(r).momentum(a.omega))
                 +M*Docking::cross(event.shift,event.dv);
    check(norm(after-before)<1.e-7 && norm(M*event.dv-linear)<1.e-9 &&
          pair.lostEnergy>0,"Capture did not conserve momentum");
    std::cout<<"Offset capture |dP| "<<norm(M*event.dv-linear)<<" kg m/s, |dH| "
             <<norm(after-before)<<" kg m2/s, energy loss "<<pair.lostEnergy<<" J\n";
    const auto release=pair.detach(a,r);
    const auto v1=release.dv+event.dv,v2=v1+pair.u;
    check(norm(r.mass*v1+m*v2-linear)<1.e-8 &&
          norm(spin()+m*Docking::cross(pair.d,v2)-before)<1.e-7,
          "Undocking imparted net momentum");
    Timeline t;
    t.place({});
    Timeline::Ticks rem=0;
    t.advanceFlight(11250ms,rem);
    auto start=t.displayCraft();
    check(t.pulse(event.dv,event.shift) &&
          t.displayCraft().position==start.position+event.shift,"Capture reference failed");
    t.advanceFlight(40s,rem);
    check(t.pulse(release.dv,release.shift),"Release reference failed");
    const auto open=viewer::SolarSnapshot::decode(viewer::SolarSnapshot{}.encodeTimeline(t)).time;
    check(open.displayCraft()==t.displayCraft(),"Changed reference after reopening");
}

void headOn() {
    const auto r=Rocket{}.body(1,.4);
    Docking d;
    Attitude a;
    d.start(a,r,18,Orbit{}.insert().position);
    d.d={18.24-r.center.x+3,0,0};
    d.u={-.2,0,0};
    const auto event=d.latch(a,r);
    const double reduced=r.mass*d.mass()/(r.mass+d.mass());
    check(std::abs(d.lostEnergy-.02*reduced)<1.e-9 && norm(a.omega)<1.e-12 &&
          std::abs(event.dv.x+.2*reduced/r.mass)<1.e-11,"Inelastic solution");
    Actuators j;
    PowerBus bus;
    j.propellant=90;
    bus.charge=1000;
    const double kg=d.mass()+j.propellant,charge=bus.charge+d.bus.charge;
    d.supply(15,bus,j);
    check(j.propellant==97.5 && bus.charge==19000 && d.mass()+j.propellant==kg &&
          bus.charge+d.bus.charge==charge,"Unbalanced services");
    d.detach(a,r);
    d.supply(20,bus,j);
    check(j.propellant==97.5 && bus.charge==19000,"Feed continued across open joint");
    d.u={-1.,0,0};
    d.step(.125,a,r,18,{});
    check(d.rejected && !d.joined && d.u.x>0,"Unsafe capture");
    d.d={18.24-r.center.x+3,.6,0};
    d.u={-.1,0,0};
    d.step(.125,a,r,18,{});
    check(!d.joined,"Off-axis capture");
    d.d={18.24-r.center.x+3+.5,0,0};
    d.u={-10,0,0};
    d.step(.125,a,r,18,{});
    check(!d.joined && d.rejected && d.u.x>0 && d.gap(a,r,18).x>0,"Port tunneling");
}

// In a frozen terrestrial field the relative equation can be checked
// against the same physical time at a much smaller numerical step.
V coast(double h) {
    Attitude a;
    const auto r=Rocket{}.body(1,.4);
    Docking d;
    d.start(a,r,18,Orbit{}.insert().position);
    d.u={.15,-.03,.04};
    for (int i=0;i<int(60/h);++i) d.step(h,a,r,18,{});
    return d.d;
}
}
int main() {
    capture();
    headOn();
    const auto ref=coast(1./128.);
    auto err=[&](double h){ return norm(coast(h)-ref); };
    std::cout<<"60 s differential coast errors "<<err(.25)<<", "<<err(.125)<<", "<<err(.0625)<<" m\n";
    check(err(.125)<err(.25)*.35 && err(.0625)<err(.125)*.35,"Relative coast refinement");
}
