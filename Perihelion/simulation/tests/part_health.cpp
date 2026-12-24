#include "ascent.hpp"
#include "atmosphere.hpp"
#include "flight_state.hpp"

#include <algorithm>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace {
using namespace std::chrono;
using namespace solar;
using Kind=PartReading::Kind;
void check(bool valid,const char* why) {
    if (!valid) throw std::runtime_error(why);
}

// An isolated, freely radiating skin in a zero-K bath has T^-3 linear in t.
void radiation() {
    constexpr double sigma=5.670374419e-8,emissivity=.79,t0=1100.,duration=60.;
    const double exact=1./std::cbrt(1./(t0*t0*t0)+3.*sigma*emissivity*duration/18000.);
    double previous=0;
    for (int hz:{4,8,16}) {
        PartHealth p;
        p.reset(Rocket{},0);
        p.nodes.resize(1);
        auto& wall=p.nodes.front();
        wall.contact=-1;
        wall.temperature=t0;
        for (int i=0;i<duration*hz;++i) p.heat(1./hz,0.,0.,0.,{},0.);
        const auto error=std::abs(wall.temperature-exact);
        std::cout<<"Radiation "<<hz<<" Hz, temperature "<<wall.temperature<<" K, error "<<error<<" K\n";
        check(error<.0002 && (!previous || std::abs(previous/error-4.)<.08),"Thermal midpoint refinement");
        previous=error;
    }
}

void conductionAndCopies() {
    Rocket r;
    r.parts={{PartKind::dropTank,0,.4,0.,0.,2}};
    PartHealth p;
    p.reset(r,0);
    auto& motor=p.nodes.front();
    auto& tank=p.nodes[motor.contact];
    check(tank.kind==Kind::tank,"No tank contact at engine");
    // At equilibrium with the ambient bath, the first midpoint source
    // heats only the engines. Three identical contacts warm the tank.
    constexpr double h=.125;
    const double delta=.5*h*14800./18000.;
    const double expected=288.15+h*3.*190.*delta/tank.capacity;
    p.heat(h,0.,288.15,0.,{},1.);
    check(tank.temperature>288.15 && std::abs(tank.temperature-expected)<1.e-12,"Incorrect conductive power");
    p.heat(h,50000.,288.15,1.,{0,0,500},0.);
    const auto& windward=p.nodes.back();
    const auto& lee=p.nodes[p.nodes.size()-2];
    check(windward.temperature>lee.temperature,"Side tanks ignored crossflow");
}

void transient() {
    check(structure::mountLoad(850.,0.,500.,150.)==1.7 &&
          structure::mountLoad(0.,300.,500.,150.)==2.,"Independent force and bending criteria");
    constexpr double demand=1.25,tau=structure::radialTau;
    const double failureTime=-tau*std::log(1.-1./demand);
    for (int hz:{8,16,32,64}) {
        const double dt=1./hz;
        double r=0,error=0;
        int n=0;
        while (r<1 && n<hz) {
            r=structure::response(r,demand,dt,tau);
            const double exact=demand*(1.-std::exp(-(++n)*dt/tau));
            error=std::max(error,std::abs(r-exact));
        }
        check(error<1.e-13 && r>=1 && n*dt>=failureTime && n*dt<failureTime+dt,
              "Held mount overload timing");
        std::cout<<"Mount "<<hz<<" Hz, peak ratio error "<<error
                 <<", first failed sample "<<n*dt<<" s, crossing "<<failureTime<<" s\n";
    }
    const double pulse=structure::response(0,demand,.125,tau);
    check(pulse<1 && std::abs(structure::response(pulse,0,tau,tau)-pulse/std::exp(1.))<1.e-13 &&
          structure::response(pulse,0,0,tau)==pulse &&
          structure::response(0,structure::rupture,.001,tau)>=1,"Pulse recovery or gross overload");
}

void replay() {
    Ascent a;
    a.rate=0;
    a.launch();
    a.advance(100s);
    check(!a.done() && a.parts.hottest()->temperature>300.,"No engine heat after launch");
    std::cout<<"100 s hot skin "<<a.parts.hottest()->name()<<' '<<a.parts.hottest()->temperature<<" K\n";
    StateWriter file;
    flightState::write(file,a);
    StateReader in{file.bytes};
    auto b=flightState::readAscent(in,a.design);
    in.finish();
    b.paused=false;
    a.advance(55s);
    b.advance(55s);
    check(a.stage()==2 && b.stage()==2 && a.parts.nodes==b.parts.nodes &&
          a.state==b.state && a.stress==b.stress,"Part temperatures or loads drifted across saved staging");
}

void stack() {
    Rocket d;
    d.parts={{PartKind::booster,0,.4,.7,1.,2},{PartKind::fin,1,.4,.2,.3,4}};
    Ascent a(d);
    a.rate=0;
    a.launch();
    check(a.parts.nodes.size()==17,"Missing stack or mounted components");
    a.advance(8s);
    check(!a.done() && a.parts.hottest()->kind==Kind::engine,"Engine heat missing");
    const auto before=a.parts;
    check(a.separate(),"Stage release");
    check(a.parts.nodes.size()==8,"Spent elements retained");
    for (const auto& p:a.parts.nodes) {
        const auto it=std::find_if(before.nodes.begin(),before.nodes.end(),[&](const auto& old){
            return old.name()==p.name();
        });
        check(it!=before.nodes.end() && it->temperature==p.temperature,"Staging reset retained temperature");
        if (p.kind==Kind::fin)
            check(p.ratio>0 && it->ratio==p.ratio,"Stage release erased upper mount response");
        check(p.contact<0 || p.contact<int(a.parts.nodes.size()),"Dangling heat contact");
    }
    StateWriter file;
    a.parts.write(file);
    StateReader in{file.bytes};
    PartHealth loaded;
    loaded.read(in,d,1);
    in.finish();
    check(loaded.nodes==a.parts.nodes,"Per-part state round trip");
    StateReader clipped{std::string_view(file.bytes).substr(0,file.bytes.size()-1)};
    try { loaded.read(clipped,d,1); }
    catch (const std::invalid_argument&) {
        check(loaded.nodes==a.parts.nodes,"Rejected save changed prior state");
        return;
    }
    throw std::runtime_error("Truncated thermal state accepted");
}

void loads() {
    Ascent a;
    a.launch();
    const auto& base=a.parts.nodes.at(3);
    check(base.kind==Kind::tank,"Expected first T-100");
    // Pure axial thrust. The first tank seat carries everything above the
    // motor cluster. No aerodynamic forces or bending on the pad.
    const double normal=a.thrust*(1.-6000./a.mass());
    const double ratio=normal/(2*std::numbers::pi*2.2*.019*250.e6);
    check(std::abs(base.ratio-ratio)<1.e-12,"Axial force balance");
    std::cout<<"Cold tank ratio "<<base.ratio<<", analytic error "<<std::abs(base.ratio-ratio)<<'\n';

    auto hot=a;
    auto& nozzle=hot.parts.nodes.front();
    nozzle.temperature=nozzle.limit*.88;
    hot.rate=0;
    hot.advance(125ms);
    check(hot.done() && hot.stress.member==Member::engine && hot.debris.broken() &&
          nozzle.ratio>1. && nozzle.temperature<nozzle.limit,"Strength did not depend on temperature");
    std::cout<<"Hot engine ratio "<<nozzle.ratio<<" at "<<nozzle.temperature<<" K\n";
}

void failure() {
    Rocket d;
    d.parts={{PartKind::fin,0,.21,.6,1.,4}};
    Ascent a(d);
    a.rate=0;
    a.launch();
    const double mass=a.mass();
    auto& fin=a.parts.nodes.back();
    fin.temperature=fin.limit-.1;
    // Controlled high-speed air pulse. The thermal limit must detach the
    // specific copy even though the other fins share its cold geometry.
    a.state={{earthRadius+21500.,0,0},{1800.,0,0}};
    a.heatRate=atmosphere::heating(a.altitude(),a.speed(),1.);
    a.advance(125ms);
    check(a.done() && a.stress.member==Member::fin && a.debris.broken() &&
          a.debris.pieces.back().copy==3 && fin.temperature==fin.limit,"Thermal failure lost copy identity");
    const double total=a.debris.pieces.front().mass+a.debris.pieces.back().mass;
    check(std::abs(total-a.mass())<1.e-6 && total<mass,"Breakup changed mass");
    std::cout<<fin.name()<<" at "<<fin.temperature<<" K, "<<a.reason<<'\n';
}
}
int main() {
    try {
        std::cout<<std::setprecision(11);
        radiation();
        conductionAndCopies();
        transient();
        replay();
        stack();
        loads();
        failure();
    } catch (const std::exception& e) {
        std::cerr<<e.what()<<'\n';
        return 1;
    }
}
