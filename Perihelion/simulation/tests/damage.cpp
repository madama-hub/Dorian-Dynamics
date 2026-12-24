#include "flight_state.hpp"
#include "aircraft.hpp"
#include "atmosphere.hpp"
#include "polar.hpp"

#include <chrono>
#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace {
using namespace solar;
using namespace std::chrono_literals;
constexpr double rad=std::numbers::pi/180.;
void check(bool valid,const char* why) {
    if (!valid) throw std::runtime_error(why);
}

void fins() {
    Ascent a;
    a.setRecovery(true);
    a.rate=0;
    a.launch();
    a.advance(100s);
    for (auto& p:a.parts.nodes)
        if (!p.stage && p.kind==PartReading::Kind::tank) p.temperature=361.;
    check(a.separate() && a.booster.damage.support==361. &&
          a.booster.damage.temperature[2]==361.,"First stage skin lost on separation");
    Rocket d;
    Fragment p;
    p.mass=d.stageDryMass(0);
    p.length=d.stages[0].height();
    p.origin={14,0,0};
    p.state={{earthRadius+3500,0,0},{-180,0,0}};
    Booster intact;
    intact.separate(p,d,0,0,nullptr);
    intact.setStick(.7,-.5,.4);
    auto hot=intact;
    hot.damage.temperature.fill(954.);
    hot.damage.advance(.0625,270000.,285.,1.,{0,180,0},0.,16000.);
    check(hot.damage.lost==1,"Selective windward fin damage");
    StateWriter out;
    hot.write(out);
    StateReader in{out.bytes};
    Booster reload;
    reload.read(in,d);
    in.finish();
    check(reload.damage==hot.damage,"Fin damage did not survive reload");
    for (auto* b:{&intact,&hot,&reload}) b->advance(.5,d,0,nullptr);
    check(hot.damage.lost==1 && hot.state==reload.state && hot.attitude.omega==reload.attitude.omega &&
          norm(hot.attitude.omega-intact.attitude.omega)>1e-4 &&
          norm(hot.lateralForce-intact.lateralForce)>1.,"Damage did not change fin wrench");
    std::cout<<"After 0.5 s with one failed fin, body rate difference "
             <<norm(hot.attitude.omega-intact.attitude.omega)<<" rad/s\n";
}

double cooling(double dt) {
    constexpr double sigma=5.670374419e-8,duration=120.;
    Shield s;
    s.temperature=900.;
    const double exact=1./std::cbrt(1./(900.*900.*900.)+3.*.79*sigma*duration/s.capacity);
    for (int i=0;i<int(duration/dt);++i) s.advance(dt,0.,0.,0.);
    return std::abs(s.temperature-exact);
}

void ablation() {
    const double a=cooling(.125), b=cooling(.0625), c=cooling(.03125);
    std::cout<<"Vacuum shield cooling error (K), 8/16/32 Hz "<<a<<" "<<b<<" "<<c<<'\n';
    check(a<.001 && b<a*.26 && c<b*.26,"Radiative cooling refinement");
    Shield s;
    s.temperature=s.pyrolysis;
    s.advance(.0625,640000.,s.temperature,0.);
    check(s.temperature==s.pyrolysis && std::abs(s.ablator-(s.fresh-.005))<1e-13,"Latent heat balance");
    s.ablator=.002;
    s.advance(.0625,640000.,s.temperature,0.);
    check(s.temperature==s.pyrolysis+2. && s.ablator==0.,"Excess heating after exhaustion");

    PartHealth stack;
    stack.reset(Rocket{},0);
    for (auto& p:stack.nodes) if (p.kind==PartReading::Kind::module) p.temperature=340.;
    EntryFlight e(Orbit{}.insert());
    e.shield.inherit(stack);
    check(e.shield.temperature==340.,"Shield temperature lost on insertion");
    e.launch(*burnNow(e.state,e.burn));
    auto damaged=e;
    damaged.shield.ablator=.1;
    for (int k=0;k<2000 && e.shield.ablator==Shield::fresh;++k) e.advance(250ms);
    check(e.shield.ablator<Shield::fresh && !e.done(),"No live ablation");
    StateWriter out;
    flightState::write(out,e);
    StateReader in{out.bytes};
    auto resumed=flightState::readEntry(in);
    in.finish();
    resumed.paused=false;
    for (auto* f:{&e,&damaged,&resumed}) f->advance(5000s);
    check(e.success() && !e.shield.failed && e.shield.ablator>0. &&
          damaged.shield.failed && !damaged.success() && damaged.canopyFraction()==0. &&
          e.state==resumed.state && e.shield==resumed.shield,"Shield breach / entry replay");
    std::cout<<"Intact vs breached touchdown "<<e.speed()<<" / "<<damaged.speed()
             <<" m/s, ablator consumed "<<Shield::fresh-e.shield.ablator<<" kg/m²\n";
}

void airfoil() {
    // M=.20 and Re=5.95 million, NASA TM 4074 Table II. These points
    // are separate from the M=.15 curve in polar.hpp.
    struct Point { double angle,lift,drag; };
    constexpr Point observed[]={{-4.08,-.4313,.00688},{1.95,.2152,.00680},{3.97,.4375,.00731},
        {6.03,.6623,.00686},{7.91,.8674,.00796},{9.99,1.0843,.01044},{11.15,1.1994,.01156},
        {12.12,1.2902,.01244},{13.13,1.3792,.01422},{14.04,1.4539,.01591},
        {15.03,1.5238,.01918},{16.29,1.5966,.02339},{17.08,1.6258,.02723},
        {18.,1.1169,.26026},{19.04,.9393,.28442}};
    double lift2=0.,drag2=0.,maxLift=0.,maxDrag=0.;
    for (auto p:observed) {
        const auto force=aero::section(p.angle*rad,p.angle*.107,1.66,.20);
        const double dl=std::abs(force.lift-p.lift), dd=std::abs(.0065+force.dragRise-p.drag);
        maxLift=std::max(maxLift,dl); maxDrag=std::max(maxDrag,dd);
        lift2+=dl*dl; drag2+=dd*dd;
        check(force.stalled==(p.angle>=18.),"Stall state");
    }
    const auto cl=std::sqrt(lift2/std::size(observed)),cd=std::sqrt(drag2/std::size(observed));
    std::cout<<"Held-out section RMS Cl "<<cl<<" Cd "<<cd<<", maxima "<<maxLift<<" "<<maxDrag<<'\n';
    check(cl<.11 && cd<.055,"Section errors exceed recorded regression envelope");
    const auto w76=.008+aero::waveDrag(.76)-.0081,w80=.008+aero::waveDrag(.80)-.012;
    std::cout<<"Held-out transonic drag errors at Mach 0.76 and 0.80 "<<w76<<" "<<w80<<'\n';
    check(std::abs(w76)<.0003 && std::abs(w80)<.0005 &&
          aero::waveDrag(1.05)>aero::waveDrag(.82),"Pressure drag rise");
    // Match dynamic pressure-normalized drag inside the live flight path.
    auto dragArea=[](double mach) {
        PlaneFlight f;
        f.phase=PlaneFlight::Phase::flying; f.automatic=false; f.throttle=0.;
        f.y=14500; f.vx=mach*atmosphere::sample(f.y).soundSpeed;
        const double q=atmosphere::pressure(f.y,f.vx);
        f.advance(8333334ns);
        return f.drag/q;
    };
    check(std::abs(dragArea(.82)-dragArea(.70)-24.*.0099)<1.e-10,"Wave drag omitted from aircraft");
}
}
int main() {
    std::cout<<std::setprecision(9);
    fins();
    ablation();
    airfoil();
}
