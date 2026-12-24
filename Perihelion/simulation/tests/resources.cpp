#include "flight_state.hpp"
#include <chrono>
#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace {
using namespace solar;
using namespace std::chrono_literals;
void check(bool valid,const char* why) {
    if (!valid) throw std::runtime_error(why);
}

void analytic() {
    // At 3 kg/s an isolated 5 kg tank empties after 1 2/3 s. A tick
    // straddles the event at every resolution below. The other tanks
    // remain full because the second valve closes before the burn.
    Rocket d;
    const auto full=d.stageCapacity(0);
    for (int n:{1,8,64}) {
        Resources network;
        network.connect(false,d,0,full);
        const auto initial=network.draw(d,0,full,0,99995.);
        double fuel=full-initial,burnTime=0;
        PowerBus bus;
        bus.charge=50.; // independent partial shutdown at 50 / (47 - 17) s
        for (int i=0;i<n;++i) {
            const double h=4./n;
            const double used=network.draw(d,0,fuel,0,3*h);
            fuel-=used;
            burnTime+=used/3;
            bus.advance(h,17.,47.);
        }
        check(fuel==200000 && network.layout()->forward==200000 &&
              network.layout()->aft==0 && std::abs(burnTime-5./3)<1.e-12,"Starvation split");
        check(bus.generated==68. && bus.supplied==118. && bus.unmet==70. &&
              bus.charge==0 && bus.curtailed==0,"Partial power at depletion");
        std::cout<<"Step "<<4./n<<" s, starvation time error "<<std::abs(burnTime-5./3)
                 <<" s, supply error "<<bus.supplied-118.<<" J\n";
    }

    // Early cutoff at a protected reserve, even with reachable aft fuel.
    Resources reserve;
    reserve.connect(false,d,0,16000.);
    check(reserve.draw(d,0,16000.,15000.,5000.)==1000. &&
          reserve.available(15000.,15000.)==0.,"Reserve consumed");
    reserve.power.advance(4.,1000.,200.);
    check(reserve.power.charge==PowerBus::capacity && reserve.power.curtailed==3200.,
          "Overflow must be counted at full charge");
}

void radial() {
    Rocket d;
    d.parts={{PartKind::dropTank,0,.4,0,1,2}};
    const double full=d.stageCapacity(0);
    Resources r;
    r.connect(false,d,0,full);
    double fuel=full-r.draw(d,0,full,0,100000.);
    check(r.available(fuel,0)==0 && r.layout()->radial==32000.,"Isolated radial feed");
    r.connect(true,d,0,fuel);
    const auto delivered=r.draw(d,0,fuel,0,full*.25);
    fuel-=delivered;
    const auto body=d.body(0,fuel/full,0,{},r.layout());
    double measured=0.;
    for (const auto& bank:body.propellant) {
        if (bank.stage==0) measured+=bank.fuel;
        if (bank.group>=0) check(bank.fuel==12000.,"Symmetric side routing");
    }
    check(std::abs(measured-fuel)<1.e-9 && std::abs(body.mass-(d.mass()-r.burned))<1.e-8,
          "Body disagreement after routing");
    // The core empties before the radial pair. The residual is reachable
    // through the manifold so a single long demand must drain both.
    check(r.draw(d,0,fuel,0,full)==fuel && *r.layout()==TankLayout{},"Branch exhaustion");

    StateWriter file;
    r.write(file);
    try {
        StateReader wrong{file.bytes};
        Resources other;
        other.read(wrong,d,0,10.);
    } catch (const std::invalid_argument&) {
        return;
    }
    throw std::runtime_error("Mismatched layout and propellant accepted");
}

void blackout() {
    // Give a saturated wheel exactly half a control interval of power.
    // The change in its stored momentum must oppose the body impulse.
    Actuators wheel;
    PowerBus::actuate(wheel,{1.e8,0,0},{},0.,.125,.5);
    check(wheel.torque.x==.5*Actuators::wheelLimit &&
          wheel.momentum.x==-.125*wheel.torque.x,"Battery-limited motor impulse");
    Ascent a;
    a.rate=0;
    a.setGenerator(false);
    a.launch();
    a.resources.power.charge=0.;
    a.jets.rcs=true;
    a.jets.translation={0,0,1};
    a.setStick(1,1,0);
    a.advance(125ms);
    check(a.thrust>0 && a.jets.propellant==Actuators::capacity &&
          a.attitude.torque==perihelion::Vec3{} && a.deflection.gimbalY==0 &&
          !a.resources.power.online(),"Unpowered wheel, gimbal or jet");
    a.setGenerator(true);
    a.advance(125ms);
    check(a.resources.power.online() && a.resources.power.charge>0 &&
          a.jets.propellant<Actuators::capacity && a.deflection.gimbalY>0,
          "Generation did not restore actuation");
}

std::string bytes(const Ascent& a) {
    StateWriter out;
    flightState::write(out,a);
    return out.bytes;
}

void flight() {
    Ascent a;
    a.setCrossfeed(false);
    a.setGenerator(false);
    a.launch();
    a.rate=6; // a one-second callback advances 64 physical seconds
    auto fine=a;
    fine.rate=0;
    a.advance(1s);
    fine.advance(50s);
    check(fine.thrust==0 && fine.availableFuel()==0,"First engine cutoff");
    fine.advance(14s);
    check(!a.done() && a.seconds()==64 && a.thrust==0 && a.stageFuel()==200000 &&
          a.stage()==1 && !a.waiting && a.resources.power.charge==74100 &&
          a.state==fine.state && a.resources==fine.resources,"Warp skipped cutoff");
    const auto tanks=a.tanks();
    check(tanks[0].fuel==0 && tanks[1].fuel==100000 && tanks[2].fuel==100000 &&
          std::abs(a.mass()-a.body().mass)<1.e-8,"Isolated tank geometry");
    const auto center=a.body().center;
    std::cout<<"At T+64 s, stranded "<<a.stageFuel()<<" kg, charge "<<a.resources.power.charge
             <<" J, CG station "<<center.x<<" m\n";

    const auto saved=bytes(a);
    StateReader in{saved};
    auto reopened=flightState::readAscent(in,a.design);
    in.finish();
    check(reopened.paused && bytes(reopened)==saved,"Isolated feed checkpoint");
    for (auto* run:{&a,&reopened}) {
        run->paused=false;
        run->rate=0;
        run->setCrossfeed(true);
        check(run->thrust>0 && run->body().center==center,"Valve opening moved fuel");
        run->advance(5s);
        run->setFeed(false);
        run->advance(5s);
        check(run->thrust==0 && run->stageFuel()==190000,"Closed main valve leaked");
        run->setFeed(true);
        run->advance(5s);
        const auto before=run->mass(),charge=run->resources.power.charge;
        check(run->separate() && run->resources.crossfeed && run->resources.valve &&
              run->resources.layout()==nullptr && run->resources.detached==180000 &&
              run->resources.power.charge==charge && run->mass()+run->debris.pieces.back().mass==before,
              "Separation introduced mass or charge");
        run->advance(5s);
        const auto& r=run->resources;
        const double massError=run->design.fuel()-r.detached-r.burned-run->fuel;
        const auto& p=r.power;
        const double energyError=PowerBus::capacity+p.generated-p.supplied-p.curtailed-p.charge;
        check(std::abs(massError)<1.e-7 && std::abs(energyError)<1.e-7,"Flight ledger");
        if (run==&a) std::cout<<"T+"<<a.seconds()<<" s, propellant residual "<<massError
                              <<" kg, electrical residual "<<energyError<<" J\n";
    }
    check(bytes(a)==bytes(reopened),"Flight diverged after restoring isolated bank");
}
}

int main() {
    std::cout<<std::setprecision(12);
    analytic();
    radial();
    blackout();
    flight();
}
