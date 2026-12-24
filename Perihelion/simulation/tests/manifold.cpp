#include "manifold.hpp"
#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace {
using namespace solar;

void check(bool valid,const char* why) {
    if (!valid) throw std::runtime_error(why);
}

OrbitControl ship(double main,double rcs,double charge) {
    OrbitControl p;
    p.dock.active=p.dock.station=p.dock.joined=true;
    p.fuel=main;
    p.jets.propellant=rcs;
    p.resources.power.charge=charge;
    return p;
}

void equalize() {
    Rocket a,b;
    b.stages[1].tanks=1;
    auto first=ship(70000.,0.,30000.),second=ship(2000.,60.,0.);
    first.resources.connect(false,a,1,first.fuel);
    first.resources.connect(true,a,1,first.fuel);
    first.slosh.cells.push_back({{0,.05,.01},{}});
    first.resources.burned=10000.;
    second.resources.burned=78000.;
    double fuel=120.;
    PowerBus bus;
    Manifold m;
    check(m.connect(11,first,a,1) && m.connect(12,second,b,1),"Docked service link");
    check(!m.connect(12,first,a,1) && !m.connect(13,second,b,1),"Duplicate link");
    check(m.balance(fuel,bus),"Balance performed");
    // Active capacities are 80,000 and 40,000 kg. Distribute 72,000
    // kg at a uniform 60% fill. The core only shares power and RCS.
    check(first.fuel==48000 && second.fuel==24000 && first.fuelExchange==-22000 &&
          second.fuelExchange==22000 && first.resources.burned==10000 &&
          second.resources.burned==78000,"Main fuel or transfer accounting");
    check(first.jets.propellant==60 && second.jets.propellant==60 && fuel==60,"RCS sharing");
    check(bus.charge==50000 && first.resources.power.charge==50000 &&
          second.resources.power.charge==50000 && bus.generated==0 && bus.supplied==0,
          "Battery sharing");
    check(!first.resources.layout() && !first.slosh.active() && !m.balance(fuel,bus),
          "Repeated operation changed a settled network");
    std::cout<<"After sharing "<<first.fuel<<", "<<second.fuel<<" kg main, "<<fuel
             <<" kg RCS and "<<bus.charge<<" J per participant\n";
}

void valves() {
    Rocket r;
    double core=0.;
    PowerBus bus;
    auto closed=ship(70000.,90.,6000.);
    auto isolated=ship(62000.,30.,9000.);
    auto guest=ship(20000.,120.,5000.);
    auto unlinked=ship(65000.,120.,200.);
    closed.resources.valve=false;
    isolated.resources.connect(false,r,1,isolated.fuel);
    const auto banks=*isolated.resources.layout();
    Manifold m;
    unlinked.dock.link=false;
    check(!m.connect(4,unlinked,r,1),"Disconnected visitor");
    unlinked.dock.link=true;
    unlinked.dock.joined=false;
    check(!m.connect(4,unlinked,r,1),"Free visitor");
    unlinked.dock.joined=true;
    unlinked.dock.release=true;
    check(!m.connect(4,unlinked,r,1),"Releasing visitor");
    check(m.connect(1,closed,r,1) && m.connect(2,isolated,r,1) && m.connect(3,guest,r,1),"Links");
    check(m.balance(core,bus) && core==60 && bus.charge==35000 &&
          closed.resources.power.charge==35000 && isolated.jets.propellant==60,
          "Independent electrical or RCS path");
    check(*isolated.resources.layout()==banks && !isolated.resources.crossfeed && !closed.resources.valve &&
          isolated.fuel==62000 && closed.fuel==70000 && guest.fuel==20000 &&
          unlinked.fuel==65000 && unlinked.jets.propellant==120 &&
          unlinked.resources.power.charge==200,"Isolated tank changed");
    for (int id:{1,2,3,4}) check(!m.balance(core,bus,id),"Unavailable priority transfer");
}

void priority() {
    Rocket r;
    auto a=ship(70000.,12.,300.),b=ship(15000.,80.,600.),c=ship(5000.,104.,11000.);
    Manifold m;
    check(m.connect(1,a,r,1) && m.connect(2,b,r,1) && m.connect(3,c,r,1),"Priority setup");
    double core=19.;
    PowerBus bus;
    check(m.balance(core,bus,1) && a.fuel==80000 && b.fuel==7500 && c.fuel==2500 &&
          !m.balance(core,bus,1),"Proportional draw");
    check(a.jets.propellant==12 && b.jets.propellant==80 && c.jets.propellant==104 &&
          core==19 && bus.charge==PowerBus::capacity && a.resources.power.charge==300 &&
          b.resources.power.charge==600 && c.resources.power.charge==11000,"Priority changed services");

    // The donor carries a full second stage. The first stage can
    // deliver just 7,000 kg. Reburning that fuel is valid at reload.
    auto donor=ship(87000.,40.,11000.),receiver=ship(500.,28.,70000.);
    receiver.resources.burned=r.fuel()-.5e3;
    Manifold pair;
    check(pair.connect(1,donor,r,0) && pair.connect(2,receiver,r,1) &&
          pair.balance(core,bus,2) && donor.fuel==r.fuel(1) && receiver.fuel==7500 &&
          donor.fuelExchange==-7000 && receiver.fuelExchange==7000,"Protected upper stage");
    receiver.fuel-=receiver.resources.draw(r,1,receiver.fuel,0.,receiver.fuel);
    StateWriter w;
    receiver.resources.write(w);
    Resources copy;
    StateReader in{w.bytes};
    copy.read(in,r,1,receiver.fuel,receiver.fuelExchange);
    in.finish();
    check(copy.burned==r.fuel()+7000 && copy==receiver.resources,"Imported propellant ledger");
}

void cycles() {
    std::array<Rocket,4> craft;
    std::array<OrbitControl,4> pilots;
    Manifold m;
    double core=30.25;
    PowerBus bus;
    auto inventory=[&] {
        perihelion::Vec3 sum{0.,core,bus.charge};
        for (const auto& p:pilots) sum=sum+perihelion::Vec3{p.fuel,p.jets.propellant,p.resources.power.charge};
        return sum;
    };
    for (int i=0;i<4;++i) {
        craft[i].stages[1].tank=i;
        pilots[i]=ship(18751.137+2721.21*i,13.4+26.29*i,12500.25+i*10911.1);
        check(m.connect(i+1,pilots[i],craft[i],1),"Four ships");
    }
    const auto initial=inventory();
    double main=0,rcs=0,energy=0,ledger=0;
    for (int i=0;i<1000;++i) {
        m.balance(core,bus);
        m.balance(core,bus,1+i%4);
        const auto error=inventory()-initial;
        main=std::max(main,std::abs(error.x));
        rcs=std::max(rcs,std::abs(error.y));
        energy=std::max(energy,std::abs(error.z));
        double net=0;
        for (int j=0;j<4;++j) {
            check(pilots[j].fuel>=0. && pilots[j].fuel<=craft[j].fuel(1),"Tank bounds");
            net+=pilots[j].fuelExchange;
        }
        ledger=std::max(ledger,std::abs(net));
    }
    std::cout<<"1000 cycles, worst main "<<main<<" kg, RCS "<<rcs<<" kg, energy "<<energy
             <<" J, ledger "<<ledger<<" kg\n";
    check(main<1.e-7 && rcs<1.e-9 && energy<1.e-7 && ledger<1.e-7,"Service inventory drift");
}
}

int main() {
    std::cout<<std::setprecision(10)<<std::unitbuf;
    equalize();
    valves();
    priority();
    cycles();
}
