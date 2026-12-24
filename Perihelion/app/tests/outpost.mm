#include "checkpoint.hpp"
#include "station.hpp"
#include "fleet.hpp"
#include "tracking.hpp"
#include <iostream>
#include <iomanip>
#include <stdexcept>

namespace {
using namespace viewer;
using namespace std::chrono_literals;
void require(bool ok,const char* why) {
    if (!ok) throw std::runtime_error(why);
}

void capture(const Atlas& a,NSString* path,int width=1280,int height=800) {
    @autoreleasepool {
        NSBitmapImageRep* bitmap=[[NSBitmapImageRep alloc] initWithBitmapDataPlanes:nil pixelsWide:width
            pixelsHigh:height bitsPerSample:8 samplesPerPixel:4 hasAlpha:YES isPlanar:NO
            colorSpaceName:NSDeviceRGBColorSpace bytesPerRow:0 bitsPerPixel:0];
        [NSGraphicsContext saveGraphicsState];
        NSGraphicsContext.currentContext=[NSGraphicsContext graphicsContextWithBitmapImageRep:bitmap];
        a.draw(NSMakeSize(width,height),Action::none);
        [NSGraphicsContext restoreGraphicsState];
        auto data=[bitmap representationUsingType:NSBitmapImageFileTypePNG properties:@{}];
        require([data writeToFile:path atomically:YES],"Capture failed");
    }
}
void savePractice(const Atlas& a,NSString* path) {
    const auto bytes=checkpoint::encode(a);
    auto restored=checkpoint::decode(bytes);
    require(restored.tape.now==a.tape.now,"Practice playhead");
    NSData* file=[NSData dataWithBytes:bytes.data() length:bytes.size()];
    require([file writeToFile:path atomically:YES],"Practice file");
}
using A=Action;
void join(Atlas& a) {
    require(a.orbitalPilot() && a.orbital->pilot.dock.station,"No encounter");
    if (a.orbital->paused) a.perform(A::play);
    const auto at=a.tape.now;
    for (int i=0;i<1600 && !a.stationJoined();++i) history::advance(a,125ms);
    const auto& d=a.orbital->pilot.dock;
    std::cout<<"Capture on "<<solar::Assembly::name(d.socket)<<" at "<<(a.tape.now-at)/4.e9
             <<" s, remaining "<<d.jets.propellant<<" kg RCS, angle "<<d.angle(a.orbital->pilot.attitude)<<'\n';
    require(a.stationJoined(),"No capture");
}
void report(const Atlas& a) {
    if (a.stationNotice) std::cerr<<a.stationNotice.UTF8String<<'\n';
    if (!a.station) return;
    const auto b=a.stationBody();
    std::cout<<std::setprecision(10)<<a.station->assembly.count()<<" installed, "<<b.mass
             <<" kg, center "<<b.center.x<<", "<<b.center.z<<" m, I "<<b.diagonal.x
             <<", "<<b.diagonal.y<<", "<<b.diagonal.z<<", xz "<<b.offDiagonal.y<<" kg m^2\n";
}
void roundTrip(Atlas& a) {
    const auto b=a.stationBody();
    const auto flight=a.stationState();
    const auto assembly=a.station->assembly;
    const auto selected=a.station->selected;
    a=checkpoint::decode(checkpoint::encode(a));
    const auto restored=a.stationBody();
    require(a.station && a.station->assembly==assembly && a.station->selected==selected &&
            a.stationState()==flight && b.mass==restored.mass && b.center==restored.center &&
            b.diagonal==restored.diagonal && b.offDiagonal==restored.offDiagonal,"Station restore");
}
void test(bool pictures) {
    Atlas a;
    stationOps::practiceOutpost(a);
    report(a);
    if (a.orbitalPilot()) {
        const auto& o=*a.orbital;
        const auto& d=o.pilot.dock;
        std::cerr<<"Incomplete launch at "<<d.socket<<" gap "<<norm(d.gap(o.pilot.attitude,
            o.pilot.body(*o.vehicle,o.active),o.vehicle->height(o.active)))<<" m, turn "
            <<d.angle(o.pilot.attitude)<<" rad, RCS "<<o.pilot.jets.propellant<<" kg\n";
    }
    require(a.station && a.atCenter() && a.controlOpen && a.fleet.size()==2 &&
            a.station->assembly.count()==4 && a.station->assembly.depth(0)==2 && a.freePorts()==2,
            "Expanded station and two visitors");
    auto layout=a.stationLayout();
    require(layout.visitors[1].id==1 && layout.visitors[2].id==2,"Ship identities");
    roundTrip(a);
    if (pictures) {
        capture(a,@"outpost.png");
        capture(a,@"outpost-small.png",800,540);
        savePractice(a,@"Outpost.perihelion");
    }
    // A third lab should close only this arm while both visiting ships
    // remain attached. Then reopen the save and rebind both ships.
    {
        auto delivery=a;
        delivery.perform(A::armFore);
        delivery.perform(A::buildRocket);
        delivery.perform(A::surveyModule);
        delivery.perform(A::buildLaunch);
        delivery.perform(A::groundLaunch);
        history::advance(delivery,280s);
        delivery.perform(A::stationTransfer);
        require(delivery.transferActive(),"Lab delivery transfer");
        history::advance(delivery,90s);
        join(delivery);
        delivery.perform(A::installModule);
        require(delivery.atCenter() && delivery.station->assembly.depth(0)==3 &&
                delivery.freePorts()==1 && delivery.stationLayout().tip(0)<0,"Third lab with guests");
        roundTrip(delivery);
        require(delivery.stationLayout().visitors==layout.visitors,"Visitors changed across installation");
    }
    auto fleet=a;
    for (auto side:{A::armFore,A::armNadir}) {
        fleet.perform(side);
        fleet.perform(A::buildRocket);
        fleet.perform(A::buildLaunch);
        fleet.perform(A::groundLaunch);
        history::advance(fleet,280s);
        require(fleet.orbitalPilot(),"Guest ascent");
        fleet.perform(A::stationTransfer);
        if (fleet.stationNotice) std::cerr<<fleet.stationNotice.UTF8String<<'\n';
        require(fleet.transferActive(),"Guest transfer");
        roundTrip(fleet);
        fleet.perform(A::play);
        history::advance(fleet,90s);
        const auto start=fleet.tape.now;
        join(fleet);
        const auto docked=fleet.stationState();
        history::seek(fleet,start);
        require(!fleet.stationJoined(),"Guest rewind");
        history::seek(fleet,fleet.tape.end);
        require(fleet.stationJoined() && fleet.stationState()==docked,"Guest replay");
        roundTrip(fleet);
        if (pictures && side==A::armNadir) {
            capture(fleet,@"four-flight.png");
            savePractice(fleet,@"Docked fleet.perihelion");
        }
        fleet.perform(A::missionControl);
        fleet.perform(A::fleetHome);
        fleet.perform(A::missionControl);
        fleet.perform(side==A::armFore?A::fleetRow4:A::fleetRow5);
    }
    require(fleet.controlOpen && fleet.fleet.size()==4 && fleet.freePorts()==0 &&
            fleet.station->selected<0,"Four occupied ports");
    roundTrip(fleet);
    if (pictures) {
        capture(fleet,@"four.png");
        capture(fleet,@"four-small.png",800,540);
        savePractice(fleet,@"Four ships.perihelion");
        auto map=fleet;
        map.perform(A::fleetFly);
        tracking::advance(map,2s);
        require(tracking::focus(map,A::mapStation),"Close station focus");
        tracking::advance(map,2s);
        capture(map,@"tracking-outpost.png");
    }
    auto damaged=fleet;
    damaged.fleet[0].flight.pilot.dock.socket=damaged.fleet[1].flight.pilot.dock.socket;
    bool caught=false;
    try { checkpoint::decode(checkpoint::encode(damaged)); }
    catch (const std::invalid_argument&) { caught=true; }
    require(caught,"Duplicate port in mission file");

    // Reverse the order of handoffs, then let one visitor leave.
    fleet.perform(A::fleetRow2);
    fleet.perform(A::fleetFly);
    require(fleet.shipId==2 && fleet.stationJoined(),"Wake visitor 2");
    const auto position=fleet.orbital->time.displayCraft().position;
    fleet.perform(A::missionControl);
    fleet.perform(A::fleetRow1);
    fleet.perform(A::fleetFly);
    require(fleet.shipId==1 && fleet.stationJoined() &&
            norm(fleet.orbital->time.displayCraft().position-position)<1.e-5,"Switch between berths");
    fleet.perform(A::serviceModule);
    fleet.perform(A::play);
    history::advance(fleet,12s);
    fleet.perform(A::endService);
    require(!fleet.orbital->pilot.dock.active && fleet.orbital->pilot.released &&
            fleet.freePorts()==1,"Released wrong number of ships");
    roundTrip(fleet);
    fleet.perform(A::missionControl);
    fleet.perform(A::fleetHome);
    require(fleet.stationLayout().tip(1)==1 && fleet.freePorts()==1,"Aft not reopened");

    // Give the last visitor a real battery deficit, and balance at fixed time.
    auto& low=a.fleet.back().flight.pilot.resources.power;
    low.generator=false;
    low.charge=12000.;
    const auto before=a.stationBody();
    const auto rcs=a.station->origin.fuel+a.fleet[0].flight.pilot.jets.propellant+a.fleet[1].flight.pilot.jets.propellant;
    const auto stock=a.fleet[0].flight.pilot.fuel+a.fleet[1].flight.pilot.fuel;
    const auto prior=*a.stationState();
    a.perform(A::balanceServices);
    const auto balanced=a.stationBody();
    const auto& power=a.station->origin.bus;
    std::cout<<"Fuel "<<stock<<" kg shared across 2 ships, RCS "<<rcs<<" kg, battery each "<<power.charge<<" J, mass error "
             <<balanced.mass-before.mass<<" kg, moving center "<<norm(before.center-balanced.center)<<" m\n";
    require(std::abs(power.charge-84000.)<1.e-7 && low.charge==power.charge &&
            std::abs(a.station->origin.fuel-rcs/3.)<1.e-9 &&
            std::abs(a.fleet[0].flight.pilot.fuel-stock/2.)<1.e-7 &&
            std::abs(balanced.mass-before.mass)<1.e-7 && norm(balanced.center-before.center)>.01 &&
            norm(a.stationState()->position-prior.position)<1.e-5,"Balance ledger");
    roundTrip(a);
    a.perform(A::fleetRow1);
    if (pictures) capture(a,@"balance.png");
    a.perform(A::refuelShip);
    require(std::abs(a.fleet[0].flight.pilot.fuel-stock)<1.e-7 &&
            a.fleet[1].flight.pilot.fuel<1.e-7,"Priority transfer");
    roundTrip(a);
    a.perform(A::fleetRow3);
    a.perform(A::armZenith);
    a.perform(A::removeModule);
    a.perform(A::confirmRemoval);
    require(a.station->assembly.count()==4,"Removed occupied module");
    a.perform(A::armFore);
    a.perform(A::removeModule);
    require(a.removePending==4 && a.station->assembly.count()==4,"Removal without confirmation");
    if (pictures) capture(a,@"removal.png");
    const auto old=*a.stationState();
    const auto b=a.stationBody();
    a.perform(A::confirmRemoval);
    const auto now=a.stationBody();
    const auto shift=a.stationOrientation().rotate(now.center-b.center);
    require(a.station->assembly.depth(0)==1 && a.station->selected==4 &&
            std::abs(b.mass-now.mass-layout.slots[4].mass)<1.e-7 &&
            norm(a.stationState()->position-(old.position+shift))<1.e-5,"Removal discontinuity");
    roundTrip(a);
    a.perform(A::fleetRow1);
    a.perform(A::fleetFly);
    require(a.stationJoined() && a.orbital->pilot.dock.assembly.depth(0)==1,"Stale parked attachment");
    roundTrip(a);
    std::cout<<"Four visitor berths, switch, fuel and power transfer, removal and restart passed\n";
}
}
int main(int argc,char**) {
    @autoreleasepool {
        try {
            test(argc>1);
            return 0;
        } catch (const std::exception& e) { std::cerr<<e.what()<<'\n'; return 1; }
    }
}
