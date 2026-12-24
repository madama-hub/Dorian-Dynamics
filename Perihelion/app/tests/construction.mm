#include "checkpoint.hpp"
#include "station.hpp"
#include "fleet.hpp"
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
void launch(Atlas& a,A payload) {
    a.perform(A::buildRocket);
    a.perform(payload);
    a.perform(A::buildLaunch);
    a.perform(A::groundLaunch);
    history::advance(a,280s);
    require(a.orbitalPilot(),"Insertion failed");
}
void transfer(Atlas& a) {
    const auto socket=a.station->selected;
    a.perform(A::stationTransfer);
    if (a.stationNotice) std::cerr<<a.stationNotice.UTF8String<<'\n';
    require(a.transferActive(),"No transfer");
    a.perform(A::nextPort);
    require(a.station->selected==socket && a.orbital->pilot.dock.socket==socket,"Moved target in flight");
    history::advance(a,1s);
    roundTrip(a);
    a.perform(A::play);
    history::advance(a,90s);
    require(a.orbital->paused && a.orbital->pilot.dock.socket==socket,"Arrival at wrong port");
    join(a);
}
void install(Atlas& a) {
    const auto& o=*a.orbital;
    const auto& d=o.pilot.dock;
    const int slot=d.socket,kind=o.vehicle->module,count=d.assembly.count();
    require(a.stationJoined() && a.station->assembly.free(slot),"Invalid installation");
    const auto payload=o.vehicle->payload+solar::modules[kind].addedMass
                        -(solar::Actuators::capacity-o.pilot.jets.propellant);
    const auto expected=a.stationBody().mass+payload;
    const auto before=*a.stationState();
    const auto core=a.stationBody().center;
    const auto q=d.target.orientation;
    const auto w=d.target.omega;
    const auto at=o.time.currentTicks();
    const auto fuel=std::min(solar::Actuators::capacity,d.jets.propellant+o.pilot.jets.propellant);
    a.perform(A::installModule);
    report(a);
    require(a.atCenter() && a.controlOpen && a.station->assembly.count()==count+1 &&
            a.station->assembly.slots[slot].module==kind && !a.tape.end &&
            a.station->origin.at==at && a.time.currentTicks()>=at,"Installation commit");
    const auto b=a.stationBody();
    require(std::abs(expected-b.mass)<1.e-8 && std::abs(a.station->origin.fuel-fuel)<1.e-10,"Mass ledger");
    require(a.stationState().has_value(),"Missing station after installation");
    auto timeline=a.station->time;
    timeline.sampleAt(at);
    const auto state=timeline.displayCraft();
    const auto shift=b.center-core;
    const double dr=norm(state.position-(before.position+q.rotate(shift)));
    const double dv=norm(state.velocity-(before.velocity+q.rotate(solar::rotation::cross(w,shift))));
    std::cout<<"Handoff "<<payload<<" kg, core position residual "<<dr<<" m, speed residual "<<dv<<" m/s\n";
    require(dr<1.e-5 && dv<1.e-7,"Core jumped when the reference center changed");
    roundTrip(a);
}
void test(bool pictures) {
    Atlas a;
    stationOps::practiceAssembly(a);
    report(a);
    require(a.orbitalPilot() && a.orbital->paused && a.orbital->pilot.dock.station &&
            a.orbital->vehicle->module==solar::stationModule && a.station->assembly.count()==2 &&
            a.station->assembly.slots[0].module==1 && a.station->assembly.slots[2].module==2 &&
            a.station->selected==3 && a.stationBody().offDiagonal.y>0,"Practice assembly");
    if (pictures) {
        capture(a,@"assembly.png");
        savePractice(a,@"Assembly.perihelion");
    }
    const auto at=a.tape.now;
    const auto state=a.stationState();
    roundTrip(a);
    join(a);
    const auto joined=a.stationState();
    roundTrip(a);
    history::seek(a,at-2*history::second);
    require(a.transferActive() && a.orbital->pilot.dock.socket==3,"Transfer history");
    history::seek(a,at);
    require(!a.stationJoined() && a.stationState()==state && a.orbital->pilot.dock.socket==3,"Arrival replay");
    history::seek(a,a.tape.end);
    require(a.stationJoined() && a.stationState()==joined && a.orbital->pilot.dock.assembly==a.station->assembly,
            "Docking replay");
    require(a.pick({1196,88},{1280,800})==A::installModule,"Cockpit install control");
    a.perform(A::orbitalMap);
    require(a.pick({1180,a.recoveryStage()?125.:83.},{1280,800})==A::installModule,"Map install control");
    a.perform(A::orbitalMap);
    if (pictures) {
        capture(a,@"docked.png");
        auto front=a;
        front.cinematic=true;
        capture(front,@"habitat.png",1920,1080);
    }
    install(a);
    require(a.station->selected==4,"Fore extension unavailable");
    if (pictures) {
        capture(a,@"mission.png");
        capture(a,@"mission-compact.png",800,540);
        savePractice(a,@"Three modules.perihelion");
    }
    // A crew visit can be parked, released, flown and replayed. It cannot
    // permanently fill the last opening or duplicate the station.
    a.perform(A::armAft);
    auto guest=a;
    launch(guest,A::crewModule);
    transfer(guest);
    guest.perform(A::installModule);
    require(guest.stationJoined() && guest.station->assembly.count()==3,"Crew installation");
    guest.perform(A::missionControl);
    guest.perform(A::fleetHome);
    roundTrip(guest);
    require(fleet::docked(guest) && fleet::docked(guest)->flight.pilot.dock.assembly==a.station->assembly,
            "Parked layout lost");
    guest.perform(A::missionControl);
    guest.perform(A::fleetFly);
    require(guest.stationJoined() && guest.orbital->pilot.dock.socket==1,"Docked crew restore");
    guest.perform(A::serviceModule);
    guest.perform(A::play);
    history::advance(guest,10s);
    guest.perform(A::endService);
    require(!guest.orbital->pilot.dock.active && guest.orbital->pilot.released,"Crew release");
    roundTrip(guest);

    // Keep an unrelated spacecraft coasting through the final delivery.
    launch(a,A::crewModule);
    a.perform(A::missionControl);
    a.perform(A::fleetHome);
    require(a.fleet.size()==1,"No parked ship");
    const auto id=a.fleet.front().id;
    const auto reserve=a.fleet.front().flight.pilot.fuel;
    launch(a,A::surveyModule);
    transfer(a);
    install(a);
    require(a.fleet.size()==1 && a.fleet.front().id==id && a.fleet.front().flight.pilot.fuel==reserve &&
            fleet::sample(a,a.fleet.front()) && a.controlSelection==1,"Lost other ship during construction");
    require(a.freePorts()==4 && a.station->assembly.count()==4,"Extensions unavailable");
    if (pictures) capture(a,@"complete.png");
    for (int i=4;i<solar::Assembly::capacity;++i)
        require(a.station->assembly.install(i,1,2500.),"Fill extension");
    a.station->selected=-1;
    launch(a,A::crewModule);
    const auto fuel=a.orbital->pilot.fuel;
    a.perform(A::stationTransfer);
    require(!a.transferActive() && a.stationNotice && a.orbital->pilot.fuel==fuel,"Full station spent fuel");
}
void select(bool pictures) {
    Atlas a;
    a.perform(A::buildRocket);
    a.perform(A::stationPreset);
    a.perform(A::buildLaunch);
    a.perform(A::groundLaunch);
    history::advance(a,240s);
    a.perform(A::deployStation);
    a.perform(A::missionControl);
    require(a.pick({1140,219},{1280,800})==A::nextPort &&
            a.pick({457,219},{800,540})==A::previousPort,"Mission Control port picker");
    a.perform(A::previousPort);
    require(a.station->selected==3,"Backwards wrap");
    roundTrip(a);
    launch(a,A::surveyModule);
    const double y=a.recoveryStage()?232.:184.;
    require(a.pick({1239,y},{1280,800})==A::nextPort && a.pick({1153,y},{1280,800})==A::previousPort,
            "Cockpit port picker");
    if (pictures) capture(a,@"picker.png");
    a.perform(A::nextPort);
    require(a.station->selected==0,"Forward wrap");
    transfer(a);
    install(a);
    require(a.station->selected==1,"Auto advance");
    a.perform(A::previousPort);
    require(a.station->selected==4,"Next free extension");
    if (pictures) capture(a,@"single.png");
}
}
int main(int argc,char**) {
    @autoreleasepool {
        try {
            test(argc>1);
            select(argc>1);
            return 0;
        } catch (const std::exception& e) { std::cerr<<e.what()<<'\n'; return 1; }
    }
}
