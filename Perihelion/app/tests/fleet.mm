#include "fleet.hpp"
#include "checkpoint.hpp"
#include "station.hpp"
#include "snapshot_file.hpp"
#include "earth.hpp"
#include "flight_map.hpp"
#include "tracking.hpp"
#include "world.hpp"
#include "mission.hpp"
#include "orbital_flight.hpp"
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
using A=Action;
void visit(Atlas& a,A row) {
    if (!a.controlOpen) a.perform(A::missionControl);
    a.perform(row);
    a.perform(A::fleetFly);
    require(!a.controlOpen && a.orbitalPilot(),"Vehicle selection did not enter orbit");
}
void home(Atlas& a) {
    if (!a.controlOpen) a.perform(A::missionControl);
    a.perform(A::fleetHome);
    require(!a.controlOpen && a.atCenter(),"Return to center");
}
void launch(Atlas& a,A module) {
    a.perform(A::buildRocket);
    a.perform(module);
    a.perform(A::buildLaunch);
    a.perform(A::groundLaunch);
    history::advance(a,280s);
    require(a.orbitalPilot(),"Insertion failed");
}
void exercise(bool pictures) {
    Display display;
    display.perform(A::atlas);
    display.perform(A::spaceCenter);
    auto& a=*display.atlas;
    require(a.pick({292,739},{1280,800})==A::missionControl &&
            a.pick({232,479},{800,540})==A::missionControl,"Mission Control home button");
    a.perform(A::missionControl);
    require(a.controlOpen && fleet::roster(a).empty(),"Empty world");
    if (pictures) capture(a,@"empty.png");
    a.perform(A::missionControl);
    fleet::practice(a);
    require(a.atCenter() && a.controlOpen && a.fleet.size()==3,"Three independent launches");
    const auto t=a.time.currentTicks();
    const auto list=fleet::roster(a);
    require(list.size()==3 && list[0].id==1 && list[2].id==3 && !list[1].active &&
            list[0].fuel>list[1].fuel && list[1].fuel>list[2].fuel,"Fleet identities or propellant");
    for (const auto& r:list)
        std::cout<<r.name.UTF8String<<"  "<<r.altitude/1000<<" km  "<<r.fuel<<" kg\n";
    require(std::abs(list[1].state.velocity.z)>1 && std::abs(list[2].state.velocity.z)>1,
            "Launch plane did not survive coasting");
    require(a.pick({948,68},{1280,800})==A::fleetFly && a.pick({603,68},{800,540})==A::fleetFly,
            "Fly button");
    if (pictures) {
        capture(a,@"control.png");
        capture(a,@"compact.png",800,540);
    }
    require(activeFlight(display) && flightSnapshot(display),"Fleet recovery not enabled");
    auto url=[NSURL fileURLWithPath:@"Mission Control.perihelion"];
    saveFile(url,display);
    Display restored;
    openFile(url,restored);
    a=std::move(*restored.atlas);
    require(a.controlOpen && fleet::roster(a)[1].state==list[1].state,"Mission Control reload");
    visit(a,A::fleetRow2);
    require(a.shipId==2 && a.orbital->vehicle->module==1 && a.orbital->paused && a.fleet.size()==2 &&
            a.orbital->time.currentTicks()==t && a.orbital->time.displayCraft()==list[1].state,"Survey handoff");
    require(a.pick({295,761},{1280,800})==A::missionControl &&
            a.pick({275,501},{800,540})==A::missionControl,"In-orbit button");
    if (pictures) capture(a,@"survey.png");
    a.perform(A::orbitalMap);
    require(a.pick({100,127},{1280,800})==A::missionControl,"Flight map button");
    if (pictures) capture(a,@"fleet-map.png");
    a.perform(A::orbitalMap);
    a.perform(A::play);
    auto forecast=a.orbital->time;
    history::advance(a,62037ms);
    a.perform(A::missionControl);
    const auto then=fleet::epoch(a);
    require(then>t && !history::advance(a,5s) && fleet::epoch(a)==then,"Control screen must freeze time");
    forecast.sampleAt(then);
    const auto current=fleet::roster(a);
    require(current[0].state!=list[0].state && current[2].state!=list[2].state &&
            current[1].state==forecast.displayCraft(),"Clock synchronization");
    if (pictures) capture(a,@"active.png");
    visit(a,A::fleetRow1);
    require(a.shipId==1 && fleet::epoch(a)==then && a.orbital->time.displayCraft()==current[0].state,
            "Crew activation moved time");
    a.perform(A::toggleRcs);
    auto& p=a.orbital->pilot;
    p.jets.rcs=true;
    p.jets.translation={1,0,0};
    a.perform(A::play);
    history::advance(a,3375ms);
    p.jets.translation={};
    const auto reserve=p.jets.propellant;
    auto reference=a.orbital->time;
    const auto burnCount=reference.run().flight()->burns.size();
    require(reserve<solar::Actuators::capacity && burnCount>0,"RCS command did not fire");
    visit(a,A::fleetRow3);
    require(a.shipId==3 && a.orbital->pilot.fuel==list[2].fuel && a.orbital->time.run().flight()->burns.empty(),
            "Ship shared fuel or burn history");
    a.perform(A::play);
    history::advance(a,73s);
    a=checkpoint::decode(checkpoint::encode(a));
    require(a.shipId==3 && a.fleet.size()==2,"In-flight save lost fleet");
    reference.sampleAt(fleet::epoch(a));
    visit(a,A::fleetRow1);
    const auto actual=a.orbital->time.displayCraft();
    std::cout<<"After second handoff, position error "<<norm(actual.position-reference.displayCraft().position)
             <<" m, velocity error "<<norm(actual.velocity-reference.displayCraft().velocity)<<" m/s\n";
    require(actual==reference.displayCraft() && a.orbital->pilot.jets.propellant==reserve &&
            a.orbital->time.run().flight()->burns.size()==burnCount,"Lost flight state after changing pilot");
    a.perform(A::play);
    history::advance(a,33s);
    const auto end=fleet::roster(a);
    history::seek(a,0);
    require(a.orbital->time.displayCraft()==actual,"Rewind before handoff");
    history::seek(a,a.tape.end);
    require(fleet::roster(a)[2].state==end[2].state,"Inactive ship drift on rewind");
    home(a);
    if (pictures) capture(a,@"home.png");
    for (int i=0;i<3;++i) {
        launch(a,A::crewModule);
        home(a);
    }
    a.perform(A::missionControl);
    a.perform(A::fleetNext);
    require(a.controlSelection==5 && a.fleet.size()==6,"Sixth ship");
    if (pictures) capture(a,@"page2.png",800,540);
    a.perform(A::fleetFly);
    require(a.shipId==6 && a.fleet.size()==5,"Second page selection");
}
void acceptedOrbit() {
    Atlas a;
    launch(a,A::crewModule);
    a.perform(A::keepOrbit);
    a.perform(A::spaceCenter);
    require(a.atCenter() && a.mapVehicle,"Accepted map vehicle");
    auto reference=a.time;
    launch(a,A::surveyModule);
    reference.sampleAt(fleet::epoch(a));
    require(a.fleet.size()==1 && fleet::roster(a)[0].state==reference.displayCraft(),
            "Launching from an accepted orbit discarded the first ship");
    a.perform(A::exitGround);
    require(a.atCenter() && a.fleet.size()==2,"Back lost a provisional orbital flight");
    visit(a,A::fleetRow1);
    require(a.shipId==1 && a.orbital->time.displayCraft()==reference.displayCraft(),
            "Reactivating accepted ship moved it");
}
void coexist() {
    Atlas a;
    stationOps::practice(a,true);
    require(a.orbitalPilot() && a.orbital->pilot.dock.station,"Approach");
    a.perform(A::missionControl);
    a.perform(A::fleetHome);
    require(a.controlOpen && !fleet::canLeave(a) && a.orbitalPilot(),"Left during approach");
    a.perform(A::missionControl);
    a.perform(A::play);
    history::advance(a,100s);
    require(a.stationJoined(),"Docking");
    const auto at=a.orbital->time.displayCraft();
    home(a);
    require(fleet::docked(a) && fleet::roster(a).size()==2 &&
            norm(a.stationState()->position-at.position)<1.e-5,"Lost assembly");
    launch(a,A::surveyModule);
    a.perform(A::stationTransfer);
    require(a.transferActive() && !a.stationNotice && a.orbital->pilot.dock.socket==1,"Next berth unavailable");
    a.perform(A::cancelTransfer);
    home(a);
    a=checkpoint::decode(checkpoint::encode(a));
    visit(a,A::fleetRow1);
    require(a.stationJoined(),"Docked vehicle was split");
    a.perform(A::serviceModule);
    a.perform(A::play);
    history::advance(a,5s);
    a.perform(A::endService);
    const auto released=a.stationState();
    home(a);
    require(!fleet::docked(a) && fleet::roster(a).size()==3 && a.stationState()==released,
            "Released station changed orbit");
}
}
int main(int argc,char**) {
    @autoreleasepool {
        try {
            exercise(argc>1);
            acceptedOrbit();
            coexist();
            std::cout<<"Fleet launches, station, restart, rewind and independent control passed\n";
        } catch (const std::exception& e) {std::cerr<<e.what()<<'\n'; return 1;}
    }
}
