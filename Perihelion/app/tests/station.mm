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
void savePractice(const Atlas& a,NSString* path) {
    const auto bytes=checkpoint::encode(a);
    auto restored=checkpoint::decode(bytes);
    require(restored.tape.now==a.tape.now,"Practice playhead");
    NSData* file=[NSData dataWithBytes:bytes.data() length:bytes.size()];
    require([file writeToFile:path atomically:YES],"Practice file");
}
void delayed(std::chrono::milliseconds wait, std::chrono::milliseconds delay) {
    Display display;
    display.perform(Action::atlas);
    auto& a=*display.atlas;
    for (bool first:{true,false}) {
        display.perform(Action::buildRocket);
        if (first) display.perform(Action::stationPreset);
        display.perform(Action::buildLaunch);
        display.perform(Action::groundLaunch);
        history::advance(a,first?240s+wait:280s+delay);
        require(a.orbitalPilot(),"Delayed launch failed");
        display.perform(Action::orbitalMap);
        display.perform(first?Action::deployStation:Action::stationTransfer);
    }
    if (a.stationNotice) std::cerr<<a.stationNotice.UTF8String<<'\n';
    require(a.transferActive(),"Delayed departure failed");
    display.perform(Action::slower);
    history::advance(a,3107ms);
    display.perform(Action::faster);
    history::advance(a,90s);
    require(a.orbital->paused && a.orbital->pilot.dock.station,"Delayed approach failed");
    display.perform(Action::play);
    for (int i=0;i<1200 && !a.stationJoined();++i) history::advance(a,125ms);
    require(a.stationJoined(),"Delayed capture failed");
    std::cout<<"Docked with "<<wait.count()<<" / "<<delay.count()<<" ms of extra wall time\n";
}

void mission(bool pictures) {
    Atlas a;
    a.perform(Action::lunar);
    a.perform(Action::earthOrigin);
    a.perform(Action::lookSun);
    a.perform(Action::spaceCenter);
    a.perform(Action::buildRocket);
    a.perform(Action::stationPreset);
    require(a.blueprint && a.blueprint->module==solar::stationModule,"Station payload");
    if (pictures) capture(a,@"hangar.png");
    a.perform(Action::buildLaunch);
    a.perform(Action::groundLaunch);
    history::advance(a,240s);
    require(a.carryingStation(),"First orbital insertion");
    if (pictures) capture(a,@"deploy.png");
    const auto release=a.orbital->time.currentTicks();
    auto independent=a.orbital->time;
    a.perform(Action::deployStation);
    require(a.atCenter() && a.station && !a.orbital && !a.time.run().flight(),"Deployment");
    require(a.time.currentTicks()>=release && a.station->origin.at==release,"Deployment clock");
    independent.sampleAt(a.time.currentTicks());
    const auto deployed=a.stationState();
    require(deployed && norm(deployed->position-independent.displayCraft().position)<1.e-5,"Station jumped");
    if (pictures) {
        capture(a,@"center.png");
        savePractice(a,@"Station in orbit.perihelion");
    }
    Display loaded;
    loaded.atlas=a;
    require(flightSnapshot(loaded) && activeFlight(loaded),"Center recovery");
    NSURL* url=[NSURL fileURLWithPath:@"station-center.perihelion"];
    saveFile(url,loaded);
    loaded.atlas.reset();
    openFile(url,loaded);
    a=std::move(*loaded.atlas);
    require(a.atCenter() && a.stationState()==deployed,"Center restore");
    a.perform(Action::mapStation);
    require(!a.atCenter() && a.tracking.target==tracking::stationId,"Center tracking shortcut");
    tracking::advance(a,2s);
    if (pictures) capture(a,@"station.png");
    a.perform(Action::spaceCenter);
    a.perform(Action::buildRocket);
    require(a.blueprint && a.blueprint->module==0 && a.stationState()==deployed,"Fresh crew build");
    a.perform(Action::buildLaunch);
    a.perform(Action::groundLaunch);
    history::advance(a,100s);
    require(a.ascent && a.stationState()!=deployed,"Station frozen during ascent");
    history::advance(a,180s);
    require(a.orbitalPilot() && !a.carryingStation(),"Crew insertion");
    const auto crew=a.orbital->time.displayCraft();
    const auto initial=a.stationState();
    const auto fuel=a.orbital->pilot.fuel;
    const auto range=norm(initial->position-crew.position);
    require(range>1.e6,"Station did not follow its own orbit");
    std::cout<<std::setprecision(10)<<"Initial range "<<range<<" m, crew fuel "<<fuel<<" kg\n";
    auto insufficient=a;
    insufficient.orbital->pilot.fuel=0;
    insufficient.perform(Action::stationTransfer);
    require(!insufficient.transferActive() && insufficient.stationNotice &&
        insufficient.orbital->time.displayCraft()==crew,"Unfunded burn changed orbit");
    a.perform(Action::serviceModule);
    if (a.stationNotice) std::cerr<<a.stationNotice.UTF8String<<'\n';
    require(a.transferActive() && a.orbital->pilot.fuel<fuel && !a.orbital->pilot.dock.active,"Departure");
    const auto& transfer=a.orbital->pilot.transfer;
    const auto duration=transfer.remaining;
    const auto started=a.tape.now;
    const auto cost=norm(transfer.arrival)+norm(a.orbital->time.displayCraft().velocity-crew.velocity);
    std::cout<<"Targeting "<<duration/1.e9<<" s at "<<cost<<" m/s\n";
    auto cancelled=a;
    cancelled.perform(Action::cancelTransfer);
    require(!cancelled.transferActive() && cancelled.orbital->pilot.fuel==a.orbital->pilot.fuel,"Abort refunded burn");
    a.perform(Action::orbitalMap);
    if (pictures) capture(a,@"transfer.png");
    history::advance(a,5s);
    const auto replayAt=a.tape.now;
    const auto midship=a.orbital->time.displayCraft();
    const auto midtarget=a.stationState();
    a=checkpoint::decode(checkpoint::encode(a));
    require(a.orbital->paused && a.flightMap && a.transferActive() && a.stationState()==midtarget &&
            a.orbital->time.displayCraft()==midship,"Transfer restore");
    a.perform(Action::play);
    history::advance(a,90s);
    if (a.stationNotice) std::cerr<<a.stationNotice.UTF8String<<'\n';
    require(!a.transferActive() && a.orbital->paused && !a.flightMap && a.orbital->pilot.dock.station &&
            a.orbital->pilot.dock.active && a.tape.now==started+4*duration,"Arrival clock");
    const auto target=a.stationState();
    independent.sampleAt(a.orbital->time.currentTicks());
    const auto mismatch=norm(independent.displayCraft().position-target->position);
    const auto& d=a.orbital->pilot.dock;
    std::cout<<"Arrival separation "<<norm(d.d)<<" m, relative speed "<<norm(d.u)
             <<" m/s, target continuity "<<mismatch<<" m, main fuel used "<<fuel-a.orbital->pilot.fuel<<" kg\n";
    require(mismatch<.01 && norm(d.u)<.001 && norm(d.d)<100,"Free-flight continuity");
    const auto& o=*a.orbital;
    const double ve=o.vehicle->stageExhaustSpeed(o.active,0.);
    const auto initialMass=o.pilot.mass(*o.vehicle,o.active)+(fuel-o.pilot.fuel);
    require(std::abs(fuel-o.pilot.fuel+initialMass*std::expm1(-cost/ve))<1.e-6,"Burn cost");
    if (pictures) {
        capture(a,@"approach.png");
        savePractice(a,@"Final approach.perihelion");
    }
    const auto arrival=a.tape.now;
    history::seek(a,replayAt);
    require(a.transferActive() && a.orbital->time.displayCraft()==midship && a.stationState()==midtarget,
            "Time travel between burns");
    history::seek(a,arrival);
    require(!a.transferActive() && a.stationState()==target,"Arrival replay");
    a.perform(Action::play);
    for (int i=0;i<1200 && !a.stationJoined();++i) history::advance(a,125ms);
    const auto& ship=*a.orbital;
    const auto& p=ship.pilot;
    std::cout<<"Approach "<<(a.tape.now-arrival)/4.e9<<" s, RCS left "<<p.jets.propellant
             <<" kg, station "<<p.dock.jets.propellant<<" kg, gap "
             <<norm(p.dock.gap(p.attitude,p.body(*ship.vehicle,ship.active),ship.vehicle->height(ship.active)))<<" m\n";
    require(a.stationJoined() && p.jets.propellant<solar::Actuators::capacity,"No capture");
    history::advance(a,5s);
    if (pictures) {
        capture(a,@"joined.png");
        auto camera=a;
        camera.cinematic=true;
        camera.chase={-.47,-.15,.78,0};
        capture(camera,@"capture.png");
        savePractice(a,@"Docked.perihelion");
    }
    a=checkpoint::decode(checkpoint::encode(a));
    require(a.stationJoined(),"Lost joint");
    a.perform(Action::serviceModule);
    a.perform(Action::play);
    history::advance(a,12s);
    const auto free=a.stationState();
    require(free && !a.stationJoined() && a.orbital->pilot.dock.active,"Undock");
    const auto reserve=a.orbital->pilot.dock.jets.propellant;
    a.perform(Action::endService);
    require(a.orbital->pilot.released && !a.orbital->pilot.dock.active &&
            norm(free->position-a.stationState()->position)<.00001,"Release continuity");
    history::advance(a,5s);
    const auto separate=a.stationState();
    a=checkpoint::decode(checkpoint::encode(a));
    require(a.stationState()==separate && a.orbital->pilot.released->fuel==reserve,"Released station restore");
    history::seek(a,arrival);
    require(a.stationState()==target && !a.orbital->pilot.released,"Future release leaked into replay");
    history::seek(a,a.tape.end);
    require(a.stationState()==separate,"Lost released station after rewind");
}
}
int main(int argc,char**) {
    @autoreleasepool {
        try {
            mission(argc>1);
            delayed(7864ms,13059ms);
            delayed(61501ms,83498ms);
            delayed(120804ms,124975ms);
            Display practice;
            practice.perform(Action::atlas);
            stationOps::practice(*practice.atlas,false);
            require(practice.atlas->transferActive() && practice.atlas->flightMap && practice.atlas->orbital->paused,
                    "Rendezvous shortcut");
            if (argc>1) savePractice(*practice.atlas,@"Transfer.perihelion");
            Atlas close;
            stationOps::practice(close,true);
            require(close.orbitalPilot() && close.orbital->paused && close.orbital->pilot.dock.station &&
                    close.orbital->pilot.dock.assist,"Approach shortcut");
            return 0;
        } catch (const std::exception& e) { std::cerr<<e.what()<<'\n'; return 1; }
    }
}
