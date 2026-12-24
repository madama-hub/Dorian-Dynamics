#include "checkpoint.hpp"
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
void rendezvous(bool pictures) {
    Atlas a;
    orbitalFlight::practiceDocking(a);
    require(a.orbitalPilot() && a.orbital->paused && a.orbital->pilot.dock.assist,"Rendezvous shortcut");
    auto& o=*a.orbital;
    auto& p=o.pilot;
    auto& d=p.dock;
    require(a.pick({100,38},{1280,800})==Action::serviceModule,"Missing approach control");
    if (pictures) {
        capture(a,@"approach.png");
        savePractice(a,@"Orbital-approach.perihelion");
    }
    a.perform(Action::play);
    history::advance(a,10s);
    const auto at=a.tape.now;
    auto resumed=checkpoint::decode(checkpoint::encode(a));
    resumed.perform(Action::play);
    history::advance(resumed,50s);
    for (int k=0;k<480 && !d.joined;++k) history::advance(a,125ms);
    std::cout<<"After "<<(a.tape.now-at)/double(history::second)+10<<" s, port residual "
             <<norm(d.gap(p.attitude,p.body(*o.vehicle,o.active),o.vehicle->height(o.active)))<<" m, rotation "
             <<d.angle(p.attitude)<<" rad, capture loss "<<d.lostEnergy<<" J\n";
    require(d.joined && d.lostEnergy>=0,"Failed guided capture");
    history::advance(a,std::chrono::nanoseconds((at+50*history::second-a.tape.now)/4));
    require(resumed.orbital->pilot.dock.joined && resumed.orbital->time.displayCraft()==o.time.displayCraft()
            && resumed.orbital->pilot.dock.jets.propellant==d.jets.propellant,"Changed capture on resume");
    if (pictures) {
        capture(a,@"joined.png");
        savePractice(a,@"Assembled.perihelion");
        a.perform(Action::orbitalMap);
        capture(a,@"assembly-map.png");
        a.perform(Action::orbitalMap);
        a.perform(Action::fuelPanel);
        capture(a,@"linked.png",960,600);
        a.perform(Action::fuelPanel);
    }
    require(d.transferred>3. && std::abs(p.jets.propellant-solar::Actuators::capacity)<1e-8,"RCS link");
    const auto end=a.tape.now;
    const auto joined=o.time.displayCraft();
    a.perform(Action::serviceLink);
    require(!d.link,"Service isolation");
    a.perform(Action::serviceModule);
    history::advance(a,5s);
    require(!d.joined && norm(d.u)>.2,"Release");
    const auto after=o.time.displayCraft();
    auto restored=checkpoint::decode(checkpoint::encode(a));
    history::seek(restored,at);
    require(restored.orbital && !restored.orbital->pilot.dock.joined,"Rewind before docking");
    history::seek(restored,at+30*history::second);
    require(restored.orbital->pilot.dock.joined && restored.tape.now==at+30*history::second,
            "Interior replay lost capture");
    history::seek(restored,end);
    require(restored.orbital->pilot.dock.joined && restored.orbital->time.displayCraft()==joined,"Capture rewind");
    restored.perform(Action::latest);
    require(!restored.orbital->pilot.dock.joined && restored.orbital->time.displayCraft()==after,"Undock rewind");
    a.perform(Action::flyModule);
    const auto fuel=d.jets.propellant;
    d.jets.translation={0,1,0};
    history::advance(a,1s);
    require(d.flyModule && d.jets.propellant<fuel,"Independent thrust");
    a.perform(Action::endService);
    a.perform(Action::returnMission);
    require(a.entry && a.entry->shield==p.shield,"Shield transfer");
}

void flight(bool pictures) {
    Atlas a;
    a.perform(Action::orbitMission);
    require(a.ascent && a.ascent->recovery,"Recovery unavailable");
    a.perform(Action::recovery);
    require(!a.ascent->recovery,"Unchecking recovery");
    a.perform(Action::recovery);
    if (pictures) {
        capture(a,@"pad.png");
        a.perform(Action::fuelPanel);
        capture(a,@"systems.png");
        a.perform(Action::fuelPanel);
    }
    a.perform(Action::groundLaunch);
    if (pictures) {
        history::advance(a,25s);
        a.flightData=true;
        capture(a,@"parts.png");
        a.flightData=false;
        history::advance(a,11s);
    } else history::advance(a,36s);
    require(a.recoveryStage() && a.recoveryStage()->active() && a.ascent->stage()==2,"Stage release");
    require(a.pick({717,136},{800,540})==Action::switchStage,"Booster control unavailable");
    const auto upper=a.ascent->state;
    const auto lower=a.recoveryStage()->state;
    a.perform(Action::switchStage);
    require(a.pick({717,88},{800,540})==Action::switchStage,"Upper stage control unavailable");
    require(a.pilotingBooster() && upper==a.ascent->state && lower==a.recoveryStage()->state,"Pilot handoff moved a stage");
    if (pictures) capture(a,@"separation.png");
    a.perform(Action::orbitalMap);
    const auto now=flightMap::earthTime(a);
    require(a.flightMap && flightMap::vehicle(a)==solar::earth::inertial(upper,now) &&
            flightMap::booster(a)==solar::earth::inertial(lower,now),"Vehicle map locations");
    if (pictures) capture(a,@"recovery-map.png");
    a.perform(Action::orbitalMap);
    const auto first=a.tape.now;
    auto manual=a;
    manual.perform(Action::groundAuto);
    manual.perform(Action::toggleLegs);
    manual.perform(Action::fullThrottle);
    history::advance(manual,500ms);
    history::advance(a,500ms);
    require(!manual.recoveryStage()->automatic && manual.recoveryStage()->legs &&
            manual.recoveryStage()->fuel<a.recoveryStage()->fuel &&
            manual.ascent->state==a.ascent->state,"Independent booster commands");
    history::advance(a,86s);
    const auto approaching=a.tape.now;
    require(a.recoveryStage()->active(),"Unexpected early impact");
    const auto approach=a.recoveryStage()->state;
    Atlas practice;
    missionView::practiceRecovery(practice);
    require(practice.pilotingBooster() && practice.ascent && practice.ascent->paused &&
            practice.recoveryStage()->state==approach && practice.tape.now==approaching,
            "Recovery shortcut differs from the live approach");
    history::seek(practice,90*history::second);
    require(practice.ascent && !practice.recoveryStage() && practice.ascent->stage()==1,
            "Practice could not rewind through separation");
    if (pictures) {
        capture(a,@"descent.png");
        savePractice(a,@"Booster-approach.perihelion");
    }
    auto opened=checkpoint::decode(checkpoint::encode(a));
    require(opened.pilotingBooster() && opened.ascent->paused && opened.recoveryStage()->state==approach,
            "Booster did not reopen paused");
    const auto& saved=*opened.recoveryStage();
    const auto& live=*a.recoveryStage();
    require(saved.orientation().w==live.orientation().w && saved.orientation().v==live.orientation().v &&
            saved.attitude.omega==live.attitude.omega && saved.gimbal==live.gimbal && saved.fins==live.fins &&
            opened.ascent->parts.nodes==a.ascent->parts.nodes,"Resumed attitude, actuators or part state changed");
    opened.perform(Action::play);
    history::advance(opened,8500ms);
    const auto& load=*opened.recoveryStage();
    require(load.active() && load.touchTime>0 && load.peakStroke>0,"No live suspension interval");
    if (pictures) {
        opened.flightData=true;
        capture(opened,@"touchdown.png");
        savePractice(opened,@"Suspension.perihelion");
        opened.flightData=false;
    }
    auto settling=checkpoint::decode(checkpoint::encode(opened));
    require(settling.recoveryStage()->compression==load.compression &&
            settling.recoveryStage()->normalLoad==load.normalLoad,"Contact state reset on load");
    settling.perform(Action::play);
    history::advance(settling,11500ms);
    history::advance(opened,11500ms);
    require(settling.recoveryStage()->state==opened.recoveryStage()->state &&
            settling.recoveryStage()->seconds()==opened.recoveryStage()->seconds(),"Settling diverged");
    history::advance(a,20s);
    const auto& landed=*a.recoveryStage();
    const double miss=world::padDistance(landed.state.position);
    std::cout << "Pad offset " << miss << " m\n";
    require(miss+landed.legRadius<=world::apronRadius && landed.terrainHeight==world::apronHeight,
            "Stock approach missed the fixed recovery pad");
    require(landed.success() && opened.recoveryStage()->state==landed.state &&
            opened.recoveryStage()->fuel==landed.fuel && opened.ascent->state==a.ascent->state,
            "Landing or resume divergence");
    std::cout << std::setprecision(11) << "Downrange " << solar::earthRadius*std::atan2(landed.state.position.y,landed.state.position.x) << " m, north " << landed.state.position.z << " m\n";
    std::cout << "First contact "<<landed.separatedAt+landed.touchTime<<" s, peak stroke "<<landed.peakStroke
              <<" m, fin losses "<<landed.damage.lost<<"\n";
    std::cout << "T+" << landed.separatedAt+landed.seconds() << " s, vertical " << landed.contactVertical
              << " m/s, lateral " << landed.contactHorizontal << " m/s, remaining " << landed.fuel << " kg\n";
    if (pictures) {
        capture(a,@"landing.png");
        capture(a,@"landing-small.png",800,540);
    }
    const double residual=landed.fuel;
    history::advance(a,150s);
    require(a.orbital && a.pilotingBooster() && a.recoveryStage()->success(),"Insertion lost booster");
    a.perform(Action::switchStage);
    const auto orbit=a.orbital->time.displayCraft();
    std::cout<<"Upper stage altitude "<<(norm(orbit.position)-solar::earthRadius)/1000<<" km\n";
    if (pictures) {
        a.perform(Action::orbitalMap);
        capture(a,@"orbital.png");
        a.perform(Action::orbitalMap);
    }
    history::seek(a,first);
    require(a.ascent && a.recoveryStage() && a.ascent->state==upper && a.recoveryStage()->state==lower,
            "Rewind across insertion");
    auto rewound=checkpoint::decode(checkpoint::encode(a));
    history::seek(rewound,approaching);
    require(rewound.recoveryStage() && rewound.recoveryStage()->state==approach,"Reopened trajectory mismatch");
    rewound.perform(Action::latest);
    require(rewound.orbital && rewound.orbital->time.displayCraft()==orbit &&
            rewound.recoveryStage() && rewound.recoveryStage()->fuel==residual,"Reopened orbit mismatch");
    history::seek(a,first);
    a.perform(Action::switchStage);
    a.perform(Action::groundAuto);
    require(a.tape.now==a.tape.end && !a.recoveryStage()->automatic,"Manual branch retained old future");
}
}

int main(int argc,char**) {
    @autoreleasepool {
        try {
            flight(argc>1);
            rendezvous(argc>1);
        } catch (const std::exception& e) {
            std::cerr << "Recovery: " << e.what() << '\n';
            return 1;
        }
    }
}
