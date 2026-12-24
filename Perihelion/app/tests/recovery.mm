#include "checkpoint.hpp"
#include "earth.hpp"
#include "flight_map.hpp"
#include "tracking.hpp"
#include "world.hpp"
#include "mission.hpp"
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
void flight(bool pictures) {
    Atlas a;
    a.perform(Action::orbitMission);
    require(a.ascent && a.ascent->recovery,"Recovery unavailable");
    a.perform(Action::recovery);
    require(!a.ascent->recovery,"Unchecking recovery");
    a.perform(Action::recovery);
    if (pictures) capture(a,@"pad.png");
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
    if (pictures) capture(a,@"descent.png");
    auto opened=checkpoint::decode(checkpoint::encode(a));
    require(opened.pilotingBooster() && opened.ascent->paused && opened.recoveryStage()->state==approach,
            "Booster did not reopen paused");
    const auto& saved=*opened.recoveryStage();
    const auto& live=*a.recoveryStage();
    require(saved.orientation().w==live.orientation().w && saved.orientation().v==live.orientation().v &&
            saved.attitude.omega==live.attitude.omega && saved.gimbal==live.gimbal && saved.fins==live.fins &&
            opened.ascent->parts.nodes==a.ascent->parts.nodes,"Resumed attitude, actuators or part state changed");
    opened.perform(Action::play);
    history::advance(opened,20s);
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
        } catch (const std::exception& e) {
            std::cerr << "Recovery: " << e.what() << '\n';
            return 1;
        }
    }
}
