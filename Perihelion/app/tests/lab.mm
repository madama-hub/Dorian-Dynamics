#include "lab.hpp"
#include "mission.hpp"
#include "snapshot_file.hpp"

#include <iostream>
#include <stdexcept>

namespace {
using namespace viewer;
using namespace std::chrono_literals;
using A=Action;

void check(bool valid,const char* why) {
    if (!valid) throw std::runtime_error(why);
}

void capture(const Display& d,NSString* file,int width=1280,int height=800) {
    @autoreleasepool {
        auto bitmap=[[NSBitmapImageRep alloc] initWithBitmapDataPlanes:nil pixelsWide:width
            pixelsHigh:height bitsPerSample:8 samplesPerPixel:4 hasAlpha:YES isPlanar:NO
            colorSpaceName:NSDeviceRGBColorSpace bytesPerRow:0 bitsPerPixel:0];
        [NSGraphicsContext saveGraphicsState];
        NSGraphicsContext.currentContext=[NSGraphicsContext graphicsContextWithBitmapImageRep:bitmap];
        d.draw(NSMakeSize(width,height));
        [NSGraphicsContext restoreGraphicsState];
        auto data=[bitmap representationUsingType:NSBitmapImageFileTypePNG properties:@{}];
        check([data writeToFile:file atomically:YES],"Screenshot failed");
    }
}

void rocket() {
    Display d;
    d.perform(A::atlas);
    d.perform(A::spaceCenter);
    d.perform(A::buildRocket);
    auto& a=*d.atlas;
    a.blueprint->parts={{solar::PartKind::fin,0,.05,0,6,2}};
    const auto original=*a.blueprint;
    auto file=[NSURL fileURLWithPath:@"Fin-test.perirocket"];
    saveFile(file,d);
    check(d.pick({521,98},{1280,800})==A::testControls,"Flight lab button");
    d.perform(A::placeParts);
    d.perform(A::testControls);
    const NSSize size{1280,800};
    check(a.testingControls && a.layout,"Placement to lab");
    lab::slide(a,A::testGimbalY,260,size);
    lab::slide(a,A::testGimbalZ,228,size);
    check(std::abs(std::hypot(a.testDeflection.gimbalY,a.testDeflection.gimbalZ)-6)<1e-10,"Gimbal cone");
    a.testAlpha=4;
    capture(d,@"rocket-lab.png");
    d.perform(A::testDynamics);
    check(a.testDynamics && d.pick({1160,430},size)==A::testGraph,"Rocket dynamics graph");
    lab::slide(a,A::testGraph,1248,size);
    check(a.testTime==8,"Inspect final response");
    capture(d,@"rocket-response.png");
    d.perform(A::testDynamics);
    d.perform(A::testDetail);
    capture(d,@"gimbal.png");
    d.perform(A::partStage);
    check(a.testStage==1,"Lab stage selection");
    capture(d,@"gimbal-upper.png",800,540);
    d.perform(A::testControls);
    check(a.layout && !a.testingControls && original==*a.blueprint,"Bench changed the rocket");
    d.perform(A::placeParts);
    d.perform(A::buildLaunch);
    check(a.ascent.has_value(),"Lab rollout");
    d.perform(A::toggleGimbal);
    check(!a.ascent->gimbalEnabled,"Pad lock");
    d.perform(A::toggleGimbal);
    a.ascent->rate=0;
    d.perform(A::groundLaunch);
    missionView::advance(a,46s);
    check(!a.ascent->done(),"Fin test reached pitch point");
    saveFile([NSURL fileURLWithPath:@"Before-fin-load.perihelion"],d);
    for(int i=0;i<17;i++) d.perform(A::steerRight);
    missionView::advance(a,125ms);
    check(!a.ascent->done() && std::abs(a.ascent->deflection.gimbalY)>.01,"No steering response");
    capture(d,@"steering.png");
    capture(d,@"steering-small.png",800,540);
    auto mid=[NSURL fileURLWithPath:@"Gimbal-in-motion.perihelion"];
    saveFile(mid,d);
    Display copy;
    openFile(mid,copy);
    check(copy.atlas->ascent && copy.atlas->ascent->deflection==a.ascent->deflection,"Gimbal checkpoint");
    copy.perform(A::play);
    missionView::advance(*copy.atlas,1250ms);
    missionView::advance(a,1250ms);
    check(a.ascent->stress.failed() && a.ascent->stress==copy.atlas->ascent->stress &&
          a.ascent->state==copy.atlas->ascent->state,"Fin failure after reload");
    capture(d,@"fin-failure.png");
    check(a.debrisRunning() && a.ascent->debris.pieces.size()==2,"Expected two independently moving pieces");
    d.perform(A::cycleDebris);
    check(a.followedPiece() && a.followedPiece()->kind==solar::Fragment::Kind::attachment,
          "Could not follow failed fin");
    const auto position=a.followedPiece()->state.position;
    d.perform(A::play);
    missionView::advance(a,1s);
    check(a.followedPiece()->state.position==position,"Paused fragment moved");
    auto failure=[NSURL fileURLWithPath:@"Fin-release.perihelion"];
    saveFile(failure,d);
    openFile(failure,copy);
    check(copy.atlas->followedPiece() && copy.atlas->ascent->paused,"Lost fragment selection");
    d.perform(A::play);
    copy.perform(A::play);
    missionView::advance(a,1s);
    missionView::advance(*copy.atlas,1s);
    check(a.followedPiece()->state==copy.atlas->followedPiece()->state &&
          a.followedPiece()->state.position!=position,"Detached trajectory after resume");
    capture(d,@"fin-track.png");
    d.perform(A::orbitalMap);
    capture(d,@"debris-map.png",800,540);
    d.perform(A::orbitalMap);
    missionView::advance(a,900s);
    std::cout << "Fin age " << a.followedPiece()->age << " s, contact velocity "
              << a.followedPiece()->impactSpeed << " m/s, altitude " << a.followedPiece()->altitude() << " m\n";
    check(!a.debrisRunning() && a.followedPiece()->landed,"Fin never touched down");
    std::cout << "Fin failed at " << a.ascent->seconds() << " s, fraction " << a.ascent->stress.ratio << '\n';
}

void plane() {
    Display d;
    d.perform(A::atlas);
    d.perform(A::spaceCenter);
    d.perform(A::buildPlane);
    auto& a=*d.atlas;
    const auto original=*a.airframe;
    d.perform(A::testControls);
    const NSSize size{1280,800};
    check(a.testingControls && d.pick({100,506},size)==A::testAlpha,"Attack angle track");
    lab::slide(a,A::testGraph,1248,size);
    check(a.testAlpha==15,"Drag the curve");
    d.perform(A::testReset);
    d.perform(A::testDynamics);
    check(a.testDynamics,"No aircraft dynamics");
    capture(d,@"aircraft-response.png");
    capture(d,@"aircraft-response-small.png",800,540);
    d.perform(A::testDynamics);
    a.testAlpha=5;
    a.testDeflection={12,15,12,25};
    capture(d,@"aircraft-lab.png");
    capture(d,@"aircraft-lab-small.png",800,540);
    d.perform(A::testDetail);
    capture(d,@"surfaces.png");
    d.perform(A::testReset);
    a.testSpeed=110; a.testAlpha=12;
    capture(d,@"overload.png");
    d.perform(A::testControls);
    check(*a.airframe==original && !a.testingControls,"Bench changed the plane");
    d.perform(A::buildLaunch);
    check(a.plane.has_value(),"Runway rollout");
    d.perform(A::cycleFlaps);
    d.perform(A::groundLaunch);
    a.plane->advance(20s);
    d.perform(A::rudderRight);
    d.perform(A::steerRight);
    d.perform(A::cycleFlaps);
    a.plane->advance(250ms);
    check(!a.plane->done() && a.plane->rudderTarget==5 && a.plane->deflection.flap>15,"Active surfaces");
    capture(d,@"airborne.png");
    capture(d,@"airborne-small.png",800,540);
    auto file=[NSURL fileURLWithPath:@"Surfaces-in-motion.perihelion"];
    saveFile(file,d);
    Display reopened;
    openFile(file,reopened);
    check(reopened.atlas->plane && reopened.atlas->plane->deflection==a.plane->deflection &&
          reopened.atlas->plane->stress==a.plane->stress &&
          reopened.atlas->plane->loadResponse==a.plane->loadResponse,"Surface checkpoint");
    d.perform(A::cycleSas);
    check(!a.plane->sas && !a.plane->automatic,"Direct control");
    d.perform(A::cycleSas);
    check(a.plane->sas && !a.plane->automatic,"SAS pitch hold");
    // Impose a reproducible 9-degree incidence in level horizontal flow.
    a.plane.emplace(original);
    auto& f=*a.plane;
    f.automatic=false; f.phase=solar::PlaneFlight::Phase::flying;
    f.throttle=0; f.vx=130; f.y=250; f.pitch=f.pitchTarget=9;
    f.advance(10ms);
    check(!f.done() && f.stress.ratio>0,"Brief wing load bypassed transient response");
    f.advance(200ms);
    check(f.done() && f.stress.failed() && f.y>0,"Wing failure");
    capture(d,@"wing-failure.png");
    std::cout << "Wing overload at 250 m, fraction " << f.stress.ratio << '\n';
}

void cockpit() {
    Display d;
    d.perform(A::atlas);
    d.perform(A::spaceCenter);
    d.perform(A::buildPlane);
    d.perform(A::buildLaunch);
    auto& a=*d.atlas;
    const NSSize compact{800,540};
    auto click=[&](NSPoint point,A action) {
        check(d.pick(point,compact)==action,"Cockpit hit area");
        d.perform(action);
    };
    click({84,45},A::fuelPanel);
    click({610,321},A::tankLess);
    const auto fuel=a.plane->fuel;
    check(fuel<a.plane->design.capacity() && a.plane->centers().mass.z<0,"Partial right tank");
    click({709,274},A::transferRight);
    check(a.plane->fuel==fuel && a.plane->centers().mass.z>0,"Wing transfer changed mass or wrong direction");
    capture(d,@"tank-selector.png",800,540);
    d.perform(A::reset);
    click({716,40},A::groundLaunch);
    auto& f=*a.plane;
    f.advance(60s);
    saveFile([NSURL fileURLWithPath:@"Turn-practice.perihelion"],d);
    auto turn=d;
    turn.atlas->plane->setStick(0,1,0);
    turn.atlas->plane->advance(1500ms);
    turn.atlas->plane->setStick(0,0,0);
    turn.atlas->plane->advance(9s);
    capture(turn,@"banked.png");
    d.perform(A::fullThrottle);
    saveFile([NSURL fileURLWithPath:@"Ready-for-loop.perihelion"],d);
    f.setStick(1,0,0);
    for (int i=0;i<2000 && f.orientation.rotate({0,1,0}).y>-.98 && !f.done();++i)
        f.advance(10ms);
    check(!f.done() && f.orientation.rotate({0,1,0}).y<-.97,"Could not fly inverted");
    capture(d,@"inverted.png");
    f.setStick(0,0,0);
    saveFile([NSURL fileURLWithPath:@"Inverted.perihelion"],d);
    d.perform(A::exitGround);
    d.perform(A::orbitMission);
    check(a.ascent.has_value(),"Cockpit pad");
    d.perform(A::groundLaunch);
    missionView::advance(a,285s);
    check(a.orbitalPilot(),"No orbital control");
    a.orbital->rateIndex=0;
    click({122,92},A::toggleRcs);
    saveFile([NSURL fileURLWithPath:@"Orbit-RCS.perihelion"],d);
    auto& p=a.orbital->pilot;
    const double before=p.jets.propellant;
    p.jets.translation={0,0,-1};
    missionView::advance(a,1s);
    check(p.jets.propellant<before && !a.orbital->time.run().flight()->burns.empty(),"RCS impulse");
    capture(d,@"orbital-jets.png");
    p.jets.translation={};
    saveFile([NSURL fileURLWithPath:@"After-pulse.perihelion"],d);
    Display replay;
    openFile([NSURL fileURLWithPath:@"After-pulse.perihelion"],replay);
    check(replay.atlas->orbital->pilot.jets.propellant==p.jets.propellant &&
          replay.atlas->orbital->time.displayCraft()==a.orbital->time.displayCraft(),"Orbital RCS checkpoint");
}

void stages() {
    Display d;
    d.perform(A::atlas);
    d.perform(A::orbitMission);
    auto& a=*d.atlas;
    a.ascent->rate=0;
    // This case follows passive wreckage. Recovery mode instead hands the
    // same physical mass to the piloted booster, covered by recovery_tests.
    if (a.ascent->recovery) d.perform(A::recovery);
    d.perform(A::groundLaunch);
    missionView::advance(a,52s);
    check(a.ascent && !a.ascent->done() && a.ascent->joint.angle()>0,"Flexible launch");
    d.perform(A::flightData);
    check(a.flightData && a.ascent->mach()>0 && a.ascent->isp()>0,"Engine and air telemetry");
    capture(d,@"transonic.png");
    capture(d,@"transonic-small.png",800,540);
    saveFile([NSURL fileURLWithPath:@"Air-data.perihelion"],d);
    d.perform(A::flightData);
    missionView::advance(a,97s);
    saveFile([NSURL fileURLWithPath:@"Before-staging.perihelion"],d);
    missionView::advance(a,2100ms);
    check(a.ascent && !a.ascent->done() && a.ascent->debris.pieces.size()==1,"Spent stage lost");
    d.perform(A::cycleDebris);
    check(a.followedPiece() && a.followedPiece()->kind==solar::Fragment::Kind::spent,"Follow spent stage");
    capture(d,@"spent-stage.png");
    d.perform(A::cycleDebris);
    check(!a.followedPiece(),"Back to powered stack");
    d.perform(A::cycleSas);
    check(a.ascent->sas==solar::Ascent::SAS::hold && !a.ascent->autopilot,"Capture local attitude");
    d.perform(A::cycleSas);
    check(a.ascent->sas==solar::Ascent::SAS::prograde,"Velocity guidance");
    d.perform(A::cycleSas);
    d.perform(A::steerLeft);
    check(a.ascent->sas==solar::Ascent::SAS::free && a.ascent->pitchRate<0,"Rate mode");
    d.perform(A::cycleSas);
    d.perform(A::steerRight);
    check(a.ascent->sas==solar::Ascent::SAS::direct && a.ascent->stick.z>0,"Direct mode");
    d.perform(A::centerStick);
    check(a.ascent->stick==perihelion::Vec3{},"Manual neutral");
    d.perform(A::groundAuto);
    check(a.ascent->autopilot,"Return to guidance");

    // Load the joint with a large maneuver on a tall, high-thrust stack.
    d.perform(A::exitGround);
    a.design.stages={{3,5,0,3},{1,1,0,3},{1,1,0,3}};
    d.perform(A::orbitMission);
    a.ascent->rate=0;
    d.perform(A::groundLaunch);
    missionView::advance(a,5s);
    a.ascent->adjust(0,45);
    missionView::advance(a,6s);
    auto file=[NSURL fileURLWithPath:@"Interstage-test.perihelion"];
    saveFile(file,d);
    Display reopened;
    openFile(file,reopened);
    check(reopened.atlas->ascent && reopened.atlas->ascent->paused,"Interstage checkpoint");
    reopened.perform(A::play);
    capture(d,@"bending.png");
    missionView::advance(a,2s);
    check(a.ascent->joint.failed() && a.debrisRunning(),"No interstage fracture");
    missionView::advance(*reopened.atlas,2s);
    check(reopened.atlas->followedPiece() && reopened.atlas->followedPiece()->state==a.followedPiece()->state,
          "Interstage replay diverged");
    a.chase.zoom=.86;
    capture(d,@"joint-break.png");
    std::cout << "Interstage failure at " << a.ascent->seconds() << " s, fraction " << a.ascent->joint.ratio() << '\n';
}
}

int main(int argc,char** argv) {
    @autoreleasepool {
        try {
            rocket();
            plane();
            stages();
            cockpit();
            for(int i=1;i<argc;++i) {
                Display legacy;
                openFile([NSURL fileURLWithPath:@(argv[i])],legacy);
                check(legacy.atlas && (legacy.atlas->plane || legacy.atlas->ascent),"Old flight lost");
                std::cout << "Imported " << argv[i] << '\n';
            }
        } catch (const std::exception& e) {
            std::cerr << "Flight lab check failed: " << e.what() << '\n';
            return 1;
        }
    }
}
