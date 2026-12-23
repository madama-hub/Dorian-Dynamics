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
    missionView::advance(*copy.atlas,5s);
    missionView::advance(a,5s);
    check(a.ascent->stress.failed() && a.ascent->stress==copy.atlas->ascent->stress &&
          a.ascent->state==copy.atlas->ascent->state,"Fin failure after reload");
    capture(d,@"fin-failure.png");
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
          reopened.atlas->plane->stress==a.plane->stress,"Surface checkpoint");
    // Impose a reproducible 12-degree incidence in level horizontal flow.
    a.plane.emplace(original);
    auto& f=*a.plane;
    f.automatic=false; f.phase=solar::PlaneFlight::Phase::flying;
    f.throttle=0; f.vx=110; f.y=250; f.pitch=f.pitchTarget=12;
    f.advance(10ms);
    check(f.done() && f.stress.failed() && f.y>0,"Wing failure");
    capture(d,@"wing-failure.png");
    std::cout << "Wing overload at 250 m, fraction " << f.stress.ratio << '\n';
}
}

int main(int argc,char** argv) {
    @autoreleasepool {
        try {
            rocket();
            plane();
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
