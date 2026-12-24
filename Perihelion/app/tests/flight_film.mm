#include "mission.hpp"
#include "station.hpp"
#include "tracking.hpp"
#include "orbital_flight.hpp"
#include "drawing.hpp"

#import <AVFoundation/AVFoundation.h>
#import <CoreVideo/CoreVideo.h>

#include <chrono>
#include <cmath>
#include <iostream>
#include <memory>
#include <numbers>
#include <string_view>
#include <stdexcept>
#include <thread>
#include <type_traits>

namespace {
using namespace viewer;
using namespace std::chrono;
constexpr int width=1280,height=800,fps=24,frames=29*fps;
constexpr double ignition=2.5;
constexpr int dynamicsFrames=15*fps;

// Two live flights at 2x. The loop is flown by holding the same pitch
// command as the arrow key. The orbital shot starts after a guided launch.
void pilotFrame(Display& d,int frame) {
    auto& a=*d.atlas;
    const int cut=10*fps;
    const auto clock=[](int i) { return nanoseconds(std::llround(i*1.e9/fps)); };
    if (!frame) {
        d.perform(Action::spaceCenter);
        d.perform(Action::buildPlane);
        d.perform(Action::buildLaunch);
        d.perform(Action::groundLaunch);
        a.plane->advance(60s);
        d.perform(Action::fullThrottle);
        d.perform(Action::faster);
        a.chase={-.61,.16,.92,0};
    }
    if (frame<cut) {
        auto& f=*a.plane;
        if (frame) f.advance(clock(frame)-clock(frame-1));
        if (frame==5) f.setStick(1,0,0);
        if (frame==229) f.setStick(0,0,0);
        if (f.done()) throw std::runtime_error("Aircraft loop interrupted");
        return;
    }
    const int i=frame-cut;
    if (!i) {
        d.perform(Action::exitGround);
        d.perform(Action::orbitMission);
        d.perform(Action::groundLaunch);
        missionView::advance(a,1110s);
        if (!a.orbitalPilot()) throw std::runtime_error("Orbital controls unavailable");
        a.orbital->rateIndex=1;
        d.perform(Action::toggleRcs);
        a.chase={.41,.16,.93,0};
    } else missionView::advance(a,clock(i)-clock(i-1));
    auto& p=a.orbital->pilot;
    p.jets.translation=i<72?perihelion::Vec3{0,0,1}:perihelion::Vec3{};
    p.setStick(i<48?.5:0,i<72?.8:0,0);
}

// Two seconds of the pitch experiment per screen second, followed by
// one complete 1/8 s launch step per frame. Never interpolate a fracture.
void dynamicsFrame(Display& d,int frame) {
    auto& a=*d.atlas;
    if (!frame) {
        d.perform(Action::spaceCenter);
        d.perform(Action::buildPlane);
        d.perform(Action::testControls);
        d.perform(Action::testDynamics);
    }
    if (frame<4*fps) {
        a.testTime=2.*frame/fps;
        return;
    }
    const bool flex=frame>=9*fps;
    const int local=frame-(flex?9:4)*fps;
    if (!local) {
        if (flex) {
            d.perform(Action::exitGround);
            a.design.stages={{3,5,0,3},{1,1,0,3},{1,1,0,3}};
        } else {
            d.perform(Action::testControls);
            d.perform(Action::buildCancel);
        }
        d.perform(Action::orbitMission);
        if (!a.ascent) throw std::runtime_error("No demonstration launcher");
        a.ascent->rate=0;
        d.perform(Action::groundLaunch);
        if (!flex) missionView::advance(a,milliseconds(139500));
    } else missionView::advance(a,milliseconds(125));
    if (flex && local==5*solar::Ascent::hz) a.ascent->adjust(0,45);
    if ((flex && local>=13*solar::Ascent::hz && !a.ascent->debris.broken()) ||
        (!flex && local>=84 && a.ascent->stage()!=2))
        throw std::runtime_error("Separation event was missed");
    const double t=double(local)/(fps*(flex?6:5));
    a.cinematic=true;
    a.chase=flex?Atlas::ChaseCamera{.52-.8*t,.11+.2*t,1.08,0}:
                 Atlas::ChaseCamera{-.36+.61*t,.1-.27*t,1.06,0};
}

void instruments(const solar::Ascent& a) {
    using namespace viewer::drawing;
    constexpr Color base=0x071626, mint=0x75edc1, coral=0xff9078;
    const bool test=a.design.stages.size()==3;
    const double t=a.seconds()+a.debris.elapsed;
    const auto color=a.joint.failed()?coral:mint;
    box(NSMakeRect(32,678,350,90),13,base,.94,.18);
    text(@"P E R I H E L I O N     /     0.32",53,745,11,cyan,0,true,.8,true);
    text(test?@"Interstage bending":@"Stage separation",52,709,23,white,0,false,0,true);
    box(NSMakeRect(958,704,290,64),12,base,.94,.18);
    text([NSString stringWithFormat:@"T+ %07.3f s     ·     3×",t],1103,736,16,white,.5,true,0,true);
    box(NSMakeRect(32,30,1216,78),13,base,.94,.18);
    NSString* note=test?(a.joint.failed()?@"Joint failed   /   Both sections now fall independently":
                             t>=5?@"Pitch target raised by 45°   /   Watch the joint load":@"Three stages   /   Guided liftoff"):
                         (a.stage()==2?@"Upper stage firing   /   Spent booster in free flight":@"First stage firing   /   Separation at 150 seconds");
    text(note,54,69,18,white,0,false,0,true);
    text(test?[NSString stringWithFormat:@"Bend %.2f°     Load %.1f%%",a.joint.angle()*180/std::numbers::pi,100*a.joint.ratio()]:
              [NSString stringWithFormat:@"Stage %d     %.2f km",a.stage(),a.altitude()*.001],
         1225,69,17,color,1,true,0,true);
}

// Cubic Hermite segments prescribe the clock and its speed at each cue.
// Only the wall clock is retimed. Every physics step runs in the app.
double missionSeconds(double screen) {
    struct Cue { double screen, mission, speed; };
    constexpr Cue cues[]{
        {ignition,0,3}, {6,10.5,3}, {11,141.,1.5}, {14.5,146.25,1.5},
        {20.5,1068.75,85}, {21.5,1192.5,190}, {26.5,3768.75,24}, {29,3828.75,24}
    };
    if (screen<=ignition) return 0;
    for (size_t i=1;i<std::size(cues);++i) {
        const auto a=cues[i-1],b=cues[i];
        if (screen>b.screen) continue;
        const double h=b.screen-a.screen,t=(screen-a.screen)/h;
        return std::lerp(a.mission,b.mission,t*t*(3-2*t))+
               h*t*(1-t)*((1-t)*a.speed-t*b.speed);
    }
    return cues[std::size(cues)-1].mission;
}

Atlas::ChaseCamera camera(double screen) {
    // Let the chase camera's built-in separation pullback and automatic
    // altitude correction run throughout the shot.
    struct Key { double at; Atlas::ChaseCamera pose; };
    constexpr Key keys[]{
        {0,    {.77, .19,1.08, 0}},
        {3.8,  {.44,.18,1.10,-.075}},
        {7.5,  {-.34,.255,1.26,-.12}},
        {11,   {.30, .11,1.08,-.035}},
        {14.5, {.69, .16,1.20, 0}},
        {19.5, {-.42,.045,.93, 0}},
        {24,   {-.72,.295,1.30,0}},
        {29,   {.52, .13,.89, 0}}
    };
    for (size_t i=1;i<std::size(keys);++i) {
        const auto [start,a]=keys[i-1];
        const auto [end,b]=keys[i];
        if (screen>end) continue;
        const double t=(screen-start)/(end-start),e=t*t*(3-2*t);
        return {std::lerp(a.yaw,b.yaw,e),std::lerp(a.elevation,b.elevation,e),
                std::lerp(a.zoom,b.zoom,e),std::lerp(a.lift,b.lift,e)};
    }
    return keys[std::size(keys)-1].pose;
}

void draw(const Display& display,CVPixelBufferRef buffer,bool dynamics) {
    if (CVPixelBufferLockBaseAddress(buffer,0)!=kCVReturnSuccess)
        throw std::runtime_error("Cannot lock video frame");
    const auto space=CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
    const auto format=CGBitmapInfo(unsigned(kCGBitmapByteOrder32Little)|unsigned(kCGImageAlphaPremultipliedFirst));
    auto cg=CGBitmapContextCreate(CVPixelBufferGetBaseAddress(buffer),width,height,8,
                                  CVPixelBufferGetBytesPerRow(buffer),space,format);
    CGColorSpaceRelease(space);
    if (!cg) {
        CVPixelBufferUnlockBaseAddress(buffer,0);
        throw std::runtime_error("Cannot make BGRA drawing context");
    }
    // Quartz's default y-up coordinates put the sky in the first memory
    // rows. The video encoder consumes those same rows from top to bottom.
    @autoreleasepool {
        [NSGraphicsContext saveGraphicsState];
        NSGraphicsContext.currentContext=[NSGraphicsContext graphicsContextWithCGContext:cg flipped:NO];
        display.draw(NSMakeSize(width,height));
        if (dynamics && display.atlas->ascent) instruments(*display.atlas->ascent);
        [NSGraphicsContext restoreGraphicsState];
    }
    CGContextRelease(cg);
    CVPixelBufferUnlockBaseAddress(buffer,0);
}

// Single campaign with cuts across the uneventful parts of the two climbs
// and transfer. Every cut advances the real vehicle and station clocks.
void stationFrame(Display& d,int i) {
    auto& a=*d.atlas;
    const auto frame=[](int n) {return nanoseconds(std::llround(n*1.e9/fps));};
    const auto dt=frame(i)-frame(i-1);
    if (!i) {
        d.perform(Action::buildRocket);
        d.perform(Action::stationPreset);
    } else if (i==2*fps || i==10*fps) {
        d.perform(Action::buildLaunch);
        d.perform(Action::groundLaunch);
        d.perform(Action::hide);
    } else if (i==5*fps) {
        history::advance(a,237s+dt);
        if (!a.carryingStation()) throw std::runtime_error("Missed station insertion");
        a.cinematic=false;
        a.orbital->paused=true;
    } else if (i==7*fps) {
        d.perform(Action::deployStation);
    } else if (i==8*fps+fps/2) {
        d.perform(Action::buildRocket);
    } else if (i==13*fps) {
        history::advance(a,277s+dt);
        a.cinematic=false;
        d.perform(Action::stationTransfer);
        if (!a.transferActive()) throw std::runtime_error("No intercept");
        d.perform(Action::orbitalMap);
        a.orbital->paused=true;
    } else if (i==15*fps) {
        a.orbital->paused=false;
        const auto remaining=a.orbital->pilot.transfer.remaining;
        // Round up to a whole wall nanosecond. The arrival clamp consumes
        // only the remaining physical time if the final frame straddles it.
        history::advance(a,nanoseconds((remaining-1536000000000ULL+1023)/1024));
    } else if (i>15*fps && i<=19*fps) {
        history::advance(a,microseconds(15625));
    } else if (i>19*fps) {
        if (i==19*fps+1) {
            if (!a.orbital || !a.orbital->pilot.dock.station) throw std::runtime_error("Missed station");
            a.cinematic=true;
            a.orbital->paused=false;
        }
        history::advance(a,microseconds(312500));
        const double t=double(i-19*fps)/(13*fps);
        a.chase={.66-1.13*t,.14-.29*t,.94-.16*t,0};
        if (i>=32*fps-1 && !a.stationJoined()) throw std::runtime_error("Station capture failed");
    } else if (a.ascent) history::advance(a,dt);
}

// Six seconds of simulated approach per second on screen. Break out
// the final four seconds for a static reading of the installed assembly.
void assemblyFrame(Atlas& a,int i) {
    if (!i) {
        stationOps::practiceAssembly(a);
        if (!a.orbitalPilot() || !a.orbital->pilot.dock.station)
            throw std::runtime_error("Missed habitat delivery");
        a.cinematic=true;
        a.perform(Action::play);
    }
    if (i<16*fps) {
        if (i) history::advance(a,milliseconds(250));
        const double t=double(i)/(16*fps);
        const double pan=t*t*(3.-2.*t);
        a.chase={-1.10+.47*pan,-.32-.09*pan,.80-.15*pan,.01};
    } else if (i==16*fps) {
        if (!a.stationJoined()) throw std::runtime_error("Habitat missed the station");
        a.perform(Action::installModule);
        if (!a.controlOpen || !a.station || a.station->assembly.count()!=3)
            throw std::runtime_error("Habitat installation failed");
    }
}

// One save, from the campus to the two berthed ships. The world stays
// paused until the last shot. Only the cameras and campus traffic move.
void outpostFrame(Atlas& a,int frame) {
    using A=Action;
    const double seconds=double(frame)/fps;
    const auto smooth=[](double t){return t*t*(3-2*t);};
    if (!frame) {
        stationOps::practiceOutpost(a);
        if (!a.controlOpen || a.fleet.size()!=2) throw std::runtime_error("No outpost");
        a.perform(A::missionControl);
    }
    if (frame<6*fps) {
        const double t=smooth(seconds/6.);
        a.campusSeconds=seconds;
        a.campus.yaw=-.85+1.03*t;
        a.campus.elevation=.51+.23*std::sin(std::numbers::pi*t);
        a.campus.distance=384.-65*t;
    } else if (frame==6*fps) {
        a.perform(A::missionControl);
        a.perform(A::fleetRow3);
    } else if (frame>=9*fps && frame<14*fps) {
        if (frame==9*fps) {
            a.perform(A::fleetFly);
            tracking::advance(a,2s);
        }
        if (frame==10*fps) tracking::focus(a,A::mapStation);
        tracking::advance(a,nanoseconds(1'000'000'000/fps));
        if (frame>12*fps) a.mapCamera().azimuth+=.006;
    } else if (frame>=14*fps) {
        if (frame==14*fps) {
            a.perform(A::missionControl);
            a.perform(A::fleetRow1);
            a.perform(A::fleetFly);
            if (!a.stationJoined()) throw std::runtime_error("No docked pilot");
            a.cinematic=true;
            a.perform(A::play);
        }
        const double t=(seconds-14.)/6.;
        a.chase={-.83+1.25*t,-.36+.14*t,.78-.1*smooth(t),0};
        history::advance(a,milliseconds(125));
    }
}

// Single continuous tracking camera. Advance the display clock only.
void surfaceFrame(Atlas& a,int frame) {
    if (!frame) {
        a.perform(Action::spaceCenter);
        a.perform(Action::orbitalMap);
        if (!a.time.paused()) a.perform(Action::play);
    }
    if (frame==fps) a.perform(Action::mapBase);
    if (frame>=fps) tracking::advance(a,nanoseconds(1'000'000'000/(fps*2)));
    if (frame>=10*fps && frame<14*fps) {
        const double t=double(frame-10*fps)/(4*fps);
        tracking::dragSite(a,NSMakeSize(width,height),-2.2*std::sin(std::numbers::pi*t),0,false);
        tracking::zoom(a,-.0048*std::sin(std::numbers::pi*t));
    }
    if (frame>=14*fps && frame<19*fps) {
        const double t=double(frame-14*fps)/(5*fps);
        tracking::zoom(a,.152*std::sin(std::numbers::pi*t));
    }
}

// One uncut sortie at 1.5 seconds of physics per second of video. The
// aircraft receives two ordinary commands. Only the chase camera is animated.
void runwayFrame(Atlas& a,int frame) {
    constexpr int start=fps, capture=start+214; // 13.375 simulation seconds
    if (!frame) {
        a.perform(Action::spaceCenter);
        a.perform(Action::buildPlane);
        a.perform(Action::buildLaunch);
        a.lights=true;
    }
    if (frame==start) a.perform(Action::groundLaunch);
    if (frame>start) history::advance(a,nanoseconds(62'500'000));
    if (frame==capture) {
        a.perform(Action::landRunway);
        if (!a.plane || !a.plane->landingGuide || a.plane->onWheels())
            throw std::runtime_error("Runway hop missed liftoff");
    }
    const double t=double(frame)/fps;
    auto ease=[t](double from,double to) {
        const double x=std::clamp((t-from)/(to-from),0.,1.);
        return x*x*(3.-2.*x);
    };
    const double side=ease(6.,11.)-ease(13.,18.);
    a.chase={-.5*std::numbers::pi+.65*(1.-ease(0,5))+1.16*side,
             .19-.13*side+.14*ease(16.,20.),.9+.20*side+.24*ease(16.,20.),0};
    if (frame==20*fps-1 && (!a.plane->success() || !a.plane->onRunway()))
        throw std::runtime_error("Runway hop did not stop on the strip");
}

int record(NSURL* output,std::string_view mode) {
    const bool dynamics=mode=="--dynamics",pilot=mode=="--pilot",docking=mode=="--docking";
    const bool station=mode=="--station",assembly=mode=="--assembly",outpost=mode=="--outpost";
    const bool surface=mode=="--surface",runway=mode=="--runway";
    if (!mode.empty() && !dynamics && !pilot && !docking && !station && !assembly && !outpost && !surface && !runway)
        throw std::runtime_error("Unrecognized movie type");
    const int frameCount=station?32*fps:(assembly || docking || outpost || surface || runway)?20*fps:(dynamics || pilot)?dynamicsFrames:frames;
    if ([NSFileManager.defaultManager fileExistsAtPath:output.path])
        throw std::runtime_error("Refusing to overwrite an existing movie");
    NSError* error=nil;
    auto writer=[[AVAssetWriter alloc] initWithURL:output fileType:AVFileTypeMPEG4 error:&error];
    if (!writer) throw std::runtime_error(error.localizedDescription.UTF8String);
    auto settings=@{AVVideoCodecKey:AVVideoCodecTypeH264, AVVideoWidthKey:@(width),
        AVVideoHeightKey:@(height), AVVideoCompressionPropertiesKey:@{
            AVVideoAverageBitRateKey:@12000000, AVVideoExpectedSourceFrameRateKey:@(fps),
            AVVideoMaxKeyFrameIntervalKey:@(fps*2)}};
    auto input=[AVAssetWriterInput assetWriterInputWithMediaType:AVMediaTypeVideo outputSettings:settings];
    input.expectsMediaDataInRealTime=NO;
    auto attributes=@{(__bridge NSString*)kCVPixelBufferPixelFormatTypeKey:@(kCVPixelFormatType_32BGRA),
        (__bridge NSString*)kCVPixelBufferWidthKey:@(width),
        (__bridge NSString*)kCVPixelBufferHeightKey:@(height),
        (__bridge NSString*)kCVPixelBufferCGBitmapContextCompatibilityKey:@YES};
    auto adaptor=[AVAssetWriterInputPixelBufferAdaptor assetWriterInputPixelBufferAdaptorWithAssetWriterInput:input
        sourcePixelBufferAttributes:attributes];
    if (![writer canAddInput:input]) throw std::runtime_error("H.264 writer unavailable");
    [writer addInput:input];
    writer.shouldOptimizeForNetworkUse=YES;
    auto check=[&](bool ok) {
        if (!ok) throw std::runtime_error(writer.error ? writer.error.localizedDescription.UTF8String :
                                          "Video encoder stalled");
    };
    check([writer startWriting]);
    [writer startSessionAtSourceTime:kCMTimeZero];
    Display display;
    display.perform(Action::atlas);
    if (docking) {
        orbitalFlight::practiceDocking(*display.atlas);
        display.perform(Action::play);
        display.perform(Action::hide);
    } else if (mode.empty()) {
        display.perform(Action::orbitMission);
        display.perform(Action::hide);
    }
    auto& a=*display.atlas;
    const int speed=mode.empty()?a.ascent->rates[a.ascent->rate]:1;
    nanoseconds previous{};
    try {
        for (int i=0;i<frameCount;++i) @autoreleasepool {
            const double screen=double(i)/fps;
            if (runway) runwayFrame(a,i);
            else if (surface) surfaceFrame(a,i);
            else if (outpost) outpostFrame(a,i);
            else if (assembly) assemblyFrame(a,i);
            else if (station) stationFrame(display,i);
            else if (docking) {
                if (i==16*fps) {
                    if (!a.orbitalPilot() || !a.orbital->pilot.dock.joined)
                        throw std::runtime_error("Missed capture");
                    a.perform(Action::serviceModule);
                }
                if (i) history::advance(a,milliseconds(125));
                const double t=screen/20.;
                a.chase={.72-1.42*t,.04-.22*std::sin(std::numbers::pi*t),
                         .84-.23*std::sin(std::numbers::pi*t),0};
            } else if (pilot) pilotFrame(display,i);
            else if (dynamics) dynamicsFrame(display,i);
            else {
                if (i==int(ignition*fps)) display.perform(Action::groundLaunch);
                if (!a.cinematic) display.perform(Action::hide);
                const nanoseconds clock(std::llround(1e9*missionSeconds(screen)/speed));
                missionView::advance(a,clock-previous);
                previous=clock;
                if (!a.cinematic || (!a.orbital && screen>=21))
                    throw std::runtime_error("Guided ascent missed orbital insertion");
                a.chase=camera(screen);
            }

            const auto deadline=steady_clock::now()+seconds(30);
            while (!input.readyForMoreMediaData) {
                check(writer.status==AVAssetWriterStatusWriting && steady_clock::now()<deadline);
                std::this_thread::sleep_for(milliseconds(2));
            }
            CVPixelBufferRef buffer=nullptr;
            if (!adaptor.pixelBufferPool ||
                CVPixelBufferPoolCreatePixelBuffer(nullptr,adaptor.pixelBufferPool,&buffer)!=kCVReturnSuccess)
                throw std::runtime_error("Cannot allocate video frame");
            std::unique_ptr<std::remove_pointer_t<CVPixelBufferRef>,decltype(&CVPixelBufferRelease)>
                hold(buffer,CVPixelBufferRelease);
            draw(display,buffer,dynamics);
            check([adaptor appendPixelBuffer:buffer withPresentationTime:CMTimeMake(i,fps)]);
            if (i%fps==0) std::cout << i << "/" << frameCount << " frames\n" << std::flush;
        }
        [writer endSessionAtSourceTime:CMTimeMake(frameCount,fps)];
        [input markAsFinished];
        auto done=dispatch_semaphore_create(0);
        [writer finishWritingWithCompletionHandler:^{ dispatch_semaphore_signal(done); }];
        check(dispatch_semaphore_wait(done,dispatch_time(DISPATCH_TIME_NOW,60*NSEC_PER_SEC))==0 &&
              writer.status==AVAssetWriterStatusCompleted);
        return frameCount;
    } catch (...) {
        if (writer.status==AVAssetWriterStatusWriting) [writer cancelWriting];
        throw;
    }
}
} // namespace

int main(int argc,char** argv) {
    @autoreleasepool {
        if (argc!=2 && argc!=3) {
            std::cerr << "Usage: flight_film destination.mp4 [--dynamics|--pilot|--docking|--station|--assembly|--outpost|--surface|--runway]\n";
            return 2;
        }
        auto url=[NSURL fileURLWithPath:[NSString stringWithUTF8String:argv[1]]];
        try {
            if (![url.pathExtension.lowercaseString isEqualToString:@"mp4"])
                throw std::runtime_error("Please specify an .mp4 destination");
            const int count=record(url,argc==3?argv[2]:"");
            std::cout << "Saved " << url.path.UTF8String << " (" << count << " frames at " << fps << " fps)\n";
        } catch (const std::exception& e) {
            std::cerr << e.what() << '\n';
            return 1;
        }
    }
}
