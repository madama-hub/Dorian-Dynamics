#include "mission.hpp"

#import <AVFoundation/AVFoundation.h>
#import <CoreVideo/CoreVideo.h>

#include <chrono>
#include <cmath>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <thread>
#include <type_traits>

namespace {
using namespace viewer;
using namespace std::chrono;
constexpr int width=1280,height=800,fps=24,frames=29*fps;
constexpr double ignition=2.5;

// Cubic Hermite segments prescribe the clock and its speed at each cue.
// Only the wall clock is retimed. Every physics step runs in the app.
double missionSeconds(double screen) {
    struct Cue { double screen, mission, speed; };
    constexpr Cue cues[]{
        {ignition,0,3}, {6,10.5,3}, {11,148.5,1.5}, {14.5,153.75,1.5},
        {20.5,956.25,85}, {21.5,1080,190}, {26.5,3656.25,24}, {29,3716.25,24}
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
        {0,    {.82, .15,1.16, 0}},
        {3.8,  {.28,-.075,.98,-.035}},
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

void draw(const Display& display,CVPixelBufferRef buffer) {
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
        [NSGraphicsContext restoreGraphicsState];
    }
    CGContextRelease(cg);
    CVPixelBufferUnlockBaseAddress(buffer,0);
}

void record(NSURL* output) {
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
    display.perform(Action::orbitMission);
    display.perform(Action::hide);
    auto& a=*display.atlas;
    const int speed=a.ascent->rates[a.ascent->rate]; // inherited by the orbital timeline
    nanoseconds previous{};
    try {
        for (int i=0;i<frames;++i) @autoreleasepool {
            const double screen=double(i)/fps;
            if (i==int(ignition*fps)) display.perform(Action::groundLaunch);
            if (!a.cinematic) display.perform(Action::hide);
            const nanoseconds clock(std::llround(1e9*missionSeconds(screen)/speed));
            missionView::advance(a,clock-previous);
            previous=clock;
            if (!a.cinematic || (!a.orbital && screen>=21))
                throw std::runtime_error("Guided ascent missed orbital insertion");
            a.chase=camera(screen);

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
            draw(display,buffer);
            check([adaptor appendPixelBuffer:buffer withPresentationTime:CMTimeMake(i,fps)]);
            if (i%fps==0) std::cout << i << "/" << frames << " frames, T+" << missionSeconds(screen) << " s\n" << std::flush;
        }
        [writer endSessionAtSourceTime:CMTimeMake(frames,fps)];
        [input markAsFinished];
        auto done=dispatch_semaphore_create(0);
        [writer finishWritingWithCompletionHandler:^{ dispatch_semaphore_signal(done); }];
        check(dispatch_semaphore_wait(done,dispatch_time(DISPATCH_TIME_NOW,60*NSEC_PER_SEC))==0 &&
              writer.status==AVAssetWriterStatusCompleted);
    } catch (...) {
        if (writer.status==AVAssetWriterStatusWriting) [writer cancelWriting];
        throw;
    }
}
} // namespace

int main(int argc,char** argv) {
    @autoreleasepool {
        if (argc!=2) {
            std::cerr << "Usage: flight_film destination.mp4\n";
            return 2;
        }
        auto url=[NSURL fileURLWithPath:[NSString stringWithUTF8String:argv[1]]];
        try {
            if (![url.pathExtension.lowercaseString isEqualToString:@"mp4"])
                throw std::runtime_error("Please specify an .mp4 destination");
            record(url);
            std::cout << "Saved " << url.path.UTF8String << " (" << frames << " frames at " << fps << " fps)\n";
        } catch (const std::exception& e) {
            std::cerr << e.what() << '\n';
            return 1;
        }
    }
}
