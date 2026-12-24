#include "gpu.hpp"
#include "mission.hpp"
#include "landscape.hpp"
#include "lighting.hpp"
#include "weather.hpp"
#include "effects.hpp"
#include "finishes.hpp"

#import <Metal/Metal.h>
#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string_view>
#include <vector>

using namespace viewer;
using namespace viewer::three;

namespace {
void require(bool ok,const char* why) {
    if (!ok) throw std::runtime_error(why);
}

// Separate scene motion from the cost of drawing it. Simulate exactly one
// second of 60 Hz callbacks at 1x, starting eight seconds after ignition.
// The regular test exercises camera motion without drawing or timing frames.
void cadence(bool measure) {
    using namespace std::chrono;
    Display display;
    display.perform(Action::orbitMission);
    display.perform(Action::groundLaunch);
    auto& a=*display.atlas;
    require(a.ascent && !a.ascent->done(),"Stock launch unavailable");
    a.ascent->rate=0;
    history::advance(a,8s);
    const int density=std::getenv("PERIHELION_RETINA")?2:1;
    const NSSize size={1280,800};
    NSBitmapImageRep* bitmap=nil;
    if (measure) {
        bitmap=[[NSBitmapImageRep alloc] initWithBitmapDataPlanes:nil pixelsWide:1280*density
            pixelsHigh:800*density bitsPerSample:8 samplesPerPixel:4 hasAlpha:YES isPlanar:NO
            colorSpaceName:NSDeviceRGBColorSpace bytesPerRow:0 bitsPerPixel:0];
        [NSGraphicsContext saveGraphicsState];
        NSGraphicsContext.currentContext=[NSGraphicsContext graphicsContextWithBitmapImageRep:bitmap];
        CGContextScaleCTM(NSGraphicsContext.currentContext.CGContext,density,density);
        for (int i=0;i<3;++i) display.draw(size);
    }
    auto eye=[&] { return landscape::hangarCamera(a,size).eye; };
    auto previous=eye();
    int motion=0;
    std::vector<double> cost;
    const auto frame=[](int i) {return nanoseconds(i*1000000000LL/60);};
    for (int i=1;i<=60;++i) @autoreleasepool {
        const auto start=steady_clock::now();
        history::advance(a,frame(i)-frame(i-1));
        if (measure) {
            display.draw(size);
            cost.push_back(duration<double,std::milli>(steady_clock::now()-start).count());
        }
        const auto current=eye();
        if (norm(current-previous)>1.e-6) ++motion;
        previous=current;
    }
    require(a.ascent && a.ascent->seconds()==9.,"Ascent clock drift at 1x");
    std::cout<<"1x ascent: "<<motion<<" camera moves per 60 callbacks, 8 physics steps";
    if (measure) {
        [NSGraphicsContext restoreGraphicsState];
        std::sort(cost.begin(),cost.end());
        std::cout<<", "<<(landscape::accelerated()?"Metal":"CPU")<<" "<<1280*density<<"x"<<800*density
                 <<", median "<<(cost[29]+cost[30])*.5<<" ms, p95 "<<cost[56]<<" ms";
    }
    std::cout<<'\n';
    if (measure) return;
    require(motion==60,"Ascent camera repeated a physics tick at 1x");
    history::advance(a,40ms);
    const auto frozen=eye();
    const auto at=a.tape.now;
    display.perform(Action::play);
    history::advance(a,300ms);
    require(eye()==frozen && at==a.tape.now,"Camera drifted during a fractional pause");
    display.perform(Action::play);
    history::advance(a,1s);
    history::seek(a,at);
    require(eye()==frozen,"Camera changed after rewinding to a fractional tick");
}

void terrain() {
    // All these camera offsets share one LOD cell. The terrain itself must
    // stay in the same body-fixed location to much better than one pixel.
    const world::Location origin;
    const auto R=world::radius(3);
    const auto& ground=world::terrain(origin);
    const auto count=ground.faces.size();
    require(count>1000 && count==ground.colors.size(),"Missing corner colors");
    require(ground.normals.size()<=count,"Misaligned terrain normals");
    require(ground.firstFoliage && ground.firstFoliage<count,"Missing decoration range");
    std::array<size_t,6> kinds{};
    for (size_t t=0;t<count;t++) {
        const auto tags=ground.colors[t];
        const auto first=tags[0]>>24;
        require(first<kinds.size() && (tags[1]>>24)==first && (tags[2]>>24)==first,
                "Invalid material on a terrain triangle");
        require((first==0)==(t<ground.firstFoliage),"Mixed ground and vegetation batches");
        kinds[first]++;
    }
    for (auto k:kinds) require(k,"Missing terrain material");
    require(fade(finish::metal(0x1a75aa),finish::lamp(0x4ab7c9),.33)==
            fade(0x1a75aa,0x4ab7c9,.33),"Finish changed software RGB");
    const auto sample=ground.faces[count/3].a;
    const auto fixed=R*origin.up+sample.x*origin.east+sample.y*origin.up+sample.z*origin.south;
    double worst=0;
    for (double offset:{.3,-.4,.15,0.}) {
        auto loc=origin;
        const double a=offset/R;
        loc.up={std::cos(a),std::sin(a),0};
        loc.east={-std::sin(a),std::cos(a),0};
        const auto& mesh=world::terrain(loc);
        require(count==mesh.faces.size() && count==mesh.colors.size(),"Unstable local tessellation");
        const auto p=mesh.faces[count/3].a;
        const auto position=(R+p.y)*loc.up+p.x*loc.east+p.z*loc.south;
        worst=std::max(worst,norm(position-fixed));
        Transform pose;
        const auto& patch=world::terrain(loc,pose);
        require(patch.faces.size()==count,"Anchor changed terrain topology");
        const auto q=pose.apply(patch.faces[count/3].a);
        require(norm(q-p)<1.e-7,"Anchored terrain and live projection disagree");
    }
    std::cout<<"Reprojected terrain error "<<worst<<" m\n";
    require(worst<1e-7,"Terrain moved with the camera");
    require(world::height(3,world::downrangeUp())==world::apronHeight,"Changed contact height");
    Mesh plumeMesh;
    plume(plumeMesh,{},.9,1.,1.,2000.);
    require(!plumeMesh.faces.empty() && plumeMesh.normals.size()==plumeMesh.faces.size() &&
        plumeMesh.colors.size()==plumeMesh.faces.size(),"Mismatched plume attributes");
}

void weather() {
    const world::Location loc;
    const auto sky=atmosphere(loc,normalized({.54,.8,.25}));
    Lens camera{{0,42,0},{1,0,0},{0,1,0},{0,0,-1},241,160.5,91.5};
    Weather air;
    air.update(321,183,loc,camera,sky);
    auto before=air.pixels;
    require(before.size()==161*92,"Odd size atmosphere resolve");
    air.update(321,183,loc,camera,sky);
    require(before==air.pixels,"Weather drifted on pause");
    auto next=sky;
    next.sun={0,-1,0};
    air.update(321,183,loc,camera,next);
    require(before!=air.pixels,"Weather did not respond to lighting");
    air.update(321,183,loc,camera,sky);
    require(before==air.pixels,"Weather did not rewind");
}

void metal() {
    if (std::getenv("PERIHELION_CPU") || !MTLCreateSystemDefaultDevice()) {
        std::cout<<"Metal unavailable or disabled, skipping GPU lease test\n";
        return;
    }
    GPU gpu;
    Lens camera{{0,0,20},{1,0,0},{0,1,0},{0,0,-1},271,177,142};
    auto sky=atmosphere({},normalized({.52,.62,.47}));
    sky.shadowRadius=12;
    Mesh body;
    body.cylinder({0,-4,0},{0,4,0},2,2,0xffffff,24);
    auto paint=[&](int w,int h,double x) {
        require(gpu.start(355,285,camera,sky),"Metal setup or shader compilation failed");
        gpu.draw(body,{{x,0,0}});
        auto frame=gpu.copyFrame(w,h);
        require(frame && CGImageGetWidth(frame)==size_t(w) && CGImageGetHeight(frame)==size_t(h),
                "Incorrect Metal frame size");
        return frame;
    };
    auto bytes=[](CGImageRef image) {
        auto data=CGDataProviderCopyData(CGImageGetDataProvider(image));
        const auto* p=CFDataGetBytePtr(data);
        std::vector<UInt8> result(p,p+CFDataGetLength(data));
        CFRelease(data);
        return result;
    };
    // Retain more than the renderer's three usual buffers. No subsequent
    // submission, even a resize, should alter the first image.
    auto first=paint(319,183,0.);
    auto original=bytes(first);
    auto second=paint(319,183,6.);
    auto third=paint(320,180,-6.);
    auto fourth=paint(710,570,3.);
    require(original.size()==4*319*183 && original!=bytes(second),"No visible mesh motion");
    require(bytes(first)==original,"A queued AppKit frame was overwritten");
    for (auto image:{first,second,third,fourth}) CGImageRelease(image);
    for (auto& f:body.faces) f.color=finish::metal(f.color);
    auto bare=paint(319,183,0.);
    require(original!=bytes(bare),"Identical RGB ignored the metal finish");
    CGImageRelease(bare);

    // All rays in this narrow cone point well away from the atmospheric
    // horizon. The only possible change from drawing weather is the volume.
    auto sampleSky=[&](double h,double dy,bool weather) {
        world::Location location;
        location.altitude=h;
        auto air=atmosphere(location,normalized({.52,.62,.47}));
        air.terrestrial=true;
        const Lens lens{{0,h,0},{1,0,0},{0,0,dy},{0,dy,0},142,127.5,91.5};
        require(gpu.start(255,183,lens,air),"Metal sky setup failed");
        if (weather) gpu.weather(Weather{});
        auto image=gpu.copyFrame(255,183);
        require(image,"Metal sky readback failed");
        auto pixels=bytes(image);
        CGImageRelease(image);
        return pixels;
    };
    // A clear patch at the midplane can see straight out of the top.
    // Aim through the lower part of the seeded field over the launch site.
    constexpr double insideHeight=Weather::cloudBase+475.;
    auto inside=sampleSky(insideHeight,1,true);
    require(inside!=sampleSky(insideHeight,1,false),"No cloud inside layer");
    require(sampleSky(Weather::cloudTop,1,true)==sampleSky(Weather::cloudTop,1,false),
            "Clouds above top boundary");
    require(sampleSky(Weather::cloudBase,-1,true)==sampleSky(Weather::cloudBase,-1,false),
            "Clouds through the planet");
    require(sampleSky(8600,-1,true)!=sampleSky(8600,-1,false),"Missing cloud from above");
    require(sampleSky(0,1,true)!=sampleSky(0,1,false),"Missing cloud from below");
    require(inside==sampleSky(insideHeight,1,true),"Clouds changed after camera rewind");
    std::cout<<"Metal materials, cloud crossing and replay passed\n";
    std::cout<<"Metal shader execution and retained frames passed\n";
}
}
int main(int argc,char** argv) {
    @autoreleasepool {
        try {
            if (argc>1 && std::string_view(argv[1])=="cadence") { cadence(true); return 0; }
            cadence(false);
            terrain();
            weather();
            metal();
            if (argc>1 && std::string_view(argv[1])=="pictures") {
                Display display;
                display.perform(Action::orbitMission);
                display.perform(Action::groundLaunch);
                display.perform(Action::hide);
                auto& a=*display.atlas;
                a.chase={.46,.17,1.10,-.06};
                int previous=0;
                for (int tick:{375,875,2100,7500,10500,14300,35625}) {
                    missionView::advance(a,std::chrono::milliseconds(tick-previous));
                    previous=tick;
                    auto bitmap=[[NSBitmapImageRep alloc] initWithBitmapDataPlanes:nil pixelsWide:1600
                        pixelsHigh:1000 bitsPerSample:8 samplesPerPixel:4 hasAlpha:YES isPlanar:NO
                        colorSpaceName:NSDeviceRGBColorSpace bytesPerRow:0 bitsPerPixel:0];
                    [NSGraphicsContext saveGraphicsState];
                    NSGraphicsContext.currentContext=[NSGraphicsContext graphicsContextWithBitmapImageRep:bitmap];
                    display.draw(NSMakeSize(1600,1000));
                    [NSGraphicsContext restoreGraphicsState];
                    auto data=[bitmap representationUsingType:NSBitmapImageFileTypePNG properties:@{}];
                    require([data writeToFile:[NSString stringWithFormat:@"launch-%d.png",tick] atomically:YES],"Capture failed");
                }
            }
        } catch (const std::exception& e) {
            std::cerr<<e.what()<<'\n';
            return 1;
        }
    }
}
