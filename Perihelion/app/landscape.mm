#include "landscape.hpp"
#include "models.hpp"
#include "gpu.hpp"
#include "effects.hpp"
#include "lighting.hpp"
#include "weather.hpp"
#include "aviation.hpp"
#include "attached.hpp"
#include "spaceport.hpp"
#include "drawing.hpp"

#include <cstdlib>
#include <numbers>

namespace viewer::landscape {
using namespace three;
namespace {
constexpr double rad=std::numbers::pi/180.;
thread_local bool usedGPU=false;

struct Frame {
    world::Location place;
    Transform pose{};
    double time=0,power=0,size=32,framing=32,heat=0;
    const solar::Rocket* rocket=nullptr;
    solar::Deflection controls{};
    solar::Stress damage{};
    int active=0;
    bool hopper=false;
    double canopyOpen=0;

    V local(V v) const { return {dot3(place.east,v),dot3(place.up,v),dot3(place.south,v)}; }
    Transform site() const {
        // Transform the launch site from the body frame into the same local
        // frame as the rocket. Subtract the origin before any float conversion.
        const V axis{1,0,0};
        return {local(solar::earthRadius*(axis-place.up)),local({0,1,0}),local(axis),local({0,0,-1})};
    }

    void locate(perihelion::Tracer t) {
        place.up=normalized(t.position);
        place.altitude=norm(t.position)-solar::earthRadius;
        place.south=normalized(cross3(t.velocity,place.up));
        if (dot3(place.south,place.south)<.5) place.south={0,0,-1};
        place.east=normalized(cross3(place.up,place.south));
        pose.base={0,place.altitude,0};
    }
};

Frame frame(const Atlas& a) {
    Frame f;
    if (a.assembling() && a.testingControls) f.controls=a.testDeflection;
    if (a.atCenter()) {
        f.size=f.framing=130;
        return f;
    }
    if (a.airframe || a.plane) {
        const auto& design=a.airframe?*a.airframe:a.plane->design;
        f.framing=f.size=std::max(solar::airframes[design.airframe].length,solar::wings[design.wing].span);
        if (!a.airframe) {
            const auto& s=*a.plane;
            f.controls=s.deflection;
            if (s.stress.failed()) f.damage=s.stress;
            f.time=s.seconds();
            f.place.altitude=s.y;
            const double yaw=s.heading*rad,p=s.pitch*rad,b=s.bank*rad;
            const V forward{std::cos(yaw),0,std::sin(yaw)},right{-std::sin(yaw),0,std::cos(yaw)};
            const V up{0,1,0};
            const auto vertical=std::cos(p)*up-std::sin(p)*forward;
            f.pose.x=std::cos(p)*forward+std::sin(p)*up;
            f.pose.y=std::cos(b)*vertical+std::sin(b)*right;
            f.pose.z=std::cos(b)*right-std::sin(b)*vertical;
            const double pivot=solar::landingGears[design.gear].height+.1;
            f.pose.base=V{s.x,s.y,s.z}+pivot*(up-f.pose.y);
        }
        return f;
    }
    if (a.blueprint) {
        f.rocket=&*a.blueprint;
        if (a.testingControls)
            f.active=std::clamp(a.testStage,0,std::max(0,int(f.rocket->stages.size())-1));
    } else if (a.exploring) {
        f.place.body=a.selected;
        // The explorer looks down over a patch. Its zoom can carry the
        // observer out past the limb without moving the simulation.
        const double h=world::height(a.selected,f.place.up);
        f.place.altitude=h+std::max(0.,a.chase.zoom-2.)*80.;
        f.pose.base.y=f.place.altitude;
        f.size=62;
    } else if (a.ascent) {
        const auto& s=*a.ascent;
        f.controls=s.deflection;
        if (s.stress.failed()) f.damage=s.stress;
        f.time=s.seconds();
        f.rocket=&s.design;
        f.active=s.stage()-1;
        f.power=s.thrust/s.design.stageThrust(f.active);
        auto rotate=[&](V v) { return solar::launchFrame(v,a.launchInclination); };
        // Transport the local axes with the launch plane. A polar crossing
        // then has no discontinuous east/west swap.
        const V up=normalized(s.state.position);
        const V east=normalized(cross3({0,0,1},up));
        f.place.up=rotate(up);
        f.place.east=rotate(east);
        f.place.south=rotate(cross3(east,up));
        f.place.altitude=s.altitude();
        const auto axes=s.localBasis();
        f.pose={{0,s.altitude(),0},axes[0],axes[1],axes[2]};
    } else if (a.entry && !(a.orbital && a.entry->phase==solar::EntryFlight::Phase::ready)) {
        const auto& e=*a.entry;
        f.locate(e.state);
        f.time=e.seconds();
        f.canopyOpen=e.phase==solar::EntryFlight::Phase::chute?e.canopyFraction():0;
        f.size=6+15*std::min(1.,f.canopyOpen*3.);
        f.heat=e.heatRate;
        // Heat shield faces the incoming stream. Near touchdown, transition
        // to an upright capsule hanging beneath its parachute.
        const double angle=std::atan2(-std::sqrt(std::max(0.,e.speed()*e.speed()-e.radialSpeed()*e.radialSpeed())),
                                        -e.radialSpeed())*std::clamp(e.height()/6000.,0.,1.);
        f.pose.x={std::cos(angle),-std::sin(angle),0};
        f.pose.y={std::sin(angle), std::cos(angle),0};
    } else if (a.orbital) {
        const auto& o=*a.orbital;
        f.locate(o.time.displayCraft());
        f.time=o.seconds();
        if (o.vehicle) {
            f.rocket=&*o.vehicle;
            f.active=o.active;
        } else f.size=6;
        // LVLH prograde attitude in coast. Orbital states have no torques.
        f.pose.x={0,-1,0};
        f.pose.y={1,0,0};
    } else {
        const auto& s=*a.ground;
        f.hopper=true;
        f.place.altitude=s.y;
        f.time=s.seconds();
        f.power=s.thrust()/s.maxThrust;
        const double x=std::sin(s.tilt*rad), y=std::cos(s.tilt*rad);
        const double u=std::sin(s.bank*rad), v=std::cos(s.bank*rad);
        f.pose={{s.x,s.y,s.z},{y,-x*v,-x*u},{x,y*v,y*u},{0,-u,v}};
    }
    if (f.rocket) f.size=f.rocket->height(f.active);
    f.framing=f.size;
    if (a.ascent && !a.blueprint && f.active) {
        const double dt=f.time-a.ascent->lastSeparationTime;
        f.framing+=f.rocket->stages[f.active-1].height()*std::exp(-.65*dt);
    }
    return f;
}

Lens camera(const Atlas& a,const Frame& f,int width,int height,double scale) {
    const auto& chase=a.chase;
    if (a.atCenter()) return spaceport::camera(width,height);
    const bool aircraft=a.airframe || a.plane;
    const bool centered=a.assembling() || aircraft || a.exploring || a.cinematic;
    const double cx=width*.5+(centered?0:105*scale);
    const double cy=height*.5+(centered?0:15*scale);
    const double focus=height*1.035;
    const V target=f.pose.base+(aircraft?1.5:f.size-.51*f.framing)*f.pose.y+V{0,f.size*chase.lift,0};
    double span=std::max(80.,height-(a.blueprint?253:centered?215:322)*scale);
    if (a.airframe) span=std::min(span,width-2*std::clamp(width*.248,198*scale,248*scale)-45*scale);
    if (a.layout) span=std::min(height-185*scale,a.airframe?width-400*scale:1.55*(width-420*scale));
    const double zoom=a.exploring?std::min(2.,chase.zoom):chase.zoom;
    double distance=zoom*f.framing*focus/(std::max(80.,span)*(a.airframe?.98:aircraft?.73:a.blueprint?.90:.85));
    if (a.assembling()) distance=std::min(distance,a.airframe?88.:std::max(115.,2.55*f.size));
    const double yaw=chase.yaw-(a.plane && !a.airframe?a.plane->heading*rad:0.);
    // Keep the horizon in the upper half of the frame as the limb drops.
    const double pitch=std::clamp(chase.elevation+.38*std::clamp(f.place.altitude/250000.,0.,1.),-1.49,1.52);
    const V back={std::sin(yaw)*std::cos(pitch),std::sin(pitch),std::cos(yaw)*std::cos(pitch)};
    V eye=target+distance*back;
    if (a.assembling() || aircraft) {
        eye.y=std::max(.4,eye.y);
        if (a.airframe) eye.y=std::min(eye.y,55.);
    } else if (f.place.altitude<8000) {
        const auto& p=f.place;
        const V foot=normalized(world::radius(p.body)*p.up+eye.x*p.east+eye.z*p.south);
        eye.y=std::max(eye.y,1.4+world::height(p.body,foot));
    }
    const V right={std::cos(yaw),0,-std::sin(yaw)};
    const V forward=normalized(target-eye);
    return {eye,right,cross3(right,forward),forward,focus,cx,cy};
}

void canopy(Mesh& mesh) {
    auto point=[](double i,double radius,double height) -> V {
        return {radius*std::cos(i*15*rad),height,radius*std::sin(i*15*rad)};
    };
    for (int i=0;i<24;++i) {
        const auto color=i%2?0xfaf5e9:0xff622b;
        V a=point(i,7,16), b=point(i+1,7,16);
        V c=point(i,4,19.5), d=point(i+1,4,19.5);
        mesh.quad(a,b,d,c,color);
        mesh.tri(c,d,{0,20.5,0},color);
        if (i%2) mesh.beam(point(i,.4,4.7),a,.031,0xe9edf0);
    }
}

struct Site {
    Mesh launch,landing,buildings;
    double height=-1;
    bool simple=false;
    void update(double h,bool low) {
        if (height==h && simple==low) return;
        height=h;
        simple=low;
        launch.clear();
        landing.clear();
        buildings.clear();
        pad(launch,h,false,low);
        pad(landing,0,true,low);
        port(buildings,low);
    }
};

struct Stack {
    Mesh mesh;
    std::optional<solar::Rocket> design;
    solar::Deflection controls{};
    solar::Stress damage{};
    int index=-1,highlight=-1;
    const Mesh& get(const solar::Rocket& r,const Frame& f,int selected) {
        if (design!=r || index!=f.active || highlight!=selected || controls!=f.controls || damage!=f.damage) {
            mesh.clear();
            rocket(mesh,r,f.active,selected,f.controls,f.damage);
            design=r;
            controls=f.controls;
            damage=f.damage;
            index=f.active;
            highlight=selected;
        }
        return mesh;
    }
};

template<class Renderer>
void vehicle(Renderer& buffer,const Atlas& a,const Frame& f) {
    const auto& pose=f.pose;
    const Mesh* ship;
    Mesh exhaust,smoke,flash;
    if (f.rocket) {
        static thread_local Stack cache;
        if (a.blueprint && a.layout && a.layout->ghost) {
            auto preview=*a.blueprint;
            preview.parts.push_back(*a.layout->ghost);
            ship=&cache.get(preview,f,a.layout->ghost->stage);
        } else ship=&cache.get(*f.rocket,f,a.blueprint && !a.testingControls?a.selectedStage:-1);
        const auto& stage=f.rocket->stages[f.active];
        for (int i=0;i<stage.engines;++i)
            plume(exhaust,bell(stage,i),bellRadius(stage),f.time,f.power,f.place.altitude,f.controls);
        if (f.power>0) attached::boosterPlumes(exhaust,*f.rocket,f.active,f.time,f.power,f.place.altitude);
        if (!a.blueprint && a.ascent && f.active && a.ascent->lastSeparationTime>=0) {
            // The spent stage is a visual cue. Its future orbit is not propagated.
            const double dt=f.time-a.ascent->lastSeparationTime;
            if (dt>=0 && dt<6) {
                Mesh debris;
                const auto& spent=f.rocket->stages[f.active-1];
                spentStage(debris,spent);
                attached::stage(debris,*f.rocket,f.active-1);
                auto falling=pose;
                falling.base=pose.base-(spent.height()+dt*(2+5*dt))*pose.y;
                falling.y=std::cos(.07*dt)*pose.y+std::sin(.07*dt)*pose.x;
                falling.x=cross3(falling.y,pose.z);
                buffer.draw(debris,falling);
                separation(flash,dt);
            }
        }
    } else if (f.hopper) {
        static const Mesh lander=[] { Mesh m; hopper(m); return m; }();
        ship=&lander;
        plume(exhaust,{0,2.45,0},1.18,f.time,f.power,f.place.altitude);
    } else {
        static const Mesh capsule=[] { Mesh m; returnCapsule(m); return m; }();
        static const Mesh recovery=[] { Mesh m; canopy(m); return m; }();
        ship=&capsule;
        if (f.canopyOpen>0) {
            const double extend=std::min(1.,3*f.canopyOpen);
            const double spread=std::sqrt(f.canopyOpen);
            Transform fabric=pose;
            fabric.x=spread*pose.x;
            fabric.z=spread*pose.z;
            fabric.y=extend*pose.y;
            fabric.base=pose.base+(4.7*(1-extend))*pose.y;
            buffer.draw(recovery,fabric);
        }
        plasma(flash,f.heat,f.time);
    }
    padSmoke(smoke,pose.base,f.time,f.power);
    if (!smoke.faces.empty()) buffer.draw(smoke);
    if (f.place.altitude<110) buffer.draw(*ship,pose,Paint::shadow);
    buffer.draw(*ship,pose);
    if (!exhaust.faces.empty()) buffer.draw(exhaust,pose,Paint::exhaust);
    if (!flash.faces.empty()) buffer.draw(flash,pose,Paint::glow);
}

template<class Renderer>
void render(Renderer& buffer,const Atlas& a,const Frame& f,const Lens& lens,const Mesh& ground,const Weather& air) {
    if (a.atCenter()) {
        // The campus is a diorama. Grade its apron without altering the
        // survey mesh used by the flight and ground contact models.
        static const Mesh meadow=[&] {
            Mesh m=ground;
            auto grade=[](V& v) {
                const double r=std::max(std::abs(v.x)/135.,std::abs(v.z)/82.);
                const double t=std::clamp((r-1.)*.95,0.,1.);
                v.y=-.12+(v.y+.12)*t*t*(3.-2.*t);
            };
            for (auto& f:m.faces) { grade(f.a); grade(f.b); grade(f.c); }
            m.box({0,-.25,0},{269,.40,160},0x678050);
            m.box({0,-.05,0},{244,.10,133},0x657583);
            return m;
        }();
        static const Mesh buildings=[] {Mesh m; spaceport::campus(m); return m;}();
        buffer.weather(air);
        buffer.draw(meadow,{},Paint::terrain);
        buffer.draw(buildings,{},Paint::shadow);
        buffer.draw(buildings);
        return;
    }
    if (a.assembling()) {
        struct Room { Mesh walls,lights; explicit Room(bool plane) {spaceport::hangar(walls,lights,plane);} };
        static const Room rocketBay(false),aircraftBay(true);
        const auto& room=a.airframe?aircraftBay:rocketBay;
        const auto scale=a.airframe?1.:std::max(1.25,f.size/38.);
        const Transform t{{0,-.17*scale,0},{scale,0,0},{0,scale,0},{0,0,scale}};
        buffer.draw(room.walls,t);
        buffer.draw(room.lights,t,Paint::glow);
        if (a.blueprint) return vehicle(buffer,a,f);
    }
    if (a.airframe || a.plane) {
        if (!a.airframe) {
            buffer.weather(air);
            static const Mesh runway=[] { Mesh m; spaceport::field(m); return m; }();
            buffer.draw(runway,{},Paint::terrain);
        }
        auto design=a.airframe?*a.airframe:a.plane->design;
        if (a.airframe && a.layout && a.layout->ghost) design.parts.push_back(*a.layout->ghost);
        static thread_local std::optional<solar::Aircraft> cached;
        static thread_local solar::Deflection controls{};
        static thread_local solar::Stress damage{};
        static thread_local Mesh airplane;
        if(cached!=design || controls!=f.controls || damage!=f.damage) {
            airplane.clear();
            aviation::airplane(airplane,design,f.controls,f.damage);
            cached=design;
            controls=f.controls;
            damage=f.damage;
        }
        if (f.place.altitude<500) buffer.draw(airplane,f.pose,Paint::shadow);
        buffer.draw(airplane,f.pose);
        return;
    }
    // From below the cloud deck, mountains must occlude the clouds.
    const bool below=lens.eye.y<Weather::deckHeight;
    if (below) buffer.weather(air);
    buffer.draw(ground,{},Paint::terrain);
    if (!below) buffer.weather(air);
    if (f.place.body==3) {
        const auto pose=f.site();
        const double diameter=24*lens.focal/std::max(1.,norm(lens.eye-pose.base));
        if (diameter>.45) {
            static thread_local Site site;
            site.update(f.rocket?f.rocket->height():32.,diameter<83);
            if (diameter>=6) {
                buffer.draw(site.buildings,pose,Paint::shadow);
                buffer.draw(site.launch,pose,Paint::shadow);
            }
            buffer.draw(site.buildings,pose);
            buffer.draw(site.launch,pose);
            auto landing=pose;
            landing.base=pose.apply({90,0,0});
            buffer.draw(site.landing,landing);
        }
    }
    if (!a.exploring) vehicle(buffer,a,f);
}

NSRect exitRect(NSSize size) { return NSMakeRect(size.width-162,size.height-64,136,35); }
} // namespace

bool accelerated() { return usedGPU; }

Lens hangarCamera(const Atlas& a,NSSize s) {
    const double scale=std::min({1.35,1700./s.width,1200./s.height});
    auto lens=camera(a,frame(a),int(s.width*scale),int(s.height*scale),scale);
    lens.cx/=scale;
    lens.cy/=scale;
    lens.focal/=scale;
    return lens;
}

void draw(const Atlas& a,NSSize size) {
    if (size.width<1 || size.height<1) return;
    const auto f=frame(a);
    const double scale=std::min({1.35,1700./size.width,1200./size.height});
    const int w=std::max(1,int(size.width*scale)),h=std::max(1,int(size.height*scale));
    const auto lens=camera(a,f,w,h,scale);
    const auto& bodies=a.orbital?a.orbital->time.run().state().bodies():a.bodies();
    const V solarDirection=normalized(bodies[0].position-bodies[f.place.body].position);
    const bool studio=a.assembling() || a.atCenter() || a.plane;
    auto sky=atmosphere(f.place,studio?normalized({-.5,.81,.38}):f.local(solarDirection));
    if (a.assembling()) { sky.air=0; sky.stars=0; }
    static const Mesh empty;
    const auto& field=a.assembling() || a.plane?empty:world::terrain(f.place);
    static thread_local Weather air;
    air.update(w,h,f.place,lens,sky);
    static thread_local GPU gpu;
    static thread_local bool metal=std::getenv("PERIHELION_CPU")==nullptr;
    usedGPU=false;
    const unsigned* pixels=nullptr;
    if (metal && gpu.start(w,h,lens,sky)) {
        render(gpu,a,f,lens,field,air);
        if (gpu.finish()) {
            pixels=gpu.data();
            usedGPU=true;
        }
    }
    if (!pixels) {
        metal=false;
        static thread_local Raster buffer;
        buffer.start(w,h,lens,sky);
        render(buffer,a,f,lens,field,air);
        pixels=buffer.data();
    }

    // Copy for AppKit. A queued draw can outlive the reusable render target.
    auto data=CFDataCreate(nullptr,reinterpret_cast<const UInt8*>(pixels),4*w*h);
    auto provider=CGDataProviderCreateWithCFData(data);
    auto space=CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
    auto format=CGBitmapInfo(unsigned(kCGBitmapByteOrder32Little)|unsigned(kCGImageAlphaNoneSkipFirst));
    auto bitmap=CGImageCreate(w,h,8,32,w*4,space,format,provider,nullptr,true,kCGRenderingIntentDefault);
    CGContextDrawImage(drawing::context(),CGRectMake(0,0,size.width,size.height),bitmap);
    CGImageRelease(bitmap);
    CGColorSpaceRelease(space);
    CGDataProviderRelease(provider);
    CFRelease(data);

    if (a.cinematic) return;
    NSGradient* shade=[[NSGradient alloc] initWithStartingColor:drawing::ink(0x020916,.94)
                                                   endingColor:drawing::ink(0x020916,0)];
    [shade drawInRect:NSMakeRect(0,size.height-134,size.width,134) angle:270];
    [shade drawInRect:NSMakeRect(0,0,size.width,144) angle:90];
}

Action pick(NSPoint p, NSSize size) {
    return NSPointInRect(p,exitRect(size))?Action::exitGround:Action::none;
}

void drawExplorer(const Atlas& a,NSSize size,Action hovered) {
    draw(a,size);
    using namespace drawing;
    text(@"SURFACE EXPLORER",28,size.height-35,11,cyan,0,true,2,true);
    text([NSString stringWithUTF8String:solar::initial[a.selected].name],26,size.height-68,24,white,0,false,0,true);
    auto rect=exitRect(size);
    box(rect,7,hovered==Action::exitGround?0x30556c:0x102336,.95);
    text(@"Return    Esc",NSMidX(rect),NSMidY(rect),13,white,.5);
    text(a.selected>=5 && a.selected<=8?@"Giant planet  /  illustrative solid proxy only":
        @"Illustrative terrain  /  solid surface",28,52,15,white);
    text(@"Drag to orbit     Scroll to zoom     Shift-drag to lift     C to recenter",28,26,12,cyan);
}
} // namespace viewer::landscape
