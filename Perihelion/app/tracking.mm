#include "tracking.hpp"
#include "fleet.hpp"
#include "drawing.hpp"
#include "lunar.hpp"
#include "world.hpp"
#include "flight_map.hpp"
#include "earth.hpp"

#include <numbers>

namespace viewer::tracking {
using namespace drawing;
namespace {
using lunarView::earth;
using lunarView::moon;
using lunarView::unit;
constexpr int pair=10,probe=11,booster=12;
constexpr double au=solar::auMeters,pi=std::numbers::pi;
constexpr Color mint=0x70edbe;

int body(Action action) {
    if (action==Action::moon) return moon;
    if (action==Action::spacecraft || action==Action::mapCraft) return probe;
    if (action==Action::mapBooster) return booster;
    if (action==Action::mapStation) return stationId;
    if (action>=Action::primary && action<=Action::ninth) return int(action)-int(Action::primary);
    return -1;
}
int base(const Atlas& a) { return a.flightMap || a.local()?earth:a.lunar?pair:0; }
bool available(const Atlas& a,int id) {
    if (id==probe) return a.flightMap || a.time.run().inFlight();
    if (id==booster) return a.flightMap && a.recoveryStage();
    if (id==stationId) return !a.stationJoined() && a.stationState().has_value();
    return true;
}
Vec3 point(const Atlas& a,int id) {
    if (id==pair) return lunarView::center(a.mapBodies()).position;
    if (id==stationId) {
        // A rewind may cross deployment before the next tracking update.
        const auto target=a.stationState();
        return a.mapBodies()[earth].position+(target?target->position:Vec3{});
    }
    if (id==probe || id==booster) {
        const auto home=a.mapBodies()[earth].position;
        if (a.flightMap)
            return home+(id==booster && a.recoveryStage()?flightMap::booster(a):flightMap::vehicle(a)).position;
        return home+(a.time.run().inFlight()?a.time.displayCraft().position:Vec3{});
    }
    return a.mapBodies()[id].position;
}
bool station(const Atlas& a) { return (a.flightMap && a.flyingView()) || (!a.atCenter() && !a.editing()); }

void select(Atlas& a,int id) {
    if (a.flightMap) { a.flightSelection=id; return; }
    a.selected=id>=probe?earth:id;
    a.craftView=false;
    a.lunar=id==moon || (a.lunar && a.selected==earth);
    if (!a.lunar) a.relativeToEarth=false;
    if (a.lunar || id>4) a.inner=false;
    a.sunFacing=false;
}

void start(Atlas& a,int target,Camera finish,int previous,Vec3 pan) {
    auto& t=a.mapTracking();
    t.from=previous;
    t.pan=pan;
    t.target=target;
    t.start=a.mapCamera();
    t.finish=finish;
    t.elapsed=0;
    t.duration=std::clamp(.65+.09*std::abs(std::log(finish.distance/a.mapCamera().distance)),.65,1.8);
    const double span=norm(point(a,previous)+pan-point(a,target));
    t.peak=span>std::max(a.mapCamera().distance,finish.distance)*.7?3*span:0;
    if (t.peak) t.duration=1.8;
    advance(a,std::chrono::nanoseconds{});
}

// Converting between the saved reference points changes no absolute camera
// coordinates. A pan remains relative to the body it was following.
int detach(Atlas& a,Vec3& pan) {
    interrupt(a);
    auto& t=a.mapTracking();
    const int old=t.target<0?base(a):t.target;
    pan=a.mapCamera().offset-t.anchor;
    if (a.sunFacing && !a.flightMap) {
        const auto sun=point(a,0)-point(a,pair);
        a.mapCamera().azimuth+=std::atan2(-sun.x,sun.y);
        a.mapCamera().elevation+=std::atan2(-sun.z,std::hypot(sun.x,sun.y));
        a.mapCamera().orbit(0,0);
    }
    return old;
}
} // namespace

Vec3 origin(const Atlas& a) {
    const auto& t=a.mapTracking();
    if (t.target<0) return point(a,base(a));
    if (!t.duration) return point(a,t.target)-t.anchor;
    const auto src=point(a,t.from)+t.pan,dst=point(a,t.target);
    return (dst+(1-t.blend)*(src-dst))-a.mapCamera().offset;
}

void interrupt(Atlas& a) {
    auto& t=a.mapTracking();
    if (!t.duration) return;
    a.mapCamera().offset=a.mapCamera().offset+(origin(a)-point(a,base(a)));
    t.duration=0;
    t.anchor=point(a,t.target)-point(a,base(a));
}

void zoom(Atlas& a,double change) {
    if (!a.draft && !a.plan) interrupt(a);
    auto& camera=a.mapCamera();
    // A globe occupies real metres. Dolly by a fraction of the clearance
    // above its surface instead of crossing the sphere, clamping the glyph
    // size or switching to a different projection mid-gesture.
    const auto center=(a.draft || a.plan?point(a,earth):origin(a))+camera.offset;
    const auto forward=a.projection(NSMakeSize(800,540)).forward;
    double floor=0;
    // The Earth-Moon barycentre lies inside Earth but is not its centre.
    // Account for that offset and a freely panned look-at point exactly.
    for (int id=0;id<pair;++id) {
        const auto d=center-point(a,id);
        const auto r=world::radius(id);
        if (dot(d,d)>=r*r) continue;
        const double along=dot(d,forward);
        floor=along+std::sqrt(along*along+r*r-dot(d,d));
        break;
    }
    camera.distance=std::clamp(floor+(camera.distance-floor)*std::exp(std::clamp(change,-2.,2.)),
                               10.+floor,Camera::maxDistance);
}

bool focus(Atlas& a,Action action) {
    const int id=body(action);
    if (id<0 || !station(a) || !available(a,id)) return false;
    Vec3 pan;
    const int old=detach(a,pan);
    select(a,id);
    if (!a.flightMap && (id==earth || id==moon || id>=probe)) { a.lunar=true; a.inner=false; }
    auto dest=a.mapCamera();
    dest.offset={};
    if (id==earth) {
        // Coming inward from the planets, reveal the lunar system first.
        // Clicking Earth from an orbit must never back out to lunar scale.
        dest.distance=dest.distance>4e9?2.23e9:4.9*solar::earthRadius;
    } else if (id>=probe) {
        const auto radius=norm(point(a,id)-point(a,earth));
        dest.distance=std::clamp(.65*(radius-solar::earthRadius),2000.,2.5e7);
        // The first station focus keeps Earth and the orbital path in view.
        // Tighten to the actual separation once a chaser comes alongside.
        if (id==stationId) dest.distance=7.6*radius;
        if (id==stationId && available(a,probe)) {
            // In the final approach frame both vehicles at their real separation.
            const auto separation=norm(point(a,probe)-point(a,id));
            dest.distance=std::min(dest.distance,std::max(80.,6.*separation));
        }
        // Approach from above the selected vehicle, never through Earth.
        const auto up=unit(point(a,id)-point(a,earth));
        dest.azimuth=std::atan2(up.x,-up.y);
        dest.elevation=std::asin(std::clamp(up.z,-1.,1.));
        if (id==stationId && dest.distance>4*radius) dest.elevation=.84;
    } else dest.distance=8.*world::radius(id);
    start(a,id,dest,old,pan);
    return true;
}

bool control(Atlas& a,Action action) {
    if (!station(a)) return false;
    if (action==Action::zoomIn || action==Action::zoomOut) {
        zoom(a,action==Action::zoomIn?-.17:.17);
        return true;
    }
    const int id=body(action);
    if (id>=0 && action!=Action::spacecraft) {
        if (!available(a,id)) return false;
        Vec3 pan;
        const auto old=detach(a,pan);
        select(a,id);
        auto& t=a.mapTracking();
        t.target=old;
        t.anchor=point(a,old)-point(a,base(a));
        a.mapCamera().offset=t.anchor+pan;
        return true;
    }
    if (a.flightMap) {
        if (action==Action::labels) { a.flightTracking.labels=!a.flightTracking.labels; return true; }
        if (action==Action::trails) { a.flightGuides=!a.flightGuides; return true; }
        if (action==Action::spacecraft)
            return focus(a,a.pilotingBooster()?Action::mapBooster:Action::mapCraft);
        if (action!=Action::inner && action!=Action::full && action!=Action::lunar &&
            action!=Action::fit && action!=Action::resetView) return false;
        Vec3 pan;
        const int old=detach(a,pan);
        auto dest=a.flightCamera;
        int target=earth;
        if (action==Action::inner || action==Action::full) {
            target=0;
            dest.distance=(action==Action::full?113.:6.05)*au;
            dest.azimuth=-.24; dest.elevation=.41; dest.roll=.04;
        } else if (action==Action::lunar) {
            target=pair;
            dest.distance=2.23e9;
        } else {
            const auto v=flightMap::vehicle(a);
            dest={1.13,.37,0,4.9*std::max(norm(v.position),solar::earthRadius*1.1)};
        }
        dest.offset={};
        a.flightSelection=target==pair?earth:target;
        start(a,target,dest,old,pan);
        return true;
    }
    if (action!=Action::lunar && action!=Action::inner && action!=Action::full && action!=Action::fit)
        return false;
    if (a.craftView && action==Action::fit) return false;
    Vec3 pan;
    const auto old=detach(a,pan);
    const auto pose=a.camera;
    a.perform(action);
    const auto dest=a.camera;
    a.camera=pose;
    start(a,base(a),dest,old,pan);
    return true;
}

bool advance(Atlas& a,std::chrono::nanoseconds elapsed) {
    if (!station(a)) return false;
    auto& t=a.mapTracking();
    if (a.flightMap && a.flightSelection==stationId && !available(a,stationId))
        a.flightSelection=a.stationJoined()?probe:earth;
    if ((t.target==stationId || t.from==stationId) && a.stationJoined() && available(a,probe)) {
        // Keep the camera on the joined assembly after capture.
        if (t.target==stationId) t.target=probe;
        if (t.from==stationId) t.from=probe;
    }
    if (!available(a,t.target) || (t.duration && !available(a,t.from))) {
        // Retiring a target must not leave the camera inside the Earth.
        const auto labels=t.labels;
        t={}; t.labels=labels;
        t.target=earth;
        t.anchor=point(a,earth)-point(a,base(a));
        a.mapCamera().offset=t.anchor;
        a.mapCamera().distance=4.9*solar::earthRadius;
        if (a.flightMap) a.flightSelection=earth;
        return true;
    }
    if (t.target<0) {
        // Existing files already carry the full reference-frame offset.
        // Reattach a centered body, leaving deliberately panned views alone.
        if (norm(a.mapCamera().offset)>1) for (int id=0;id<=stationId;++id) {
            if (!available(a,id)) continue;
            const auto delta=point(a,id)-point(a,base(a));
            if (norm(delta-a.mapCamera().offset)>.01) continue;
            t.target=id;
            t.anchor=delta;
            break;
        }
        return false;
    }
    if (!t.duration) {
        const auto anchor=point(a,t.target)-point(a,base(a));
        if (anchor==t.anchor) return false;
        a.mapCamera().offset=anchor+(a.mapCamera().offset-t.anchor);
        t.anchor=anchor;
        return true;
    }
    t.elapsed+=std::chrono::duration<double>(elapsed).count();
    const auto u=std::clamp(t.elapsed/t.duration,0.,1.);
    const double s=u*u*(3-2*u);
    auto turn=[&](double x,double y){ return x+s*std::remainder(y-x,2*pi); };
    auto& c=a.mapCamera();
    c.azimuth=turn(t.start.azimuth,t.finish.azimuth);
    c.elevation=std::lerp(t.start.elevation,t.finish.elevation,s);
    c.roll=turn(t.start.roll,t.finish.roll);
    const auto source=point(a,t.from)+t.pan,dest=point(a,t.target);
    const double d0=t.start.distance,d1=t.finish.distance;
    // Move the center in projected space. Linear interpolation in metres
    // would send a planet offscreen during a multi-decade logarithmic zoom.
    auto leg=[&](double x,double y,double k) {
        c.distance=std::exp(std::lerp(std::log(x),std::log(y),k));
        c.distance=std::clamp(c.distance,10.,Camera::maxDistance);
        return x>=y?1-(1-k)*c.distance/x:k*c.distance/y;
    };
    if (!t.peak) t.blend=leg(d0,d1,s);
    else {
        const auto f=u<.5?2*u:2*u-1;
        const auto k=f*f*(3-2*f);
        t.blend=u<.5?.5*leg(d0,t.peak,k):.5+.5*leg(t.peak,d1,k);
    }
    c.offset=dest+(1-t.blend)*(source-dest)-point(a,base(a));
    if (u==1) {
        t.duration=0;
        c=t.finish;
        t.anchor=dest-point(a,base(a));
        c.offset=t.anchor;
    }
    return true;
}

namespace {
constexpr Color colors[]{0xffbf69,0xbfbab7,0xf5c78b,cyan,0xff8b65,0xe9a583,
                         0xf4de9b,0x6ee5d8,0x82a8ff,0xe6e1d7,mint,mint,0xff9876,stationColor};
constexpr double sizes[]{14,4.5,6.5,7,5.5,11,9,7.5,7.5,4};
struct Marker {
    int id;
    Pixel p;
    double r;
    NSRect label{};
    bool near=false,labelOnly=false;
};
NSRect bounds(const Atlas&,NSSize size) {
    const double left=0;
    return NSMakeRect(left,0,size.width-left,size.height);
}
Action action(int i) {
    if (i==stationId) return Action::mapStation;
    return i==booster?Action::mapBooster:i==probe?Action::mapCraft:i==moon?Action::moon:follow(i+1);
}
NSString* name(const Atlas& a,int i) {
    if (i==stationId) return @"Station";
    if (i==booster) return @"Booster";
    if (i==probe) {
        if (!a.flightMap) return fleet::activeName(a);
        if (a.plane) return @"Aircraft";
        if (a.entry) return @"Capsule";
        if (a.followedPiece()) return @"Debris";
        if (a.orbitalPilot() && a.orbital->pilot.dock.joined) return @"Assembly";
        if (a.orbitalPilot() && (a.shipId || !a.fleet.empty())) return fleet::activeName(a);
        if (a.recoveryStage()) return @"Upper stage";
        return a.ascent?@"Launcher":a.ground?@"Hopper":@"Spacecraft";
    }
    return [NSString stringWithUTF8String:solar::initial[i].name];
}
int selected(const Atlas& a) { return a.flightMap?a.flightSelection:a.selected; }

std::vector<Marker> layout(const Atlas& a,const View& v,NSSize size) {
    const auto box=bounds(a,size);
    const auto& b=a.mapBodies();
    const double scale=std::clamp(10*au/a.mapCamera().distance,.60,1.);
    const auto primary=v.project(b[earth].position);
    const double lunarSpan=norm(b[moon].position-b[earth].position);
    std::vector<NSRect> occupied{
        NSMakeRect(0,size.height-(a.flightMap?81:72),size.width,81),
        NSMakeRect(0,0,size.width,a.flightMap?(a.station?143:104):142)
    };
    if (a.plan || a.draft || (!a.flightMap && a.mapPanel))
        occupied.push_back(NSMakeRect(0,0,270,size.height));
    std::vector<Marker> marks;
    for (int i=0;i<=stationId;++i) {
        if ((a.draft || a.plan) && i>=probe) continue;
        if (i==pair || !available(a,i)) continue;
        const auto p=v.project(point(a,i));
        if (i==moon && primary.depth>0 && v.focal*lunarSpan/primary.depth<13) continue;
        if (i>=probe && p.depth<.25) continue;
        if (i>=probe && i!=stationId && !a.flightMap && v.focal*solar::earthRadius/p.depth<4.) continue;
        // At planetary scale the station and Earth share one pixel. Keep
        // the label selectable without covering the planet's hit target.
        const bool labelOnly=i==stationId && v.focal*solar::earthRadius/p.depth<1.;
        double r=std::clamp(v.focal*solar::earthRadius/std::max(1.,p.depth),3.,6.);
        bool near=false;
        if (i<pair) {
            const double radius=world::radius(i);
            if (p.depth<=-radius) continue;
            const double z=std::max(1.,p.depth);
            // Give distant worlds a selectable point. Once resolved, their
            // apparent size follows the tangent cone without a size cap.
            double minimum=sizes[i]*scale;
            if (i==earth) minimum=std::clamp(v.focal*6.2e7/z,minimum,40.);
            if (i==moon) minimum=std::clamp(v.focal*1.88e7/z,minimum,15.);
            if (i==0 && a.mapCamera().distance<.05*au) minimum=5;
            r=std::max(minimum,v.focal*radius/std::sqrt(std::max(1.,z*z-radius*radius)));
            near=z<2.8*radius;
            if (near && norm(b[i].position-v.eye)>5.*radius) continue;
        }
        if (!near && !NSPointInRect({p.x,p.y},NSInsetRect(box,-r,-r))) continue;
        marks.push_back({i,p,r,{},near,labelOnly});
        if (!near && r<120) occupied.push_back(NSMakeRect(p.x-r-2,p.y-r-2,2*r+4,2*r+4));
    }
    std::stable_partition(marks.begin(),marks.end(),[&](auto& m){return m.id==selected(a) || m.id>=probe;});
    const bool lunarScale=(a.flightMap || a.lunar) && a.mapCamera().distance>7e8 && a.mapCamera().distance<3e9;
    if (lunarScale) std::stable_partition(marks.begin(),marks.end(),
        [](const auto& m){return m.id==earth || m.id==moon;});
    if (a.mapTracking().labels) for (auto& m:marks) {
        if (m.near || ((a.draft || a.plan) && m.id==earth)) continue;
        const auto [x,y,z]=m.p;
        if (lunarScale && (m.id==earth || m.id==moon)) {
            const auto l=lunarView::layout(a,v,size);
            m.label=m.id==moon?l.moonLabel:l.earthLabel;
            occupied.push_back(m.label);
            continue;
        }
        const double half=m.id>=probe?47:m.id==earth || m.id==moon || !m.id?27:36;
        for (auto offset:{NSPoint{0,-m.r-18},NSPoint{0,m.r+18},
                          NSPoint{m.r+half+7,0},NSPoint{-m.r-half-7,0},
                          NSPoint{half+58.,-31.},NSPoint{half+58.,31.},
                          NSPoint{-half-58.,-31.},NSPoint{-half-58.,31.},
                          NSPoint{0,64.},NSPoint{0,-64.}}) {
            const auto r=NSMakeRect(x+offset.x-half,y+offset.y-10,half*2,20);
            if (!NSContainsRect(box,r) || std::any_of(occupied.begin(),occupied.end(),
                [&](NSRect other){return bool(NSIntersectsRect(other,r));})) continue;
            occupied.push_back(r);
            m.label=r;
            break;
        }
        if (m.id>=probe && NSIsEmptyRect(m.label)) {
            const auto labelX=std::clamp(x,NSMinX(box)+half,NSMaxX(box)-half);
            const auto labelY=std::clamp(y+(m.id==probe?28:-28),NSMinY(box)+18,NSMaxY(box)-18);
            m.label=NSMakeRect(labelX-half,labelY-10,half*2,20);
        }
    }
    std::sort(marks.begin(),marks.end(),[](auto& a,auto& b){
        if ((a.id>=probe)!=(b.id>=probe)) return a.id<probe;
        return a.p.depth>b.p.depth;
    });
    return marks;
}

// Intersect the actual sphere in eye space. Only sample the visible frame,
// even when the horizon extends many screen widths beyond the window.
void planet(const View& v,const Marker& m,Vec3 center,Vec3 sun,NSRect viewport,double time) {
    const double r=world::radius(m.id);
    // Exact tangent extents along the camera axes let the halo fit even
    // off-center. Intersect with the viewport before sizing the pixel buffer.
    const Vec3 delta=center-v.eye;
    const double outer=r*(m.id==earth?1.064:1.002);
    const auto z=m.p.depth;
    NSRect rect=viewport;
    if (z>outer) {
        auto extent=[&](double axis,double center) {
            const double k=v.focal/(z*z-outer*outer);
            const double half=k*outer*std::sqrt(axis*axis+z*z-outer*outer)+1;
            return std::pair{center+k*axis*z-half,2*half};
        };
        auto [x,width]=extent(dot(delta,v.right),v.cx);
        auto [y,height]=extent(dot(delta,v.up),v.cy);
        rect=NSIntersectionRect(viewport,NSMakeRect(x,y,width,height));
    }
    if (NSIsEmptyRect(rect)) return;
    const double sample=std::min(1.45,1024./std::max(NSWidth(rect),NSHeight(rect)));
    const int w=std::max(1,int(sample*NSWidth(rect))),h=std::max(1,int(sample*NSHeight(rect)));
    // A planet-centred view can stay completely still as the entire
    // system moves in ICRF. Cache just that image, never its trajectory.
    struct Last {
        int id=-1;
        Vec3 delta{},sun{};
        View v{};
        NSRect rect{};
        CGImageRef image=nullptr;
        ~Last() { if (image) CGImageRelease(image); }
    };
    static thread_local Last last;
    if (last.image && last.id==m.id && last.v.right==v.right && last.v.up==v.up &&
        last.v.focal==v.focal && last.v.cx==v.cx && last.v.cy==v.cy &&
        norm(last.delta-delta)<.001 && norm(last.sun-sun)<.00025 &&
        std::abs(NSWidth(last.rect)-NSWidth(rect))<.001 && std::abs(NSHeight(last.rect)-NSHeight(rect))<.001) {
        CGContextDrawImage(context(),rect,last.image);
        return;
    }
    static thread_local std::vector<unsigned char> data;
    data.assign(4*w*h,0);
    // Rotate the sampling axes once per frame instead of rotating every
    // texture lookup. Project the markers in inertial coordinates as usual.
    auto rotatedView=v;
    if (m.id==earth) {
        auto body=[&](Vec3 p){return solar::earth::rotate(p,-time);};
        rotatedView.eye=body(v.eye-center);
        rotatedView.right=body(v.right);
        rotatedView.up=body(v.up);
        rotatedView.forward=body(v.forward);
        center={};
        sun=body(sun);
    }
    shadeMap(rotatedView,m.id,center,sun,r,{NSMinX(rect),NSMaxY(rect),NSWidth(rect),NSHeight(rect),data.data(),w,h});
    auto rgb=CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
    auto bitmap=CGBitmapContextCreate(data.data(),w,h,8,4*w,rgb,kCGImageAlphaPremultipliedLast);
    auto image=CGBitmapContextCreateImage(bitmap);
    CGContextDrawImage(context(),rect,image);
    if (m.r>=80.) {
        if (last.image) CGImageRelease(last.image);
        last.image=CGImageRetain(image);
        last.id=m.id;
        last.v=v;
        last.sun=sun;
        last.delta=delta;
        last.rect=rect;
    }
    CGImageRelease(image);
    CGContextRelease(bitmap);
    CGColorSpaceRelease(rgb);
}

void orbit(const View& v,Vec3 origin,Vec3 r,Vec3 speed,double mu,Color c) {
    lunarView::Ellipse e(r,speed,mu);
    if (!e.bound()) return;
    const auto g=context();
    bool connected=false;
    CGContextBeginPath(g);
    for (int k=0;k<=256;++k) {
        const auto t=2*pi*k/256;
        const auto p=v.project(origin+e.point(std::cos(t),std::sin(t)));
        if (p.depth<1.e5) { connected=false; continue; }
        if (connected) CGContextAddLineToPoint(g,p.x,p.y);
        else CGContextMoveToPoint(g,p.x,p.y);
        connected=true;
    }
    CGContextSetStrokeColorWithColor(g,ink(c,.72).CGColor);
    CGContextSetLineWidth(g,1.3);
    CGContextStrokePath(g);
}
} // namespace

void draw(const Atlas& a,const View& v,NSSize size) {
    const auto& b=a.mapBodies();
    const auto& home=b[earth];
    const auto g=context();
    const auto boxRect=bounds(a,size);
    CGContextSaveGState(g);
    CGContextClipToRect(g,boxRect);
    const auto marks=layout(a,v,size);
    const bool guides=a.flightMap?a.flightGuides:a.guides;
    if (guides) {
        const auto r=b[moon].position-home.position;
        const auto depth=v.project(home.position).depth;
        if (depth>0 && v.focal*norm(r)/depth>10) {
            CGContextSaveGState(g);
            CGContextSetAlpha(g,std::clamp((v.focal*norm(r)/depth-10)/22.,0.,1.));
            orbit(v,home.position,r,b[moon].velocity-home.velocity,home.mu+b[moon].mu,cyan);
            CGContextRestoreGState(g);
        }
    }
    const auto pairLayout=lunarView::layout(a,v,size);
    for (const auto& m:marks) {
        if (m.id>=probe) continue;
        const auto [x,y,z]=m.p;
        const auto r=m.r;
        const auto c=colors[m.id];
        const bool fade=m.id==earth && !m.near && pairLayout.behind &&
            v.focal*norm(home.position-b[moon].position)/z>13;
        if (fade) { CGContextSaveGState(g); CGContextSetAlpha(g,pairLayout.earthOpacity); CGContextBeginTransparencyLayer(g,nullptr); }
        // The large Earth draws its own Sun-facing halo. Fade the finder
        // circle and isotropic marker glow as real limb shading takes over.
        const double finder=m.id==earth?std::clamp((132.-r)/80.,0.,1.):1.;
        if (!m.near && finder>0)
            glow(x,y,r*(m.id?(r>16?1.8:3.5):5),c,finder*(m.id?(r>16?.21:.35):.68));
        const double radius=world::radius(m.id);
        const auto real=v.focal*radius/std::sqrt(std::max(1.,z*z-radius*radius));
        if (m.near || (r>16 && real>=r-.01))
            planet(v,m,b[m.id].position,m.id?unit(b[0].position-b[m.id].position):Vec3{},boxRect,flightMap::earthTime(a));
        else if (m.id==earth || m.id==moon) {
            drawBody(v,{m.p,r*z/v.focal,r,0,m.id==earth?Surface::earth:Surface::moon,
                        unit(b[0].position-b[m.id].position)},b[m.id].position,size);
        } else {
            dotAt(x,y,r,c,1);
            if (!m.id) glow(x,y,1.6*r,0xfff9cd,1);
            else {
                CGContextSaveGState(g);
                CGContextBeginPath(g);
                CGContextAddEllipseInRect(g,CGRectMake(x-r,y-r,2*r,2*r));
                CGContextClip(g);
                glow(x-.4*r,y+.45*r,1.3*r,white,.66);
                glow(x+.6*r,y-.5*r,1.5*r,sky,.85);
                CGContextRestoreGState(g);
            }
        }
        if (!m.near && finder>0 && (m.id==selected(a) || m.id==a.mapTracking().target)) {
            const double ring=r+5;
            CGContextSetStrokeColorWithColor(g,ink(c,.84*finder).CGColor);
            CGContextSetLineWidth(g,1.25);
            CGContextStrokeEllipseInRect(g,CGRectMake(x-ring,y-ring,2*ring,2*ring));
        }
        if (fade) { CGContextEndTransparencyLayer(g); CGContextRestoreGState(g); }
    }
    const bool paths=guides && !a.draft && !a.plan &&
                     (a.flightMap || a.time.run().inFlight() || available(a,stationId));
    if (paths || !a.fleet.empty()) {
        std::vector<NSRect> occupied;
        for (auto& m:marks) {
            if (!NSIsEmptyRect(m.label)) occupied.push_back(NSInsetRect(m.label,-4,-4));
            if (m.id>=probe) occupied.push_back(NSMakeRect(m.p.x-10,m.p.y-10,20,20));
        }
        fleet::markers(a,v,size,occupied);
        if (paths) flightMap::paths(a,v,size,std::move(occupied));
    }
    for (const auto& m:marks) if (m.id>=probe && !m.labelOnly) {
        const auto [x,y,z]=m.p;
        const auto c=colors[m.id];
        glow(x,y,3.2*m.r,c,.52);
        if (m.id==stationId) {
            // The two wings stay visible even when the chaser covers the hub.
            for (double dx:{-11.,6.}) box(NSMakeRect(x+dx,y-4,5,8),1,c,1);
            line(x-7,y,x+7,y,c,1,1.5);
        }
        dotAt(x,y,m.r+1,sky,1);
        dotAt(x,y,m.r-.5,c,1);
        dotAt(x,y,m.r*.33,white,1);
    }
    for (auto m:marks) if (!NSIsEmptyRect(m.label)) {
        const double x=NSMidX(m.label),y=NSMidY(m.label),dx=x-m.p.x,dy=y-m.p.y;
        const double f=(m.r+2)/std::max(1.,std::hypot(dx,dy));
        const auto c=colors[m.id];
        line(m.p.x+dx*f,m.p.y+dy*f,x,y,c,.65);
        box(m.label,6,sky,.88);
        const bool active=m.id>=probe || m.id==selected(a) || m.id==a.mapTracking().target;
        text(name(a,m.id),x,y,active?13:12,active?c:white,.5,false,0,active);
    }
    CGContextRestoreGState(g);
}

Action pick(const Atlas& a,const View& v,NSSize size,NSPoint p) {
    if (!NSPointInRect(p,bounds(a,size))) return Action::none;
    const auto marks=layout(a,v,size);
    Action best=Action::none;
    double nearest=1e9;
    // At rendezvous the pick radii can overlap. Select the nearer marker
    // on screen and leave both labels independently clickable.
    for (auto m:marks) {
        if (NSPointInRect(p,m.label)) return action(m.id);
        if (m.id<probe || m.labelOnly) continue;
        const auto d=std::hypot(p.x-m.p.x,p.y-m.p.y);
        if (d<=m.r+3. && d<nearest) { best=action(m.id); nearest=d; }
    }
    if (best!=Action::none) return best;
    for (auto m:marks) {
        if (m.id>=probe) continue;
        const auto d=std::hypot(p.x-m.p.x,p.y-m.p.y);
        if (m.id==moon && d<=m.r && !m.near) return Action::moon;
        if (m.near) {
            const auto v0=point(a,m.id)-v.eye;
            const auto ray=v.ray(p.x,p.y);
            const double along=dot(v0,ray);
            if (along>0 && norm(v0-along*ray)<=world::radius(m.id)) best=action(m.id);
        } else if (d<=std::max(15.,m.r) && d<nearest) { best=action(m.id); nearest=d; }
    }
    return best;
}
} // namespace viewer::tracking
