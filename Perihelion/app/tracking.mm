#include "tracking.hpp"
#include "drawing.hpp"
#include "lunar.hpp"
#include "world.hpp"

#include <numbers>

namespace viewer::tracking {
using namespace drawing;
namespace {
using lunarView::earth;
using lunarView::moon;
using lunarView::unit;
constexpr int pair=10,probe=11;
constexpr double au=solar::auMeters,pi=std::numbers::pi;
constexpr Color mint=0x70edbe;

int body(Action action) {
    if (action==Action::moon) return moon;
    if (action==Action::spacecraft) return probe;
    if (action>=Action::primary && action<=Action::ninth) return int(action)-int(Action::primary);
    return -1;
}
int base(const Atlas& a) { return a.local()?earth:a.lunar?pair:0; }
Vec3 point(const Atlas& a,int id) {
    if (id==pair) return lunarView::center(a.bodies()).position;
    if (id==probe) return a.bodies()[earth].position+
        (a.time.run().inFlight()?a.time.displayCraft().position:Vec3{});
    return a.bodies()[id].position;
}
bool station(const Atlas& a) { return !a.atCenter() && !a.editing(); }

void select(Atlas& a,int id) {
    a.selected=id==probe?earth:id;
    a.craftView=false;
    a.lunar=id==moon || (a.lunar && a.selected==earth);
    if (!a.lunar) a.relativeToEarth=false;
    if (a.lunar || id>4) a.inner=false;
    a.sunFacing=false;
}

void start(Atlas& a,int target,Camera finish,int previous,Vec3 pan) {
    auto& t=a.tracking;
    t.from=previous;
    t.pan=pan;
    t.target=target;
    t.start=a.camera;
    t.finish=finish;
    t.elapsed=0;
    t.duration=std::clamp(.65+.09*std::abs(std::log(finish.distance/a.camera.distance)),.65,1.8);
    const double span=norm(point(a,previous)+pan-point(a,target));
    t.peak=span>std::max(a.camera.distance,finish.distance)*.7?3*span:0;
    if (t.peak) t.duration=1.8;
    advance(a,std::chrono::nanoseconds{});
}

// Converting between the saved reference points changes no absolute camera
// coordinates. A pan remains relative to the body it was following.
int detach(Atlas& a,Vec3& pan) {
    interrupt(a);
    auto& t=a.tracking;
    const int old=a.craftView?earth:t.target<0?base(a):t.target;
    pan=a.camera.offset-(a.craftView?Vec3{}:t.anchor);
    if (a.sunFacing) {
        const auto sun=point(a,0)-point(a,pair);
        a.camera.azimuth+=std::atan2(-sun.x,sun.y);
        a.camera.elevation+=std::atan2(-sun.z,std::hypot(sun.x,sun.y));
        a.camera.orbit(0,0);
    }
    return old;
}
} // namespace

Vec3 origin(const Atlas& a) {
    const auto& t=a.tracking;
    if (t.target<0) return point(a,base(a));
    if (!t.duration) return point(a,t.target)-t.anchor;
    const auto src=point(a,t.from)+t.pan,dst=point(a,t.target);
    return (dst+(1-t.blend)*(src-dst))-a.camera.offset;
}

void interrupt(Atlas& a) {
    auto& t=a.tracking;
    if (!t.duration) return;
    a.camera.offset=a.camera.offset+(origin(a)-point(a,base(a)));
    t.duration=0;
    t.anchor=point(a,t.target)-point(a,base(a));
}

bool focus(Atlas& a,Action action) {
    const int id=body(action);
    if (id<0 || !station(a) || (id==probe && !a.time.run().inFlight())) return false;
    Vec3 pan;
    const int old=detach(a,pan);
    select(a,id);
    if (id==earth || id==moon || id==probe) { a.lunar=true; a.inner=false; }
    auto dest=a.camera;
    dest.offset={};
    // At Earth the first visit frames the Moon's full orbit. A second
    // double-click resolves low orbits. Other bodies fit their own sphere.
    dest.distance=id==earth && (old!=earth || a.camera.distance>4e9)?2.23e9:
                  id==probe?3.4e7:std::max(2e7,8.0*world::radius(id));
    start(a,id,dest,old,pan);
    return true;
}

bool control(Atlas& a,Action action) {
    if (!station(a)) return false;
    const int id=body(action);
    if (id>=0 && id!=probe) {
        Vec3 pan;
        const auto old=detach(a,pan);
        select(a,id);
        auto& t=a.tracking;
        t.target=old;
        t.anchor=point(a,old)-point(a,base(a));
        a.camera.offset=t.anchor+pan;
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
    auto& t=a.tracking;
    if (a.craftView) {
        if (a.camera.distance<2.8e8) return false;
        a.craftView=false;
        a.inner=false;
        a.lunar=true;
        t.target=earth;
        t.duration=0;
        t.anchor=point(a,earth)-point(a,pair);
        a.camera.offset=a.camera.offset+t.anchor;
        return true;
    }
    if (t.target<0) {
        // Existing files already carry the full reference-frame offset.
        // Reattach a centered body, leaving deliberately panned views alone.
        if (norm(a.camera.offset)>1) for (int id=0;id<=probe;++id) {
            if (id==probe && !a.time.run().inFlight()) continue;
            const auto delta=point(a,id)-point(a,base(a));
            if (norm(delta-a.camera.offset)>.01) continue;
            t.target=id;
            t.anchor=delta;
            break;
        }
        return false;
    }
    if (!t.duration) {
        const auto anchor=point(a,t.target)-point(a,base(a));
        if (anchor==t.anchor) return false;
        a.camera.offset=anchor+(a.camera.offset-t.anchor);
        t.anchor=anchor;
        return true;
    }
    t.elapsed+=std::chrono::duration<double>(elapsed).count();
    const auto u=std::clamp(t.elapsed/t.duration,0.,1.);
    const double s=u*u*(3-2*u);
    auto turn=[&](double x,double y){ return x+s*std::remainder(y-x,2*pi); };
    auto& c=a.camera;
    c.azimuth=turn(t.start.azimuth,t.finish.azimuth);
    c.elevation=std::lerp(t.start.elevation,t.finish.elevation,s);
    c.roll=turn(t.start.roll,t.finish.roll);
    const auto source=point(a,t.from)+t.pan,dest=point(a,t.target);
    const double d0=t.start.distance,d1=t.finish.distance;
    // Move the center in projected space. Linear interpolation in metres
    // would send a planet offscreen during a multi-decade logarithmic zoom.
    auto leg=[&](double x,double y,double k) {
        c.distance=std::exp(std::lerp(std::log(x),std::log(y),k));
        c.zoom(0);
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
                         0xf4de9b,0x6ee5d8,0x82a8ff,0xe6e1d7,mint,mint};
constexpr double sizes[]{14,4.5,6.5,7,5.5,11,9,7.5,7.5,4};
struct Marker {
    int id;
    Pixel p;
    double r;
    NSRect label{};
};
NSRect bounds(NSSize size) { return NSMakeRect(274,144,size.width-274,size.height-240); }
Action action(int i) { return i==probe?Action::spacecraft:i==moon?Action::moon:follow(i+1); }
NSString* name(int i) {
    return i==probe?@"Spacecraft":[NSString stringWithUTF8String:solar::initial[i].name];
}

std::vector<Marker> layout(const Atlas& a,const View& v,NSSize size) {
    const auto box=bounds(size);
    const auto& b=a.bodies();
    const double scale=std::clamp(10*au/a.camera.distance,.60,1.);
    const auto primary=v.project(b[earth].position);
    const double lunarSpan=norm(b[moon].position-b[earth].position);
    std::vector<NSRect> occupied{
        NSMakeRect(274,size.height-133,size.width-274,37),
        NSMakeRect(274,144,size.width-274,43)
    };
    std::vector<Marker> marks;
    for (int i=0;i<=probe;++i) {
        if (i==pair || (i==probe && !a.time.run().inFlight())) continue;
        const auto p=v.project(point(a,i));
        if (p.depth<1e5) continue;
        if (i==moon && primary.depth>0 && v.focal*lunarSpan/primary.depth<13) continue;
        if (i==probe && v.focal*norm(a.time.displayCraft().position)/p.depth<5) continue;
        double r=5;
        if (i!=probe) {
            double minimum=sizes[i]*scale;
            if (i==earth) minimum=std::clamp(v.focal*6.2e7/p.depth,minimum,40.);
            if (i==moon) minimum=std::clamp(v.focal*1.88e7/p.depth,minimum,15.);
            if (i==0 && a.camera.distance<.05*au) minimum=5;
            r=std::clamp(world::radius(i)*v.focal/p.depth,minimum,std::max(40.,box.size.height*.45));
        }
        if (r<18 && !NSPointInRect({p.x,p.y},box)) continue;
        if (!NSPointInRect({p.x,p.y},NSInsetRect(box,-r,-r))) continue;
        marks.push_back({i,p,r});
        occupied.push_back(NSMakeRect(p.x-r-2,p.y-r-2,2*r+4,2*r+4));
    }
    // Give the selected object first choice of a readable annotation.
    std::stable_partition(marks.begin(),marks.end(),[&](auto& m){return m.id==a.selected;});
    const auto l=lunarView::layout(a,v,size);
    if (a.tracking.labels) for (auto& m:marks) {
        const auto [x,y,z]=m.p;
        if (a.lunar && a.camera.distance>7e8 && a.camera.distance<3e9 && (m.id==earth || m.id==moon)) {
            m.label=m.id==moon?l.moonLabel:l.earthLabel;
            occupied.push_back(m.label);
            continue;
        }
        const double half=m.id==probe?46:m.id==earth || m.id==moon || !m.id?27:36;
        for (auto offset:{NSPoint{0,-m.r-18},NSPoint{0,m.r+18},
                          NSPoint{m.r+half+7,0},NSPoint{-m.r-half-7,0}}) {
            const auto r=NSMakeRect(x+offset.x-half,y+offset.y-10,half*2,20);
            if (!NSContainsRect(box,r) || std::any_of(occupied.begin(),occupied.end(),
                [&](NSRect other){return bool(NSIntersectsRect(other,r));})) continue;
            occupied.push_back(r);
            m.label=r;
            break;
        }
    }
    std::sort(marks.begin(),marks.end(),[](auto& a,auto& b){
        if (a.id==probe || b.id==probe) return a.id!=probe;
        return a.p.depth>b.p.depth;
    });
    return marks;
}

// Use the same procedural materials as the terrain. A small angular cache
// keeps noise evaluation out of the per-pixel camera motion loop.
void planet(const View& v,const Marker& m,Vec3 sun) {
    constexpr int width=384,height=192;
    static thread_local std::array<std::vector<Color>,9> cache;
    auto& map=cache[m.id];
    if (map.empty()) {
        map.reserve(width*height);
        for (int j=0;j<height;++j) for (int i=0;i<width;++i) {
            const double lon=pi*(2*(i+.5)/width-1),lat=pi*((j+.5)/height-.5);
            map.push_back(world::mapColor(m.id,{std::cos(lat)*std::cos(lon),
                                               std::cos(lat)*std::sin(lon),std::sin(lat)}));
        }
    }
    const int side=std::clamp(int(2.5*m.r),32,432);
    std::vector<unsigned char> data(4*side*side);
    for (int j=0;j<side;++j) for (int i=0;i<side;++i) {
        const double x=2*(i+.5)/side-1,y=1-2*(j+.5)/side,d=1-x*x-y*y;
        if (d<=0) continue;
        const auto n=x*v.right+y*v.up-std::sqrt(d)*v.forward;
        const int col=std::clamp(int(width*(.5+std::atan2(n.y,n.x)/(2*pi))),0,width-1);
        const int row=std::clamp(int(height*(.5+std::asin(std::clamp(n.z,-1.,1.))/pi)),0,height-1);
        const auto albedo=map[row*width+col];
        const double light=m.id?.23+.91*std::sqrt(std::max(0.,dot(n,sun))):.80+.35*std::sqrt(d);
        auto* pixel=data.data()+4*(j*side+i);
        for (int k=0;k<3;++k) pixel[k]=std::min(255.,light*((albedo>>(16-8*k))&255));
        pixel[3]=255;
    }
    auto rgb=CGColorSpaceCreateDeviceRGB();
    auto bitmap=CGBitmapContextCreate(data.data(),side,side,8,4*side,rgb,kCGImageAlphaPremultipliedLast);
    auto image=CGBitmapContextCreateImage(bitmap);
    CGContextDrawImage(context(),CGRectMake(m.p.x-m.r,m.p.y-m.r,2*m.r,2*m.r),image);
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
    const auto& b=a.bodies();
    const auto& home=b[earth];
    const auto g=context();
    CGContextSaveGState(g);
    CGContextClipToRect(g,bounds(size));
    const auto marks=layout(a,v,size);
    if (a.guides) {
        const auto r=b[moon].position-home.position;
        const auto depth=v.project(home.position).depth;
        if (depth>0 && v.focal*norm(r)/depth>10) {
            CGContextSaveGState(g);
            CGContextSetAlpha(g,std::clamp((v.focal*norm(r)/depth-10)/22.,0.,1.));
            orbit(v,home.position,r,b[moon].velocity-home.velocity,home.mu+b[moon].mu,cyan);
            CGContextRestoreGState(g);
        }
        if (a.time.run().inFlight() && !a.time.run().flight()->landed()) {
            const auto ship=a.time.displayCraft();
            if (depth>0 && v.focal*norm(ship.position)/depth>5)
                orbit(v,home.position,ship.position,ship.velocity,home.mu,mint);
        }
    }
    const auto l=lunarView::layout(a,v,size);
    for (auto m:marks) {
        const auto [x,y,z]=m.p;
        const auto r=m.r;
        const auto c=colors[m.id];
        const bool fade=m.id==earth && l.behind && v.focal*norm(home.position-b[moon].position)/z>13;
        if (fade) { CGContextSaveGState(g); CGContextSetAlpha(g,l.earthOpacity); CGContextBeginTransparencyLayer(g,nullptr); }
        if (m.id==earth || m.id==moon) {
            drawBody(v,{m.p,r*z/v.focal,r,0,m.id==earth?Surface::earth:Surface::moon,
                        unit(b[0].position-b[m.id].position)},b[m.id].position,size);
        } else {
            glow(x,y,r*(m.id?(r>16?1.8:3.5):5),c,m.id?(r>16?.21:.35):.68);
            if (r>16 && m.id!=probe) planet(v,m,m.id?unit(b[0].position-b[m.id].position):Vec3{});
            else {
                dotAt(x,y,r,c,1);
                if (!m.id) glow(x,y,1.6*r,0xfff9cd,1);
                else if (m.id==probe) dotAt(x,y,2,white,1);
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
        }
        if (m.id==a.selected || m.id==a.tracking.target) {
            const double ring=r+5;
            CGContextSetStrokeColorWithColor(g,ink(c,.84).CGColor);
            CGContextSetLineWidth(g,1.25);
            CGContextStrokeEllipseInRect(g,CGRectMake(x-ring,y-ring,2*ring,2*ring));
        }
        if (fade) { CGContextEndTransparencyLayer(g); CGContextRestoreGState(g); }
    }
    for (auto m:marks) if (!NSIsEmptyRect(m.label)) {
        const double x=NSMidX(m.label),y=NSMidY(m.label),dx=x-m.p.x,dy=y-m.p.y;
        const double f=(m.r+2)/std::max(1.,std::hypot(dx,dy));
        const auto c=colors[m.id];
        line(m.p.x+dx*f,m.p.y+dy*f,x,y,c,.65);
        box(m.label,6,sky,.88);
        const bool active=m.id==a.selected || m.id==a.tracking.target;
        text(name(m.id),x,y,active?13:12,active?c:white,.5,false,0,active);
    }
    CGContextRestoreGState(g);
}

Action pick(const Atlas& a,const View& v,NSSize size,NSPoint p) {
    if (!NSPointInRect(p,bounds(size))) return Action::none;
    const auto marks=layout(a,v,size);
    Action best=Action::none;
    double nearest=1e9;
    for (auto m:marks) {
        if (NSPointInRect(p,m.label)) return action(m.id);
        const auto d=std::hypot(p.x-m.p.x,p.y-m.p.y);
        if (m.id==moon && d<=m.r) return Action::moon;
        if (d<=std::max(15.,m.r) && d<nearest) { best=action(m.id); nearest=d; }
    }
    return best;
}
} // namespace viewer::tracking
