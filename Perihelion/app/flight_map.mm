#include "flight_map.hpp"
#include "drawing.hpp"
#include "lunar.hpp"
#include "tracking.hpp"
#include <numbers>

namespace viewer::flightMap {
using namespace drawing;
namespace {
using lunarView::unit;
using lunarView::cross;
constexpr double R=solar::earthRadius,pi=std::numbers::pi,tau=2*pi;
constexpr Color panel=0x0b1626,mint=0x71edbf,gold=0xffc674,coral=0xff917d;

struct Sample {
    perihelion::Tracer state;
    NSString* phase;
    double seconds,rate;
    bool ready,paused,done,local=false;
};

// Project a flat local exercise onto the sphere without interpreting a long
// runway as gained altitude. Velocity is the derivative of this same map.
template<class T>
Sample local(const T& f,NSString* name,bool ready) {
    const Vec3 base{R,f.x,-f.z},horizontal{0,f.vx,-f.vz};
    const auto up=unit(base);
    const auto v=f.vy*up+((R+f.y)/norm(base))*(horizontal-dot(horizontal,up)*up);
    return {{(R+f.y)*up,v},name,f.seconds(),f.rates[f.rate],ready,f.paused,f.done(),true};
}

Sample read(const Atlas& a) {
    if (a.ascent) {
        const auto& f=*a.ascent;
        using Phase=solar::Ascent::Phase;
        const bool ready=f.phase==Phase::ready;
        if (const auto* part=a.followedPiece()) {
            return {{solar::launchFrame(part->state.position,a.launchInclination),
                     solar::launchFrame(part->state.velocity,a.launchInclination)},
                    part->landed?@"Debris on ground":@"Detached body",a.ascentElapsed(),
                    double(f.rates[f.rate]),false,f.paused,f.done() && !a.debrisRunning()};
        }
        NSString* title=ready?@"Launchpad":f.done()?@"Ascent ended":f.phase==Phase::coast?@"Coasting":
            [NSString stringWithFormat:@"Ascent   /   Stage %d",f.stage()];
        return {{solar::launchFrame(f.state.position,a.launchInclination),
                 solar::launchFrame(f.state.velocity,a.launchInclination)},title,a.ascentElapsed(),
                double(f.rates[f.rate]),ready,f.paused,f.done() && !a.debrisRunning()};
    }
    if (a.entry) {
        const auto& f=*a.entry;
        const bool ready=f.phase==solar::EntryFlight::Phase::ready;
        return {f.state,ready?@"Deorbit ready":f.done()?@"Descent ended":@"Capsule return",
                f.seconds(),double(f.rate),ready,f.paused,f.done()};
    }
    if (a.orbital) {
        const auto& f=*a.orbital;
        return {f.time.displayCraft(),@"Orbital coast",f.seconds(),double(f.rate()),false,f.paused,
                f.time.run().flight()->landed()};
    }
    if (a.plane) return local(*a.plane,@"Aircraft",a.plane->phase==solar::PlaneFlight::Phase::ready);
    return local(*a.ground,@"Hop range",a.ground->phase==solar::Ground::Phase::ready);
}

struct Guide {
    Points path;
    std::optional<Vec3> ap,pe;
    double high=0,low=0,period=0,inclination=0,extent=R;
    bool impact=false,escape=false,plane=false;
};

// One osculating Earth conic through the live state, never a simulation step.
// Eccentric anomaly keeps the bound case well behaved even on a purely
// vertical launch, where the semiminor axis and angular momentum vanish.
Guide guide(const Sample& s,double mu) {
    Guide g;
    const auto& [r,v]=s.state;
    const double radius=norm(r);
    g.extent=std::max(R,radius);
    if (s.done || (radius<=R+1e-6 && dot(r,v)<=radius*1e-6)) return g;
    const Vec3 h=cross(r,v),ev=(1/mu)*cross(v,h)-unit(r);
    const double e=norm(ev),p=dot(h,h)/mu,invA=2/radius-dot(v,v)/mu;
    g.low=p/(1+e)-R;
    g.escape=invA<=0;
    g.impact=g.low<=0 && (!g.escape || dot(r,v)<0);
    g.plane=norm(h)>1.e-6;
    if (g.plane) g.inclination=std::atan2(std::hypot(h.x,h.y),h.z)*180/pi;
    const auto x=e>1e-12?unit(ev):unit(r);
    const auto y=g.plane?cross(unit(h),x):Vec3{};
    g.path.push_back(r);
    auto angle=[](double c) { return std::acos(std::clamp(c,-1.,1.)); };
    if (!g.escape) {
        const double a=1/invA,b=std::sqrt(a*p);
        g.high=a*(1+e)-R;
        if (!g.impact) g.period=tau*a*std::sqrt(a/mu);
        double start=e>1e-12?std::atan2(dot(r,v)/std::sqrt(mu*a),1-radius/a):0;
        if (start<0) start+=tau;
        const double end=g.impact && e>0?tau-angle((1-R/a)/e):start+tau;
        auto point=[&](double u) {
            const auto half=std::sin(.5*u);
            return (p/(1+e)-2*a*half*half)*x+(b*std::sin(u))*y;
        };
        if (e>1.e-5) {
            if (!g.impact || start<=pi) g.ap=point(pi);
            if (!g.impact) g.pe=point(0);
        }
        for (int k=1;k<=384;++k) g.path.push_back(point(std::lerp(start,end,k/384.)));
    } else {
        // An open orbit has no finite apogee. Draw to five current radii
        // unless the incoming branch reaches the sphere first.
        const double limit=g.impact?R:5*radius;
        if (p<radius*1e-12) g.path.push_back(limit*unit(r));
        else {
            const double start=std::atan2(dot(y,r),dot(x,r));
            const double end=(g.impact?-1.:1.)*angle((p/limit-1)/e);
            for (int k=1;k<=256;++k) {
                const double u=std::lerp(start,end,k/256.);
                g.path.push_back((p/(1+e*std::cos(u)))*(std::cos(u)*x+std::sin(u)*y));
            }
        }
    }
    if (g.impact) g.path.back()=R*unit(g.path.back());
    for (auto point:g.path) g.extent=std::max(g.extent,norm(point));
    return g;
}

// Clip each segment before projection. A close camera can straddle the
// orbital plane, where projecting both endpoints would produce infinities.
bool behind(const View& v,Vec3 p) {
    const auto d=p-v.eye;
    const auto t=std::clamp(-dot(v.eye,d)/std::max(1.,dot(d,d)),0.,1.);
    return norm(v.eye+t*d)<R-.001;
}

void curve(const View& v,const Points& points,Color color,NSSize size) {
    if (points.size()<2) return;
    auto front=[NSBezierPath bezierPath],back=[NSBezierPath bezierPath];
    auto p=v.project(points.front());
    for (size_t i=1;i<points.size();++i) {
        const auto q=v.project(points[i]);
        if (p.depth>.25 && q.depth>.25) {
            double lo=0,hi=1;
            const auto dx=q.x-p.x,dy=q.y-p.y;
            auto clip=[&](double u,double d,double edge) {
                if (!d) return u>=0 && u<=edge;
                const auto a=-u/d,b=(edge-u)/d;
                lo=std::max(lo,std::min(a,b));
                hi=std::min(hi,std::max(a,b));
                return lo<hi;
            };
            if (clip(p.x,dx,size.width) && clip(p.y,dy,size.height)) {
                auto path=behind(v,points[i])?back:front;
                [path moveToPoint:{p.x+lo*dx,p.y+lo*dy}];
                [path lineToPoint:{p.x+hi*dx,p.y+hi*dy}];
            }
        }
        p=q;
    }
    const CGFloat dash[]={4,4};
    [back setLineDash:dash count:2 phase:0];
    for (auto path:{back,front}) {
        path.lineWidth=path==front?3.5:2.5;
        [ink(sky,.48) setStroke]; [path stroke];
        path.lineWidth=path==front?1.9:1.15;
        [ink(color,path==front?.95:.53) setStroke]; [path stroke];
    }
}

NSString* distance(double m) {
    if (std::abs(m)<1000) return [NSString stringWithFormat:@"%.0f m",m];
    if (std::abs(m)>=1.e10) return [NSString stringWithFormat:@"%.3g AU",m/solar::auMeters];
    return [NSString stringWithFormat:std::abs(m)>1e8?@"%.3g km":@"%.1f km",m/1000];
}
struct Button { Action action; NSRect rect; NSString* label; };
std::vector<Button> buttons(const Atlas& a,const Sample& s,NSSize size) {
    const auto w=size.width,h=size.height;
    const double y=h-74;
    std::vector<Button> list{
        {Action::spacecraft,NSMakeRect(w-409,y,95,34),@"Vehicle"},
        {Action::lunar,NSMakeRect(w-307,y,79,34),@"Moon"},
        {Action::full,NSMakeRect(w-221,y,77,34),@"Solar"},
        {Action::orbitalMap,NSMakeRect(w-137,y,113,34),@"Flight   M"},
        {Action::fit,NSMakeRect(23,24,76,34),@"Earth"},
        {Action::trails,NSMakeRect(105,24,75,34),@"Orbits"},
        {Action::labels,NSMakeRect(186,24,74,34),@"Labels"}
    };
    if (!s.done) {
        list.push_back({Action::slower,NSMakeRect(w*.5-95,24,36,34),@"−"});
        list.push_back({s.ready?Action::groundLaunch:Action::play,NSMakeRect(w*.5-55,24,110,34),
            s.ready?(a.entry?@"Deorbit":a.plane?@"Take off":@"Launch"):
                [NSString stringWithFormat:@"%@   %g×",s.paused?@"Play":@"Pause",s.rate]});
        list.push_back({Action::faster,NSMakeRect(w*.5+59,24,36,34),@"+"});
    }
    if (a.recoveryStage()) {
        list.push_back({Action::switchStage,NSMakeRect(w-165,66,141,34),a.pilotingBooster()?@"Upper stage":@"Pilot booster"});
    } else if (a.ascent && !a.ascent->debris.pieces.empty()) {
        list.push_back({Action::cycleDebris,NSMakeRect(w-165,66,141,34),@"Cycle debris"});
    }
    if (a.orbital && !a.entry && !a.pilotingBooster()) {
        if (!s.done) list.push_back({Action::planBurn,NSMakeRect(w-236,24,101,34),@"Plan burn"});
        list.push_back({Action::keepOrbit,NSMakeRect(w-129,24,105,34),@"Keep orbit"});
    }
    return list;
}
} // namespace

const solar::Timeline& clock(const Atlas& a) { return a.orbital?a.orbital->time:a.time; }

const Bodies& bodies(const Atlas& a) {
    // This is a read-only sample from the authoritative solar integrator.
    // Carry only the Verlet force cache between frames. Seeking backwards
    // or crossing insertion replaces the anchor from the actual timeline.
    const auto& t=clock(a);
    const auto& initial=t.run().state();
    const double dt=initial.step_seconds();
    const double fraction=(t.currentTicks()%solar::Timeline::ticksPerStep)*
                           (dt/solar::Timeline::ticksPerStep);
    const double elapsed=a.entry?fraction+a.entry->seconds():a.orbital?fraction:
                         a.ascent?a.ascentElapsed():a.plane?fraction+a.plane->seconds():
                         a.ground?fraction+a.ground->seconds():fraction;
    if (elapsed<=0.) return initial.bodies();
    struct SampleCache {
        std::optional<perihelion::Simulation> whole;
        std::uint64_t anchor=0;
        Bodies start,partial;
        double last=-1;
    };
    static thread_local SampleCache cache;
    const auto steps=std::uint64_t(elapsed/dt);
    const auto goal=initial.steps()+steps;
    if (!cache.whole || initial.steps()!=cache.anchor || initial.bodies()!=cache.start ||
        goal<cache.whole->steps()) {
        cache.anchor=initial.steps();
        cache.start=initial.bodies();
        cache.whole=initial;
        cache.last=-1;
    }
    while (cache.whole->steps()<goal) cache.whole->step();
    const double sub=elapsed-steps*dt;
    if (sub<=1.e-10) return cache.whole->bodies();
    if (elapsed!=cache.last) {
        perihelion::Simulation tail(cache.whole->bodies(),sub);
        tail.step();
        cache.partial=tail.bodies();
        cache.last=elapsed;
    }
    return cache.partial;
}

perihelion::Tracer vehicle(const Atlas& a) { return read(a).state; }
perihelion::Tracer booster(const Atlas& a) {
    if (const auto* b=a.recoveryStage())
        return {solar::launchFrame(b->state.position,a.launchInclination),
                solar::launchFrame(b->state.velocity,a.launchInclination)};
    return vehicle(a);
}

void paths(const Atlas& a,const View& view,NSSize size,std::vector<NSRect> occupied) {
    auto v=view;
    const auto& earth=a.mapBodies()[solar::earthIndex];
    v.eye=v.eye-earth.position;
    if (norm(v.eye)>v.focal*R*.4) return;
    const auto sample=a.flightMap?read(a):Sample{a.time.displayCraft(),@"Spacecraft",0,1,false,
                                                 a.time.paused(),a.time.run().flight()->landed()};
    auto track=[&](Sample s,Color color,bool active) {
        const auto g=guide(s,earth.mu);
        curve(v,g.path,color,size);
        if (!active || !a.mapTracking().labels || norm(v.eye)>v.focal*R/85.) return;
        auto mark=[&](const std::optional<Vec3>& p,NSString* title) {
            if (!p) return;
            const auto k=v.project(*p);
            if (k.depth<=1. || k.x<55 || k.x>size.width-55 || k.y<111 || k.y>size.height-99) return;
            // Stage names, body labels and the vehicle marker always have
            // priority, especially when both vehicles are near apogee.
            const auto used=[&](NSRect r) {
                return std::any_of(occupied.begin(),occupied.end(),
                    [&](NSRect other){return bool(NSIntersectsRect(r,other));});
            };
            if (used(NSMakeRect(k.x-5,k.y-5,10,10))) return;
            const auto margin=a.mapPanel?278.:12.;
            const auto field=a.flightMap?NSMakeRect(12,109,size.width-24,size.height-204):
                                         NSMakeRect(margin,146,size.width-margin-12,size.height-226);
            for (NSPoint delta:{NSPoint{0,18},NSPoint{0,-18},NSPoint{68,0},NSPoint{-68,0}}) {
                const auto badge=NSMakeRect(k.x+delta.x-53,k.y+delta.y-10,106,20);
                if (!NSContainsRect(field,badge) || used(badge)) continue;
                occupied.push_back(NSInsetRect(badge,-4,-4));
                dotAt(k.x,k.y,3.8,color,.95);
                box(badge,9,panel,.86);
                text([NSString stringWithFormat:@"%@  %@",title,distance(norm(*p)-R)],
                     NSMidX(badge),NSMidY(badge),11,color,.5,true);
                break;
            }
        };
        mark(g.ap,@"Ap"); mark(g.pe,@"Pe");
    };
    if (a.flightMap && a.ascent && !a.followedPiece()) {
        Points history;
        for (auto p:a.ascent->path) history.push_back(solar::launchFrame(p,a.launchInclination));
        history.push_back(sample.state.position);
        curve(v,history,gold,size);
    }
    if (a.flightMap && a.recoveryStage()) {
        auto other=sample;
        other.state=booster(a);
        other.done=false;
        track(other,coral,a.pilotingBooster());
    }
    track(sample,mint,!a.pilotingBooster());
}

void draw(const Atlas& a,NSSize size,Action hovered) {
    const auto view=a.projection(size);
    a.drawMap(view,size);
    const auto s=read(a);
    const auto [r,v]=a.pilotingBooster()?booster(a):s.state;
    const auto w=size.width,h=size.height;
    const auto focus=a.flightTracking.target;
    NSString* followed=focus<0?@"Earth":focus==10?@"Earth–Moon":focus==11?@"Vehicle":focus==12?@"Booster":
        [NSString stringWithUTF8String:solar::initial[focus].name];
    box(NSMakeRect(22,h-76,292,40),20,panel,.87,.17);
    text(a.flightTracking.duration?@"Focusing":@"Following",39,h-56,12,dim);
    text(followed,107,h-56,14,white,0,false,0,true);
    const auto seconds=static_cast<long long>(s.seconds+1.e-7);
    text([NSString stringWithFormat:@"T+%02lld:%02lld",seconds/60,seconds%60],297,h-56,12,dim,1,true);
    const auto scale=a.flightCamera.distance/view.focal;
    const auto decade=std::pow(10.,std::floor(std::log10(114*scale)));
    const auto length=decade*(114*scale>=5*decade?5:114*scale>=2*decade?2:1);
    line(30,85,30+length/scale,85,dim,.9,1.4);
    for (auto x:{30.,30.+length/scale}) line(x,81,x,89,dim,.9,1.4);
    text(distance(length),42+length/scale,85,11,white,0,true);
    box(NSMakeRect(w*.5-127,70,254,31),15,panel,.85,.14);
    text([NSString stringWithFormat:@"%@   ·   %.1f m/s",distance(norm(r)-R),norm(v)],w*.5,85,12,
         a.pilotingBooster()?coral:mint,.5,true,0,true);
    for (auto& b:buttons(a,s,size)) {
        const auto& rect=b.rect;
        const bool active=(b.action==Action::labels && a.flightTracking.labels) ||
            (b.action==Action::trails && a.flightGuides) || b.action==Action::orbitalMap;
        box(rect,17,b.action==hovered?0x385169:active?0x244651:panel,.94,.18);
        text(b.label,NSMidX(rect),NSMidY(rect),12,active?cyan:white,.5,false,0,true);
    }
}

Action pick(const Atlas& a,NSPoint location,NSSize size) {
    for (auto& b:buttons(a,read(a),size))
        if (NSPointInRect(location,b.rect)) return b.action;
    return tracking::pick(a,a.projection(size),size,location);
}
} // namespace viewer::flightMap
