#include "flight_map.hpp"
#include "drawing.hpp"
#include "lunar.hpp"
#include "spacecraft.hpp"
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
                    part->landed?@"Debris on ground":@"Detached body",f.seconds()+f.debris.elapsed,
                    double(f.rates[f.rate]),false,f.paused,f.done() && !a.debrisRunning()};
        }
        NSString* title=ready?@"Launchpad":f.done()?@"Ascent ended":f.phase==Phase::coast?@"Coasting":
            [NSString stringWithFormat:@"Ascent   /   Stage %d",f.stage()];
        return {{solar::launchFrame(f.state.position,a.launchInclination),
                 solar::launchFrame(f.state.velocity,a.launchInclination)},title,f.seconds()+f.debris.elapsed,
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

View projection(const Atlas& a,NSSize size,const Guide& g) {
    auto pose=a.flightCamera;
    pose.azimuth+=1.02;
    const double tilt=pose.elevation/(pi/2);
    pose.elevation+=.47*(1-tilt*tilt);
    pose.roll-=.31;
    const double zoom=std::clamp(pose.distance/Camera{}.distance,.10,6.);
    // Keep Earth stationary while the vehicle climbs through low orbit.
    const auto span=std::min(size.width-282,size.height-240);
    const double extent=std::max(R*1.12,1000*std::ceil(g.extent/1000));
    pose.distance=4.8*extent;
    auto v=pose.view(size.width,size.height,{},{});
    v.cx=(size.width+274)*.5;
    v.cy=(size.height+47)*.5;
    v.focal=span*2.00/zoom;
    return v;
}

bool behind(const View& v,Vec3 point) {
    const auto d=point-v.eye;
    return norm(v.eye+std::clamp(-dot(v.eye,d)/dot(d,d),0.,1.)*d)<R-.001;
}

void curve(const View& v,const Points& points,Color color) {
    if (points.size()<2) return;
    auto front=[NSBezierPath bezierPath],back=[NSBezierPath bezierPath];
    NSBezierPath* current=nil;
    Pixel last=v.project(points[0]);
    for (size_t i=1;i<points.size();++i) {
        auto next=v.project(points[i]);
        auto path=behind(v,points[i])?back:front;
        if (current!=path) [path moveToPoint:{last.x,last.y}];
        [path lineToPoint:{next.x,next.y}];
        current=path;
        last=next;
    }
    const CGFloat dash[]={4,5};
    [back setLineDash:dash count:2 phase:0];
    for (auto path:{back,front}) {
        path.lineJoinStyle=NSLineJoinStyleRound;
        path.lineWidth=4;
        [ink(sky,.65) setStroke];
        [path stroke];
        path.lineWidth=1.9;
        [ink(color,path==front?1:.63) setStroke];
        [path stroke];
    }
}

NSString* distance(double m) {
    if (std::abs(m)<1000) return [NSString stringWithFormat:@"%.1f m",m];
    return [NSString stringWithFormat:std::abs(m)>1e8?@"%.3g km":@"%.2f km",m/1000];
}

void plot(const Atlas& a,const Sample& s,const Guide& g,NSSize size) {
    const auto v=projection(a,size,g);
    spacecraft::drawEarth(a,v,size);
    auto ctx=context();
    CGContextSaveGState(ctx);
    CGContextClipToRect(ctx,NSMakeRect(274,143,size.width-274,size.height-239));
    if (a.ascent && !s.ready) {
        Points actual;
        for (auto p:a.ascent->path) actual.push_back(solar::launchFrame(p,a.launchInclination));
        actual.push_back(s.state.position);
        curve(v,actual,cyan);
    }
    curve(v,g.path,gold);
    const auto p=v.project(s.state.position);
    auto mark=[&](Vec3 point,NSString* label,Color c) {
        const auto q=v.project(point);
        if (std::hypot(q.x-p.x,q.y-p.y)<38) return;
        dotAt(q.x,q.y,5,sky,1);
        dotAt(q.x,q.y,3,c,1);
        const double y=q.y+(q.y>v.cy?16:-16);
        box(NSMakeRect(q.x-16,y-9,32,18),6,panel,.96);
        text(label,q.x,y,10,c,.5,true,0,true);
    };
    if (g.ap) mark(*g.ap,@"Ap",gold);
    if (g.pe) mark(*g.pe,@"Pe",gold);
    if (g.impact) mark(g.path.back(),@"×",coral);
    const bool far=behind(v,s.state.position);
    const double x=p.x+(p.x>v.cx?-53:53),y=p.y+(p.y>v.cy?-30:30);
    line(p.x,p.y,x,y,sky,1,3);
    line(p.x,p.y,x,y,mint,.95,1.3);
    box(NSMakeRect(x-35,y-11,70,22),7,panel,.97,.18);
    text(far?@"Far side":a.followedPiece()?@"Debris":@"Vehicle",x,y,11,mint,.5,false,0,true);
    glow(p.x,p.y,25,mint,.54);
    dotAt(p.x,p.y,9,sky,1);
    dotAt(p.x,p.y,6,mint,1);
    dotAt(p.x,p.y,2,white,1);
    CGContextRestoreGState(ctx);
}

// Local height versus downrange surface distance. This makes metre-scale
// hops visible without enlarging their trajectory on the globe.
void profile(const Sample& s,const Guide& g,NSSize size) {
    if (g.path.empty() || !g.impact || g.extent>R+30000 || size.height<590) return;
    const double x=296,y=161,w=200,h=88;
    const auto origin=unit(s.state.position);
    auto range=[&](Vec3 r) { return R*std::atan2(norm(cross(origin,r)),dot(origin,r)); };
    const double span=range(g.path.back()),peak=std::max(1.,g.extent-R);
    box(NSMakeRect(x-12,y-10,w+24,h+32),10,panel,.90,.2);
    text(@"COAST PROFILE",x,y+h+5,10,gold,0,true,.8,true);
    text(distance(peak),x+w,y+h+5,10,white,1,true);
    line(x,y+20,x+w,y+20,dim,.57);
    text(@"Now",x,y+6,10,dim);
    text([NSString stringWithFormat:@"%@ ahead",distance(span)],x+w,y+6,10,dim,1);
    auto path=[NSBezierPath bezierPath];
    for (auto r:g.path) {
        const auto point=NSMakePoint(x+w*range(r)/std::max(1.,span),y+20+(h-26)*(norm(r)-R)/peak);
        if (!path.elementCount) [path moveToPoint:point];
        else [path lineToPoint:point];
    }
    [ink(gold,1) setStroke];
    path.lineWidth=1.6;
    [path stroke];
    dotAt(x,y+20+(h-26)*(norm(s.state.position)-R)/peak,3.8,mint,1);
}

void telemetry(const Sample& s,const Guide& g,NSSize size) {
    const auto top=size.height-100,height=std::min(393.,top-143);
    box(NSMakeRect(26,top-height,232,height),15,panel,.95,.18);
    dotAt(46,top-23,4,mint,1);
    text(s.phase,59,top-23,15,white,0,false,0,true);
    line(42,top-43,242,top-43,dim,.2);
    text(@"ALTITUDE",43,top-62,10,dim,0,true,1,true);
    text(distance(norm(s.state.position)-R),42,top-87,22,mint,0,true,0,true);
    const auto pitch=(height-139)/6;
    auto pair=[&](int i,NSString* name,NSString* value,Color color=white) {
        const auto y=top-106-(i+.5)*pitch;
        text(name,43,y,12,dim);
        text(value,241,y,12,color,1,true,0,true);
    };
    const auto [r,v]=s.state;
    const double speed=norm(v);
    pair(0,@"Speed",[NSString stringWithFormat:@"%.1f m/s",speed]);
    pair(1,@"Climb",[NSString stringWithFormat:@"%+.1f m/s",dot(unit(r),v)]);
    pair(2,@"Inclination",g.plane?[NSString stringWithFormat:@"%.2f°",g.inclination]:@"—");
    pair(3,@"Apogee",g.path.empty()?@"—":g.escape?@"Unbound":distance(g.high),gold);
    pair(4,@"Perigee",g.path.empty()?@"—":distance(g.low),g.impact?coral:gold);
    pair(5,@"Period",g.period?[NSString stringWithFormat:@"%.2f min",g.period/60]:@"—");
    const auto y=top-height+19;
    line(42,y+16,242,y+16,dim,.2);
    NSString* status=g.path.empty()?@"No free-flight arc":g.impact?@"Intersects Earth":
                     g.escape?@"Escape trajectory":@"Bound orbit";
    text(status,43,y,12,g.impact?coral:g.escape?gold:mint,0,false,0,true);
}

struct Button { Action action; NSRect rect; NSString* label; };
std::vector<Button> buttons(const Atlas& a,const Sample& s,NSSize size) {
    const double w=size.width,y=size.height-74;
    std::vector<Button> items{
        {Action::save,NSMakeRect(w-410,y,75,34),@"Save"},
        {Action::open,NSMakeRect(w-327,y,75,34),@"Open"},
        {Action::fit,NSMakeRect(w-244,y,63,34),@"Fit"},
        {Action::orbitalMap,NSMakeRect(w-173,y,147,34),@"Flight view    M"}
    };
    if (a.ascent && !a.ascent->debris.pieces.empty())
        items.push_back({Action::cycleDebris,NSMakeRect(w-211,39,170,34),@"Cycle bodies    ⇥"});
    if (!s.done) {
        items.push_back({Action::slower,NSMakeRect(40,39,35,34),@"−"});
        items.push_back({Action::faster,NSMakeRect(184,39,35,34),@"+"});
        if (!s.ready || !a.entry || a.entry->valid)
            items.push_back({s.ready?Action::groundLaunch:Action::play,NSMakeRect(82,39,95,34),
                             s.ready?(a.entry?@"Deorbit":a.plane?@"Take off":@"Launch"):s.paused?@"Resume":@"Pause"});
    }
    if (a.orbital && !a.entry) {
        if (!s.done) items.push_back({Action::planBurn,NSMakeRect(w-301,39,119,34),@"Plan burn   B"});
        items.push_back({Action::keepOrbit,NSMakeRect(w-174,39,134,34),@"Keep orbit   K"});
    }
    return items;
}

void instruments(const Atlas& a,const Sample& s,const Guide& g,NSSize size,Action hovered) {
    const auto w=size.width,h=size.height;
    text(@"P E R I H E L I O N",28,h-40,11,cyan,0,true,1,true);
    text(@"Flight map",26,h-67,23,white,0,false,0,true);
    const int t=int(s.seconds);
    text([NSString stringWithFormat:@"T+%02d:%02d:%02d",t/3600,t/60%60,t%60],187,h-66,15,white,0,true);
    text(s.done?@"ENDED":s.ready?@"READY":s.paused?@"PAUSED":@"LIVE",187,h-40,10,
         s.paused?gold:mint,0,true,1,true);
    telemetry(s,g,size);
    box(NSMakeRect(26,21,w-52,103),14,panel,.96,.16);
    line(43,99,66,99,gold,1,2);
    NSString* model=s.local?@"Local projection   ·   No thrust, lift or drag":
        @"Instantaneous coast   ·   Earth gravity only, no thrust or drag";
    text(model,75,99,w<920?11:12,gold,0,false,0,true);
    if (a.ascent && !s.ready && w>=980) {
        line(448,99,470,99,cyan,1,2);
        text(@"Flown path",478,99,12,cyan);
    }
    text(@"Drag to rotate   ·   Scroll to zoom",w-43,99,11,dim,1);
    if (!s.done) text([NSString stringWithFormat:@"%g×",s.rate],235,56,14,white,0,true,0,true);
    else text(@"Flight ended",43,56,13,white,0,false,0,true);
    if (a.orbital && !a.entry) {
        if (w>=940) text(a.orbital->provisional?@"Both actions commit this flight":@"Map actions",324,56,12,dim);
    } else if (!a.ascent || a.ascent->debris.pieces.empty()) {
        NSString* note=s.ready?(a.entry && !a.entry->valid?@"Deorbit unavailable":@"Return to start"):
            s.done?@"M to return to the vehicle":g.impact?@"Guide ends at the spherical Earth surface":
            @"Space to pause or resume";
        text(note,w-44,56,12,g.impact?coral:dim,1);
    }
    for (auto& b:buttons(a,s,size)) {
        const bool hot=b.action==hovered,primary=b.action==Action::orbitalMap;
        box(b.rect,8,primary?(hot?0x9affd9:mint):(hot?0x294562:0x17263b),1,.17);
        text(b.label,NSMidX(b.rect),NSMidY(b.rect),12,primary?sky:white,.5,false,0,true);
    }
}
} // namespace

void draw(const Atlas& a,NSSize size,Action hovered) {
    const auto s=read(a);
    const auto g=guide(s,a.bodies()[solar::earthIndex].mu);
    plot(a,s,g,size);
    profile(s,g,size);
    instruments(a,s,g,size,hovered);
}

Action pick(const Atlas& a,NSPoint location,NSSize size) {
    for (auto& b:buttons(a,read(a),size))
        if (NSPointInRect(location,b.rect)) return b.action;
    return Action::none;
}
} // namespace viewer::flightMap
