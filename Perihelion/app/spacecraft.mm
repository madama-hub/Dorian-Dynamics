#include "spacecraft.hpp"
#include "tracking.hpp"
#include "hud.hpp"
#include "lunar.hpp"

#include <numbers>

namespace viewer::spacecraft {
using namespace drawing;
using lunarView::cross;
namespace {
constexpr Color mint=0x70edbe, amber=0xffc778, panel=0x0d1724;
constexpr double tau=2*std::numbers::pi;
constexpr double left=57, right=234;

// This inspector belongs to the tracking station. The live flight map has
// separate controls and the placement editor keeps its own sidebar.
NSRect inspector(NSSize size,bool ready) {
    const double top=size.height-78;
    const double bottom=std::max(top-350.,121.)+(ready?0.:40.);
    return NSMakeRect(20,bottom,243,top-bottom);
}

struct Button { Action action; NSRect rect; NSString* title; bool quick=false; };
std::vector<Button> buttons(const Atlas& a, NSSize size) {
    const double h=size.height, w=size.width;
    if (a.draft) {
        return {
            {Action::lowOrbit,NSMakeRect(38,h-195,67,30),@"Low"},
            {Action::polarOrbit,NSMakeRect(110,h-195,68,30),@"Polar"},
            {Action::highOrbit,NSMakeRect(183,h-195,70,30),@"High"},
            {Action::lowerOrbit,NSMakeRect(38,h-247,29,26),@"−"},
            {Action::raiseOrbit,NSMakeRect(224,h-247,29,26),@"+"},
            {Action::altitude,NSMakeRect(left-8,h-276,right-left+16,24),@""},
            {Action::lowerTilt,NSMakeRect(38,h-327,29,26),@"−"},
            {Action::raiseTilt,NSMakeRect(224,h-327,29,26),@"+"},
            {Action::orbitTilt,NSMakeRect(left-8,h-356,right-left+16,24),@""},
            {Action::abortCraft,NSMakeRect(w-335,40,100,42),@"Cancel"},
            {Action::launchCraft,NSMakeRect(w-222,40,194,42),a.time.run().flight()?@"Replace orbit    ↵":@"Place in orbit    ↵"}
        };
    }
    const bool ready=a.time.run().inFlight() && !a.time.run().flight()->landed();
    std::vector<Button> items{
        {Action::planCraft,NSMakeRect(20,72,120,38),@"New orbit",true},
        {ready?Action::followFlight:Action::insertionTime,NSMakeRect(148,72,115,38),
         ready?@"3D flight  Z":@"To insertion",true}
    };
    if (a.mapPanel) {
        const double b=NSMinY(inspector(size,ready));
        if (ready) {
            items.push_back({Action::planBurn,NSMakeRect(28,b+50,111,34),@"Maneuver"});
            items.push_back({Action::returnMission,NSMakeRect(145,b+50,110,34),@"Return"});
            items.push_back({Action::insertionTime,NSMakeRect(28,b+10,111,34),@"To insertion"});
        }
        items.push_back({Action::removeCraft,NSMakeRect(ready?145:28,b+10,ready?110:227,34),@"Remove"});
    }
    return items;
}

void controls(const Atlas& a, NSSize size, Action hovered) {
    const auto orbit=a.settings();
    for (const auto& [action,rect,title,quick]:buttons(a,size)) {
        const double x=NSMidX(rect), y=NSMidY(rect);
        if (!a.draft) {
            const bool hot=hovered==action,primary=action==Action::followFlight;
            if (quick) hud::surface(rect,19);
            const auto color=hud::control(quick?NSInsetRect(rect,3,3):rect,
                {.hot=hot,.selected=action==Action::planBurn,.primary=primary,.raised=!quick});
            text(title,x,y,quick?13:12,action==Action::removeCraft?hud::danger:color,.5,false,0,true);
            continue;
        }
        if (action==Action::altitude || action==Action::orbitTilt) {
            const double fraction=action==Action::altitude ?
                std::sqrt((orbit.altitudeKm-200)/35800.) : orbit.inclinationTenths/1800.;
            const double k=left+(right-left)*fraction;
            line(left,y,right,y,dim,.36,3);
            line(left,y,k,y,mint,.95,3);
            dotAt(k,y,hovered==action?10:8,mint,.24);
            dotAt(k,y,5.5,mint,1);
            continue;
        }
        const bool selected=(action==Action::lowOrbit && orbit.altitudeKm==400 && orbit.inclinationTenths==516) ||
            (action==Action::polarOrbit && orbit.altitudeKm==800 && orbit.inclinationTenths==900) ||
            (action==Action::highOrbit && orbit.altitudeKm==35786 && orbit.inclinationTenths==0);
        const bool main=action==Action::launchCraft;
        box(rect,8,main?mint:selected?0x175045:hovered==action?0x28445d:0x142232,1,.15);
        text(title,x,y,main?14:12,main?sky:selected?mint:white,.5,false,0,true);
    }
}

void readout(const Atlas& a, NSSize size, const perihelion::Tracer& state, bool flying) {
    const double h=size.height, w=size.width;
    const auto orbit=a.settings();
    if (a.draft) {
        box(NSMakeRect(28,h-371,235,259),16,panel,.98,.15);
        text(@"CIRCULAR START",45,h-137,11,mint,0,true,1,true);
        text(@"Altitude above Earth",45,h-212,11,dim);
        text([NSString stringWithFormat:@"%d km",orbit.altitudeKm],145,h-235,16,white,.5,true,0,true);
        text(@"Inclination",45,h-292,11,dim);
        text([NSString stringWithFormat:@"%.1f°",orbit.inclinationTenths*.1],145,h-315,16,white,.5,true,0,true);
        box(NSMakeRect(28,h-469,235,86),14,panel,.98,.15);
        text(@"Orbital speed",44,h-409,12,dim);
        text([NSString stringWithFormat:@"%.3f km/s",norm(state.velocity)/1000],247,h-409,13,mint,1,true);
        text(@"Period",44,h-443,12,dim);
        text([NSString stringWithFormat:@"%.2f min",orbit.period()/60],247,h-443,13,white,1,true);
        if (h>583) text(@"↑ ↓  Altitude     ← →  Inclination",30,h-496,11,dim);
        if (h>617) text(@"1  Low      2  Polar      3  High",30,h-518,11,dim);
        text(@"EARTH-CENTERED   ·   ICRF",w-32,h-115,10,mint,1,true,1,true);
        if (w>970 && orbit.inclinationTenths%1800) {
            line(292,h-118,312,h-118,cyan,.84,1.3);
            text(@"Reference plane",319,h-118,11,dim);
            line(430,h-118,450,h-118,mint,1,2);
            text(@"Orbit",457,h-118,11,mint);
        }
        const bool branch=a.time.currentTicks()<a.time.latestTicks();
        NSString* info=branch && a.time.run().flight()?@"Replaces probe and clears later history":
            branch?@"Placement clears later history":a.time.run().flight()?
            @"Placement replaces this flight":@"Start at the displayed date";
        text(info,w>970?290:29,w>970?69:37,w>970?14:11,branch?amber:dim,0,false,0,true);
        if (w>970) text(@"One coasting probe   ·   No thrust or drag",290,45,12,dim);
        return;
    }
    const auto& flight=*a.time.run().flight();
    const double elapsed=(a.time.currentTicks()/double(solar::Timeline::ticksPerStep)-flight.insertion)*
                          a.time.run().state().step_seconds();
    const double r=norm(state.position), speed=norm(state.velocity);
    const auto normal=cross(state.position,state.velocity);
    const double inclination=std::atan2(std::hypot(normal.x,normal.y),normal.z)*360/tau;
    const double mu=a.bodies()[solar::earthIndex].mu;
    const double invA=2/r-speed*speed/mu;
    const double minutes=invA>0?tau/std::sqrt(mu*invA*invA*invA)/60:0;
    const bool stopped=flying && flight.landed();
    const auto rect=inspector(size,flying && !stopped);
    const double top=NSMaxY(rect),x=NSMinX(rect)+15,end=NSMaxX(rect)-15;
    const double rule=NSMinY(rect)+(flying && !stopped?94:54);
    const auto accent=flying && !stopped?hud::mint:hud::gold;
    hud::surface(rect);
    text(flight.launched?@"Payload":@"Probe",x,top-23,15,white,0,false,0,true);
    text(!flying?@"Pending":stopped?@"On surface":@"Coasting",end,top-23,12,accent,1);
    line(x,top-43,end,top-43,white,.12);
    text(flying?@"Altitude":@"Planned altitude",x,top-63,12,hud::muted);
    text([NSString stringWithFormat:@"%.2f km",(r-solar::earthRadius)/1000],end,top-63,16,accent,1,false,0,true);
    // Keep the time and maneuver totals visible even on short windows.
    const double step=(top-63-rule-20)/6.;
    auto row=[&](int i,NSString* title,NSString* value) {
        const double y=top-63-step*i;
        text(title,x,y,12,hud::muted);
        text(value,end,y,12,white,1,true);
    };
    row(1,@"Speed",[NSString stringWithFormat:@"%.3f km/s",speed/1000]);
    row(2,@"Inclination",stopped?@"—":[NSString stringWithFormat:@"%.2f°",inclination]);
    row(3,@"Period",stopped?@"—":minutes?[NSString stringWithFormat:@"%.2f min",minutes]:@"Unbound");
    row(4,flying?@"Flight time":@"Until insertion",[NSString stringWithFormat:@"%.1f min",std::abs(elapsed)/60]);
    double total=0;
    int count=0;
    for (const auto& event:flight.burns) {
        if (event.ticks()>a.time.currentTicks()) break;
        total+=norm(event.deltaV);
        ++count;
    }
    if (count) row(5,[NSString stringWithFormat:@"%d burn%@",count,count==1?@"":@"s"],
                   [NSString stringWithFormat:@"Δv %.1f m/s",total]);
    else row(5,@"Frame",@"Earth-relative");
    row(6,@"JD · TDB",[NSString stringWithFormat:@"%.5f",solar::jdTDB+a.time.flightSeconds()/solar::day]);
    line(x,rule,end,rule,white,.12);
}

// Project an illustrative satellite glyph. Its long axis follows screen velocity.
void satellite(Pixel p, Pixel next, bool behind) {
    auto g=context();
    CGContextSaveGState(g);
    CGContextTranslateCTM(g,p.x,p.y);
    CGContextRotateCTM(g,std::atan2(next.y-p.y,next.x-p.x));
    glow(0,0,29,mint,.32);
    dotAt(0,0,24,0x071427,.73);
    line(0,-17,0,17,white,.95,2);
    for (double y:{-14.,14.}) {
        box(NSMakeRect(-5,y-7,10,14),1,0x2960a8,1,.9);
        line(0,y-7,0,y+7,cyan,.67,.8);
        for (double d:{-3.,2.}) line(-5,y+d,5,y+d,cyan,.65,.7);
    }
    box(NSMakeRect(-9,-5,18,10),2,0xf2eee3,1,.75);
    box(NSMakeRect(-8,-4,5,8),1,0xe29d44,1);
    dotAt(7,0,2,mint,1);
    CGContextRestoreGState(g);
    if (behind) {
        const CGFloat dash[]={3,4};
        CGContextSetLineDash(g,0,dash,2);
        CGContextSetLineWidth(g,1.3);
        CGContextSetStrokeColorWithColor(g,ink(mint,.95).CGColor);
        CGContextStrokeEllipseInRect(g,NSMakeRect(p.x-25,p.y-25,50,50));
        CGContextSetLineDash(g,0,nullptr,0);
    }
}

void map(const Atlas& a, const View& view, NSSize size, const perihelion::Tracer& state, bool flying) {
    const auto& b=a.bodies();
    const double r=solar::earthRadius;
    const auto origin=view.project({});
    drawEarth(a,view,size);
    auto g=context();
    CGContextSaveGState(g);
    CGContextSetLineCap(g,kCGLineCapRound);
    auto hidden=[&](Vec3 point) {
        const Vec3 delta=point-view.eye;
        const double f=std::clamp(-dot(view.eye,delta)/dot(delta,delta),0.,1.);
        return norm(view.eye+f*delta)<r;
    };
    const auto& [position,velocity]=state;
    // Paint each whole curve twice so the dark outline stays under the color
    // even where consecutive segments meet over bright clouds.
    auto guide=[&](auto pointAt, bool reference) {
        NSBezierPath *near=[NSBezierPath bezierPath], *far=[NSBezierPath bezierPath];
        auto last=view.project(position);
        for (int k=1;k<=256;++k) {
            const auto theta=tau*k/256;
            const auto point=pointAt(std::cos(theta),std::sin(theta));
            const auto p=view.project(point);
            if (p.depth>1e5 && last.depth>1e5) {
                const bool back=hidden(point);
                if (!back || (!reference && (k/3)%2==0)) {
                    NSBezierPath* path=back?far:near;
                    [path moveToPoint:{last.x,last.y}];
                    [path lineToPoint:{p.x,p.y}];
                }
            }
            last=p;
        }
        auto stroke=[&](NSBezierPath* path, double width, double opacity) {
            path.lineCapStyle=NSLineCapStyleRound;
            path.lineWidth=width+2.2;
            [ink(sky,.64) setStroke];
            [path stroke];
            path.lineWidth=width;
            [ink(reference?cyan:mint,opacity) setStroke];
            [path stroke];
        };
        stroke(far,1.35,.8);
        stroke(near,reference?1.2:2,reference?.85:1.);
    };
    if (a.draft && a.draft->inclinationTenths%1800)
        guide([&](double c,double s){return a.draft->radius()*Vec3{c,s,0};},true);
    lunarView::Ellipse ellipse(position,velocity,b[solar::earthIndex].mu);
    if (ellipse.bound() && (a.guides || a.draft))
        guide([&](double c,double s){return ellipse.point(c,s);},false);
    const auto p=view.project(position);
    bool showEarth=origin.depth>r;
    if ((a.draft || flying) && p.depth>1e5 && p.x>=275 && p.x<=size.width &&
        p.y>=144 && p.y<=size.height-96) {
        const bool far=hidden(position);
        satellite(p,view.project(position+velocity),far);
        const double sign=p.x+153>size.width?-1.:1.;
        const double dy=p.y+48>size.height-110?-34:34;
        const auto x=p.x+sign*92, y=p.y+dy;
        if (std::hypot(p.x-origin.x,p.y-origin.y)<62 ||
            (std::abs(x-origin.x)<90 && std::abs(y-origin.y)<28)) showEarth=false;
        line(p.x+sign*15,p.y+.5*dy,p.x+sign*34,y,mint,.92);
        line(p.x+sign*34,y,x,y,mint,.92);
        box(NSMakeRect(x-55,y-12,110,24),6,0x0a201f,.97,.45);
        const bool payload=flying && a.time.run().flight()->launched;
        text(payload?(far?@"Payload  ·  far":@"Payload"):(far?@"Probe 01  ·  far":@"Probe 01"),x,y,12,mint,.5,false,0,true);
    }
    if (showEarth) {
        box(NSMakeRect(origin.x-30,origin.y-12,60,24),7,sky,.65);
        text(@"Earth",origin.x,origin.y,14,white,.5,false,0,true);
    }
    CGContextRestoreGState(g);
}
} // namespace

void drawEarth(const Atlas& a,const View& view,NSSize size) {
    // The preview solver supplies Earth-relative vectors. Translate the
    // eye exactly once for the shared barycentric map behind its overlays.
    auto sky=view;
    sky.eye=sky.eye+a.mapBodies()[solar::earthIndex].position;
    a.drawMap(sky,size);
}

void fit(Atlas& a) {
    if (!a.draft) {
        a.tracking.target=-1;
        a.tracking.duration=0.;
        a.tracking.anchor={};
    }
    a.camera=tracking::earthPose(a);
    if (a.draft) a.camera.distance=4.8*a.settings().radius();
    if (!a.draft && a.time.run().inFlight()) {
        const auto& state=a.time.run().flight()->state;
        const lunarView::Ellipse ellipse(state.position,state.velocity,a.bodies()[solar::earthIndex].mu);
        const auto radius=norm(state.position);
        const auto extent=ellipse.bound()?std::min(ellipse.p/(1-norm(ellipse.e)),radius*20):radius;
        a.camera.distance=std::clamp(4.9*std::max(extent,solar::earthRadius*1.1),2e7,Camera::maxDistance);
    }
    if (a.draft) {
        a.camera.azimuth=.93;
        a.camera.elevation=.28;
        a.camera.roll=.09;
    }
}

void begin(Atlas& a) {
    a.previousCamera=a.camera;
    a.draft=a.time.run().flight()?a.time.run().flight()->orbit:solar::Orbit{};
    fit(a);
}

void focus(Atlas& a) {
    a.craftView=true;
    a.selected=solar::earthIndex;
    a.inner=a.lunar=a.sunFacing=a.relativeToEarth=a.relativeToSun=a.details=false;
    fit(a);
}

static void update(Atlas& a, solar::Orbit orbit) {
    // Preserve the zoom ratio and viewing direction while the orbit changes.
    a.camera.distance*=orbit.radius()/a.settings().radius();
    a.camera.distance=std::clamp(a.camera.distance,solar::earthRadius+10.,Camera::maxDistance);
    a.draft=orbit;
}

void slide(Atlas& a, Action field, double x) {
    if (!a.draft) return;
    auto orbit=*a.draft;
    const auto t=std::clamp((x-left)/(right-left),0.,1.);
    if (field==Action::altitude) orbit.altitudeKm=200+int(std::lround(3580*t*t))*10;
    if (field==Action::orbitTilt) orbit.inclinationTenths=int(std::lround(1800*t));
    update(a,orbit);
}

void edit(Atlas& a, Action action) {
    auto orbit=*a.draft;
    switch (action) {
        case Action::abortCraft: case Action::spacecraft: case Action::cancel:
            a.draft.reset();
            a.camera=a.previousCamera;
            return;
        case Action::launchCraft: {
            auto pose=a.camera;
            a.time.place(orbit);
            a.retainStation();
            a.mapVehicle.reset();
            a.mapPilot.reset();
            a.shipId=0;
            a.kept={};
            a.draft.reset();
            focus(a);
            a.camera=pose;
            a.guides=true;
            return;
        }
        case Action::fit: return fit(a);
        case Action::zoomIn: return a.camera.zoom(-.17);
        case Action::zoomOut: return a.camera.zoom(.17);
        case Action::lowOrbit: orbit={400,516}; break;
        case Action::polarOrbit: orbit={800,900}; break;
        case Action::highOrbit: orbit={35786,0}; break;
        case Action::lowerOrbit: orbit.altitudeKm=std::max(200,orbit.altitudeKm-10); break;
        case Action::raiseOrbit: orbit.altitudeKm=std::min(36000,orbit.altitudeKm+10); break;
        case Action::lowerTilt: orbit.inclinationTenths=std::max(0,orbit.inclinationTenths-10); break;
        case Action::raiseTilt: orbit.inclinationTenths=std::min(1800,orbit.inclinationTenths+10); break;
        default: return;
    }
    update(a,orbit);
}

Action pick(const Atlas& a, NSPoint p, NSSize size) {
    for (const auto& b:buttons(a,size))
        if (NSPointInRect(p,b.rect)) return b.action;
    return Action::none;
}

void draw(const Atlas& a, const View& view, NSSize size, Action hovered) {
    if (!a.draft && !a.mapPanel) return controls(a,size,hovered);
    const bool flying=!a.draft && a.time.run().inFlight();
    const auto state=flying?a.time.displayCraft():a.draft?a.settings().insert():a.time.run().flight()->checkpoints.front();
    // Only the editor has a synthetic circular preview. A live spacecraft
    // is rendered in the same inertial map as its planet and the Moon.
    if (a.draft) map(a,view,size,state,flying);
    readout(a,size,state,flying);
    controls(a,size,hovered);
}

NSString* description(const Atlas& a) {
    const auto orbit=a.settings();
    NSString* status=a.draft?@"Orbit preview":!a.time.run().inFlight()?@"Pending insertion":
        a.time.run().flight()->landed()?@"Surface":@"Coasting";
    return [NSString stringWithFormat:@"%@, Earth orbit, initial altitude %d km, inclination %.1f degrees, JD %.6f TDB, %@, %g days per second, step %llu, latest step %llu",
        status,orbit.altitudeKm,orbit.inclinationTenths*.1,a.time.run().julianDate(),
        a.time.paused() || a.draft?@"paused":a.time.reversing()?@"rewinding":@"running",a.time.rate(),
        (unsigned long long)a.time.run().state().steps(),
        (unsigned long long)(a.time.latestTicks()/solar::Timeline::ticksPerStep)];
}
} // namespace viewer::spacecraft
