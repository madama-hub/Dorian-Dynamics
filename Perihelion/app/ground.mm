#include "ground.hpp"
#include "display.hpp"
#include "landscape.hpp"
#include "hud.hpp"

#include <cmath>
#include <numbers>

namespace viewer::groundView {
using namespace drawing;
namespace {
using solar::Ground;
using Phase=Ground::Phase;
using hud::mint,hud::gold,hud::danger,hud::muted;

NSString* phaseName(const Ground& f) {
    if (f.done()) return f.phase==Phase::crashed?@"Hard landing":f.success()?@"On target":@"Off target";
    if (f.phase==Phase::ready) return @"Sage Flats";
    if (f.paused) return @"Paused";
    if (!f.fuel) return @"Fuel empty";
    if (!f.automatic) return @"Manual";
    return f.approaching?@"Descent":f.y<18?@"Liftoff":@"Transfer";
}

void telemetry(NSSize size,const Ground& f,bool history,bool expanded) {
    const double w=size.width,h=size.height;
    const bool ready=f.phase==Phase::ready;
    const Color signal=f.phase==Phase::crashed?danger:f.paused || (!f.success() && f.done())?gold:mint;
    hud::surface(NSMakeRect(24,h-69,208,44),22);
    dotAt(43,h-47,4,signal,1);
    text(phaseName(f),56,h-47,14,white,0,false,0,true);
    text([NSString stringWithFormat:@"%.1f s",f.seconds()],214,h-47,12,muted,1,true);
    // Keep an approach instrument beside the vehicle, with both components
    // of lateral velocity and signed position relative to the landing pad.
    const double l=24,r=230,top=h-(history?178:86);
    const bool compact=top<413;
    const double step=compact?std::min(19.,(top-216)/8.):24.;
    const double bottom=top-95-step*(expanded?8:3);
    hud::surface(NSMakeRect(l,bottom,r-l,top-bottom));
    text(@"Clearance",l+15,top-21,12,muted);
    text([NSString stringWithFormat:@"%.1f m",f.height()],l+15,top-47,23,white,0,false,0,true);
    auto row=[&](int i,NSString* name,NSString* value,Color color=white) {
        const double y=top-70-i*step;
        text(name,l+15,y,12,muted);
        text(value,r-15,y,12,color,1,true);
    };
    const bool final=f.done() || (f.height()<25 && f.vy<0);
    row(0,@"Vertical",[NSString stringWithFormat:@"%+.1f m/s",f.vy],
        final?(std::abs(f.vy)<=Ground::maxVertical?mint:gold):white);
    const Color drift=final && f.horizontalSpeed()>Ground::maxLateral?gold:white;
    if (expanded) {
        row(1,@"East",[NSString stringWithFormat:@"%+.1f m/s",f.vx],drift);
        row(2,@"South",[NSString stringWithFormat:@"%+.1f m/s",f.vz],drift);
        row(3,@"Bank",[NSString stringWithFormat:@"%+.0f°",f.bank],final && f.attitude()>Ground::maxTilt?gold:white);
        row(4,@"To pad 02",[NSString stringWithFormat:@"%.1f m",f.padDistance()],f.padDistance()<=Ground::touchdownRadius?mint:white);
        row(5,@"Offset E / S",[NSString stringWithFormat:@"%+.0f / %+.0f m",f.x-Ground::target,f.z]);
        row(6,@"Thrust",[NSString stringWithFormat:@"%.0f kN",f.thrust()*.001]);
        if (f.done()) row(7,@"Fuel used",[NSString stringWithFormat:@"%.0f kg",Ground::capacity-f.fuel]);
        else row(7,@"Hover throttle",[NSString stringWithFormat:@"%.1f%%",100*f.mass()*Ground::gravity/Ground::maxThrust]);
    } else {
        row(1,@"Lateral",[NSString stringWithFormat:@"%.1f m/s",f.horizontalSpeed()],drift);
        row(2,@"To pad 02",[NSString stringWithFormat:@"%.1f m",f.padDistance()]);
    }
    const double fuel=f.fuel/Ground::capacity;
    const Color color=fuel>.16?mint:danger;
    row(expanded?8:3,@"Fuel",[NSString stringWithFormat:@"%.0f kg",f.fuel],color);
    box(NSMakeRect(l+15,bottom+11,r-l-30,4),2,white,.16);
    if (fuel>0) box(NSMakeRect(l+15,bottom+11,(r-l-30)*fuel,4),2,color,1);

    if (history || (!expanded && !f.done())) return;
    NSString* title=nil;
    NSString* detail=nil;
    if (ready) {
        const bool heavy=!f.automatic &&
            Ground::maxThrust*f.throttle*std::cos(f.attitude()*std::numbers::pi/180.)<=Ground::gravity*f.mass();
        title=heavy?@"Increase throttle for liftoff":@"Pad 02  ·  90 m east  ·  Climb to 120 m";
        detail=heavy?@"Vertical thrust must exceed weight":@"Touchdown   ≤ 3 m/s vertical   ·   ≤ 2 m/s lateral   ·   ≤ 7° tilt";
    } else if (f.done()) {
        title=f.success()?@"Landed on pad 02":f.phase==Phase::landed?@"Landed outside target":@"Touchdown limits exceeded";
        detail=[NSString stringWithFormat:@"Peak %.1f m   ·   Vertical %.2f m/s   ·   Lateral %.2f m/s",
                      f.peak,std::abs(f.vy),f.horizontalSpeed()];
    }
    if (title) {
        const double center=w*.5+(w<900?88:0);
        hud::surface(NSMakeRect(center-184,h-145,368,59));
        text(title,center,h-105,14,signal,.5,false,0,true);
        text(detail,center,h-127,11,white,.5);
    }
}

struct Button { Action action; NSRect rect; NSString* title; };
struct Console {
    const double width;
    double center(int i) const { return 36+width*(i+.5)/6.; }
    double key(int i, int direction) const { return center(i)+direction*(width/12.-20); }
    NSRect rect(int i) const { return NSMakeRect(center(i)-width/12.+5,36,width/6.-10,60); }
    explicit Console(double w):width(w-72) {}
};

std::vector<Button> buttons(NSSize size,const Ground& f) {
    const double w=size.width,h=size.height;
    Console c(w);
    const auto small=[&](int i,int dir) { return NSMakeRect(c.key(i,dir)-14,36,28,30); };
    const bool ready=f.phase==Phase::ready;
    const NSRect cut=c.rect(3);
    return {
        {Action::buildRocket,NSMakeRect(w-447,h-65,119,36),@"Rocket hangar"},
        {Action::orbitMission,NSMakeRect(w-318,h-65,150,36),@"Orbit mission"},
        {Action::exitGround,NSMakeRect(w-157,h-65,133,36),@"Back"},
        {Action::throttleDown,small(0,-1),@"−"},
        {Action::throttleUp,small(0,1),@"+"},
        {Action::steerLeft,small(1,-1),@"←"},
        {Action::steerRight,small(1,1),@"→"},
        {Action::slower,small(2,-1),@"−"},
        {Action::faster,small(2,1),@"+"},
        {Action::groundCut,NSMakeRect(NSMinX(cut),68,NSWidth(cut),28),@"Cut engine"},
        {Action::reset,NSMakeRect(NSMinX(cut),36,NSWidth(cut),27),@"Reset"},
        {Action::groundAuto,c.rect(4),f.automatic?@"Guided":@"Manual"},
        {f.done()?Action::reset:ready?Action::groundLaunch:Action::play,c.rect(5),
            f.done()?@"Fly again":ready?@"Launch":f.paused?@"Resume":@"Pause"}
    };
}

void controls(NSSize size,const Ground& f, Action hovered) {
    Console c(size.width);
    hud::surface(NSMakeRect(24,22,size.width-48,88),23);
    hud::surface(NSMakeRect(size.width-451,size.height-69,431,44),22);
    text(@"Throttle",c.center(0),85,12,dim,.5);
    text(@"Tilt",c.center(1),85,12,dim,.5);
    text(@"Time",c.center(2),85,12,dim,.5);
    text([NSString stringWithFormat:@"%.0f%%",100*f.throttle],c.center(0),51,13,white,.5,true,0,true);
    text([NSString stringWithFormat:@"%.0f°",f.tilt],c.center(1),51,13,white,.5,true,0,true);
    text([NSString stringWithFormat:@"%g×",Ground::rates[f.rate]],c.center(2),51,13,white,.5,true,0,true);
    for (auto [action,rect,title]:buttons(size,f)) {
        const bool primary=NSMidX(rect)>c.center(4)+1 && NSHeight(rect)>40;
        const bool selected=action==Action::groundAuto && f.automatic;
        const bool disabled=f.done() && (action==Action::groundCut || action==Action::groundAuto || action==Action::throttleUp ||
            action==Action::throttleDown || action==Action::steerLeft || action==Action::steerRight);
        const bool stepper=NSWidth(rect)<30;
        const double inset=NSHeight(rect)>40?10:0;
        const auto color=hud::control(NSInsetRect(rect,0,inset),
            {.hot=action==hovered,.selected=selected,.primary=primary,.enabled=!disabled,.raised=stepper});
        text(title,NSMidX(rect),NSMidY(rect),primary?14:stepper?16:13,
             !disabled && action==Action::groundCut?gold:color,.5,false,0,!stepper);
    }
}

} // namespace

void begin(Atlas& a) { a.resetInstruments(); a.chase={}; a.ground.emplace(); }

void perform(Atlas& a, Action action) {
    auto& f=*a.ground;
    switch (action) {
        case Action::flightData: a.flightData=!a.flightData; break;
        case Action::exitGround: a.flightData=false; a.ground.reset(); break;
        case Action::reset: f=Ground{}; break;
        case Action::groundLaunch: f.launch(); break;
        case Action::groundAuto: if (!f.done()) f.automatic=!f.automatic; break;
        case Action::groundCut: f.adjust(-1,0); break;
        case Action::throttleUp: f.adjust(.03,0); break;
        case Action::throttleDown: f.adjust(-.03,0); break;
        case Action::bankLeft: f.adjust(0,0,-2); break;
        case Action::bankRight: f.adjust(0,0,2); break;
        case Action::steerLeft: f.adjust(0,-2); break;
        case Action::steerRight: f.adjust(0,2); break;
        case Action::faster: f.rate=std::min(f.rate+1,int(f.rates.size()-1)); break;
        case Action::slower: f.rate=std::max(f.rate-1,0); break;
        case Action::play: if (f.phase==Phase::flying) f.paused=!f.paused; break;
        default: break;
    }
}

Action pick(const Atlas& a, NSPoint point, NSSize size) {
    for (const auto& b:buttons(size,*a.ground))
        if (NSPointInRect(point,b.rect)) return b.action;
    return Action::none;
}

void advance(Atlas& a, std::chrono::nanoseconds elapsed) { a.ground->advance(elapsed); }

NSString* description(const Atlas& a) {
    const auto& f=*a.ground;
    return [NSString stringWithFormat:@"Sage Flats, %@, %@, %.1f m above terrain, vertical %.2f m/s, east %.2f m/s, %.1f m to pad, %.1f percent throttle, tilt %.1f degrees, %.0f kg fuel",
        phaseName(f),f.automatic?@"guided":@"manual",f.height(),f.vy,f.vx,f.padDistance(),100*f.throttle,f.tilt,f.fuel];
}

void draw(const Atlas& a, NSSize size, Action hovered) {
    const auto& f=*a.ground;
    auto g=context();
    CGContextSaveGState(g);
    CGContextSetLineCap(g,kCGLineCapRound);
    landscape::draw(a,size);
    telemetry(size,f,a.tape.visible,a.flightData);
    controls(size,f,hovered);
    CGContextRestoreGState(g);
}
} // namespace viewer::groundView
