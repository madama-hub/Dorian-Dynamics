#include "ground.hpp"
#include "display.hpp"
#include "landscape.hpp"
#include "drawing.hpp"

#include <cmath>
#include <numbers>

namespace viewer::groundView {
using namespace drawing;
namespace {
using solar::Ground;
using Phase=Ground::Phase;
constexpr Color mint=0x75edc1, gold=0xffc882, danger=0xff856b, panel=0x081223;

NSString* phaseName(const Ground& f) {
    if (f.done()) return f.phase==Phase::crashed?@"HARD LANDING":f.success()?@"ON TARGET":@"OFF TARGET";
    if (f.phase==Phase::ready) return @"ON PAD";
    if (f.paused) return @"PAUSED";
    if (!f.fuel) return @"FUEL EMPTY";
    if (!f.automatic) return @"MANUAL";
    return f.approaching?@"DESCENT":f.y<18?@"LIFTOFF":@"TRANSFER";
}

void telemetry(NSSize size, const Ground& f) {
    const double w=size.width,h=size.height;
    text(@"P E R I H E L I O N",27,h-34,11,cyan,0,false,.6,true);
    text(@"Sage Flats",25,h-64,28,white,0,false,0,true);
    const Color signal=f.phase==Phase::crashed ? danger : f.paused || (!f.success() && f.done()) ? gold : mint;
    dotAt(197,h-34,4,signal,1);
    text(phaseName(f),210,h-34,11,signal,0,true,1,true);
    text([NSString stringWithFormat:@"T + %06.2f s",f.seconds()],194,h-61,16,white,0,true,0,true);

    const double l=24, r=219;
    box(NSMakeRect(l,h-328,r-l,233),15,panel,.9,.16);
    text(@"ABOVE TERRAIN",l+15,h-117,10,dim,0,true,1,true);
    text([NSString stringWithFormat:@"%.1f m",f.height()],l+15,h-144,21,white,0,true,0,true);
    line(l+15,h-166,r-15,h-166,dim,.26);
    auto row=[&](double y, NSString* name, NSString* value, Color c) {
        text(name,l+15,h-y,12,dim);
        text(value,r-15,h-y,12,c,1,true);
    };
    row(188,@"Vertical",[NSString stringWithFormat:@"%+.1f m/s",f.vy],
        std::abs(f.vy)<=Ground::maxVertical ? mint : gold);
    row(214,@"Eastward",[NSString stringWithFormat:@"%+.1f m/s",f.vx],
        f.horizontalSpeed()<=Ground::maxLateral ? mint : gold);
    row(240,@"To pad 02",[NSString stringWithFormat:@"%.1f m",f.padDistance()],white);
    row(266,@"Thrust",[NSString stringWithFormat:@"%.0f kN",f.thrust()*.001],white);
    const double fuel=f.fuel/Ground::capacity;
    const Color c=fuel>.16?cyan:danger;
    row(292,@"Propellant",[NSString stringWithFormat:@"%.0f kg",f.fuel],c);
    box(NSMakeRect(l+15,h-313,r-l-30,5),2,dim,.25);
    if (fuel>0) box(NSMakeRect(l+15,h-313,(r-l-30)*fuel,5),2,c,1);

    NSString* title=@"Fly to pad 02";
    NSString* subtitle=@"Reach 120 m, then land 90 m east";
    if (f.done()) {
        title=f.success()?@"Soft landing on pad 02":f.phase==Phase::landed?@"Soft landing outside target":@"Touchdown limits exceeded";
        subtitle=[NSString stringWithFormat:@"Peak %.1f m   ·   Touchdown %.2f m/s vertical, %.2f m/s lateral",
                  f.peak,std::abs(f.vy),f.horizontalSpeed()];
    } else if (f.phase==Phase::ready && !f.automatic &&
               Ground::maxThrust*f.throttle*std::cos(f.attitude()*std::numbers::pi/180.)<=Ground::gravity*f.mass()) {
        title=@"Increase throttle for liftoff";
        subtitle=@"Vertical thrust must exceed weight";
    } else if (f.phase==Phase::flying) {
        title=f.automatic?f.approaching?@"Guided landing":@"Guided ascent":@"Manual flight";
        subtitle=f.automatic?@"Use the arrows to take control":@"Press A for landing guidance";
    }
    const double x=(w+214)*.5;
    box(NSMakeRect(x-201,h-164,402,83),14,panel,.86,.14);
    text(title,x,h-103,17,white,.5,false,0,true);
    text(subtitle,x,h-127,12,white,.5);
    if (!f.done()) text(@"Touchdown   ≤ 3 m/s vertical    ·    ≤ 2 m/s lateral    ·    ≤ 7° tilt",
                        x,h-148,11,white,.5);
    box(NSMakeRect(l,h-438,r-l,99),12,panel,.90,.12);
    row(358,@"Southward",[NSString stringWithFormat:@"%+.1f m/s",f.vz],white);
    row(383,@"Bank    Q / E",[NSString stringWithFormat:@"%+.0f°",f.bank],cyan);
    row(413,@"Offset E / S",[NSString stringWithFormat:@"%+.0f / %+.0f m",f.x-Ground::target,f.z],white);
    if (h>653) {
        box(NSMakeRect(l,h-507,r-l,57),12,panel,.84,.12);
        text(f.done()?@"Fuel used":@"Hover throttle",l+15,h-467,11,dim);
        NSString* value=f.done()?[NSString stringWithFormat:@"%.0f kg",Ground::capacity-f.fuel]:
            [NSString stringWithFormat:@"%.1f%%",100*f.mass()*Ground::gravity/Ground::maxThrust];
        text(value,r-15,h-467,12,mint,1,true);
        text(f.done()?@"R  Reset flight":@"Drag · Zoom · C to center",l+15,h-489,11,dim);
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
        {Action::buildRocket,NSMakeRect(w-447,h-65,119,36),@"Build rocket  W"},
        {Action::orbitMission,NSMakeRect(w-318,h-65,150,36),@"Orbit mission    O"},
        {Action::exitGround,NSMakeRect(w-157,h-65,133,36),@"Back    Esc"},
        {Action::throttleDown,small(0,-1),@"−"},
        {Action::throttleUp,small(0,1),@"+"},
        {Action::steerLeft,small(1,-1),@"←"},
        {Action::steerRight,small(1,1),@"→"},
        {Action::slower,small(2,-1),@"−"},
        {Action::faster,small(2,1),@"+"},
        {Action::groundCut,NSMakeRect(NSMinX(cut),68,NSWidth(cut),28),@"Cut engine   X"},
        {Action::reset,NSMakeRect(NSMinX(cut),36,NSWidth(cut),27),@"Reset   R"},
        {Action::groundAuto,c.rect(4),f.automatic?@"Auto  •  A":@"Manual   A"},
        {f.done()?Action::reset:ready?Action::groundLaunch:Action::play,c.rect(5),
            f.done()?@"Fly again":ready?@"Launch    ↵":f.paused?@"Resume":@"Pause"}
    };
}

void controls(NSSize size,const Ground& f, Action hovered) {
    Console c(size.width);
    box(NSMakeRect(24,22,size.width-48,88),16,panel,.98,.18);
    text(@"Throttle  ↑ ↓",c.center(0),85,12,dim,.5);
    text(@"Tilt  ← →",c.center(1),85,12,dim,.5);
    text(@"Speed  S F",c.center(2),85,12,dim,.5);
    text([NSString stringWithFormat:@"%.0f%%",100*f.throttle],c.center(0),51,13,white,.5,true,0,true);
    text([NSString stringWithFormat:@"%.0f°",f.tilt],c.center(1),51,13,white,.5,true,0,true);
    text([NSString stringWithFormat:@"%g×",Ground::rates[f.rate]],c.center(2),51,13,white,.5,true,0,true);
    for (auto [action,rect,title]:buttons(size,f)) {
        const bool primary=NSMidX(rect)>c.center(4)+1 && NSHeight(rect)>40;
        const bool selected=action==Action::groundAuto && f.automatic;
        const bool disabled=f.done() && (action==Action::groundCut || action==Action::groundAuto || action==Action::throttleUp ||
            action==Action::throttleDown || action==Action::steerLeft || action==Action::steerRight);
        const auto bg=primary?mint:selected?0x124239:action==hovered?0x344c6b:0x172638;
        box(rect,8,bg,disabled?.6:1,.16);
        const auto color=disabled?dim:primary?sky:selected?mint:action==Action::groundCut?gold:white;
        text(title,NSMidX(rect),NSMidY(rect),primary?15:NSWidth(rect)<30?16:12,color,.5,false,0,true);
    }
}

} // namespace

void begin(Atlas& a) { a.chase={}; a.ground.emplace(); }

void perform(Atlas& a, Action action) {
    auto& f=*a.ground;
    switch (action) {
        case Action::exitGround: a.ground.reset(); break;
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
    telemetry(size,f);
    controls(size,f,hovered);
    CGContextRestoreGState(g);
}
} // namespace viewer::groundView
