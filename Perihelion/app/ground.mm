#include "ground.hpp"
#include "display.hpp"
#include "drawing.hpp"

#include <cmath>
#include <numbers>

namespace viewer::groundView {
using namespace drawing;
namespace {
using solar::Ground;
using Phase=Ground::Phase;
constexpr Color mint=0x75edc1, gold=0xffc882, danger=0xff856b, panel=0x081223;

struct Lens {
    double scale, originX, originY;
    Lens(NSSize size, const Ground& flight) {
        const double half=(size.width-235)*.5;
        const double center=std::clamp(Ground::target*.5,flight.x-45.,flight.x+45.);
        scale=std::min({(2*half)/142.,(size.height-332.)/(49.+std::clamp(flight.y,0.,180.)),10.});
        originX=211+half-center*scale;
        originY=174-std::max(0.,flight.y-180.)*scale;
    }
    double x(double meters) const { return originX+scale*meters; }
    double y(double meters) const { return originY+scale*meters; }
};

void fill(double x,double y,double w,double h,Color color,double alpha=1) {
    auto g=context();
    CGContextSetFillColorWithColor(g,ink(color,alpha).CGColor);
    CGContextFillRect(g,CGRectMake(x,y,w,h));
}

void polygon(std::initializer_list<CGPoint> points,Color color,double alpha=1) {
    auto g=context();
    CGContextSetFillColorWithColor(g,ink(color,alpha).CGColor);
    CGContextBeginPath(g);
    CGContextAddLines(g,points.begin(),points.size());
    CGContextClosePath(g);
    CGContextFillPath(g);
}

// Distant ridges move by a fraction of the foreground displacement. The
// distant terrain and clouds are decorative. Only Ground::terrain collides.
void landscape(NSSize size, const Ground& f, const Lens& lens) {
    const double w=size.width,h=size.height;
    const double base=std::max(-.7*h,lens.originY);
    const double horizon=base+.12*(h-174);
    auto gradient=[[NSGradient alloc] initWithColorsAndLocations:
        ink(0xffba80),0.,ink(0xca8998),.17,ink(0x465382),.43,ink(0x162b51),.7,ink(0x060e1e),1.,nil];
    fill(0,0,w,h,0x142137);
    [gradient drawInRect:NSMakeRect(0,std::max(0.,base),w,h-std::max(0.,base)) angle:90];
    const double night=std::clamp(f.y/12000.,0.,.94);
    if (night>0) fill(0,0,w,h,0x030916,night);
    for (int i=1;i<=95;++i) {
        const double x=std::fmod(i*129.287+i*i*39.12,w);
        const double y=h*(.55+.45*std::fmod(i*.618034,1.));
        dotAt(x,y,(i%7==0?1.:.55),white,.22+.08*(i%4));
    }
    const double sunX=.79*w, sunY=horizon+.082*h;
    if (sunY>0 && night<.8) {
        glow(sunX,sunY,150,0xff963f,.48);
        dotAt(sunX,sunY,std::min(23.,w*.017),0xffedc1,.96);
        glow(sunX,sunY,50,0xffd69a,.52);
    }
    for (int k=0;k<14;++k) {
        const double x=w*std::fmod(k*.381966,1.);
        const double y=horizon+h*(.07+.21*std::fmod(k*.3841,1.));
        const double width=50.+26*(k%5);
        polygon({{x-width,y},{x-18,y+3},{x+width,y+4},{x,y-1}},0xffc4a4,.16*(1-night));
    }
    auto g=context();
    for (int k=0;k<3;++k) {
        const double floor=horizon-k*.048*h;
        if (floor+100<0) continue;
        CGContextBeginPath(g);
        CGContextMoveToPoint(g,0,0);
        for (double i=0;i<w+5;i+=4) {
            const double p=i+96*k+f.x*(.08+k*.12);
            const double ridge=.033*std::sin(p*.012)+.022*std::cos(p*.022)
                              +.008*std::sin(p*.083)+.002*std::cos(p*.22);
            CGContextAddLineToPoint(g,i,floor+h*ridge);
        }
        CGContextAddLineToPoint(g,w,0);
        CGContextClosePath(g);
        CGContextSetFillColorWithColor(g,ink(k==0?0x705876:k==1?0x423e61:0x252c49).CGColor);
        CGContextFillPath(g);
    }
    if (lens.originY<0) return;
    for (int k=0;k<4;++k) {
        const double y=base+8+k*3;
        for (double i=std::fmod(-f.x*.6,29.);i<w;i+=29.) {
            if (std::sin(i*.1+k)>-.5)
                dotAt(i,y+2*std::sin(i),k?.7:1.2,k%2?0xffbe80:0xffe6bc,.64);
        }
    }

    CGContextBeginPath(g);
    CGContextMoveToPoint(g,0,0);
    for (double x=0;x<w+3;x+=2)
        CGContextAddLineToPoint(g,x,lens.y(Ground::terrain((x-lens.originX)/lens.scale)));
    CGContextAddLineToPoint(g,w,0);
    CGContextClosePath(g);
    CGContextSetFillColorWithColor(g,ink(0x111d2d).CGColor);
    CGContextSetStrokeColorWithColor(g,ink(0x605267).CGColor);
    CGContextSetLineWidth(g,1.6);
    CGContextDrawPath(g,kCGPathFillStroke);
    fill(0,0,w,base-15,0x090f1d,.77);
}

void tower(double elapsed) {
    // All coordinates here and in the vehicle drawing are local meters.
    constexpr Color steel=0x29344a, edge=0x536178;
    for (int i=0;i<8;++i) {
        const double y=i*5.;
        fill(-15,y,6,5,steel,.26);
        line(-15,y,-9,y+5,steel,1,.31);
        line(-9,y,-15,y+5,edge,1,.21);
        fill(-15.5,y,7,.55,steel);
        fill(-15.5,y+.55,7,.15,0xeea66c);
        if (i%2) dotAt(-14.6,y+1,.18,0xffcb89,1);
    }
    for (double x:{-15.,-9.}) {
        fill(x-.31,0,.62,40,steel);
        fill(x+.12,0,.19,40,edge);
    }
    fill(-16,39,8,2,steel);
    fill(-16,41,8,.35,0xfbba70);
    fill(-13,41,.23,5,steel);
    fill(-10,41,.18,3,steel);
    fill(-8.8,28,5.5,.7,steel);
    line(-9,24,-3.3,28,steel,1,.41);
    line(-10.2,45,-2,37,steel,.88,.13);
    fill(-13.2,37,11.4,.46,steel);
    line(-13.2,37,-12.8,46,steel,.9,.13);
    const double pulse=.65+.35*std::cos(5*elapsed);
    dotAt(-12.9,46,.32,0xff7c62,pulse);
    glow(-12.9,46,2,0xff6642,pulse*.62);
    for (int i=0;i<3;++i) {
        const double x=-31.+5*i,h=9.+(i%2)*2;
        box(NSMakeRect(x,0,4.4,h),1.8,0x8792a4,1);
        fill(x+.4,0,1.4,h-.55,0x47546c);
        fill(x+3.1,0,.51,h-.38,0xedd3b6);
        for (int j=1;j<4;++j) fill(x,j*2.15,4.4,.21,0x26364d);
    }
    fill(-32,0,16,1.4,steel);
    line(-29,2.4,-12,2.4,edge,1,.33);
    line(-29,1.8,-12,1.8,steel,1,.4);
}

void pad(double x, Color color) {
    const double r=Ground::padRadius;
    fill(x-r,-1.7,2*r,1.7,0x35475d);
    fill(x-r,-.32,2*r,.32,color);
    for (double s:{-1.,1.}) {
        line(x+s*(r-.5),0,x+s*(r-.5),2.1,0x324359,1,.22);
        dotAt(x+s*(r-.5),2.1,.26,color,1);
        glow(x+s*(r-.5),2.1,2.3,color,.57);
        for (int i=0;i<3;++i)
            line(x+s*(7+i),-1.6,x+s*(7.8+i),-.45,color,.76,.32);
    }
}

void rocket(double tilt,double power,double seconds,double clearance) {
    auto g=context();
    CGContextSaveGState(g);
    CGContextRotateCTM(g,-tilt*std::numbers::pi/180.);
    if (power>0) {
        const double length=power*(17.+1.4*std::sin(79*seconds));
        const double end=std::max(-clearance,2.5-length);
        glow(0,2.8,8,0xff9633,.51);
        polygon({{-1.4,2.8},{-2.2,1.1},{-1.04,end*.65},{0,end},{1.04,end*.65},{2.2,1.1},{1.4,2.8}},0xffac76,.87);
        polygon({{-1.,2.8},{-1.5,1.2},{-.66,end*.55},{0,end*.85},{.66,end*.55},{1.5,1.2},{1.,2.8}},0xb6ddff,1);
        polygon({{-.84,2.8},{0,end*.55},{.84,2.8}},0xffffff,1);
    }
    polygon({{-1.48,2.5},{-.77,5},{.77,5},{1.48,2.5}},0x151d31,1);
    fill(-1.48,2.48,2.96,.28,0x61718a);
    for (double s:{-1.,1.}) {
        polygon({{2.1*s,23.8},{3.47*s,21.5},{3.47*s,19.5},{2.1*s,20.2}},0x1b2c47);
        polygon({{2*s,11.5},{3.82*s,5.1},{3.82*s,3.8},{2*s,5.1}},0x233d5b);
        line(1.7*s,8.1,4.2*s,.24,0x192132,1,.56);
        line(2.2*s,4.1,4.2*s,.24,0x95a3b6,1,.24);
        fill(4.2*s-.84,0,1.68,.37,0x141d2a);
    }
    auto body=[NSBezierPath bezierPath];
    [body moveToPoint:{-2.24,4.3}];
    [body lineToPoint:{-2.24,26}];
    [body curveToPoint:{0,32} controlPoint1:{-2.24,28.5} controlPoint2:{-.86,31.2}];
    [body curveToPoint:{2.24,26} controlPoint1:{.86,31.2} controlPoint2:{2.24,28.5}];
    [body lineToPoint:{2.24,4.3}];
    [body closePath];
    auto metal=[[NSGradient alloc] initWithColorsAndLocations:
        ink(0x56697d),0.,ink(0xafc2d0),.32,ink(0xfdfbf0),.72,ink(0xf8cca2),1.,nil];
    [metal drawInBezierPath:body angle:0];
    fill(-2.24,4.3,4.48,1.7,0x172b46);
    fill(-2.24,6.35,4.48,.29,0x243b59);
    fill(-2.24,21,4.48,1.6,0x152840);
    fill(-2.24,22.64,4.48,.28,mint);
    for (double y:{10.2,18.3,24.6}) line(-2.24,y,2.24,y,0x344964,.42,.13);
    dotAt(.35,26.2,1.08,0x233c5a,1);
    dotAt(.52,26.45,.42,0x72d7fb,1);
    polygon({{-.91,13.3},{.53,16.9},{1.6,13.3},{.52,14.4}},0x233c5a);
    fill(-1.95,6.9,.38,13.5,0x48576e,.72);
    CGContextRestoreGState(g);
}

void range(NSSize size, const Ground& f) {
    const Lens lens(size,f);
    landscape(size,f,lens);
    drawPad(lens.originX,lens.originY,32*lens.scale,f.seconds());
    auto g=context();
    CGContextSaveGState(g);
    CGContextTranslateCTM(g,lens.originX,lens.originY);
    CGContextScaleCTM(g,lens.scale,lens.scale);
    pad(Ground::target,mint);
    if (f.thrust()>0 && f.height()<18) {
        const double t=f.seconds();
        for (int j=1;j<=16;++j) {
            const double p=std::fmod(t*1.25+j*.618,1.);
            const double x=f.x+(j%2?1:-1)*p*18;
            dotAt(x,Ground::terrain(x)+1.4+p*j*.32,1+p*3.1,0xffddb4,
                  .46*(1-p)*(1-f.height()/18));
        }
    }
    CGContextTranslateCTM(g,f.x,f.y);
    rocket(f.tilt,f.thrust()/Ground::maxThrust,f.seconds(),f.height());
    CGContextRestoreGState(g);
    if (lens.originY>140) {
        const auto label=[&](double x,NSString* title, Color color) {
            const auto center=lens.x(x);
            if (center<55 || center>size.width-55) return;
            text(title,center,139,11,color,.5,true,1,true);
        };
        label(0,@"01  LAUNCH",cyan);
        label(Ground::target,@"02  LANDING",mint);
    }
    const double x=lens.x(f.x), y=lens.y(f.y);
    if (f.height()>9 && x+86<size.width && lens.originY>130) {
        const double u=x+6*lens.scale+8,bottom=lens.y(Ground::terrain(f.x));
        line(u,bottom,u,y,white,.43);
        line(u-4,bottom,u+4,bottom,white,.8);
        line(u-4,y,u+4,y,white,.8);
        if (y-bottom>35) {
            box(NSMakeRect(u-34,(bottom+y)*.5-10,68,20),6,panel,.86);
            text([NSString stringWithFormat:@"%.1f m",f.height()],u,(bottom+y)*.5,11,white,.5,true);
        }
    }
}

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
    dotAt(247,h-34,4,signal,1);
    text(phaseName(f),260,h-34,11,signal,0,true,1,true);
    text([NSString stringWithFormat:@"T + %06.2f s",f.seconds()],242,h-61,16,white,0,true,0,true);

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
        std::abs(f.vx)<=Ground::maxLateral ? mint : gold);
    row(240,@"To pad 02",[NSString stringWithFormat:@"%+.1f m",Ground::target-f.x],white);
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
                  f.peak,std::abs(f.vy),std::abs(f.vx)];
    } else if (f.phase==Phase::ready && !f.automatic &&
               Ground::maxThrust*f.throttle*std::cos(f.tilt*std::numbers::pi/180.)<=Ground::gravity*f.mass()) {
        title=@"Increase throttle for liftoff";
        subtitle=@"Vertical thrust must exceed weight";
    } else if (f.phase==Phase::flying) {
        title=f.automatic?f.approaching?@"Guided landing":@"Guided ascent":@"Manual flight";
        subtitle=f.automatic?@"Use the arrows to take control":@"Press A for landing guidance";
    }
    const double x=(w+214)*.5;
    text(title,x,h-103,17,white,.5,false,0,true);
    text(subtitle,x,h-127,12,white,.5);
    if (!f.done()) text(@"Touchdown   ≤ 3 m/s vertical    ·    ≤ 2 m/s lateral    ·    ≤ 7° tilt",
                        x,h-148,11,white,.5);
    if (h>614) {
        box(NSMakeRect(l,h-397,r-l,57),12,panel,.84,.12);
        text(f.done()?@"Fuel used":@"Hover throttle",l+15,h-357,11,dim);
        NSString* value=f.done()?[NSString stringWithFormat:@"%.0f kg",Ground::capacity-f.fuel]:
            [NSString stringWithFormat:@"%.1f%%",100*f.mass()*Ground::gravity/Ground::maxThrust];
        text(value,r-15,h-357,12,mint,1,true);
        text(f.done()?@"R  Reset flight":@"Upright, still air",l+15,h-379,11,dim);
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

void drawPad(double x, double y, double rocketHeight, double seconds) {
    auto g=context();
    CGContextSaveGState(g);
    CGContextTranslateCTM(g,x,y);
    CGContextScaleCTM(g,rocketHeight/32.,rocketHeight/32.);
    tower(seconds);
    pad(0,cyan);
    CGContextRestoreGState(g);
}

void drawRocket(double x, double y, double height, double tiltDegrees, double power, double seconds) {
    auto g=context();
    CGContextSaveGState(g);
    CGContextTranslateCTM(g,x,y);
    CGContextScaleCTM(g,height/32.,height/32.);
    rocket(tiltDegrees,power,seconds,1e6);
    CGContextRestoreGState(g);
}

void begin(Atlas& a) { a.ground.emplace(); }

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
        phaseName(f),f.automatic?@"guided":@"manual",f.height(),f.vy,f.vx,Ground::target-f.x,100*f.throttle,f.tilt,f.fuel];
}

void draw(const Atlas& a, NSSize size, Action hovered) {
    const auto& f=*a.ground;
    auto g=context();
    CGContextSaveGState(g);
    CGContextSetLineCap(g,kCGLineCapRound);
    range(size,f);
    telemetry(size,f);
    controls(size,f,hovered);
    CGContextRestoreGState(g);
}
} // namespace viewer::groundView
