#include "mission.hpp"
#include "drawing.hpp"
#include "ground.hpp"
#include "spacecraft.hpp"

#include <numbers>

namespace viewer::missionView {
using namespace drawing;
namespace {
using Up=solar::Ascent::Phase;
using Down=solar::EntryFlight::Phase;
constexpr Color mint=0x75edc1, gold=0xffc882, danger=0xff886e, panel=0x091626;

struct Presentation {
    bool ready, done, success, paused;
    int rate;
    double seconds, altitude, speed, vertical, pressure, load, peakQ;
    NSString* phase;
};

Presentation read(const Atlas& a) {
    if (a.ascent) {
        const auto& f=*a.ascent;
        NSString* name=@[@"On the pad",@"First stage",@"Upper stage",@"Coast to apogee",@"Orbit achieved",@"Ascent failed"][int(f.phase)];
        return {f.phase==Up::ready,f.done(),f.success(),f.paused,f.rates[f.rate],f.seconds(),f.altitude(),
                f.speed(),f.radialSpeed(),f.dynamicPressure,f.load,f.peakQ,name};
    }
    const auto& f=*a.entry;
    NSString* name=@[@"Deorbit plan",@"Coast to entry",@"Atmospheric entry",@"Parachute descent",@"Touchdown",@"Hard landing"][int(f.phase)];
    return {f.phase==Down::ready,f.done(),f.success(),f.paused,f.rate,f.seconds(),f.altitude(),
            f.speed(),f.radialSpeed(),f.dynamicPressure,f.load,f.peakQ,name};
}

bool allowed(const Atlas& a) {
    const auto remaining=solar::Timeline::limit/solar::Timeline::ticksPerStep-a.time.run().state().steps();
    if (a.ascent) return a.ascent->done() ? remaining>=a.ascent->worldSteps() : remaining>=128;
    return a.entry->valid && remaining>=solar::Timeline::perDay;
}

void capsule(double x,double y,double scale,const solar::EntryFlight& f) {
    auto g=context();
    CGContextSaveGState(g);
    CGContextTranslateCTM(g,x,y);
    CGContextScaleCTM(g,scale,scale);
    if (f.phase==Down::chute) {
        for (int j=-3;j<=3;++j) {
            double top=124-2.4*j*j;
            line(j*3.,34,j*24.,top,0xe6ecf7,.92,1);
        }
        for (int j=-3;j<3;++j) {
            auto path=[NSBezierPath bezierPath];
            const double x0=j*24., x1=x0+24., y0=124-2.4*j*j, y1=124-2.4*(j+1)*(j+1);
            [path moveToPoint:{x0,y0}];
            [path curveToPoint:{x1,y1} controlPoint1:{x0+2,y0+12} controlPoint2:{x1-2,y1+12}];
            [path curveToPoint:{0,176} controlPoint1:{x1*.93,y1+44} controlPoint2:{x1*.64,176}];
            [path curveToPoint:{x0,y0} controlPoint1:{x0*.64,176} controlPoint2:{x0*.93,y0+44}];
            [path closePath];
            [ink(j%2?0xf56b40:0xfff0d7) setFill];
            [path fill];
        }
    } else if (f.phase==Down::entry && f.speed()>900) {
        const auto heat=std::clamp(f.load/5.,.04,1.);
        glow(0,0,85,0xff6824,heat);
        for (int j=-4;j<=4;++j)
            line(j*6.,5,j*11.,40+heat*(45+9*std::sin(12*f.seconds()+j)),gold,.52*heat,2);
    }
    auto shell=[NSBezierPath bezierPath];
    [shell moveToPoint:{-28,6}];
    [shell lineToPoint:{-11,37}];
    [shell lineToPoint:{11,37}];
    [shell lineToPoint:{28,6}];
    [shell closePath];
    auto gradient=[[NSGradient alloc] initWithColorsAndLocations:
        ink(0x68798e),0.,ink(0xb0c6d9),.36,ink(0xfff6df),.68,ink(0xedb380),1.,nil];
    [gradient drawInBezierPath:shell angle:0];
    box(NSMakeRect(-30,0,60,8),4,0x243248,1,.28);
    box(NSMakeRect(-12,33,24,6),2,0x43536e,1,.14);
    for (double dx:{-6.,6.}) {
        dotAt(dx,23,4.6,0x0c2438,1);
        dotAt(dx+1,24,2,cyan,.9);
    }
    CGContextRestoreGState(g);
}

// Follow the vehicle in an illustrative local side view. Altitude controls
// the horizon and air color. The meters and m/s in the panel are physical.
void scene(const Atlas& a,NSSize size,const Presentation& p) {
    const auto w=size.width,h=size.height;
    const auto cx=(w+232)*.5;
    const double altitude=std::max(0.,p.altitude);
    const double space=std::clamp(altitude/80000.,0.,1.);
    const double low=std::clamp(1-altitude/2600.,0.,1.);
    const double floor=153+(h-540)*.09;
    auto g=context();
    CGContextSaveGState(g);
    auto gradient=[[NSGradient alloc] initWithColorsAndLocations:ink(0xf8a765),0.,ink(0x557da3),.40,
                  ink(0x193358),.67,ink(0x060e21),1.,nil];
    [gradient drawInRect:NSMakeRect(0,0,w,h) angle:90];
    [ink(0x030916,.96*space) setFill];
    NSRectFillUsingOperation(NSMakeRect(0,0,w,h),NSCompositingOperationSourceOver);
    for (int k=1;k<290;++k) {
        const auto x=w*std::fmod(k*.75487766,1.);
        const auto y=h*std::fmod(k*.5698403+.01*std::sin(72.*k),1.);
        dotAt(x,y,(k%11==0?1.1:.6),white,(.05+.6*space)*(.35+.14*(k%5)));
    }
    const double sunX=.86*w, sunY=h*.65;
    glow(sunX,sunY,125,0xffc075,.21+.23*low);
    dotAt(sunX,sunY,15,0xffeed1,.96);
    glow(sunX,sunY,46,0xffcf81,.62);
    const double R=2.1*w, top=floor+(1-low)*.11*h, cy=top-R;
    for (int j=8;j>0;--j) {
        const double r=R+j*2.;
        CGContextSetFillColorWithColor(g,ink(0x67d9ff,.04+.09*space).CGColor);
        CGContextFillEllipseInRect(g,CGRectMake(cx-r,cy-r,2*r,2*r));
    }
    auto limb=[NSBezierPath bezierPathWithOvalInRect:NSMakeRect(cx-R,cy-R,2*R,2*R)];
    [ink(0x0c3f72) setFill];
    [limb fill];
    CGContextSaveGState(g);
    [limb addClip];
    for (int i=0;i<190;++i) {
        const auto x=w*std::fmod(i*.618034+10.-std::fmod(.00024*p.seconds,1.),1.);
        const double y=top-std::fmod(i*13.8,170.);
        line(x,y,x+12+8*(i%8),y+std::sin(i)*3,0x89b4c8,.22,1+i%6);
    }
    CGContextRestoreGState(g);
    if (low>0) {
        for (int layer=0;layer<3;++layer) {
            CGContextBeginPath(g);
            CGContextMoveToPoint(g,0,0);
            for (double x=0;x<w+5;x+=4) {
                double d=x-cx;
                const auto slope=std::clamp(std::abs(d)/155.,0.,1.);
                const auto peak=25+10*std::sin(.02*x+layer)+4*std::sin(.08*x)+2*std::cos(.29*x);
                CGContextAddLineToPoint(g,x,floor+slope*peak*(3-layer)*.95);
            }
            CGContextAddLineToPoint(g,w,0);
            CGContextSetFillColorWithColor(g,ink(layer==0?0x495169:layer==1?0x30374f:0x142034,low).CGColor);
            CGContextFillPath(g);
        }
    }
    const double rise=std::clamp(std::log1p(altitude)/std::log(12001.),0.,1.);
    const double y=floor+rise*(.5*h-floor+20);
    const double scale=std::clamp((h-270)/440.,.56,1.3);
    if (a.ascent) {
        const auto& f=*a.ascent;
        const double length=(f.stage()==1?150:94)*scale;
        if (low>0) groundView::drawPad(cx,floor-std::min(400.,altitude*.35),150*scale,p.seconds);
        const auto axis=f.tilt*std::numbers::pi/180.;
        const double thrust=f.thrust/(f.stage()==1?6e6:1.15e6);
        groundView::drawRocket(cx-length*.48*std::sin(axis),y,length,f.tilt,thrust,p.seconds);
    } else capsule(cx,y,scale,*a.entry);
    CGContextRestoreGState(g);
}

struct Button { Action action; NSRect rect; NSString* title; };
std::vector<Button> buttons(const Atlas& a, NSSize size,const Presentation& p) {
    const double w=size.width;
    const bool running=!p.ready && !p.done;
    std::vector<Button> result{
        {Action::exitGround,NSMakeRect(w-147,size.height-65,120,36),@"Back   Esc"},
        {Action::reset,NSMakeRect(42,40,96,40),@"Reset   R"},
        {Action::slower,NSMakeRect(152,40,40,40),@"−"},
        {Action::faster,NSMakeRect(272,40,40,40),@"+"}
    };
    if (running || allowed(a)) {
        const auto label=p.ready?(a.ascent?@"Launch    ↵":@"Deorbit    ↵"):
            p.done?(a.ascent?(p.success?@"Enter orbit   ↵":@"Retry   ↵"):@"Finish   ↵"):
            p.paused?@"Resume   Space":@"Pause   Space";
        result.push_back({running?Action::play:Action::groundLaunch,NSMakeRect(w-206,40,162,40),label});
    }
    return result;
}

void instruments(const Atlas& a, const Presentation& p, NSSize size) {
    double h=size.height, w=size.width;
    const auto color=p.done&&!p.success?danger:mint;
    const auto cx=(w+232)*.5;
    const bool tall=h>655;
    text(@"P E R I H E L I O N",29,h-39,11,cyan,0,false,.65,true);
    text(a.ascent?@"Orbital launch":@"Capsule return",27,h-74,25,white,0,false,0,true);
    text([NSString stringWithFormat:@"T+%02d:%02d:%02d",int(p.seconds)/3600,int(p.seconds)/60%60,int(p.seconds)%60],
         w-167,h-47,15,white,1,true,1,true);
    box(NSMakeRect(26,h-414,221,308),15,panel,.92,.17);
    text(@"ALTITUDE",43,h-129,10,dim,0,true,1,true);
    auto height=p.altitude>=10000?[NSString stringWithFormat:@"%.2f km",p.altitude/1000]:
                                  [NSString stringWithFormat:@"%.1f m",p.altitude];
    text(height,42,h-158,23,color,0,true,0,true);
    auto row=[&](int i, NSString* name, NSString* value, Color c=white) {
        const double y=h-196-i*29.;
        text(name,43,y,12,dim);
        text(value,231,y,12,c,1,true);
    };
    row(0,@"Speed",[NSString stringWithFormat:@"%.1f m/s",p.speed]);
    row(1,@"Climb rate",[NSString stringWithFormat:@"%+.1f m/s",p.vertical]);
    row(2,@"Load",[NSString stringWithFormat:@"%.2f g",p.load],p.load>5?gold:white);
    row(3,@"Dynamic q",[NSString stringWithFormat:@"%.2f kPa",p.pressure*.001]);
    row(4,@"Peak q",[NSString stringWithFormat:@"%.2f kPa",p.peakQ*.001]);
    if (a.ascent) {
        const auto& f=*a.ascent;
        row(5,@"Propellant",[NSString stringWithFormat:@"%.2f t",f.fuel*.001],cyan);
        row(6,@"Thrust",[NSString stringWithFormat:@"%.0f kN",f.thrust*.001]);
        row(7,f.success()?@"Insertion Δv":@"Pitch from up",f.success()?
            [NSString stringWithFormat:@"%.1f m/s",f.insertionDv]:
            [NSString stringWithFormat:@"%.1f°",f.tilt],gold);
        if (tall) {
            // Trace real height against mission time, including the coast.
            const double b=h-531;
            box(NSMakeRect(26,b,221,105),14,panel,.92,.17);
            text(@"ALTITUDE   /   TIME",42,b+84,10,dim,0,true,1,true);
            line(43,b+18,230,b+18,dim,.4);
            line(43,b+18,43,b+66,dim,.4);
            auto trace=[NSBezierPath bezierPath];
            [trace moveToPoint:{43,b+18}];
            NSPoint end{43,b+18};
            for (std::size_t k=1;k<f.path.size();++k) {
                end={43.+187*k/std::max(1000.,double(f.path.size())),
                    b+18+49*std::clamp((norm(f.path[k])-solar::earthRadius)/320000.,0.,1.)};
                [trace lineToPoint:end];
            }
            [ink(color) setStroke];
            trace.lineWidth=1.6;
            [trace stroke];
            dotAt(end.x,end.y,3.8,color,1);
        }
    } else {
        const auto& f=*a.entry;
        row(5,@"Peak load",[NSString stringWithFormat:@"%.2f g",f.peakLoad],gold);
        row(6,@"Deorbit Δv",f.valid?[NSString stringWithFormat:@"%.1f m/s",std::hypot(f.burn.prograde,f.burn.radial)]:@"—",gold);
        row(7,@"Chute",f.phase==Down::chute || f.success()?@"Open":@"Packed",cyan);
    }
    text(p.phase,cx,h-103,w<900?21:25,color,.5,false,0,true);
    NSString *info=nil;
    if (!allowed(a)) info=a.entry && !a.entry->valid?@"Requires a low orbit suitable for a retrograde burn":@"Too close to the timeline limit";
    else if (a.ascent) {
        const auto& f=*a.ascent;
        switch (f.phase) {
            case Up::ready: info=@"Sage Flats   /   Two stages   /   Automatic guidance"; break;
            case Up::booster: info=@"Climbing and pitching toward the horizon"; break;
            case Up::upper: info=@"Booster separated   ·   Building horizontal speed"; break;
            case Up::coast: info=@"Engines off   ·   Waiting for circularization"; break;
            case Up::orbit: info=@"Transfer position and velocity to the Solar System"; break;
            case Up::failed: info=@"Orbit missed   ·   Reset to retry"; break;
        }
    } else {
        switch (a.entry->phase) {
            case Down::ready: info=@"Target perigee 20 km   ·   Automatic parachute"; break;
            case Down::coast: info=@"Coasting toward the 120 km entry interface"; break;
            case Down::entry: info=@"Drag slows the capsule in the lower atmosphere"; break;
            case Down::chute: info=@"Canopy deployed   ·   Target 10 m/s or less"; break;
            case Down::landed: info=@"Capsule recovered   ·   Finish to retire the flight"; break;
            case Down::crashed: info=@"Touchdown above limits   ·   Reset to retry"; break;
        }
    }
    text(info,cx,h-133,w<960?12:14,white,.5);
}

} // namespace

void draw(const Atlas& a, NSSize size, Action hovered) {
    const auto p=read(a);
    scene(a,size,p);
    instruments(a,p,size);
    const auto w=size.width;
    box(NSMakeRect(26,21,w-52,79),15,panel,.97,.18);
    text([NSString stringWithFormat:@"%d×",p.rate],232,60,15,white,.5,true,0,true);
    const auto info=p.done?
        (a.entry?@"Finish removes this flight":!p.success?@"Orbit missed":
         a.time.run().flight()?@"Replaces existing flight":
         a.time.currentTicks()<a.time.latestTicks()?@"Clears later history":@"Keep the insertion state"):
        p.ready?(a.ascent?@"Guided ascent":@"Guided return"):p.paused?@"Paused":@"In flight";
    text(info,333,70,w<880?11:13,p.done?gold:white,0,false,0,true);
    text(@"S / F   Change speed",333,49,11,dim);
    for (const auto& b:buttons(a,size,p)) {
        const bool primary=b.action==Action::groundLaunch || b.action==Action::play;
        box(b.rect,8,primary?mint:b.action==hovered?0x39516c:0x18283d,1,.17);
        text(b.title,NSMidX(b.rect),NSMidY(b.rect),13,primary?sky:white,.5,false,0,true);
    }
}

Action pick(const Atlas& a, NSPoint point, NSSize size) {
    for (const auto& b:buttons(a,size,read(a))) if (NSPointInRect(point,b.rect)) return b.action;
    return Action::none;
}

void advance(Atlas& a, std::chrono::nanoseconds elapsed) {
    if (a.ascent) a.ascent->advance(elapsed);
    else a.entry->advance(elapsed);
}

void perform(Atlas& a, Action action) {
    // Surface missions are provisional. Back restores the exact original
    // orbit and playhead, even after a complete ascent or descent.
    if (action==Action::exitGround) {
        a.entry.reset();
        a.ascent.reset();
        return;
    }
    const auto p=read(a);
    if (action==Action::reset) {
        if (a.ascent) a.ascent.emplace();
        else a.entry.emplace(a.time.run().flight()->state);
        return;
    }
    if (action==Action::slower || action==Action::faster) {
        const int sign=action==Action::faster?1:-1;
        if (a.ascent) {
            auto& f=*a.ascent;
            f.rate=std::clamp(f.rate+sign,0,int(f.rates.size()-1));
        } else {
            auto& f=*a.entry;
            f.rate=std::clamp(sign==1?f.rate*2:f.rate/2,f.rates.front(),f.rates.back());
        }
        return;
    }
    if (action==Action::play && !p.ready && !p.done) {
        if (a.ascent) a.ascent->paused=!p.paused;
        else a.entry->paused=!p.paused;
        return;
    }
    if (action!=Action::groundLaunch || !allowed(a)) return;
    if (p.ready) {
        if (a.ascent) a.ascent->launch();
        else {
            // Run against the same whole-step state and local basis as B.
            const auto trial=a.time.predict(a.entry->burn);
            if (trial.valid) a.entry->launch(trial.after);
        }
    } else if (p.done && a.ascent) {
        if (!p.success) { a.ascent.emplace(); return; }
        if (a.time.insertLaunch(a.ascent->state,a.ascent->worldSteps())) {
            a.ground.reset();
            a.ascent.reset();
            a.guides=true;
            spacecraft::focus(a);
        }
    } else if (p.done && a.entry && a.time.finishReturn(p.seconds)) {
        a.entry.reset();
        a.perform(Action::lunar);
    }
}

NSString* description(const Atlas& a) {
    const auto p=read(a);
    return [NSString stringWithFormat:@"%@, %@, altitude %.1f m, speed %.1f m/s, %.1f seconds, %d times speed",
            a.ascent?@"Launch":@"Return",p.phase,p.altitude,p.speed,p.seconds,p.rate];
}
} // namespace viewer::missionView
