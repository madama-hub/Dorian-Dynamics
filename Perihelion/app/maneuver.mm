#include "maneuver.hpp"
#include "drawing.hpp"
#include "lunar.hpp"
#include "spacecraft.hpp"

#include <numbers>

namespace viewer::maneuver {
using namespace drawing;
namespace {
constexpr Color mint=0x70edbe, amber=0xffbf69, red=0xff947f, panel=0x0d1724;
constexpr double left=79, right=212, limit=3000;
constexpr int daySteps=solar::Timeline::perDay;
constexpr double tau=2*std::numbers::pi;

double magnitude(const solar::Maneuver& m) {
    return std::hypot(m.prograde,m.radial,m.normal);
}

double inclination(const solar::Prediction& p) {
    const auto h=lunarView::cross(p.after.position,p.after.velocity);
    return std::atan2(std::hypot(h.x,h.y),h.z)*360/tau;
}

NSString* delay(const Atlas& a) {
    const double seconds=a.plan->delaySteps*a.time.run().state().step_seconds();
    if (!seconds) return @"Now";
    return [NSString stringWithFormat:@"+%02d:%02d:%04.1f",int(seconds)/3600,int(seconds)/60%60,
            std::fmod(seconds,60.)];
}

NSString* status(const Atlas& a) {
    const auto& p=a.prediction;
    if (a.apsisUnavailable) return @"No usable apsis within 24 h";
    if (!magnitude(*a.plan)) return @"Set a nonzero Δv";
    if (!p.valid && p.impact) return @"Impact before burn";
    if (!p.valid) return @"Burn unavailable at this time";
    if (p.impact) return @"Impact predicted";
    if (p.escape) return @"Earth escape trajectory";
    return a.plan->delaySteps ? @"Coast to burn and pause" : @"Burn now and pause";
}

// Keep the full predicted arc in frame, including a long departure trajectory.
// Preserve any zoom or rotation the user has applied while editing.
double extent(const Atlas& a) {
    double r=norm(a.time.run().flight()->state.position);
    for (auto v:a.prediction.approach) r=std::max(r,norm(v));
    for (auto v:a.prediction.path) r=std::max(r,norm(v));
    return std::max(r,solar::earthRadius);
}

void update(Atlas& a, solar::Maneuver m) {
    a.apsisUnavailable=false;
    m.delaySteps=std::clamp(m.delaySteps,0,daySteps);
    for (double* x:{&m.prograde,&m.radial,&m.normal})
        *x=std::clamp(*x,-limit,limit);
    const auto& old=*a.plan;
    if (m.delaySteps==old.delaySteps && m.prograde==old.prograde &&
        m.radial==old.radial && m.normal==old.normal) return;
    const double previous=extent(a);
    a.plan=m;
    a.prediction=a.time.predict(m);
    a.camera.distance*=extent(a)/previous;
    a.camera.zoom(0);
}

struct Field {
    Action slider, less, more;
    NSString* title;
    double value;
    Color color;
};

struct Button { Action action; NSRect rect; NSString* label; };

struct Controls {
    double h, w, pitch, bottom;
    std::array<Field,4> fields;
    std::array<Button,5> buttons;

    Controls(const solar::Maneuver& m, NSSize size) :
        h(size.height), w(size.width), pitch(std::clamp((h-268)/4,54.,80.)),
        bottom(h-302-3*pitch),
        fields{{
            {Action::burnDelay,Action::burnEarlier,Action::burnLater,@"Burn delay",double(m.delaySteps),amber},
            {Action::burnPrograde,Action::lessPrograde,Action::morePrograde,@"Prograde",m.prograde,mint},
            {Action::burnRadial,Action::lessRadial,Action::moreRadial,@"Radial",m.radial,cyan},
            {Action::burnNormal,Action::lessNormal,Action::moreNormal,@"Normal",m.normal,0xc3acff}
        }},
        buttons{{
            {Action::burnRaise,NSMakeRect(39,h-184,66,30),@"Raise"},
            {Action::burnLower,NSMakeRect(112,h-184,66,30),@"Lower"},
            {Action::burnPlane,NSMakeRect(185,h-184,66,30),@"Tilt"},
            {Action::cancelBurn,NSMakeRect(w-266,31,76,34),@"Cancel"},
            {Action::executeBurn,NSMakeRect(w-182,31,142,34),@"Execute burn   ↵"}
        }} {}
    double y(int k) const { return h-232-k*pitch; }
    NSRect less(int k) const { return NSMakeRect(39,y(k)-13,27,26); }
    NSRect more(int k) const { return NSMakeRect(224,y(k)-13,27,26); }
};

void panelControls(const Atlas& a, const Controls& c, Action hovered) {
    box(NSMakeRect(28,c.bottom,235,c.h-112-c.bottom),16,panel,.98,.15);
    text(@"PLAN MANEUVER",43,c.h-136,11,amber,0,true,1,true);
    auto button=[&](Button b) {
        const bool execute=b.action==Action::executeBurn;
        const bool disabled=execute && !a.prediction.valid;
        const bool hot=hovered==b.action && !disabled;
        Color bg=hot?0x28445d:0x142232, fg=disabled?dim:white;
        if (execute && !disabled) {
            bg=a.prediction.impact?red:hot?0xffdba9:amber;
            fg=sky;
        }
        box(b.rect,8,bg,1,.15);
        text(b.label,NSMidX(b.rect),NSMidY(b.rect),execute?13:12,fg,.5,false,0,true);
    };
    for (auto b:c.buttons) button(b);
    for (int k=0;k<4;++k) {
        const auto& f=c.fields[k];
        const double y=c.y(k);
        text(f.title,42,y+27,12,white,0,false,0,true);
        NSString* value=k?[NSString stringWithFormat:std::round(f.value)==f.value?@"%+.0f m/s":@"%+.2f m/s",f.value]:delay(a);
        text(value,249,y+27,12,f.color,1,true,0,true);
        button({f.less,c.less(k),@"−"});
        button({f.more,c.more(k),@"+"});
        // Quadratic response reserves the middle of each slider for small burns.
        const double t=k?.5+.5*std::copysign(std::sqrt(std::abs(f.value)/limit),f.value)
                         :std::sqrt(f.value/daySteps);
        const double x=left+t*(right-left), zero=k?(left+right)*.5:left;
        line(left,y,right,y,dim,.32,3);
        if (k) line(zero,y-5,zero,y+5,dim,.9);
        line(zero,y,x,y,f.color,1,3);
        dotAt(x,y,hovered==f.slider?10:8,f.color,.24);
        dotAt(x,y,5.5,f.color,1);
    }
    line(42,c.bottom+44,248,c.bottom+44,dim,.22);
    text(@"Total Δv",42,c.bottom+22,13,white,0,false,0,true);
    text([NSString stringWithFormat:@"%.1f m/s",magnitude(*a.plan)],248,c.bottom+22,15,amber,1,true,0,true);
    if (c.bottom>62) text(@"1  Raise      2  Lower      3  Tilt",31,c.bottom-24,11,dim);
    if (c.bottom>87) text(@"← →  Delay      ↑ ↓  Prograde",31,c.bottom-46,11,dim);
    if (c.bottom>140) {
        text(@"A / P  Circularize at the next",31,c.bottom-83,11,dim);
        text(@"apogee or perigee.",31,c.bottom-103,11,dim);
    }
}

NSString* metric(double number, NSString* units) {
    return [NSString stringWithFormat:std::abs(number)<1e5?@"%.1f %@":@"%.3g %@",number,units];
}

void results(const Atlas& a, NSSize size) {
    const auto& p=a.prediction;
    const double w=size.width, col=(w-346)/4;
    box(NSMakeRect(286,24,w-314,110),16,panel,.98,.17);
    auto label=[&](int i, NSString* name, NSString* value, Color color) {
        const double x=302+i*col;
        text(name,x,112,10,dim,0,true,.8,true);
        text(p.valid?value:@"—",x,89,w<940?13:16,color,0,true,0,true);
    };
    label(0,@"PERIGEE",metric(p.perigeeKm,@"km"),p.impact?red:amber);
    label(1,@"APOGEE",p.escape?@"Unbound":metric(p.apogeeKm,@"km"),amber);
    label(2,@"PERIOD",p.escape?@"—":metric(p.periodSeconds/60,@"min"),white);
    label(3,@"INCLINATION",[NSString stringWithFormat:@"%.2f°",inclination(p)],white);
    line(302,71,w-43,71,dim,.2);
    const bool branch=a.time.currentTicks()<a.time.latestTicks();
    const auto color=!p.valid || p.impact?red:p.escape?amber:mint;
    dotAt(307,branch?57:48,3.8,color,1);
    text(status(a),319,branch?57:48,w<920?11:13,color,0,false,0,true);
    if (branch) text(@"Replaces later history",319,38,11,amber);
}

// Draw the osculating guide independently from the numerical prediction. A
// dimmed segment lies on the far side of the solid Earth from the camera.
void arc(const View& view, const Points& points, Color color, double width, bool dashed=false) {
    if (points.size()<2) return;
    auto visible=[&](Vec3 point) {
        const auto d=point-view.eye;
        const double dd=dot(d,d);
        return dd>0 && norm(view.eye+std::clamp(-dot(view.eye,d)/dd,0.,1.)*d)>=solar::earthRadius;
    };
    NSBezierPath* nearPath=[NSBezierPath bezierPath];
    NSBezierPath* farPath=[NSBezierPath bezierPath];
    NSBezierPath* current=nil;
    auto last=view.project(points.front());
    for (std::size_t k=1;k<points.size();++k) {
        const auto p=view.project(points[k]);
        if (p.depth>1e5 && last.depth>1e5) {
            NSBezierPath* path=visible(points[k])?nearPath:farPath;
            if (path!=current) [path moveToPoint:{last.x,last.y}];
            [path lineToPoint:{p.x,p.y}];
            current=path;
        } else current=nil;
        last=p;
    }
    auto stroke=[&](NSBezierPath* path,double opacity) {
        if (dashed) {
            const CGFloat pieces[]={5,5};
            [path setLineDash:pieces count:2 phase:0];
        }
        path.lineCapStyle=NSLineCapStyleRound;
        path.lineJoinStyle=NSLineJoinStyleRound;
        path.lineWidth=width+2.6;
        [ink(sky,.7) setStroke];
        [path stroke];
        path.lineWidth=width;
        [ink(color,opacity) setStroke];
        [path stroke];
    };
    stroke(farPath,.57);
    stroke(nearPath,1.);
}

void paths(const Atlas& a, const View& view, NSSize size) {
    const auto& p=a.prediction;
    const auto& craft=a.time.run().flight()->state;
    const auto now=view.project(craft.position);
    const auto node=view.project(p.before.position);
    const double w=size.width, h=size.height;
    const auto bounds=NSMakeRect(274,141,w-274,h-237);
    const auto onMap=[&](Pixel point) {
        return point.depth>1e5 && NSPointInRect({point.x,point.y},bounds);
    };
    auto g=context();
    CGContextSaveGState(g);
    CGContextClipToRect(g,bounds);
    const lunarView::Ellipse orbit(craft.position,craft.velocity,a.bodies()[solar::earthIndex].mu);
    if (orbit.bound()) {
        Points reference;
        reference.reserve(257);
        for (int k=0;k<=256;++k) {
            const double angle=tau*k/256;
            reference.push_back(orbit.point(std::cos(angle),std::sin(angle)));
        }
        arc(view,reference,cyan,1.55,true);
    }
    arc(view,p.approach,mint,2);
    arc(view,p.path,amber,2.4);
    if (onMap(now)) {
        dotAt(now.x,now.y,8,sky,.9);
        dotAt(now.x,now.y,5.4,mint,1);
        dotAt(now.x,now.y,2,white,1);
    }
    if (p.valid && onMap(node)) {
        // The arrow shows the projected direction only. Its screen length
        // stays fixed so a small insertion correction remains readable.
        const auto tip=view.project(p.before.position+p.deltaV);
        const double dx=tip.x-node.x, dy=tip.y-node.y, length=std::hypot(dx,dy);
        CGContextSaveGState(g);
        CGContextTranslateCTM(g,node.x,node.y);
        glow(0,0,26,amber,.4);
        if (length>1e-8 && tip.depth>0) {
            CGContextSaveGState(g);
            CGContextRotateCTM(g,std::atan2(dy,dx));
            CGContextSetLineCap(g,kCGLineCapRound);
            for (auto color:{sky,amber}) {
                const double width=color==sky?4.6:2.;
                line(8,0,37,0,color,1,width);
                line(29,5,37,0,color,1,width);
                line(29,-5,37,0,color,1,width);
            }
            CGContextRestoreGState(g);
        }
        CGContextRotateCTM(g,tau/8);
        box(NSMakeRect(-8,-8,16,16),2,sky,1);
        box(NSMakeRect(-6,-6,12,12),2,amber,1);
        box(NSMakeRect(-3,-3,6,6),1,sky,1);
        CGContextRestoreGState(g);
    }
    if (p.impact && !p.path.empty() && norm(p.path.back())<=solar::earthRadius) {
        const auto hit=view.project(p.path.back());
        if (onMap(hit)) {
            dotAt(hit.x,hit.y,9,sky,.9);
            for (int s:{-1,1}) line(hit.x-4,hit.y+4*s,hit.x+4,hit.y-4*s,red,1,2.3);
        }
    }
    CGContextRestoreGState(g);

    const double y=h-114;
    box(NSMakeRect(286,y-14,367,28),9,panel,.90,.12);
    line(299,y,305,y,cyan,1,1.7);
    line(310,y,316,y,cyan,1,1.7);
    text(@"Current",323,y,11,white);
    dotAt(387,y,4,mint,1);
    text(@"Probe",397,y,11,white);
    CGContextSaveGState(g);
    CGContextTranslateCTM(g,451,y);
    CGContextRotateCTM(g,tau/8);
    box(NSMakeRect(-4,-4,8,8),1,amber,1);
    CGContextRestoreGState(g);
    text(@"Burn",462,y,11,white);
    line(507,y,523,y,amber,1,2.4);
    text(p.escape || p.periodSeconds>solar::day ? @"After burn · 24 h" : @"After burn",531,y,11,white);
}

} // namespace

void fit(Atlas& a) {
    spacecraft::fit(a);
    a.camera.distance=std::clamp(5.1*extent(a),2e7,Camera::maxDistance);
}

void begin(Atlas& a) {
    if (a.plan || !a.time.run().inFlight() || a.time.run().flight()->landed()) return;
    a.previousCamera=a.camera;
    a.apsisUnavailable=false;
    a.plan.emplace();
    a.prediction=a.time.predict(*a.plan);
    fit(a);
}

void slide(Atlas& a, Action field, double x) {
    if (!a.plan) return;
    auto m=*a.plan;
    const double t=std::clamp((x-left)/(right-left),0.,1.);
    const double s=2*t-1;
    const double value=std::round(limit*s*std::abs(s));
    switch (field) {
        case Action::burnDelay: m.delaySteps=int(std::lround(daySteps*t*t)); break;
        case Action::burnPrograde: m.prograde=value; break;
        case Action::burnRadial: m.radial=value; break;
        case Action::burnNormal: m.normal=value; break;
        default: return;
    }
    update(a,m);
}

void edit(Atlas& a, Action action) {
    if (!a.plan) return;
    auto m=*a.plan;
    switch (action) {
        case Action::cancel: case Action::cancelBurn:
            a.camera=a.previousCamera;
            a.plan.reset();
            a.prediction={};
            return;
        case Action::executeBurn: {
            const auto before=a.time.currentTicks();
            if (!a.apsisUnavailable && a.prediction.valid && a.time.execute(m)) {
                history::mapBurn(a,before);
                a.plan.reset();
                a.prediction={};
                a.guides=true;
            }
            return;
        }
        case Action::roundApogee: case Action::roundPerigee: {
            auto circular=a.time.circularizeAtApsis(action==Action::roundApogee);
            if (!circular) {
                a.apsisUnavailable=true;
                a.plan=solar::Maneuver{0,0,0,0};
                a.prediction={};
                return;
            }
            update(a,*circular);
            return;
        }
        case Action::fit: return fit(a);
        case Action::zoomIn: return a.camera.zoom(-.17);
        case Action::zoomOut: return a.camera.zoom(.17);
        case Action::burnRaise: m={m.delaySteps,100,0,0}; break;
        case Action::burnLower: m={m.delaySteps,-50,0,0}; break;
        case Action::burnPlane: m={m.delaySteps,0,0,300}; break;
        case Action::burnEarlier: --m.delaySteps; break;
        case Action::burnLater: ++m.delaySteps; break;
        case Action::lessPrograde: --m.prograde; break;
        case Action::morePrograde: ++m.prograde; break;
        case Action::lessRadial: --m.radial; break;
        case Action::moreRadial: ++m.radial; break;
        case Action::lessNormal: --m.normal; break;
        case Action::moreNormal: ++m.normal; break;
        default: return;
    }
    update(a,m);
}

void draw(const Atlas& a, const View& view, NSSize size, Action hovered) {
    spacecraft::drawEarth(a,view,size);
    paths(a,view,size);
    results(a,size);
    panelControls(a,Controls(*a.plan,size),hovered);
}

Action pick(const Atlas& a, NSPoint p, NSSize size) {
    const Controls c(*a.plan,size);
    for (const auto& b:c.buttons) if (NSPointInRect(p,b.rect))
        return b.action==Action::executeBurn && !a.prediction.valid?Action::none:b.action;
    for (int k=0;k<4;++k) {
        if (NSPointInRect(p,c.less(k))) return c.fields[k].less;
        if (NSPointInRect(p,c.more(k))) return c.fields[k].more;
        if (NSPointInRect(p,NSMakeRect(left-8,c.y(k)-12,right-left+16,24))) return c.fields[k].slider;
    }
    return Action::none;
}

NSString* description(const Atlas& a) {
    const auto& m=*a.plan;
    const auto& p=a.prediction;
    NSString* apogee=p.escape?@"unbound":metric(p.apogeeKm,@"km");
    NSString* result=p.valid?[NSString stringWithFormat:@"perigee %.1f km, apogee %@, inclination %.2f degrees",
        p.perigeeKm,apogee,inclination(p)]:@"no prediction";
    return [NSString stringWithFormat:@"Maneuver preview, delay %@, prograde %+.0f, radial %+.0f, normal %+.0f m/s, total %.1f m/s, %@, %@",
        delay(a),m.prograde,m.radial,m.normal,magnitude(m),result,status(a)];
}
} // namespace viewer::maneuver
