#include "display.hpp"
#include "drawing.hpp"
#include "catalogue.hpp"

#include <numbers>

namespace viewer {
using namespace drawing;
namespace {
using solar::initial;
constexpr double au=solar::auMeters;
constexpr std::array<Color,9> colors{0xffbf69,0xbfbab7,0xf5c78b,0x68dbff,0xff8b65,
                                      0xe9a583,0xf4de9b,0x6ee5d8,0x82a8ff};
constexpr std::array<double,9> sizes{15,4.5,6.5,7,5.5,11,9,7.5,7.5};
NSString* name(int i) {
    return i==3 ? @"Earth–Moon" : [NSString stringWithUTF8String:initial[i].name];
}

NSString* heading(int i) {
    return i ? [NSString stringWithFormat:@"%@ barycenter",name(i)] : @"Sun";
}

struct Button { Action action; NSRect rect; NSString* title; };
std::array<Button,8> buttons(const Atlas& atlas, NSSize size) {
    const double h=size.height;
    return {{
        {Action::cancel,NSMakeRect(28,24,235,38),@"Orbit sandbox"},
        {Action::vectors,NSMakeRect(28,71,235,38),atlas.details?@"All systems":@"Position & velocity"},
        {Action::inner,NSMakeRect(289,h-78,76,31),@"Inner"},
        {Action::full,NSMakeRect(370,h-78,76,31),@"Full"},
        {Action::fit,NSMakeRect(453,h-78,36,31),@"R"},
        {Action::trails,NSMakeRect(496,h-78,36,31),@"T"},
        {Action::ssb,NSMakeRect(44,h-191,94,27),@"SSB"},
        {Action::sun,NSMakeRect(148,h-191,98,27),@"Sun"}
    }};
}

struct Controls {
    double left=286, right, center, railMin, railMax;
    explicit Controls(double width) : right(width-28), center((left+right)/2),
        railMin(left+68), railMax(right-68) {}

    std::array<Button,8> items() const {
        return {{
            {Action::start,NSMakeRect(left+5,91,56,30),@"Start"},
            {Action::latest,NSMakeRect(right-61,91,56,30),@"Latest"},
            {Action::back,NSMakeRect(center-231,43,38,38),@"backward.end.fill"},
            {Action::rewind,NSMakeRect(center-181,43,38,38),@"backward.fill"},
            {Action::play,NSMakeRect(center-131,43,38,38),@"play.fill"},
            {Action::step,NSMakeRect(center-81,43,38,38),@"forward.end.fill"},
            {Action::slower,NSMakeRect(center-4,43,38,38),@"minus"},
            {Action::faster,NSMakeRect(center+190,43,38,38),@"plus"}
        }};
    }
};

void transport(const solar::Timeline& time, NSSize size, Action hovered) {
    const Controls c(size.width);
    box(NSMakeRect(c.left,24,c.right-c.left,110),16,0x0d1724,.98,.17);
    const double head=c.railMin+(c.railMax-c.railMin)*time.fraction();
    line(c.railMin,106,c.railMax,106,dim,.31,3);
    line(c.railMin,106,head,106,cyan,.88,3);
    dotAt(head,106,hovered==Action::scrub?10:8,cyan,.2);
    dotAt(head,106,5,white,1);
    line(c.center-25,42,c.center-25,80,white,.16);
    for (auto [action,rect,title] : c.items()) {
        const double x=NSMidX(rect),y=NSMidY(rect);
        if (action==Action::start || action==Action::latest) {
            text(title,x,y,12,hovered==action?cyan:dim,.5);
            continue;
        }
        const bool reverse=action==Action::rewind;
        const bool primary=action==Action::play;
        const bool active=(primary && !time.reversing()) || (reverse && time.reversing());
        const bool inactive=(action==Action::slower && time.rate()==time.rates.front()) ||
                            (action==Action::faster && time.rate()==time.rates.back());
        if (active || hovered==action) box(rect,19,active?cyan:white,active?1:.1);
        symbol(active && !time.paused() ? @"pause.fill" : title,x,y,primary?17:15,
               active?sky:inactive?0x536779:white);
    }
    text([NSString stringWithFormat:@"%g  d/s",time.rate()],c.center+112,65,17,white,.5,true,0,true);
    text(@"S  slower     F  faster",c.center+112,38,10,dim,.5);
    text(@"J  rewind      Space  play / pause",c.center-137,33,10,dim,.5);
}

NSRect rowRect(int i, NSSize size) {
    const auto step=std::min(38.,(size.height-288)/9.);
    return NSMakeRect(35,size.height-146-step*(i+1),221,step-2);
}

bool onMap(Pixel p, NSSize size) {
    return p.depth>1e6 && p.x>=280 && p.x<size.width-8 && p.y>149 && p.y<size.height-100;
}

Vec3 cross(Vec3 a, Vec3 b) {
    return {a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x};
}
Vec3 unit(Vec3 a) { return (1/norm(a))*a; }

// Instantaneous two-body ellipses for orientation only. In this basis the
// first vertex lies at the planet. The N-body solver never reads these lines.
void orbitGuides(const Atlas& atlas, const View& view) {
    constexpr int n=256;
    static const auto circle=[] {
        std::array<std::array<double,2>,n+1> unitCircle{};
        for (int k=0;k<=n;++k) {
            const double a=k*2*std::numbers::pi/n;
            unitCircle[k]={std::cos(a),std::sin(a)};
        }
        return unitCircle;
    }();
    const auto& bodies=atlas.bodies();
    const auto& sun=bodies[0];
    const auto g=context();
    for (int i=1;i<9;++i) {
        const auto r=bodies[i].position-sun.position, v=bodies[i].velocity-sun.velocity;
        const double mu=sun.mu+bodies[i].mu;
        const auto h=cross(r,v);
        if (!norm(h) || !norm(r)) continue;
        const auto x=unit(r), y=unit(cross(h,x));
        const auto e=(1/mu)*cross(v,h)-x;
        const double p=dot(h,h)/mu;
        if (norm(e)>=1) continue;
        const bool active=i==atlas.selected;
        bool connected=false;
        CGContextBeginPath(g);
        for (const auto& [c,s] : circle) {
            const auto u=c*x+s*y;
            const auto b=view.project(sun.position+(p/(1+dot(e,u)))*u);
            if (b.depth<=1e8) { connected=false; continue; }
            if (connected) CGContextAddLineToPoint(g,b.x,b.y);
            else CGContextMoveToPoint(g,b.x,b.y);
            connected=true;
        }
        CGContextSetStrokeColorWithColor(g,ink(colors[i],active?.77:.38).CGColor);
        CGContextSetLineWidth(g,active?1.5:1.);
        CGContextStrokePath(g);

        // Brighter arc = measured history, relative to the Sun at each sample.
        // Use the instantaneous period only to size the lookback window.
        const double a=p/(1-dot(e,e));
        const double window=0.075*2*std::numbers::pi*std::sqrt(a*a*a/mu)/solar::day;
        const double now=atlas.time.days();
        const int stride=std::max(1,int(window/28));
        auto b=view.project(bodies[i].position);
        for (int d=int(std::ceil(now))-1; d>=0 && now-d<=window; d-=stride) {
            const auto& past=atlas.time.run().checkpoint(d);
            const auto prev=view.project(sun.position+(past[i].position-past[0].position));
            if (prev.depth>1e8 && b.depth>1e8)
                line(prev.x,prev.y,b.x,b.y,colors[i],.86*(1-(now-d)/window),active?3:2);
            b=prev;
        }
    }
}

void marker(int i, Pixel p, bool selected, double scale) {
    const auto color=colors[i];
    const auto r=sizes[i]*scale;
    glow(p.x,p.y,r*(i?3.5:5),color,i?.32:.54);
    dotAt(p.x,p.y,r,color,1);
    if (!i) glow(p.x,p.y,1.6*r,0xfff9cd,1);
    else {
        CGContextSaveGState(context());
        CGContextBeginPath(context());
        CGContextAddEllipseInRect(context(),CGRectMake(p.x-r,p.y-r,2*r,2*r));
        CGContextClip(context());
        glow(p.x-.4*r,p.y+.5*r,r*1.35,white,.7);
        glow(p.x+.6*r,p.y-.5*r,r*1.45,0x051122,.95);
        CGContextRestoreGState(context());
    }
    if (selected) {
        const auto radius=r+6;
        CGContextSetStrokeColorWithColor(context(),ink(color).CGColor);
        CGContextSetLineWidth(context(),1.4);
        CGContextStrokeEllipseInRect(context(),CGRectMake(p.x-radius,p.y-radius,radius*2,radius*2));
    }
}

void chart(const Atlas& atlas, const View& view, NSSize size) {
    CGContextSaveGState(context());
    CGContextClipToRect(context(),CGRectMake(274,144,size.width-274,size.height-240));
    if (atlas.guides) orbitGuides(atlas,view);
    std::array<Pixel,9> points;
    std::vector<int> order;
    for (int i=0;i<9;++i) {
        points[i]=view.project(atlas.bodies()[i].position);
        if (onMap(points[i],size)) order.push_back(i);
    }
    auto sun=points[0], selected=points[atlas.selected];
    if (atlas.selected && onMap(selected,size) && onMap(sun,size)) {
        const CGFloat dash[]={4,4};
        CGContextSetLineDash(context(),0,dash,2);
        line(sun.x,sun.y,selected.x,selected.y,colors[atlas.selected],.63);
        CGContextSetLineDash(context(),0,nullptr,0);
    }
    std::sort(order.begin(),order.end(),[&](int a,int b){return points[a].depth>points[b].depth;});
    const auto scale=std::clamp(10*au/atlas.camera.distance,.60,1.);
    const bool crowded=atlas.camera.distance>55*au;
    std::vector<NSRect> occupied;
    for (int i: order) {
        auto [x,y,z]=points[i];
        marker(i,points[i],false,scale);
        double radius=sizes[i]*scale+(crowded?2:6);
        occupied.push_back(NSMakeRect(x-radius,y-radius,2*radius,2*radius));
    }
    if (onMap(selected,size)) marker(atlas.selected,selected,true,scale);
    // Give the selected label first choice in crowded views.
    std::stable_partition(order.begin(),order.end(),[&](int i){return i==atlas.selected;});
    for (int i: order) {
        auto [x,y,z]=points[i];
        if (crowded && i>0 && i<5 && i!=atlas.selected) continue;
        const double shift=sizes[i]*scale+16;
        for (int k=0;k<4;++k) {
            const double dx=k<2?0:(k==2?1:-1)*(51+sizes[i]*scale);
            const double dy=k<2?(k==0?-shift:shift):0;
            const NSRect r=NSMakeRect(x+dx-43,y+dy-9,86,18);
            if (NSMinX(r)<276 || NSMaxX(r)>size.width || NSMinY(r)<145 || NSMaxY(r)>size.height-97)
                continue;
            if (std::any_of(occupied.begin(),occupied.end(),[&](NSRect b){return NSIntersectsRect(b,r);}))
                continue;
            occupied.push_back(r);
            const bool active=i==atlas.selected;
            text(name(i),x+dx,y+dy,active?13:12,active?colors[i]:white,.5,false,0,active);
            break;
        }
    }
    CGContextRestoreGState(context());
}

void readout(const Atlas& atlas, NSSize size) {
    const double h=size.height;
    const int i=atlas.selected;
    const auto& state=atlas.bodies()[i];
    const auto origin=atlas.relativeToSun ? atlas.bodies()[0] : perihelion::Body{};
    const Vec3 r=.001*(state.position-origin.position);
    const Vec3 v=.001*(state.velocity-origin.velocity);
    dotAt(47,h-136,4,colors[i],1);
    text(heading(i),60,h-136,13,white,0,false,0,true);
    auto group=[&](double top,NSString* title,Vec3 v, int digits,Color color) {
        text(title,45,top,10,dim,0,true,.8,true);
        int k=0;
        for (double value : {v.x,v.y,v.z}) {
            const double y=top-21*(k+1);
            text(@[@"X",@"Y",@"Z"][k++],45,y,11,dim,0,true);
            text([NSString stringWithFormat:@"%.*f",digits,value],245,y,13,color,1,true);
        }
    };
    group(h-213,@"POSITION  /  KM",r,2,white);
    group(h-307,@"VELOCITY  /  KM/S",v,6,colors[i]);
    if (h>590) {
        text([NSString stringWithFormat:@"ID %d    GM %.7g km³/s²",initial[i].id,state.mu/1e9],
             45,h-402,11,dim,0,true);
    }
}

NSString* calendar(double seconds) {
    // Gregorian labels on the TDB axis. No time zone, UTC or leap-second conversion.
    using namespace std::chrono;
    const auto stamp=sys_days{year{2000}/January/1}+hours{12}+std::chrono::seconds{long(seconds)};
    const auto date=floor<days>(stamp);
    const year_month_day ymd(date);
    const hh_mm_ss clock(stamp-date);
    NSString* month=@[@"Jan",@"Feb",@"Mar",@"Apr",@"May",@"Jun",@"Jul",@"Aug",@"Sep",@"Oct",@"Nov",@"Dec"][unsigned(ymd.month())-1];
    return [NSString stringWithFormat:@"%02u %@ %04d   %02ld:%02ld:%02ld TDB",
            unsigned(ymd.day()),month,int(ymd.year()),long(clock.hours().count()),
            long(clock.minutes().count()),long(clock.seconds().count())];
}
} // namespace

Atlas::Atlas() { fit(); }

void Atlas::fit() {
    camera=Camera{};
    camera.azimuth=inner?-.24:.43;
    camera.elevation=inner?.41:.36;
    camera.roll=.04;
    camera.distance=(inner?6.05:113.)*au;
}

View Atlas::projection(NSSize size) const {
    // Follow the moving Sun without changing the inertial state.
    auto view=camera.view(size.width,size.height,{},bodies()[0].position);
    view.cx=(size.width+270)*.5;
    view.cy=(size.height+48)*.5;
    view.focal=1.86*std::min((size.width-320)/1.39,size.height-262);
    return view;
}

void Atlas::perform(Action action) {
    if (action>=Action::primary && action<=Action::ninth) {
        selected=int(action)-int(Action::primary);
        if (inner && selected>4) { inner=false; fit(); }
        return;
    }
    switch (action) {
        case Action::inner:
            inner=true;
            if (selected>4) selected=3;
            fit();
            break;
        case Action::full: case Action::center: inner=false; fit(); break;
        case Action::fit: fit(); break;
        case Action::ssb: relativeToSun=false; details=true; break;
        case Action::vectors: details=!details; break;
        case Action::trails: guides=!guides; break;
        case Action::play: time.toggle(); break;
        case Action::forward:
            if (time.reversing()) time.rewind();
            if (time.paused()) time.toggle();
            break;
        case Action::rewind: time.rewind(); break;
        case Action::faster: time.changeSpeed(1); break;
        case Action::slower: time.changeSpeed(-1); break;
        case Action::step: time.singleStep(1); break;
        case Action::back: time.singleStep(-1); break;
        case Action::start: time.seek(0); break;
        case Action::latest: time.seek(1); break;
        case Action::reset: time.restart(); break;
        case Action::sun: relativeToSun=true; details=true; break;
        case Action::zoomIn: camera.zoom(-.17); break;
        case Action::zoomOut: camera.zoom(.17); break;
        default: break;
    }
}

void Atlas::scrub(double x, NSSize size) {
    const Controls c(size.width);
    time.seek((x-c.railMin)/(c.railMax-c.railMin));
}

Action Atlas::pick(NSPoint point, NSSize size) const {
    for (auto b: buttons(*this,size)) {
        if (!details && (b.action==Action::ssb || b.action==Action::sun)) continue;
        if (NSPointInRect(point,b.rect)) return b.action;
    }
    const Controls c(size.width);
    for (auto b : c.items()) if (NSPointInRect(point,b.rect))
        return b.action==Action::play && time.reversing() ? Action::forward : b.action;
    if (NSPointInRect(point,NSMakeRect(c.railMin-6,92,c.railMax-c.railMin+12,28))) return Action::scrub;
    if (!details)
        for (int i=0;i<9;++i) if (NSPointInRect(point,rowRect(i,size))) return follow(i+1);
    const auto view=projection(size);
    Action hit=Action::none;
    double best=17;
    for (int i=0;i<9;++i) {
        auto p=view.project(bodies()[i].position);
        const double distance=std::hypot(point.x-p.x,point.y-p.y);
        if (onMap(p,size) && distance<best) { hit=follow(i+1); best=distance; }
    }
    return hit;
}

NSString* Atlas::description() const {
    return [NSString stringWithFormat:@"%@, JD %.6f TDB, %@, %g days per second, %@ view, %@, ID %d, %@ origin, distance %.3f AU",
            calendar(time.run().state().time_seconds()),time.run().julianDate(),
            time.paused()?@"paused":time.reversing()?@"rewinding":@"running",time.rate(),
            inner?@"inner":@"full",heading(selected),initial[selected].id,
            relativeToSun?@"Sun":@"solar system barycenter",camera.distance/au];
}

void Atlas::draw(NSSize size, Action hovered) const {
    const auto view=projection(size);
    skyDome(view,size);
    chart(*this,view,size);
    const double w=size.width,h=size.height;
    text(@"P E R I H E L I O N",31,h-52,11,cyan,0,false,.6,true);
    text(@"Solar System",29,h-84,27,white,0,false,0,true);
    NSString* status=time.finished()?@"LIMIT · RETURN TO RESTART":time.paused()?@"PAUSED":
                     time.reversing()?@"REWINDING":@"RUNNING";
    text(status,w-30,h-40,10,time.paused()?colors[0]:time.reversing()?cyan:0x67e3ba,1,true,1,true);
    text(calendar(time.run().state().time_seconds()),w-30,h-62,w<850?13:16,white,1,true,0,true);
    text([NSString stringWithFormat:@"JD %.5f   ·   +%.2f d",time.run().julianDate(),time.days()],
         w-30,h-84,10,dim,1,true);
    const auto bottom=details?std::max(145.,h-427.):NSMinY(rowRect(8,size))-7;
    box(NSMakeRect(28,bottom,235,h-112-bottom),16,0x0d1724,.97,.15);
    if (details) readout(*this,size);
    else {
        text(@"SYSTEM",47,h-131,10,dim,0,true,1,true);
        text(@"AU FROM SUN",242,h-131,10,dim,1,true,1,true);
        for (int i=0;i<9;++i) {
            const auto r=rowRect(i,size);
            const auto y=NSMidY(r);
            const bool active=i==selected;
            if (active || hovered==follow(i+1)) box(r,8,active?colors[i]:white,active?.14:.08);
            text([NSString stringWithFormat:@"%d",i+1],48,y,10,dim,.5,true);
            dotAt(65,y,3.4,colors[i],1);
            text(name(i),78,y,13,active?colors[i]:white,0,false,0,active);
            const auto distance=norm(bodies()[i].position-bodies()[0].position)/au;
            text([NSString stringWithFormat:@"%.4f",distance],241,y,11.5,active?white:dim,1,true);
        }
    }
    text(guides?@"Orbit guides  ·  Markers enlarged":@"Markers enlarged  ·  T for guides",
         30,bottom-18,11,dim);
    if (bottom>182) text(@"Drag to rotate  ·  Scroll to zoom",30,bottom-40,11,dim);
    if (bottom>208) text(@"1–9 select  ·  R resets the view",30,bottom-60,11,dim);
    if (bottom>236) text([NSString stringWithFormat:@"N-body  ·  ICRF  ·  Δt %g s",
                          time.run().state().step_seconds()],30,bottom-83,11,cyan);
    if (guides && bottom>258) text(@"Bright arcs show past motion",30,bottom-104,11,dim);
    transport(time,size,hovered);
    for (auto b : buttons(*this,size)) {
        if (!details && (b.action==Action::ssb || b.action==Action::sun)) continue;
        const bool active=b.action==(inner?Action::inner:Action::full) ||
                          b.action==(relativeToSun?Action::sun:Action::ssb) || (b.action==Action::trails && guides);
        box(b.rect,8,active?cyan:hovered==b.action?0x28445d:0x142232,1,.15);
        const double x=NSMidX(b.rect),y=NSMidY(b.rect);
        if (b.action==Action::fit) symbol(@"scope",x,y,17,white);
        else if (b.action==Action::trails) symbol(@"circle.dotted",x,y,17,active?sky:white);
        else if (b.action==Action::vectors) {
            symbol(details?@"list.bullet":@"waveform.path.ecg",49,y,16,cyan);
            text(b.title,67,y,13,white,0,false,0,true);
            text(@"G",245,y,11,dim,1,true);
        } else if (b.action==Action::cancel) {
            symbol(@"chevron.left",48,y,13,cyan);
            text(b.title,63,y,13,white,0,false,0,true);
            text(@"P",245,y,11,dim,1,true);
        } else text(b.title,x,y,12,active?sky:white,.5,false,0,true);
    }
}
} // namespace viewer
