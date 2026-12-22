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
std::array<Button,6> buttons(NSSize size) {
    const double w=size.width,h=size.height;
    return {{
        {Action::cancel,NSMakeRect(28,24,235,38),@"Back to simulation"},
        {Action::inner,NSMakeRect(289,h-78,76,31),@"Inner"},
        {Action::full,NSMakeRect(370,h-78,76,31),@"Full"},
        {Action::fit,NSMakeRect(453,h-78,36,31),@"R"},
        {Action::ssb,NSMakeRect(w-154,103,54,24),@"SSB"},
        {Action::sun,NSMakeRect(w-96,103,54,24),@"Sun"}
    }};
}

NSRect rowRect(int i, NSSize size) {
    const auto step=std::min(38.,(size.height-252)/9.);
    return NSMakeRect(35,size.height-146-step*(i+1),221,step-2);
}

bool onMap(Pixel p, NSSize size) {
    return p.depth>1e6 && p.x>=280 && p.x<size.width-8 && p.y>149 && p.y<size.height-100;
}

Vec3 cross(Vec3 a, Vec3 b) {
    return {a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x};
}
Vec3 unit(Vec3 a) { return (1/norm(a))*a; }

// Equally spaced distance guides in the plane spanned by the heliocentric
// Earth-Moon position and velocity at this epoch. They contain no orbital fits.
void rangeRings(const View& view, double spacing) {
    const auto& sun=initial[0].state;
    const auto& earth=initial[3].state;
    const auto x=unit(earth.position-sun.position);
    const auto y=unit(cross(cross(x,earth.velocity-sun.velocity),x));
    constexpr int n=240;
    for (int ring=1;ring<=3;++ring) {
        const double radius=ring*spacing*au;
        auto at=[&](int k) {
            double theta=k*2*std::numbers::pi/n;
            return view.project(sun.position+radius*(std::cos(theta)*x+std::sin(theta)*y));
        };
        auto a=at(0);
        for (int k=1;k<=n;++k) {
            auto b=at(k);
            if (a.depth>1e8 && b.depth>1e8) {
                line(a.x,a.y,b.x,b.y,0x88b6d5,.24,.8);
                if (k%10==0) dotAt(b.x,b.y,1.3,dim,.46);
            }
            a=b;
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
    rangeRings(view,atlas.inner?.5:10);
    std::array<Pixel,9> points;
    std::vector<int> order;
    for (int i=0;i<9;++i) {
        points[i]=view.project(initial[i].state.position);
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
    const double w=size.width, left=286, right=w-28;
    const bool wide=w>985;
    const int i=atlas.selected;
    const auto& entry=initial[i];
    const auto& state=entry.state;
    const auto origin=atlas.relativeToSun ? initial[0].state : perihelion::Body{};
    const Vec3 r=.001*(state.position-origin.position);
    const Vec3 v=.001*(state.velocity-origin.velocity);
    box(NSMakeRect(left,24,right-left,114),15,0x0d1724,.98,.17);
    dotAt(left+20,115,3.8,colors[i],1);
    text(heading(i),left+32,115,14,white,0,false,0,true);
    text(wide ? [NSString stringWithFormat:@"ID %d    GM %.7g km³/s²  ·  DE440",entry.id,state.mu/1e9]
              : [NSString stringWithFormat:@"ID %d",entry.id],left+223,115,11,dim,0,true);
    if (w>1100) text(@"Origin",w-168,115,11,dim,1);
    const double first=left+(wide?158:103);
    double step=(right-first-16)/3;
    int j=0;
    for (NSString* axis in @[@"X",@"Y",@"Z"])
        text(axis,first+(++j)*step,88,10,dim,1,true,0,true);
    text(@"Position · km",left+16,66,wide?12:11,dim);
    text(@"Velocity · km/s",left+16,44,wide?12:11,dim);
    j=0;
    for (double value : {r.x,r.y,r.z})
        text([NSString stringWithFormat:@"%.2f",value],first+(++j)*step,66,wide?13:11,white,1,true);
    j=0;
    for (double value : {v.x,v.y,v.z})
        text([NSString stringWithFormat:@"%.6f",value],first+(++j)*step,44,wide?13:11,colors[i],1,true);
}
} // namespace

Atlas::Atlas() { fit(); }

void Atlas::fit() {
    camera=Camera{};
    camera.azimuth=inner?-.24:.43;
    camera.elevation=inner?.52:.36;
    camera.roll=.04;
    camera.distance=(inner?5.4:116.)*au;
}

View Atlas::projection(NSSize size) const {
    // The camera is anchored at the SSB. Changing the readout's origin is
    // independent of rotation, pan and zoom.
    auto view=camera.view(size.width,size.height,{},{});
    view.cx=(size.width+270)*.5;
    view.cy=(size.height+48)*.5;
    view.focal=1.86*std::min(size.width-320,size.height-246);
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
        case Action::ssb: relativeToSun=false; break;
        case Action::sun: relativeToSun=true; break;
        case Action::zoomIn: camera.zoom(-.17); break;
        case Action::zoomOut: camera.zoom(.17); break;
        default: break;
    }
}

Action Atlas::pick(NSPoint point, NSSize size) const {
    for (auto b: buttons(size)) if (NSPointInRect(point,b.rect)) return b.action;
    for (int i=0;i<9;++i) if (NSPointInRect(point,rowRect(i,size))) return follow(i+1);
    const auto view=projection(size);
    Action hit=Action::none;
    double best=17;
    for (int i=0;i<9;++i) {
        auto p=view.project(initial[i].state.position);
        const double distance=std::hypot(point.x-p.x,point.y-p.y);
        if (onMap(p,size) && distance<best) { hit=follow(i+1); best=distance; }
    }
    return hit;
}

NSString* Atlas::description() const {
    return [NSString stringWithFormat:@"JD %.1f TDB, %@ view, %@, ID %d, %@ origin, distance %.3f AU",
            solar::jdTDB,inner?@"inner":@"full",heading(selected),initial[selected].id,
            relativeToSun?@"Sun":@"solar system barycenter",camera.distance/au];
}

void Atlas::draw(NSSize size, Action hovered) const {
    const auto view=projection(size);
    skyDome(view,size);
    chart(*this,view,size);
    const double w=size.width,h=size.height;
    text(@"P E R I H E L I O N",31,h-52,11,cyan,0,false,.6,true);
    text(@"Solar System",29,h-84,27,white,0,false,0,true);
    text(@"JPL HORIZONS   /   FIXED EPOCH",w-30,h-45,10,cyan,1,true,1,true);
    text(@"01 Jan 2000   12:00 TDB",w-30,h-68,16,white,1,false,0,true);
    text([NSString stringWithFormat:@"JD %.1f    ·    ICRF    ·    DE441",solar::jdTDB],
         w-30,h-88,10,dim,1,true);
    const auto bottom=NSMinY(rowRect(8,size))-7;
    box(NSMakeRect(28,bottom,235,h-112-bottom),16,0x0d1724,.97,.15);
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
        const auto distance=norm(initial[i].state.position-initial[0].state.position)/au;
        text([NSString stringWithFormat:@"%.4f",distance],241,y,11.5,active?white:dim,1,true);
    }
    text(inner?@"0.5 AU grid  ·  Markers enlarged":@"10 AU grid  ·  Markers enlarged",
         30,bottom-19,11,dim);
    if (bottom>150) {
        text(@"Drag to rotate  ·  Scroll to zoom",30,bottom-41,11,dim);
        text(@"1–9 select  ·  R resets the view",30,bottom-60,11,dim);
    }
    readout(*this,size);
    for (auto b : buttons(size)) {
        const bool active=b.action==(inner?Action::inner:Action::full) ||
                          b.action==(relativeToSun?Action::sun:Action::ssb);
        box(b.rect,8,active?cyan:hovered==b.action?0x28445d:0x142232,1,.15);
        const double x=NSMidX(b.rect),y=NSMidY(b.rect);
        if (b.action==Action::fit) symbol(@"scope",x,y,17,white);
        else if (b.action==Action::cancel) {
            symbol(@"chevron.left",48,y,13,cyan);
            text(b.title,63,y,13,white,0,false,0,true);
            text(@"Esc",245,y,11,dim,1,true);
        } else text(b.title,x,y,12,active?sky:white,.5,false,0,true);
    }
}
} // namespace viewer
