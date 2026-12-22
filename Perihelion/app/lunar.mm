#include "lunar.hpp"
#include "drawing.hpp"

#include <numbers>

namespace viewer::lunarView {
using namespace drawing;
namespace {
constexpr Color moonlight=0xe6e1d7, gold=0xffc477;
constexpr double tau=2*std::numbers::pi;

template<class Project>
void curve(const Ellipse& ellipse, Project project, Color tint, double alpha) {
    if (!ellipse.bound()) return;
    auto g=context();
    bool connected=false;
    CGContextBeginPath(g);
    for (int k=0;k<=256;++k) {
        const double a=tau*k/256;
        const auto p=project(ellipse.point(std::cos(a),std::sin(a)));
        if (p.depth<1) { connected=false; continue; }
        if (connected) CGContextAddLineToPoint(g,p.x,p.y);
        else CGContextMoveToPoint(g,p.x,p.y);
        connected=true;
    }
    CGContextSetStrokeColorWithColor(g,ink(tint,alpha).CGColor);
    CGContextSetLineWidth(g,1.3);
    CGContextStrokePath(g);
}

void path(const Atlas& atlas, const View& view) {
    const auto& b=atlas.bodies();
    const auto origin=center(b);
    const auto q=b[moon].position-b[earth].position;
    const auto v=b[moon].velocity-b[earth].velocity;
    // The Moon occupies the Earth mass fraction of the separation vector.
    const double scale=b[earth].mu/origin.mu;
    curve({q,v,origin.mu},[&](Vec3 r){ return view.project(origin.position+scale*r); },cyan,.50);
    const auto now=atlas.time.days();
    auto point=scale*q, velocity=scale*v;
    auto current=view.project(origin.position+point);
    double time=now;
    for (int d=int(std::ceil(now))-1;d>=0 && now-d<=9;--d) {
        const auto& past=atlas.time.run().checkpoint(d);
        // Express both ends and tangents in the moving frame. Cubic Hermite
        // interpolation smooths the drawing between daily checkpoints only.
        const auto end=scale*(past[moon].position-past[earth].position);
        const auto tangent=scale*(past[moon].velocity-past[earth].velocity);
        const auto dt=(d-time)*solar::day;
        for (int k=1;k<=6;++k) {
            const double t=k/6., u=1-t;
            const auto r=(u*u*(1+2*t))*point+(t*t*(1+2*u))*end
                        +(dt*t*u)*(u*velocity-t*tangent);
            const auto prev=view.project(origin.position+r);
            if (current.depth>1e6 && prev.depth>1e6) {
                const double opacity=1-(now-time+t*(time-d))/9;
                line(prev.x,prev.y,current.x,current.y,cyan,.12*opacity,7);
                line(prev.x,prev.y,current.x,current.y,cyan,opacity,2.7);
            }
            current=prev;
        }
        time=d;
        point=end;
        velocity=tangent;
    }
    const auto a=view.project(b[earth].position), m=view.project(b[moon].position);
    if (a.depth>1e6 && m.depth>1e6) {
        const CGFloat dash[]={3,6};
        CGContextSetLineDash(context(),0,dash,2);
        line(a.x,a.y,m.x,m.y,white,.42);
        CGContextSetLineDash(context(),0,nullptr,0);
    }
}

void lightDirection(const View& view, Vec3 sun, NSSize size) {
    const double dx=dot(sun,view.right), dy=dot(sun,view.up);
    const double length=std::hypot(dx,dy);
    if (length<.01) return;
    const double x=size.width-72, y=182;
    const double u=dx/length,v=dy/length;
    line(x-11*u,y-11*v,x+12*u,y+12*v,gold,.9,1.5);
    for (double s : {-1.,1.})
        line(x+12*u,y+12*v,x+5*u+s*4*v,y+5*v-s*4*u,gold,.9,1.5);
    text(@"TO SUN",x,y-24,10,gold,.5,true,.7,true);
}
} // namespace

void overview(const Atlas& atlas, NSSize size) {
    const double top=size.height-112, bottom=panelBottom(size);
    const double radius=std::min(91.,(top-bottom-144)*.5);
    const double x=145.5, y=top-40-radius;
    const auto& b=atlas.bodies();
    const auto pair=center(b);
    const auto r=pair.position-b[0].position, v=pair.velocity-b[0].velocity;
    const auto& start=atlas.time.run().checkpoint(0);
    const auto first=center(start);
    // Keep a fixed overhead view even when rotating the close-up. Project ICRF
    // +X onto the epoch orbital plane so the pair visibly moves around the Sun.
    const auto normal=unit(cross(first.position-start[0].position,first.velocity-start[0].velocity));
    const auto right=unit(Vec3{1,0,0}-normal.x*normal), up=cross(normal,right);
    auto project=[&](Vec3 point) -> Pixel {
        return {x+radius*dot(point,right)/solar::auMeters,y+radius*dot(point,up)/solar::auMeters,1};
    };
    text(@"AROUND THE SUN",45,top-21,10,dim,0,true,.8,true);
    text([NSString stringWithFormat:@"%.4f AU",norm(r)/solar::auMeters],245,top-21,11,cyan,1,true);
    const auto p=project(r);
    if (atlas.guides) {
        curve({r,v,b[0].mu+pair.mu},project,cyan,.50);
        auto current=p;
        const double now=atlas.time.days();
        for (int d=int(std::ceil(now))-1;d>=0 && now-d<80;d-=3) {
            const auto& past=atlas.time.run().checkpoint(d);
            const auto prev=project(center(past).position-past[0].position);
            line(current.x,current.y,prev.x,prev.y,cyan,1-(now-d)/80,2.7);
            current=prev;
        }
    }
    line(x,y,p.x,p.y,cyan,.24);
    glow(x,y,34,gold,.48);
    dotAt(x,y,8,gold,1);
    glow(x,y,10,0xfffcce,.96);
    text(@"Sun",x,y-21,11,gold,.5);
    glow(p.x,p.y,17,cyan,.46);
    dotAt(p.x,p.y,5.2,cyan,1);
    dotAt(p.x,p.y,2.3,white,.9);
    text(@"Earth–Moon barycenter",x,y-radius-21,12,cyan,.5,false,0,true);
    if (top-bottom>350) {
        const double offset=norm(b[earth].position-pair.position)/1000;
        text([NSString stringWithFormat:@"%.0f km from Earth’s center",offset],x,y-radius-42,11,dim,.5);
    }
    line(45,bottom+65,245,bottom+65,dim,.24);
    const double km=norm(b[moon].position-b[earth].position)/1000;
    const double speed=norm(b[moon].velocity-b[earth].velocity)/1000;
    text(@"Separation",45,bottom+44,12,dim);
    text([NSString stringWithFormat:@"%.0f km",km],245,bottom+44,13,white,1,true);
    text(@"Relative speed",45,bottom+21,12,dim);
    text([NSString stringWithFormat:@"%.3f km/s",speed],245,bottom+21,13,white,1,true);
}

void draw(const Atlas& atlas, const View& view, NSSize size) {
    const auto& b=atlas.bodies();
    CGContextSaveGState(context());
    CGContextClipToRect(context(),CGRectMake(274,144,size.width-274,size.height-240));
    CGContextSetLineCap(context(),kCGLineCapRound);
    if (atlas.guides) path(atlas,view);
    std::array<int,2> order{earth,moon};
    if (view.project(b[earth].position).depth<view.project(b[moon].position).depth)
        std::swap(order[0],order[1]);
    for (const int i: order) {
        const bool blue=i==earth;
        const auto point=b[i].position;
        const auto p=view.project(point);
        if (p.depth<1e6) continue;
        const double radius=markerRadius(i,view,p.depth);
        if (p.x<274-radius || p.x>size.width+radius || p.y<144-radius || p.y>size.height-96+radius)
            continue;
        Globe globe{p,radius*p.depth/view.focal,radius,0,blue?Surface::earth:Surface::moon,
                    unit(b[0].position-point)};
        drawBody(view,globe,point,size);
        const auto tint=blue?cyan:moonlight;
        if (atlas.selected==i) {
            const double s=radius+6;
            CGContextSetStrokeColorWithColor(context(),ink(tint,.75).CGColor);
            CGContextSetLineWidth(context(),1.15);
            CGContextStrokeEllipseInRect(context(),CGRectMake(p.x-s,p.y-s,s*2,s*2));
        }
        double x=p.x, y=p.y-radius-21;
        if (!blue) {
            // Place the label outside the path as the Moon moves around Earth.
            const auto a=view.project(b[earth].position);
            const double angle=std::atan2(p.y-a.y,p.x-a.x);
            x+=(radius+34)*std::cos(angle);
            y=p.y+(radius+21)*std::sin(angle);
        }
        x=std::clamp(x,306.,size.width-34);
        y=std::clamp(y,158.,size.height-110);
        box(NSMakeRect(x-25,y-10,50,20),6,sky,.68);
        text(blue?@"Earth":@"Moon",x,y,14,tint,.5,false,0,true);
    }
    if (atlas.guides) {
        lightDirection(view,unit(b[0].position-center(b).position),size);
        // The perspective scale is exact in the plane through the pair center.
        const auto depth=view.project(center(b).position).depth;
        if (depth>1e6) {
            const double km=depth/view.focal/1000;
            const double decade=std::pow(10.,std::floor(std::log10(120*km)));
            const double length=(120*km>=5*decade?5:120*km>=2*decade?2:1)*decade;
            const double x=302, end=x+length/km;
            line(x,179,end,179,dim,1,1.3);
            for (double edge: {x,end}) line(edge,175,edge,183,dim,1);
            text([NSString stringWithFormat:@"%.0f km",length],x,161,10,dim,0,true);
        }
    }
    CGContextRestoreGState(context());
}
} // namespace viewer::lunarView
