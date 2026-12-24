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

void distantSun(Pixel p, const View& view, NSSize size, double au) {
    if (p.depth<1e6 || p.x<274 || p.x>size.width || p.y<144 || p.y>size.height-96) return;
    // IAU 2015 nominal solar radius in metres. The glow and minimum size
    // are visual aids, as with the other markers.
    const double r=std::clamp(view.focal*6.957e8/p.depth,4.,24.);
    glow(p.x,p.y,14*r,0xff842e,.16);
    glow(p.x,p.y,6*r,0xffb640,.55);
    glow(p.x,p.y,2*r,0xffe185,.96);
    dotAt(p.x,p.y,r,0xfff9d1,1);
    const double x=std::clamp(p.x,335.,size.width-62);
    const double y=p.y>size.height-131 ? p.y-r-18 : p.y+r+18;
    text([NSString stringWithFormat:@"Sun  ·  %.3f AU",au],x,y,11,gold,.5,true,0,true);
}

bool visible(Pixel p, double radius, NSSize size) {
    return p.depth>1e6 && p.x>=274-radius && p.x<=size.width+radius &&
           p.y>=144-radius && p.y<=size.height-96+radius;
}

NSRect labelAt(Pixel p, double offset, bool above, NSSize size,double left) {
    if (p.depth<=1.e6 || p.x<left || p.x>size.width || p.y<112 || p.y>size.height-72)
        return NSZeroRect;
    const double x=std::clamp(p.x,left+31.,size.width-31);
    double y=p.y+(above?offset:-offset);
    if (y<156 || y>size.height-88) y=p.y+(above?-offset:offset);
    return NSMakeRect(x-26,y-10,52,20);
}

void label(NSRect rect, Pixel p, double radius, NSString* name, Color tint) {
    if (NSIsEmptyRect(rect)) return;
    const double x=NSMidX(rect), y=NSMidY(rect);
    const double d=std::hypot(x-p.x,y-p.y);
    const double u=(x-p.x)/d, v=(y-p.y)/d;
    line(p.x+(radius+2)*u,p.y+(radius+2)*v,x,y,tint,.8,1.1);
    box(rect,6,sky,.91);
    text(name,x,y,14,tint,.5,false,0,true);
}
} // namespace

Layout layout(const Atlas& atlas, const View& view, NSSize size) {
    const auto& b=atlas.mapBodies();
    Layout l;
    l.a=view.project(b[earth].position);
    l.m=view.project(b[moon].position);
    l.sun=view.project(b[0].position);
    l.earthRadius=markerRadius(earth,view,l.a.depth);
    l.moonRadius=markerRadius(moon,view,l.m.depth);
    const double separation=std::hypot(l.a.x-l.m.x,l.a.y-l.m.y);
    const double overlap=l.earthRadius+l.moonRadius-separation;
    l.behind=l.a.depth>1e6 && l.m.depth>l.a.depth && overlap>0;
    if (l.behind) {
        const double t=std::clamp(overlap/(2*l.moonRadius),0.,1.);
        l.earthOpacity=1-.55*t*t*(3-2*t);
    }

    // The Moon has priority. Keep its label at a fixed offset from its own
    // projection, even when both centers coincide. Only Earth's label yields.
    const double clearance=markerRadius(earth,view,view.project(center(b).position).depth)+17;
    const double left=atlas.mapPanel && !atlas.flightMap?270.:0.;
    l.moonLabel=labelAt(l.m,std::max(l.moonRadius+23,clearance),false,size,left);
    l.earthLabel=labelAt(l.a,l.earthRadius+23,true,size,left);
    if (!NSIsEmptyRect(l.earthLabel) && !NSIsEmptyRect(l.moonLabel)) {
        const double r=l.moonRadius+5;
        auto collision=[&](NSRect rect) {
            return NSIntersectsRect(rect,NSInsetRect(l.moonLabel,-3,-3)) ||
                   NSIntersectsRect(rect,NSMakeRect(l.m.x-r,l.m.y-r,2*r,2*r));
        };
        if (collision(l.earthLabel)) {
            l.earthLabel=NSZeroRect;
            for (double sign:{-1.,1.}) {
                const auto x=l.a.x+sign*(l.earthRadius+41);
                const auto option=NSMakeRect(x-26,l.a.y-10,52,20);
                if (NSMinX(option)>left && NSMaxX(option)<size.width && !collision(option)) {
                    l.earthLabel=option;
                    break;
                }
            }
        }
    }
    return l;
}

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
    const auto l=layout(atlas,view,size);
    distantSun(l.sun,view,size,norm(b[0].position-center(b).position)/solar::auMeters);
    if (atlas.guides) path(atlas,view);
    std::array<int,2> order{earth,moon};
    if (l.a.depth<l.m.depth)
        std::swap(order[0],order[1]);
    for (const int i: order) {
        const bool blue=i==earth;
        const auto point=b[i].position;
        const auto p=blue?l.a:l.m;
        const double radius=blue?l.earthRadius:l.moonRadius;
        if (!visible(p,radius,size)) continue;
        const bool fade=blue && l.behind;
        if (fade) {
            CGContextSaveGState(context());
            CGContextSetAlpha(context(),l.earthOpacity);
            const double half=radius*3.2;
            CGContextBeginTransparencyLayerWithRect(context(),
                CGRectMake(p.x-half,p.y-half,2*half,2*half),nullptr);
        }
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
        if (fade) {
            CGContextEndTransparencyLayer(context());
            CGContextRestoreGState(context());
        }
    }
    // Draw annotations after both spheres so the front sphere cannot hide them.
    if (l.behind) {
        const double r=l.moonRadius+1;
        CGContextSetLineWidth(context(),1.15);
        CGContextSetStrokeColorWithColor(context(),ink(moonlight,.92).CGColor);
        CGContextStrokeEllipseInRect(context(),CGRectMake(l.m.x-r,l.m.y-r,2*r,2*r));
    }
    label(l.earthLabel,l.a,l.earthRadius,@"Earth",cyan);
    label(l.moonLabel,l.m,l.moonRadius,@"Moon",moonlight);
    if (atlas.guides) {
        // Keep a bearing beside the view controls while the Sun is off screen.
        if (!visible(l.sun,0,size)) {
            const auto direction=unit(b[0].position-center(b).position);
            const double dx=dot(direction,view.right), dy=dot(direction,view.up);
            const double length=std::hypot(dx,dy);
            if (length>.01 && size.width>880) {
                const double x=size.width-273, y=166, u=dx/length, v=dy/length;
                line(x-10*u,y-10*v,x+11*u,y+11*v,gold,.95,1.5);
                for (double s:{-1.,1.})
                    line(x+11*u,y+11*v,x+4*u+s*4*v,y+4*v-s*4*u,gold,.95,1.5);
            }
        }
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
