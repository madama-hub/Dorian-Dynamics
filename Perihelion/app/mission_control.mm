#include "mission_control.hpp"
#include "earth.hpp"
#include "fleet.hpp"
#include "hud.hpp"
#include "lunar.hpp"
#include "tracking.hpp"
#include <numbers>

namespace viewer::missionControl {
namespace {
using namespace drawing;
using A=Action;
using Row=fleet::Row;
constexpr int perPage=int(A::fleetRow5)-int(A::fleetRow1)+1;

Color accent(const Row& r) {
    if (r.station) return tracking::stationColor;
    return r.active?hud::mint:cyan;
}

NSString* altitude(double metres) {
    if (metres<0) return @"—";
    return [NSString stringWithFormat:metres>1.e7?@"%.0f km":@"%.1f km",metres*.001];
}

// Use the same sunlight, Earth rotation and spacecraft states as the live
// map. The curve is the two-body ellipse tangent to the selected state.
// Neither the drawing nor the hit test advances the world clock.
void locator(const Atlas& a,NSSize size,NSRect chart,const std::vector<Row>& rows,int selected) {
    const auto& bodies=a.mapBodies();
    const auto& earth=bodies[solar::earthIndex];
    auto sun=lunarView::unit(bodies[0].position-earth.position);
    const auto* focus=rows.empty()?nullptr:&rows[selected];
    const auto range=focus?norm(focus->state.position):0.;
    const auto extent=std::max(1.13*solar::earthRadius,range);
    const auto span=std::min(NSWidth(chart),NSHeight(chart));
    const Camera camera{std::atan2(sun.x,-sun.y)+.95,.68,.17,9.*extent};
    auto view=camera.view(size.width,size.height,{},{});
    skyDome(view,size);
    view.cx=NSMidX(chart);
    view.cy=NSMidY(chart);
    view.focal=3.63*span;
    const auto r=solar::earthRadius;
    const auto radius=view.focal*r/std::sqrt(camera.distance*camera.distance-r*r);
    auto bodyView=view;
    const double t=double(fleet::epoch(a))*a.time.run().state().step_seconds()/solar::Timeline::ticksPerStep;
    for (auto v:{&bodyView.eye,&bodyView.right,&bodyView.up,&bodyView.forward,&sun})
        *v=solar::earth::rotate(*v,-t);
    drawBody(bodyView,{view.project({}),r,radius,0,Surface::earth,sun},{},size);
    if (!focus || range<r) return;

    const auto g=context();
    CGContextSaveGState(g);
    CGContextClipToRect(g,chart);
    const auto& s=focus->state;
    const lunarView::Ellipse orbit(s.position,s.velocity,earth.mu);
    const auto color=accent(*focus);
    if (orbit.bound()) {
        CGContextBeginPath(g);
        bool connected=false;
        for (int i=0;i<=192;++i) {
            const auto theta=2*std::numbers::pi*i/192;
            const auto p=view.project(orbit.point(std::cos(theta),std::sin(theta)));
            if (p.depth<1.e5) { connected=false; continue; }
            if (connected) CGContextAddLineToPoint(g,p.x,p.y);
            else CGContextMoveToPoint(g,p.x,p.y);
            connected=true;
        }
        CGContextSetStrokeColorWithColor(g,ink(color,.79).CGColor);
        CGContextSetLineWidth(g,1.35);
        CGContextStrokePath(g);
    }
    // Plot the selected craft last so that a close pair stays readable.
    for (const auto& other:rows) {
        if (&other==focus || norm(other.state.position)<r) continue;
        const auto p=view.project(other.state.position);
        if (p.depth<1.e5) continue;
        dotAt(p.x,p.y,5,sky,.9);
        dotAt(p.x,p.y,3,accent(other),.9);
    }
    const auto p=view.project(s.position);
    glow(p.x,p.y,26,color,.45);
    dotAt(p.x,p.y,8,sky,.92);
    dotAt(p.x,p.y,5,color,1.);
    CGContextSetLineWidth(g,1.3);
    CGContextSetStrokeColorWithColor(g,ink(color).CGColor);
    CGContextStrokeEllipseInRect(g,NSMakeRect(p.x-11,p.y-11,22,22));
    CGContextRestoreGState(g);
}

// Layout and picking share the same rectangles, including the last short page.
Action layout(const Atlas& a,NSSize size,Action hover,const NSPoint* mouse) {
    const auto rows=fleet::roster(a);
    const int count=int(rows.size());
    const int selected=std::clamp(a.controlSelection,0,std::max(0,count-1));
    const int first=(selected/perPage)*perPage;
    const int visible=std::min(perPage,count-first);
    const auto w=size.width,h=size.height;
    const double width=std::min(1320.,w-2*std::clamp(.04*w,22.,60.));
    const double left=(w-width)*.5,right=w-left;
    const double header=h-std::clamp(h*.078,41.,71.);
    const bool compact=width<900;
    const double tableWidth=std::clamp(.51*width,393.,620.);
    const double rowHeight=std::clamp((h-237.)/perPage,52.,78.);
    const double tableHeight=count?57+rowHeight*std::min(count,perPage)+(count>perPage?51:8):220.;
    const auto table=NSMakeRect(left,(h-tableHeight)*.5-11,tableWidth,tableHeight);
    const auto chart=NSMakeRect(NSMaxX(table)+12,153,right-NSMaxX(table)-12,header-193);
    const auto cx=NSMidX(chart);
    const bool home=a.atCenter();
    const bool free=fleet::canLeave(a);
    Action hit=A::none;
    auto control=[&](A action,NSRect bounds,NSString* title,NSString* icon=nil,
                     bool primary=false,bool enabled=true) {
        if (mouse) {
            if (enabled && NSPointInRect(*mouse,bounds)) hit=action;
            return;
        }
        const auto c=hud::control(bounds,{.hot=action==hover,.primary=primary,.enabled=enabled,.raised=true});
        if (icon) symbol(icon,NSMidX(bounds),NSMidY(bounds),14,c);
        else text(title,NSMidX(bounds),NSMidY(bounds),primary?15:13,c,.5,false,0,true);
    };
    if (!mouse) {
        locator(a,size,chart,rows,selected);
        symbol(@"point.3.connected.trianglepath.dotted",left+14,header,25,hud::mint);
        text(@"Mission Control",left+40,header,compact?23:27,white,0,false,0,true);
        hud::surface(table,24);
        if (a.controlNotice.length) text(a.controlNotice,w*.5,22,13,hud::gold,.5);
    }
    control(A::missionControl,NSMakeRect(right-40,header-20,40,40),nil,@"xmark");
    if (count)
        control(home?A::buildRocket:A::fleetHome,NSMakeRect(right-190,header-20,139,40),
                home?@"Rocket hangar":@"Space center",nil,false,home || free);
    if (!count) {
        const double x=NSMidX(table),y=NSMidY(table);
        if (!mouse) {
            symbol(@"globe.americas.fill",x,y+60,32,hud::mint);
            text(@"No spacecraft in orbit",x,y+15,19,white,.5,false,0,true);
            text(@"Launch a rocket to start your fleet.",x,y-12,14,hud::muted,.5);
        }
        control(home?A::buildRocket:A::fleetHome,NSMakeRect(x-91,y-81,182,42),
                home?@"Rocket hangar":@"Space center",nil,true,home || free);
        return hit;
    }

    const auto top=NSMaxY(table),fuel=NSMaxX(table)-27,alt=fuel-(compact?100:125);
    if (!mouse) {
        text(@"Spacecraft",left+26,top-29,13,hud::muted,0,false,0,true);
        text(@"Altitude",alt,top-29,13,hud::muted,1,false,0,true);
        text(@"Fuel",fuel,top-29,13,hud::muted,1,false,0,true);
    }
    for (int i=0;i<visible;++i) {
        const auto& r=rows[first+i];
        const auto action=A(int(A::fleetRow1)+i);
        const auto rect=NSMakeRect(left+9,top-55-rowHeight*(i+1),tableWidth-18,rowHeight-3);
        if (mouse) {
            if (NSPointInRect(*mouse,rect)) return action;
            continue;
        }
        const bool current=first+i==selected;
        const auto c=accent(r);
        const auto y=NSMidY(rect);
        const auto label=hud::control(rect,{.hot=action==hover,.selected=current,.accent=c,.radius=14});
        if (r.station) symbol(@"antenna.radiowaves.left.and.right",left+31,y,17,c);
        else if (r.active) symbol(@"location.fill",left+31,y,15,c);
        else dotAt(left+31,y,4.5,c,.94);
        text(r.name,left+51,y+10,compact?15:17,label,0,false,0,true);
        text(r.status,left+51,y-10,12,hud::muted);
        text(altitude(r.altitude),alt,y,compact?12:14,label,1,true);
        const auto kg=r.fuel<0?@"—":[NSString stringWithFormat:@"%.0f kg",r.fuel];
        text(kg,fuel,y,compact?12:14,label,1,true);
    }
    if (count>perPage) {
        const auto y=NSMinY(table)+26;
        control(A::fleetPrevious,NSMakeRect(fuel-64,y-16,32,32),nil,@"chevron.left",false,first>0);
        control(A::fleetNext,NSMakeRect(fuel-24,y-16,32,32),nil,@"chevron.right",false,first+visible<count);
        if (!mouse) text([NSString stringWithFormat:@"%d–%d of %d",first+1,first+visible,count],
                         left+26,y,13,hud::muted);
    }
    const auto& chosen=rows[selected];
    if (!mouse) {
        text(chosen.name,cx,138,compact?20:22,white,.5,false,0,true);
        const auto hvec=lunarView::cross(chosen.state.position,chosen.state.velocity);
        NSString* detail=chosen.status;
        if (norm(hvec)>0.) {
            const auto angle=std::acos(std::clamp(hvec.z/norm(hvec),-1.,1.))*180/std::numbers::pi;
            detail=[NSString stringWithFormat:@"%.0f m/s    ·    %.1f° inclination",norm(chosen.state.velocity),angle];
        }
        text(detail,cx,109,13,hud::muted,.5);
    }
    const auto title=chosen.station?@"Track station":chosen.active?@"Return to flight":@"Fly spacecraft";
    control(A::fleetFly,NSMakeRect(cx-97,46,194,44),title,nil,true,chosen.flyable);
    return hit;
}
}

void draw(const Atlas& a,NSSize size,Action hover) { layout(a,size,hover,nullptr); }
Action pick(const Atlas& a,NSPoint p,NSSize size) { return layout(a,size,Action::none,&p); }
} // namespace viewer::missionControl
