#include "mission_control.hpp"
#include "earth.hpp"
#include "fleet.hpp"
#include "hud.hpp"
#include "landscape.hpp"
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

void stationCard(const Atlas& a,NSRect rect,int focus,int occupied) {
    auto assembly=a.stationLayout();
    if (a.stationJoined()) {
        const auto& o=*a.orbital;
        assembly.berth(o.pilot.dock.socket,a.shipId?a.shipId:a.nextShip,
                       o.pilot.body(*o.vehicle,o.active),o.vehicle->height(o.active));
    }
    const auto fuel=a.orbitalPilot() && a.orbital->pilot.dock.station?
        a.orbital->pilot.dock.jets.propellant:a.station->origin.fuel;
    const auto b=assembly.body(fuel);
    const double x=NSMinX(rect),right=NSMaxX(rect),y=NSMaxY(rect);
    const double step=(NSWidth(rect)-74)/solar::Assembly::ports;
    hud::surface(rect,20);
    for (int i=0;i<solar::Assembly::ports;++i) {
        const auto cx=x+37+(i+.5)*step;
        const auto slot=NSMakeRect(cx-step*.5+1,y-51,step-2,44);
        const int depth=assembly.depth(i);
        const bool docked=assembly.visitors[i].id!=0;
        const auto color=docked?hud::gold:i==focus?hud::mint:depth?tracking::stationColor:hud::muted;
        if (i==focus || (occupied>=0 && i==occupied%4)) hud::control(slot,{.selected=true,.accent=color,.radius=11});
        NSString* status=@"Open";
        if (depth) {
            const auto mod=assembly.slots[i+4*(depth-1)].module;
            status=[NSString stringWithFormat:@"%s %d",solar::Assembly::label(mod),depth];
        }
        if (docked) status=[NSString stringWithFormat:@"Ship %02d",assembly.visitors[i].id];
        text([NSString stringWithUTF8String:solar::Assembly::name(i)],cx,y-21,11,hud::muted,.5);
        text(status,cx,y-38,step<75?10:12,color,.5,false,0,true);
    }
    line(x+15,y-58,right-15,y-58,white,.14);
    text([NSString stringWithFormat:@"Station   %.1f kg",b.mass],x+16,y-76,13,white,0,false,0,true);
    text([NSString stringWithFormat:@"Ixz  %.0f kg·m²",b.offDiagonal.y],right-16,y-76,12,hud::muted,1);
    text(@"Core axes",x+16,y-96,11,hud::muted);
    text(@"Center (m)",x+16,y-115,12,hud::muted);
    text(@"Inertia (kg·m²)",x+16,y-134,12,hud::muted);
    auto axis=[&](int i,NSString* name,double offset,double moment) {
        const auto col=right-16-(2-i)*(NSWidth(rect)-124)/3;
        text(name,col,y-96,11,hud::muted,1);
        text([NSString stringWithFormat:@"%.2f",offset],col,y-115,12,white,1,true);
        text([NSString stringWithFormat:@"%.0f",moment],col,y-134,12,white,1,true);
    };
    axis(0,@"X",b.center.x,b.diagonal.x);
    axis(1,@"Y",b.center.y,b.diagonal.y);
    axis(2,@"Z",b.center.z,b.diagonal.z);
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
    const double rowHeight=std::clamp((h-280.)/perPage,44.,78.);
    const double tableHeight=count?57+rowHeight*std::min(count,perPage)+(count>perPage?51:8):220.;
    const auto table=NSMakeRect(left,std::max(99.,(h-tableHeight)*.5-11),tableWidth,tableHeight);
    const auto occupied=count?rows[selected].berth:-1;
    const bool station=count && a.station && (rows[selected].station || occupied>=0);
    const double bottom=station?260:153;
    const auto chart=NSMakeRect(NSMaxX(table)+12,bottom,right-NSMaxX(table)-12,header-40-bottom);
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
    if (station) {
        const auto width=std::min(NSWidth(chart),428.);
        const auto card=NSMakeRect(cx-width*.5,100,width,150);
        const bool busy=a.transferActive() || (a.orbitalPilot() && a.orbital->pilot.dock.active);
        const auto target=occupied>=0?occupied:busy?a.orbital->pilot.dock.socket:a.station->selected;
        const auto focus=rows[selected].station && !busy && a.inspectedArm>=0?a.inspectedArm:target%4;
        if (!mouse) {
            skyDome(Camera{.95,.68,.17,9.*solar::earthRadius}.view(w,h,{},{}),size);
            auto viewport=chart;
            viewport.origin.y+=20;
            viewport.size.height-=20;
            landscape::stationPreview(a,focus==target%4?target:-1,viewport);
            stationCard(a,card,focus,occupied);
            const solar::OrbitControl* guest=nullptr;
            if (occupied>=0) {
                if (rows[selected].active) guest=a.orbitalPilot()?&a.orbital->pilot:&*a.mapPilot;
                for (const auto& s:a.fleet) if (s.id==rows[selected].id) guest=&s.flight.pilot;
            }
            const auto& base=a.station->origin;
            const auto* d=a.orbitalPilot() && a.orbital->pilot.dock.station?&a.orbital->pilot.dock:nullptr;
            const double rcs=guest?guest->jets.propellant:d?d->jets.propellant:base.fuel;
            auto bus=guest?guest->resources.power:d?d->bus:base.bus;
            const auto now=fleet::epoch(a);
            if (!guest && !d && now>base.at) bus.advance(double(now-base.at)*225.e-9/8.,1450.,180.);
            if (guest && !rows[selected].active)
                for (const auto& s:a.fleet) if (s.id==rows[selected].id && now>s.since)
                    bus.advance(double(now-s.since)*225.e-9/8.,750.,
                                320.+(guest->jets.wheels?280.:0.)+(guest->jets.rcs?100.:0.));
            text([NSString stringWithFormat:@"%@   ·   RCS %.1f kg   ·   Battery %.0f%%",
                guest?(guest->dock.link?@"Linked":@"Isolated"):@"Core",rcs,
                100*bus.charge/solar::PowerBus::capacity],cx,265,12,hud::muted,.5);

        }
        if (rows[selected].station && !busy) {
            if (mouse) {
                const double step=(width-74)/4;
                for (int i=0;i<4;++i)
                    if (NSPointInRect(*mouse,NSMakeRect(NSMinX(card)+37+i*step,199,step,44)))
                        hit=A(int(A::armFore)+i);
            }
            if (a.freePorts()>1) {
                control(A::previousPort,NSMakeRect(NSMinX(card)+5,204,30,30),nil,@"chevron.left");
                control(A::nextPort,NSMakeRect(NSMaxX(card)-35,204,30,30),nil,@"chevron.right");
            }
        }
    } else if (!mouse) locator(a,size,chart,rows,selected);
    if (!mouse) {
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
        NSString* status=r.station?[NSString stringWithFormat:@"%d of %d ports open",
            a.freePorts(),solar::Assembly::ports]:r.status;
        const int berth=r.berth;
        if (berth>=0) status=[NSString stringWithFormat:@"Docked   ·   %s",solar::Assembly::name(berth)];
        text(status,left+51,y-10,12,hud::muted);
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
    if (!mouse && !station) {
        text(chosen.name,cx,138,compact?20:22,white,.5,false,0,true);
        const auto hvec=lunarView::cross(chosen.state.position,chosen.state.velocity);
        NSString* detail=chosen.status;
        if (norm(hvec)>0.) {
            const auto angle=std::acos(std::clamp(hvec.z/norm(hvec),-1.,1.))*180/std::numbers::pi;
            detail=[NSString stringWithFormat:@"%.0f m/s    ·    %.1f° inclination",norm(chosen.state.velocity),angle];
        }
        text(detail,cx,109,13,hud::muted,.5);
    }
    if (station && (home || a.stationJoined()) && free) {
        const auto layout=a.stationLayout();
        const int side=a.inspectedArm>=0?a.inspectedArm:a.station->selected%4;
        const bool remove=chosen.station && home && side>=0 && !layout.visitors[side].id && layout.depth(side);
        const bool linked=fleet::docked(a) || a.stationJoined();
        const bool confirm=a.removePending>=0;
        const double mid=NSMidX(table);
        if (remove) {
            const int last=side+4*(layout.depth(side)-1);
            NSString* label=confirm?@"Confirm removal":[NSString stringWithFormat:@"Remove %s",
                solar::Assembly::label(layout.slots[last].module)];
            control(confirm?A::confirmRemoval:A::removeModule,
                NSMakeRect(mid-(linked?169:81),46,162,44),label);
        }
        if (linked) {
            int visitors=bool(a.stationJoined());
            for (const auto& v:layout.visitors) visitors+=v.id!=0;
            const bool refuel=occupied>=0 && visitors>1;
            const double x=mid+(remove?7:refuel?-169:-81);
            control(A::balanceServices,NSMakeRect(x,46,162,44),@"Balance supplies");
            if (refuel) control(A::refuelShip,NSMakeRect(mid+7,46,162,44),@"Refuel selected");
            if (!mouse && !a.controlNotice) {
                NSString* hint=hover==A::refuelShip?@"Draw main fuel from other linked ships":hover==A::balanceServices?
                    @"Share fuel, RCS and battery charge":nil;
                if (hint) text(hint,mid,22,12,hud::muted,.5);
            }
        }
    }
    const auto title=chosen.station?@"Track station":chosen.active?@"Return to flight":@"Fly spacecraft";
    control(A::fleetFly,NSMakeRect(cx-97,46,194,44),title,nil,true,chosen.flyable);
    return hit;
}
}

void draw(const Atlas& a,NSSize size,Action hover) { layout(a,size,hover,nullptr); }
Action pick(const Atlas& a,NSPoint p,NSSize size) { return layout(a,size,Action::none,&p); }
} // namespace viewer::missionControl
