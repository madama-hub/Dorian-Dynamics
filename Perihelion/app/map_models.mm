#include "map_models.hpp"
#include "drawing.hpp"
#include "fleet.hpp"
#include "landscape.hpp"
#include "lighting.hpp"
#include "models.hpp"
#include "tracking.hpp"

namespace viewer::mapModels {
namespace {
using namespace three;
using Q=solar::Quaternion;

// The 3D flight meshes have +Y along the vehicle. Their horizontal
// axes correspond to +Y and -Z in the right-handed body frame.
Transform rigid(V cm,Q q,V offset) {
    return {cm-q.rotate(offset),q.rotate({0,1,0}),q.rotate({1,0,0}),q.rotate({0,0,-1})};
}

struct RocketRef {
    const solar::Rocket* design=nullptr;
    const solar::OrbitControl* pilot=nullptr;
    int stage=0;
};
RocketRef rocketAt(const Atlas& a,int id) {
    if (id==tracking::vehicleId) {
        if (a.flightMap) {
            if (!a.orbitalPilot()) return {};
            const auto& o=*a.orbital;
            return {&*o.vehicle,&o.pilot,o.active};
        }
        if (a.mapVehicle && a.mapPilot) return {&*a.mapVehicle,&*a.mapPilot,a.mapStage};
    } else if (id>=tracking::fleetBase) {
        const auto& o=a.fleet.at(id-tracking::fleetBase).flight;
        if (o.vehicle) return {&*o.vehicle,&o.pilot,o.active};
    }
    return {};
}

// One shared depth buffer handles both vehicles at a rendezvous. Allocate
// it only after an object actually resolves at the map scale.
struct Layer {
    const View& view;
    NSSize size;
    V sun;
    Raster* image=nullptr;
    int w=0,h=0;
    bool visible(V cm,double extent) const {
        const auto p=view.project(cm);
        if (p.depth<=0) return false;
        const double diameter=view.focal*extent/p.depth;
        return diameter>=18. && p.x>=-diameter && p.x<=size.width+diameter &&
               p.y>=-diameter && p.y<=size.height+diameter;
    }
    Raster& raster() {
        if (image) return *image;
        static thread_local Raster buffer;
        image=&buffer;
        const auto scale=std::min(1.40,1600./std::max(size.width,size.height));
        w=std::max(1,int(size.width*scale));
        h=std::max(1,int(size.height*scale));
        Lens lens{view.eye,view.right,view.up,view.forward,
                  scale*view.focal,scale*view.cx,scale*(size.height-view.cy)};
        Sky light;
        light.zenith=light.horizon=0;
        light.air=0;
        light.sun=sun;
        world::Location place;
        place.altitude=norm(view.eye)-solar::earthRadius;
        place.up=normalized(view.eye);
        light.light=atmosphere(place,{0,dot3(place.up,sun),0}).light;
        buffer.start(w,h,lens,light);
        return buffer;
    }
    void composite() const {
        if (!image) return;
        static thread_local std::vector<unsigned> pixels;
        pixels.assign(image->data(),image->data()+w*h);
        for (auto& pixel:pixels) if (pixel==0xff000000u) pixel=0;
        const auto rgb=CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
        auto bitmap=CGBitmapContextCreate(pixels.data(),w,h,8,w*4,rgb,
            unsigned(kCGBitmapByteOrder32Little)|unsigned(kCGImageAlphaPremultipliedFirst));
        auto frame=CGBitmapContextCreateImage(bitmap);
        CGContextDrawImage(drawing::context(),NSMakeRect(0,0,size.width,size.height),frame);
        CGImageRelease(frame);
        CGContextRelease(bitmap);
        CGColorSpaceRelease(rgb);
    }
};
}

double span(const Atlas& a,int id) {
    if (id==tracking::vehicleId && a.flightMap && a.plane) {
        const auto& d=a.plane->design;
        return std::max(solar::airframes[d.airframe].length,solar::wings[d.wing].span);
    }
    if (id==tracking::vehicleId && a.flightMap && a.ascent && !a.recoveryStage() &&
        a.ascent->debris.pieces.empty()) {
        const auto p=a.ascent->displayPose().state.position;
        if (norm(p-V{solar::earthRadius,0,0})<10000.)
            return a.ascent->design.height(a.ascent->stage()-1);
    }
    if (id==tracking::stationId || (id==tracking::vehicleId && a.stationJoined())) {
        // Fit the displaced mass center, not just the geometric hub.
        const auto layout=a.stationLayout();
        auto center=a.stationBody().center;
        double radius=0;
        if (a.stationJoined()) {
            const auto& o=*a.orbital;
            const auto& d=o.pilot.dock;
            const auto mass=o.pilot.mass(*o.vehicle,o.active);
            center=center-(mass/(mass+d.mass()))*d.alignment.conjugate().rotate(d.lever);
            const auto tip=layout.mount(d.socket)+
                (o.vehicle->height(o.active)+solar::Assembly::noseExtension)*layout.axis(d.socket);
            radius=norm(tip-center)+2.5;
        }
        // The wing tips reach eleven metres from the hub. Arm lengths
        // include all installed modules, then the visitor's nose and hull.
        radius=std::max(radius,12.+norm(center));
        for (int i=0;i<solar::Assembly::ports;++i) {
            auto tip=layout.mount(i+layout.depth(i)*solar::Assembly::ports);
            const int id=layout.visitors[i].id;
            if (id) for (const auto& visit:a.fleet) if (visit.id==id) {
                const auto& ship=visit.flight;
                tip=tip+(ship.vehicle->height(ship.active)+solar::Assembly::noseExtension)*layout.axis(i);
                break;
            }
            radius=std::max(radius,norm(tip-center)+2.5);
        }
        return 2*radius;
    }
    const auto r=rocketAt(a,id);
    return r.design?r.design->height(r.stage):0.;
}

void draw(const Atlas& a,const View& world,NSSize size) {
    if (a.draft || a.plan) return;
    const auto& bodies=a.mapBodies();
    const auto earth=bodies[solar::earthIndex].position;
    auto view=world;
    view.eye=view.eye-earth;
    Layer layer{view,size,normalized(bodies.front().position-earth)};
    const bool live=a.flightMap && a.orbitalPilot();
    const auto* d=live && a.orbital->pilot.dock.active?&a.orbital->pilot.dock:nullptr;
    if (const auto state=a.stationState(); state && layer.visible(state->position,span(a,tracking::stationId))) {
        auto q=a.stationOrientation();
        auto center=state->position;
        if (d && d->station) {
            const auto& o=*a.orbital;
            const auto& p=o.pilot;
            if (d->joined) {
                q=p.displayOrientation()*d->alignment;
                const double m=p.mass(*o.vehicle,o.active);
                center=o.time.displayCraft().position+
                    (m/(m+d->mass()))*p.displayOrientation().rotate(d->lever);
            } else {
                const double dt=p.remainder*1.e-9;
                center=center+dt*d->u;
                q=q*Q::fromRotation(dt*d->target.omega);
            }
        }
        const int marked=d && d->station?(d->joined?-1:d->socket):a.station->selected;
        landscape::drawStation(layer.raster(),a,rigid(center,q,a.stationBody().center),marked);
    }
    auto ship=[&](int id,V cm) {
        const auto r=rocketAt(a,id);
        if (!r.design || !layer.visible(cm,r.design->height(r.stage))) return;
        const auto& p=*r.pilot;
        const auto q=p.displayOrientation();
        const auto body=p.body(*r.design,r.stage);
        if (p.dock.joined)
            cm=cm-(p.dock.mass()/(body.mass+p.dock.mass()))*q.rotate(p.dock.lever);
        struct Model {
            std::optional<solar::Rocket> design;
            int stage=0;
            bool panels=false;
            Mesh mesh;
        };
        static thread_local Model model;
        const bool panels=r.design->module==solar::stationModule && !a.station;
        if (model.design!=*r.design || model.stage!=r.stage || model.panels!=panels) {
            model={*r.design,r.stage,panels,{}};
            rocket(model.mesh,*r.design,r.stage,-1,{},{},{},panels);
        }
        layer.raster().draw(model.mesh,rigid(cm,q,body.center));
    };
    if (live) ship(tracking::vehicleId,a.orbital->time.displayCraft().position);
    else if (!a.flightMap && a.time.run().inFlight()) ship(tracking::vehicleId,a.time.displayCraft().position);
    for (int i=0;i<int(a.fleet.size());++i) {
        const auto& parked=a.fleet[i];
        if (parked.flight.pilot.dock.joined) continue;
        if (const auto state=fleet::sample(a,parked)) ship(tracking::fleetBase+i,state->position);
    }
    layer.composite();
}
} // namespace viewer::mapModels
