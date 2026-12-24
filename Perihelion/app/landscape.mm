#include "landscape.hpp"
#include "flight_map.hpp"
#include "earth.hpp"
#include "models.hpp"
#include "gpu.hpp"
#include "effects.hpp"
#include "lighting.hpp"
#include "weather.hpp"
#include "aviation.hpp"
#include "attached.hpp"
#include "lab.hpp"
#include "spaceport.hpp"
#include "drawing.hpp"

#include <cstdlib>
#include <chrono>
#include <type_traits>
#include <numbers>

namespace viewer::landscape {
using namespace three;
namespace {
constexpr double rad=std::numbers::pi/180.;
thread_local bool usedGPU=false;

struct Frame {
    world::Location place;
    Transform pose{},ground{};
    double time=0,power=0,size=32,framing=32,heat=0;
    const solar::Rocket* rocket=nullptr;
    solar::Deflection controls{};
    solar::Stress damage{};
    // Keep every sampled body alive through both the camera and draw calls.
    // The pilot tape only contains the solver's committed state.
    solar::DebrisField debris;
    int followed=-1;
    const solar::Fragment* follow() const {
        return followed>=0 && followed<int(debris.pieces.size())?&debris.pieces[followed]:nullptr;
    }
    std::optional<solar::Booster> recovery;
    Transform lower{},module{};
    bool encounter=false,stationTarget=false,deployArrays=false;
    bool onBooster=false;
    V focusOffset{};
    BendChain bends{};
    int active=0;
    bool hopper=false,mapTerrain=false;
    double canopyOpen=0;

    V local(V v) const { return {dot3(place.east,v),dot3(place.up,v),dot3(place.south,v)}; }
    Transform rigid(V position,solar::Quaternion orientation,int plane,V offset={}) const {
        // All bodies share one tangent frame, even when following the
        // separated stage. Subtract Earth-scale coordinates in binary64.
        auto axis=[&](V v){ return local(solar::launchFrame(orientation.rotate(v),plane)); };
        const auto center=solar::launchFrame(position-orientation.rotate(offset),plane);
        return {local(center-solar::earthRadius*place.up),axis({0,1,0}),axis({1,0,0}),axis({0,0,-1})};
    }
    Transform site() const {
        // Transform the launch site from the body frame into the same local
        // frame as the rocket. Subtract the origin before any float conversion.
        const V axis{1,0,0};
        return {local(solar::earthRadius*(axis-place.up)),local({0,1,0}),local(axis),local({0,0,-1})};
    }

    void locate(perihelion::Tracer t) {
        place.up=normalized(t.position);
        place.altitude=norm(t.position)-solar::earthRadius;
        place.south=normalized(cross3(t.velocity,place.up));
        if (dot3(place.south,place.south)<.5) place.south={0,0,-1};
        place.east=normalized(cross3(place.up,place.south));
        pose.base={0,place.altitude,0};
    }
};

Frame frame(const Atlas& a) {
    Frame f;
    if (a.assembling() && a.testingControls) f.controls=lab::preview(a);
    if (a.atCenter()) {
        f.size=f.framing=130;
        return f;
    }
    if (a.airframe || a.plane) {
        const auto& design=a.airframe?*a.airframe:a.plane->design;
        f.framing=f.size=std::max(solar::airframes[design.airframe].length,solar::wings[design.wing].span);
        if (!a.airframe) {
            const auto& s=*a.plane;
            f.controls=s.deflection;
            if (s.stress.failed()) f.damage=s.stress;
            f.time=s.seconds();
            // The gear datum and the map use the same body-fixed point.
            // Convert the aircraft north/up/east basis to east/up/south.
            const auto fixed=s.earthFixed();
            f.place.up=normalized(fixed.position);
            f.place.east=normalized(cross3({0,0,1},f.place.up));
            f.place.south=cross3(f.place.east,f.place.up);
            f.place.altitude=s.y;
            const auto axis=[](V d){ return V{d.z,d.y,-d.x}; };
            const auto center=s.centers().mass;
            f.focusOffset=V{0,s.y,0}+axis(center);
            const auto p=aircraftPose({},s.orientation,0);
            f.pose={f.focusOffset-axis(s.orientation.rotate(center)),axis(p.x),axis(p.y),axis(p.z)};
        }
        return f;
    }
    if (a.blueprint) {
        f.rocket=&*a.blueprint;
        if (a.testingControls)
            f.active=std::clamp(a.testStage,0,std::max(0,int(f.rocket->stages.size())-1));
    } else if (a.exploring) {
        f.place.body=a.selected;
        // The explorer looks down over a patch. Its zoom can carry the
        // observer out past the limb without moving the simulation.
        const double h=world::height(a.selected,f.place.up);
        f.place.altitude=h+std::max(0.,a.chase.zoom-2.)*80.;
        f.pose.base.y=f.place.altitude;
        f.size=62;
    } else if (a.ascent) {
        const auto& s=*a.ascent;
        f.controls=s.deflection;
        if (s.stress.failed()) f.damage=s.stress;
        f.time=a.ascentElapsed()+s.displayRemainder();
        const auto displayed=s.displayPose();
        if (a.recoveryStage()) f.recovery=s.displayBooster();
        if (!s.debris.pieces.empty()) {
            f.debris=s.displayDebris();
            if (!a.pilotingBooster()) f.followed=a.debrisFocus<0?f.debris.coreIndex():a.debrisFocus;
        }
        for (std::size_t k=0;k<f.bends.size();++k)
            f.bends[k]={s.joints[k].pitch,s.joints[k].yaw};
        f.rocket=&s.design;
        f.active=s.stage()-1;
        f.power=s.thrust/s.design.stageThrust(f.active);
        auto rotate=[&](V v) { return solar::launchFrame(v,a.launchInclination); };
        // Transport the local axes with the launch plane. A polar crossing
        // then has no discontinuous east/west swap.
        const auto* part=f.follow();
        const auto& focus=a.pilotingBooster()?f.recovery->state:part?part->state:displayed.state;
        const V up=normalized(focus.position);
        const V east=normalized(cross3({0,0,1},up));
        f.place.up=rotate(up);
        f.place.east=rotate(east);
        f.place.south=rotate(cross3(east,up));
        f.place.altitude=norm(focus.position)-solar::earthRadius;
        f.pose=f.rigid(displayed.state.position,displayed.orientation,s.planeDegrees);
    } else if (a.entry && !(a.orbital && a.entry->phase==solar::EntryFlight::Phase::ready)) {
        const auto e=a.entry->displaySample();
        f.locate(solar::earth::fixed(e.state,e.epoch+e.seconds()));
        f.time=e.seconds();
        f.canopyOpen=e.phase==solar::EntryFlight::Phase::chute?e.canopyFraction():0;
        f.size=6+15*std::min(1.,f.canopyOpen*3.);
        f.heat=e.heatRate;
        // Heat shield faces the incoming stream. Near touchdown, transition
        // to an upright capsule hanging beneath its parachute.
        const double angle=std::atan2(-std::sqrt(std::max(0.,e.speed()*e.speed()-e.radialSpeed()*e.radialSpeed())),
                                        -e.radialSpeed())*std::clamp(e.height()/6000.,0.,1.);
        f.pose.x={std::cos(angle),-std::sin(angle),0};
        f.pose.y={std::sin(angle), std::cos(angle),0};
    } else if (a.orbital) {
        const auto& o=*a.orbital;
        const auto state=solar::earth::fixed(o.time.displayCraft(),o.time.flightSeconds());
        f.locate(state);
        f.time=o.seconds();
        if (o.vehicle) {
            f.rocket=&*o.vehicle;
            f.active=o.active;
            // Only the first station payload opens the large arrays.
            // Later deliveries keep both blankets stowed as habitats.
            f.deployArrays=o.vehicle->module==solar::stationModule && !a.station;
            // The inclination rotation is already in the pilot quaternion.
            const auto rotation=solar::Quaternion::fromRotation({0,0,-solar::earth::omega*o.time.flightSeconds()});
            const auto pose=rotation*o.pilot.displayOrientation();
            const double remainder=o.pilot.remainder*1.e-9;
            if (const auto* active=a.recoveryStage())
                f.recovery=active->displaySample(remainder,*o.vehicle,a.launchInclination,
                    [](V up){return world::height(solar::earthIndex,up);});
            const auto& d=o.pilot.dock;
            if (d.active && !a.pilotingBooster()) {
                const auto body=o.pilot.body(*o.vehicle,o.active);
                // Free approach uses relative velocity and body-frame
                // angular rate. Captured vehicles share one rigid transform.
                const V offset=d.joined?pose.rotate(d.lever):rotation.rotate(d.d+remainder*d.u);
                const auto target=d.joined?pose*d.alignment:
                    rotation*d.target.orientation*solar::Quaternion::fromRotation(remainder*d.target.omega);
                const auto center=state.position-(d.joined?d.mass()/(body.mass+d.mass()):0.)*offset;
                f.pose=f.rigid(center,pose,0,body.center);
                // Relative state follows both mass centers. Mesh vertices
                // stay in the hub frame when an asymmetric payload moves
                // the station's mass center away from the core.
                f.module=f.rigid(center+offset,target,0,d.targetBody().center);
                f.encounter=true;
                f.stationTarget=d.station;
            } else f.pose=f.rigid(state.position,pose,0, o.pilot.body(*o.vehicle,o.active).center);
        } else {
            // A directly placed tracer has no physical attitude state.
            f.size=6;
            f.pose.x={0,-1,0};
            f.pose.y={1,0,0};
        }
    } else {
        const auto& s=*a.ground;
        f.hopper=true;
        f.place.altitude=s.y;
        f.time=s.seconds();
        f.power=s.thrust()/s.maxThrust;
        const double x=std::sin(s.tilt*rad), y=std::cos(s.tilt*rad);
        const double u=std::sin(s.bank*rad), v=std::cos(s.bank*rad);
        f.pose={{s.x,s.y,s.z},{y,-x*v,-x*u},{x,y*v,y*u},{0,-u,v}};
    }
    if (f.rocket) f.size=f.rocket->height(f.active);
    if (f.rocket && f.recovery) {
        const auto& b=*f.recovery;
        f.onBooster=a.pilotingBooster();
        if (f.onBooster && a.orbital) {
            // Once the upper stage has crossed into orbit, keep the same
            // tangent plane under the lower stage even at zero ground speed.
            const auto up=normalized(b.state.position);
            const auto east=normalized(cross3({0,0,1},up));
            f.place.up=solar::launchFrame(up,a.launchInclination);
            f.place.east=solar::launchFrame(east,a.launchInclination);
            f.place.south=solar::launchFrame(cross3(east,up),a.launchInclination);
            f.place.altitude=b.altitude();
            f.pose=f.rigid(a.orbital->time.displayCraft().position,a.orbital->pilot.displayOrientation(),0);
        }
        f.lower=f.rigid(b.state.position,b.orientation(),a.launchInclination,b.origin);
    }
    f.framing=f.size;
    if (const auto* part=f.follow()) {
        f.framing=std::max(6.,part->length+part->radius);
        // The camera follows the visible midpoint. A depleted stage's
        // center of mass can be much closer to the engine than its nose.
        if (part->kind!=solar::Fragment::Kind::attachment) {
            const auto pose=f.rigid(part->state.position,part->orientation,
                                    a.ascent->planeDegrees,part->origin);
            f.focusOffset=pose.base+.5*part->length*pose.y-V{0,f.place.altitude,0};
        }
    }
    return f;
}

// A vertical nose has no azimuth. Hold the last chase direction at the
// pole and slew toward the new heading after crossing it. Only the camera
// uses this history, never aircraft attitude, game inputs or dynamics.
double chaseHeading(const solar::PlaneFlight& plane,V nose) {
    static thread_local const solar::PlaneFlight* previous=nullptr;
    static thread_local double time=0,heading=0;
    const double dt=plane.seconds()-time;
    const double projected=std::hypot(nose.x,nose.z);
    const double goal=projected<1.e-9?plane.heading*rad:std::atan2(nose.z,nose.x);
    if (&plane!=previous || dt<0 || dt>1 || !plane.steps) heading=goal;
    else {
        const double limit=120*rad*dt*std::min(1.,projected/.15);
        heading+=std::clamp(std::remainder(goal-heading,2*std::numbers::pi),-limit,limit);
    }
    previous=&plane;
    time=plane.seconds();
    return heading;
}

Lens camera(const Atlas& a,const Frame& f,int width,int height,double scale) {
    const auto& chase=a.chase;
    if (a.atCenter()) {
        auto lens=spaceport::camera(width,height,a.campus);
        lens.eye=f.site().apply(lens.eye+V{solar::Ground::campusEast,0,0});
        return lens;
    }
    const bool aircraft=a.airframe || a.plane;
    const bool range=f.hopper && !a.cinematic;
    const bool instruments=a.flyingView() && !a.cinematic && !range;
    const double cx=width*.5+(range?105*scale:0.);
    const double cy=height*.5+(range?15*scale:instruments?-std::min(height*.064,52.*scale):0.);
    const double focus=height*1.035;
    const auto* part=f.follow();
    V target=part?f.focusOffset+V{0,f.place.altitude+f.framing*chase.lift,0}:
        f.pose.base+(aircraft?1.5:f.size-.51*f.framing)*f.pose.y+V{0,f.size*chase.lift,0};
    if (a.plane && !a.airframe) target=f.focusOffset+V{0,f.size*chase.lift,0};
    double framing=f.deployArrays?std::max(23.,f.framing):f.framing;
    if (f.recovery && !part) {
        const double lowerLength=f.rocket->stages.front().height();
        const V lower=f.lower.base+.5*lowerLength*f.lower.y;
        const V upper=f.pose.base+.5*f.size*f.pose.y;
        if (f.onBooster) {
            framing=lowerLength+3.;
            target=lower+V{0,framing*chase.lift,0};
        }
        // Both views briefly frame the full separating assembly.
        const auto t=std::clamp((4.-f.recovery->seconds())/3.,0.,1.);
        const auto blend=t*t*(3-2*t);
        const auto mid=.5*(lower+upper)+.25*(f.size-lowerLength)*f.pose.y;
        target=target+blend*(mid-target);
        framing=std::lerp(framing,.5*(f.size+lowerLength)+norm(upper-lower),blend);
    }
    if (!f.onBooster && a.ascent && !a.blueprint && !a.ascent->debris.pieces.empty()) {
        // Show both sides of a separation briefly, then ease back to the
        // selected body. A manual selection of a small fin stays close.
        const auto& d=f.debris;
        const auto& last=d.pieces.back();
        const double age=d.broken()?d.elapsed:f.time-a.ascent->lastSeparationTime;
        if (age>=0 && age<4 && (!part || a.debrisFocus<0 ||
            (part==&last && !d.broken()))) {
            const auto pose=f.rigid(last.state.position,last.orientation,a.ascent->planeDegrees,last.origin);
            const V other=last.kind==solar::Fragment::Kind::attachment?
                f.local(solar::launchFrame(last.state.position,a.ascent->planeDegrees)-solar::earthRadius*f.place.up):
                pose.base+.5*last.length*pose.y;
            const V primary=d.broken()?f.focusOffset+V{0,f.place.altitude,0}:f.pose.base+.5*f.size*f.pose.y;
            const double length=d.broken() && part?part->length:f.size;
            const auto delta=other-primary;
            const double separation=norm(delta);
            const double t=std::clamp((4.-age)/2.5,0.,1.);
            const double blend=t*t*(3-2*t);
            const double shift=std::clamp(.5+(last.length-length)/std::max(1.,4*separation),0.,1.);
            const V mid=primary+shift*delta;
            target=target+blend*(mid+V{0,f.framing*chase.lift,0}-target);
            framing=std::lerp(framing,std::max(framing,separation+.5*(last.length+length)),blend);
        }
    }
    if (f.encounter) {
        const auto bus=f.pose.base+.5*f.size*f.pose.y;
        target=.5*(bus+f.module.base)+V{0,f.size*chase.lift,0};
        double extent=f.stationTarget?12.:9.;
        if (f.stationTarget) {
            const auto& layout=a.orbital->pilot.dock.assembly;
            for (int i=0;i<solar::Assembly::ports;++i) {
                extent=std::max(extent,norm(layout.mount(i+layout.depth(i)*4)));
                const auto& guest=layout.visitors[i];
                if (guest.id) for (const auto& ship:a.fleet) if (guest.id==ship.id)
                    extent=std::max(extent,norm(layout.mount(guest.socket))+
                        ship.flight.vehicle->height(ship.flight.active)+.24);
            }
        }
        framing=std::max(framing,norm(f.module.base-bus)+.5*f.size+extent);
    }
    double span=std::max(80.,height-(a.blueprint?253:range?322:instruments?204:215)*scale);
    if (a.airframe) span=std::min(span,width-2*std::clamp(width*.248,198*scale,248*scale)-45*scale);
    if (a.layout) span=std::min(height-185*scale,a.airframe?width-400*scale:1.55*(width-420*scale));
    const double zoom=a.exploring?std::min(2.,chase.zoom):chase.zoom;
    double distance=zoom*framing*focus/(std::max(80.,span)*(a.airframe?.98:aircraft?.73:a.blueprint?.90:.85));
    if (a.assembling()) distance=std::min(distance,a.airframe?88.:std::max(115.,2.55*f.size));
    const double yaw=chase.yaw-(a.plane && !a.airframe?chaseHeading(*a.plane,f.pose.x):0.);
    // Keep the horizon in the upper half of the frame as the limb drops.
    // A lower sight line at the pad leaves room for the tower silhouette.
    const double lead=a.ascent && !part && !f.onBooster?.095*std::clamp(1.-f.place.altitude/3500.,0.,1.):0.;
    double pitch=std::clamp(chase.elevation-lead+.38*std::clamp(f.place.altitude/250000.,0.,1.),-1.49,1.52);
    // At low altitude constrain the orbit angle before placing the eye.
    // Simply lifting an underground eye collapses the viewing distance,
    // pulling the lens inside an aircraft as it rolls on the runway.
    const double floor=aircraft || a.assembling()?.4:1.4;
    const double minPitch=std::asin(std::clamp((floor-target.y)/distance,-1.,.998));
    pitch=std::max(pitch,minPitch);
    const V back={std::sin(yaw)*std::cos(pitch),std::sin(pitch),std::cos(yaw)*std::cos(pitch)};
    V eye=target+distance*back;
    if (a.assembling()) {
        eye.y=std::max(.4,eye.y);
        if (a.airframe) eye.y=std::min(eye.y,55.);
    } else if (f.place.altitude<8000) {
        const auto& p=f.place;
        const V foot=normalized(world::radius(p.body)*p.up+eye.x*p.east+eye.z*p.south);
        eye.y=std::max(eye.y,1.4+world::height(p.body,foot));
        // Clearing the eye alone still lets a ridge hide the engines.
        // Test the sightline to the base at launch and on final approach.
        // A rise of D metres at fraction t needs D/t metres at the camera.
        if (f.rocket && !part && !a.exploring && p.altitude<1500.) {
            const V base=f.onBooster?f.lower.base:f.pose.base;
            for (int i=2;i<=20;++i) {
                const double t=i/20.;
                const auto probe=base+t*(eye-base);
                const auto up=normalized(world::radius(p.body)*p.up+probe.x*p.east+probe.z*p.south);
                const double floorHeight=world::height(p.body,up)+t*3.;
                eye.y+=std::max(0.,floorHeight-probe.y)/t;
            }
        }
    }
    const V right={std::cos(yaw),0,-std::sin(yaw)};
    const V forward=normalized(target-eye);
    return {eye,right,cross3(right,forward),forward,focus,cx,cy};
}

void canopy(Mesh& mesh) {
    auto point=[](double i,double radius,double height) -> V {
        return {radius*std::cos(i*15*rad),height,radius*std::sin(i*15*rad)};
    };
    for (int i=0;i<24;++i) {
        const auto color=i%2?0xfaf5e9:0xff622b;
        V a=point(i,7,16), b=point(i+1,7,16);
        V c=point(i,4,19.5), d=point(i+1,4,19.5);
        mesh.quad(a,b,d,c,color);
        mesh.tri(c,d,{0,20.5,0},color);
        if (i%2) mesh.beam(point(i,.4,4.7),a,.031,0xe9edf0);
    }
}

struct Site {
    Mesh launch,landing,buildings;
    double height=-1;
    bool simple=false;
    void update(double h,bool low) {
        if (height==h && simple==low) return;
        height=h;
        simple=low;
        launch.clear();
        landing.clear();
        buildings.clear();
        pad(launch,h,false,low);
        pad(landing,0,true,low);
        port(buildings,low);
    }
};

struct Stack {
    Mesh mesh;
    std::optional<solar::Rocket> design;
    solar::Deflection controls{};
    solar::Stress damage{};
    BendChain bends{};
    bool deployArrays=false;
    int index=-1,highlight=-1;
    const Mesh& get(const solar::Rocket& r,const Frame& f,int selected) {
        if (design!=r || index!=f.active || highlight!=selected || controls!=f.controls ||
            damage!=f.damage || bends!=f.bends || deployArrays!=f.deployArrays) {
            mesh.clear();
            bends=f.bends;
            deployArrays=f.deployArrays;
            rocket(mesh,r,f.active,selected,f.controls,f.damage,bends,deployArrays);
            design=r;
            controls=f.controls;
            damage=f.damage;
            index=f.active;
            highlight=selected;
        }
        return mesh;
    }
};

struct Wreckage {
    struct Key {
        solar::Fragment::Kind kind;
        int stage,group,copy;
        bool operator==(const Key&) const = default;
    };
    std::optional<solar::Rocket> design;
    std::vector<Key> keys;
    std::vector<Mesh> meshes;
    BendChain bends{};
    void update(const solar::Ascent& s,BendChain chain) {
        const auto& pieces=s.debris.pieces;
        if (!s.debris.broken()) chain={};
        std::vector<Key> current;
        for (const auto& p:pieces) current.push_back({p.kind,p.stage,p.group,p.copy});
        if (design==s.design && current==keys && bends==chain) return;
        design=s.design;
        bends=chain;
        keys=std::move(current);
        meshes.resize(pieces.size());
        const int core=s.debris.coreIndex();
        for (int i=0;i<int(pieces.size());++i) {
            meshes[i].clear();
            const auto* other=core<0?nullptr:i==core?&pieces.back():&pieces[core];
            fragmentMesh(meshes[i],s.design,pieces[i],other,bends);
        }
    }
};

template<class Renderer>
void fragments(Renderer& buffer,const solar::Ascent& s,const Frame& f) {
    static thread_local Wreckage cache;
    cache.update(s,f.bends);
    const auto& pieces=f.debris.pieces;
    for (std::size_t i=0;i<pieces.size();++i) {
        const auto& p=pieces[i];
        const auto pose=f.rigid(p.state.position,p.orientation,s.planeDegrees,p.origin);
        const auto& shape=cache.meshes[i];
        if (norm(pose.base-V{0,f.place.altitude,0})>std::max(5000.,p.length*1500)) continue;
        if (p.altitude()<110 && f.place.altitude<500) buffer.draw(shape,pose,Paint::shadow);
        buffer.draw(shape,pose);
        if (p.kind==solar::Fragment::Kind::core && f.debris.elapsed<.65) {
            Mesh flash;
            separation(flash,f.debris.elapsed);
            auto origin=pose;
            origin.base=pose.apply({p.origin.y,p.origin.x,-p.origin.z});
            if (!flash.faces.empty()) buffer.draw(flash,origin,Paint::glow);
        }
    }
}

// Mesh axes are +Y along the tank and +X east at launch. Each foot
// terminates exactly on the contact circle used by the dynamics.
void legs(Mesh& m,bool deployed,const solar::Booster* b=nullptr) {
    constexpr Color carbon=0x202c36, silver=0xabb7bd, gold=0xf39b41;
    for (int i=0;i<4;++i) {
        const double angle=(45+i*90)*rad;
        const V out{std::cos(angle),0,std::sin(angle)},side{-out.z,0,out.x};
        const V root=2.14*out+V{0,3.8,0};
        const V piston=2.16*out+V{0,6.6,0};
        const V foot=deployed?solar::Booster::legRadius*out+V{0,-solar::Booster::legHeight+.11+(b?b->compression[i]:0.),0}
                             :2.56*out+V{0,9.24,0};
        const V joint=.28*root+.72*foot;
        for (const int s:{-1,1}) {
            const V hinge=root+(.43*s)*side;
            m.cylinder(hinge,foot,.155,.095,carbon,8);
            m.beam(hinge-.09*side,hinge+.09*side,.22,silver,10);
        }
        m.cylinder(piston,.5*(piston+joint),.155,.145,carbon,10);
        m.beam(.5*(piston+joint),joint,.084,silver,8);
        m.beam(joint-.13*side,joint+.13*side,.12,gold,8);
        const V normal=deployed?V{0,1,0}:out;
        m.cylinder(foot-.11*normal,foot+.09*normal,.39,.31,carbon,10);
    }
}

template<class Renderer>
void lowerStage(Renderer& buffer,const Frame& f) {
    if (!f.recovery) return;
    const auto& b=*f.recovery;
    const auto& s=f.rocket->stages.front();
    const auto& pose=f.lower;
    if (!f.onBooster && norm(pose.base-f.pose.base)>s.height()*1500) return;
    // Cache the barrel. The legs, fins and plume follow the actuators
    // sampled at the simulation playhead, including during rewind.
    struct Geometry { std::optional<solar::Rocket> design; Mesh body; };
    static thread_local Geometry variant;
    auto& [design,body]=variant;
    if (design!=*f.rocket) {
        body.clear();
        design=*f.rocket;
        spentStage(body,s);
        attached::stage(body,*f.rocket,0);
        // Interstage rim and dark inner dome.
        const auto length=s.height();
        body.cylinder({0,length-.21,0},{0,length+.035,0},2.18,2.18,0x293841,32);
        body.cylinder({0,length+.04,0},{0,length+.13,0},1.95,1.67,0x87919b,32);
    }
    Mesh panels;
    legs(panels,b.legs,&b);
    const auto length=s.height();
    for (int i=0;i<4;++i) {
            if (b.damage.failedFin(i)) continue;
            const V out{std::cos(i*90*rad),0,std::sin(i*90*rad)};
            const V axis{-out.z,0,out.x};
            const V root=V{0,length-1.6,0}+2.15*out;
            const double angle=b.fins.x+axis.x*b.fins.z+axis.z*b.fins.y;
            const auto chord=Hinge(root,out,angle/rad).rotate(axis);
            for (int k=-3;k<=3;++k) {
                const V near=root+(.19*k)*chord;
                panels.beam(near,near+1.12*out,.037,0x2d3f49);
                const V bar=root+(.56+.18*k)*out;
                panels.beam(bar-.57*chord,bar+.57*chord,.033,0x3c505c);
            }
    }
    buffer.draw(panels,pose);
    if (b.clearance()<110) buffer.draw(body,pose,Paint::shadow);
    buffer.draw(body,pose);
    if (b.thrust>0) {
        Mesh flame;
        const double power=std::clamp(b.thrust/s.thrust(),0.,1.);
        solar::Deflection def;
        const double slope=norm(b.gimbal);
        const double scale=slope>0?std::asin(std::min(1.,slope))/(rad*slope):0.;
        def.gimbalY=b.gimbal.y*scale;
        def.gimbalZ=b.gimbal.z*scale;
        for (int i=0;i<s.engines;++i)
            plume(flame,bell(s,i),bellRadius(s),b.seconds(),power,b.clearance(),def);
        if (!flame.faces.empty()) buffer.draw(flame,pose,Paint::exhaust);
        if (b.clearance()<65) {
            Mesh dust;
            const auto foot=pose.base-V{0,b.terrainHeight,0};
            padSmoke(dust,foot,b.seconds(),power,std::is_same_v<Renderer,GPU>);
            Transform surface;
            surface.base.y=b.terrainHeight;
            if (!dust.faces.empty()) buffer.draw(dust,surface,std::is_same_v<Renderer,GPU>?Paint::dust:Paint::solid);
        }
    }
}

const Mesh& stationHub() {
    static const Mesh core=[] { Mesh m; station(m,{},true); return m; }();
    return core;
}

// Incoming ships and installed modules both begin at the physical mating
// plane. A full arm extends along -Y in the local port mesh coordinates.
Transform mountPose(const solar::Assembly& layout,const Transform& hub,int i) {
    auto t=stationPort(hub,i);
    t.base=t.base-(norm(layout.mount(i))-solar::Assembly::arm)*t.y;
    return t;
}

const Atlas::OrbitalView* visiting(const Atlas& a,int id) {
    for (const auto& ship:a.fleet) if (id==ship.id) return &ship.flight;
    if (a.stationJoined() && id==(a.shipId?a.shipId:a.nextShip)) return &*a.orbital;
    return nullptr;
}

void stationParts(const Atlas& a,const solar::Assembly& assembly,int socket,const Transform& hub,auto draw) {
    draw(stationHub(),hub);
    struct Guest { Mesh mesh; std::optional<solar::Rocket> design; int stage=-1; };
    static thread_local std::array<Guest,solar::Assembly::ports> guests;
    for (int side=0;side<solar::Assembly::ports;++side) {
        for (int level=0;level<assembly.depth(side);++level) {
            const int i=side+level*solar::Assembly::ports;
            draw(stationSegment(assembly.slots[i].module,false),mountPose(assembly,hub,i));
        }
        const int tip=assembly.tip(side);
        if (tip>=0) draw(stationSegment(0,tip==socket),mountPose(assembly,hub,tip));
        const auto& guest=assembly.visitors[side];
        if (!guest.id) continue;
        const auto* o=visiting(a,guest.id);
        if (!o || !o->vehicle) continue;
        auto& cache=guests[side];
        if (cache.stage!=o->active || cache.design!=o->vehicle) {
            cache.stage=o->active;
            cache.design=o->vehicle;
            cache.mesh.clear();
            rocket(cache.mesh,*o->vehicle,o->active,-1);
            const auto h=o->vehicle->height(o->active);
            cache.mesh.cylinder({0,h-.12,0},{0,h+.24,0},.68,.87,0xebb165,32);
        }
        auto t=mountPose(assembly,hub,guest.socket);
        t.base=t.base-(o->vehicle->height(o->active)+solar::Assembly::noseExtension)*t.y;
        draw(cache.mesh,t);
    }
}

template<class Renderer>
void vehicle(Renderer& buffer,const Atlas& a,const Frame& f) {
    const auto& pose=f.pose;
    const Mesh* ship;
    Mesh exhaust,smoke,flash;
    if (f.rocket) {
        lowerStage(buffer,f);
        if (f.encounter) {
            // The training target retains its single forward ring.
            static const Mesh depot=[] {
                Mesh m;
                auto segment=[&](double start,double end,double a,double b,Color color) {
                    m.cylinder({0,start,0},{0,end,0},a,b,color,36);
                };
                segment(-2.8,-2.36,1.22,1.55,0x263244);
                segment(-2.36,1.85,1.55,1.55,0xd4dde2);
                for (double y:{-2.32,-1.92,.98,1.64})
                    segment(y,y+.12,1.579,1.579,0x405169);
                segment(1.85,2.52,1.55,.88,0xb8c3cc);
                segment(2.52,2.87,.86,.86,0x272d38);
                segment(2.87,3.,.94,.94,0xefa644);
                segment(3.,3.005,.68,.68,0x172636);
                for (int side:{-1,1}) {
                    m.beam({side*1.52,0,0},{side*8.15,0,0},.102,0x99acba);
                    for (int k=0;k<4;++k) {
                        const auto x=side*(3.08+1.53*k);
                        m.box({x,0,0},{1.51,3.98,.12},0x9ca9af);
                        for (int j=0;j<6;++j) for (int i=0;i<3;++i)
                            m.box({x+.476*(i-1),.638*(j-2.5),0},{.46,.625,.135},
                                (i+j)%3?0x193767:0x274884);
                    }
                }
                for (int k=0;k<8;++k) {
                    V dir{std::cos(k*45*rad),0,std::sin(k*45*rad)};
                    m.beam(1.54*dir+V{0,-1.48,0},1.54*dir+V{0,.61,0},.065,0xaab8c0);
                    m.beam(1.54*dir+V{0,1.24,0},1.58*dir+V{0,1.24,0},.135,0x102234);
                }
                return m;
            }();
            if (f.stationTarget) {
                const auto& d=a.orbital->pilot.dock;
                stationParts(a,d.assembly,d.joined?-1:d.socket,f.module,
                    [&](const Mesh& part,const Transform& frame){buffer.draw(part,frame);});
            } else buffer.draw(depot,f.module);
            Mesh port;
            port.cylinder({0,f.size-.12,0},{0,f.size+.24,0},.68,.87,0xebb165,32);
            buffer.draw(port,pose);
        }
        if (f.onBooster && norm(pose.base-f.lower.base)>f.size*1500) return;
        if (!a.blueprint && a.ascent && !a.ascent->debris.pieces.empty()) {
            fragments(buffer,*a.ascent,f);
            if (a.ascent->debris.broken() ||
                norm(pose.base-V{0,f.place.altitude,0})>f.size*1500.) return;
        }
        static thread_local Stack cache;
        if (a.blueprint && a.layout && a.layout->ghost) {
            auto preview=*a.blueprint;
            preview.parts.push_back(*a.layout->ghost);
            ship=&cache.get(preview,f,a.layout->ghost->stage);
        } else ship=&cache.get(*f.rocket,f,a.blueprint && !a.testingControls?a.selectedStage:-1);
        const auto& stage=f.rocket->stages[f.active];
        if (a.ascent && !a.blueprint && a.ascent->recovery && !f.active) {
            static const Mesh folded=[] {Mesh m; legs(m,false); return m;}();
            buffer.draw(folded,pose);
        }
        for (int i=0;i<stage.engines;++i)
            plume(exhaust,bell(stage,i),bellRadius(stage),f.time,f.power,pose.base.y,f.controls);
        if (f.power>0) attached::boosterPlumes(exhaust,*f.rocket,f.active,f.time,f.power,pose.base.y);
        if (!a.blueprint && ((a.ascent && !a.ascent->done()) || a.orbitalPilot())) {
            const auto& j=a.ascent?a.ascent->jets:a.orbital->pilot.jets;
            const V torque=j.torque-j.wheelTorque;
            if (j.rcs && norm(j.force)+norm(torque)>0.) {
                const V center=a.ascent?a.ascent->body().center:
                    a.orbital->pilot.body(*f.rocket,f.active).center;
                fireJets(exhaust,reactionJets(stage,center,j.force,torque),f.time);
            }
        }
        if (!a.blueprint && a.ascent && f.active && a.ascent->lastSeparationTime>=0) {
            const double dt=f.time-a.ascent->lastSeparationTime;
            if (dt>=0 && dt<1.) separation(flash,dt);
        }
    } else if (f.hopper) {
        static const Mesh lander=[] { Mesh m; hopper(m); return m; }();
        ship=&lander;
        plume(exhaust,{0,2.45,0},1.18,f.time,f.power,f.place.altitude);
    } else {
        static const Mesh capsule=[] { Mesh m; returnCapsule(m); return m; }();
        static const Mesh recovery=[] { Mesh m; canopy(m); return m; }();
        ship=&capsule;
        if (f.canopyOpen>0) {
            const double extend=std::min(1.,3*f.canopyOpen);
            const double spread=std::sqrt(f.canopyOpen);
            Transform fabric=pose;
            fabric.x=spread*pose.x;
            fabric.z=spread*pose.z;
            fabric.y=extend*pose.y;
            fabric.base=pose.base+(4.7*(1-extend))*pose.y;
            buffer.draw(recovery,fabric);
        }
        plasma(flash,f.heat,f.time);
    }
    padSmoke(smoke,pose.base,f.time,f.power,std::is_same_v<Renderer,GPU>);
    if (!smoke.faces.empty()) buffer.draw(smoke,{},std::is_same_v<Renderer,GPU>?Paint::dust:Paint::solid);
    if (f.place.altitude<110) buffer.draw(*ship,pose,Paint::shadow);
    buffer.draw(*ship,pose);
    if (!exhaust.faces.empty()) buffer.draw(exhaust,pose,Paint::exhaust);
    if (a.lights && f.rocket && !a.assembling()) {
        // Put the beacon and position lights directly on the live mesh.
        // This follows staging and custom diameters without another body model.
        for (auto direction:{V{0,1,0},V{-1,0,0},V{1,0,0}}) {
            V tip{};
            for (const auto& face:ship->faces)
                for (auto p:{face.a,face.b,face.c}) if (dot3(p,direction)>dot3(tip,direction)) tip=p;
            flash.box(tip,{.26,.26,.26},direction.x<0?0xff594c:direction.x>0?0x45ffbc:0xfff8d3);
        }
    }
    if (!flash.faces.empty()) buffer.draw(flash,pose,Paint::glow);
}

template<class Renderer>
void render(Renderer& buffer,const Atlas& a,const Frame& f,const Lens& lens,const Mesh& ground,const Weather& air) {
    // When the eye enters the layer the cloud segment between us and
    // the ground must composite over it. Keep the vehicle in front.
    constexpr double baseHeight=std::is_same_v<Renderer,GPU>?Weather::cloudBase:Weather::deckHeight;
    const bool below=lens.eye.y<baseHeight;
    if (a.assembling()) {
        struct Room { Mesh walls,lights; explicit Room(bool plane) {spaceport::hangar(walls,lights,plane);} };
        static const Room rocketBay(false),aircraftBay(true);
        const auto& room=a.airframe?aircraftBay:rocketBay;
        const auto scale=a.airframe?1.:std::max(1.25,f.size/38.);
        const Transform t{{0,-.17*scale,0},{scale,0,0},{0,scale,0},{0,0,scale}};
        buffer.draw(room.walls,t,Paint::interior);
        buffer.draw(room.lights,t,Paint::glow);
        if (a.blueprint) return vehicle(buffer,a,f);
    }
    // From below the cloud deck, mountains must occlude the clouds.
    if (!a.airframe && below) buffer.weather(air);
    buffer.draw(ground,f.ground,Paint::terrain);
    if (!a.airframe && !below) buffer.weather(air);
    if (f.place.body==3 && !a.airframe) {
        const auto up=world::downrangeUp();
        if (norm(f.place.up-up)*solar::earthRadius<45000.) {
            const auto east=V{-up.y,up.x,0};
            const auto base=f.local((solar::earthRadius+world::apronHeight)*up-solar::earthRadius*f.place.up);
            Transform dock{base,f.local(east),f.local(up),f.local({0,0,-1})};
            if (norm(base-lens.eye)<45*lens.focal) {
                static const Mesh apron=[] {
                    Mesh m;
                    pad(m,0.,true);
                    // Approach lights and a segmented boundary stand
                    // outside the feet, so the center remains unobstructed.
                    for (int i=0;i<32;++i) {
                        const double angle=i*2*std::numbers::pi/32;
                        const V p{17*std::cos(angle),.05,17*std::sin(angle)};
                        m.cylinder(p,p+V{0,.23,0},.17,.145,0x28313c,8);
                        m.cylinder(p+V{0,.23,0},p+V{0,.37,0},.14,.14,i%8?0xa9d0ce:0xff9f33,8);
                    }
                    return m;
                }();
                buffer.draw(apron,dock);
            }
        }
        const auto pose=f.site();
        // One campus, fixed in pad coordinates. The map, home camera and
        // live ascent all transform the same buildings into the local frame.
        Transform campus=pose;
        campus.base=pose.apply({solar::Ground::campusEast,0,0});
        const auto metres=norm(lens.eye-campus.base);
        if (metres<35.*lens.focal && lens.camera(campus.base).z>-700.) {
            auto locate=[&](Transform local) {
                auto axis=[&](V d) { return d.x*pose.x+d.y*pose.y+d.z*pose.z; };
                return Transform{campus.apply(local.base),axis(local.x),axis(local.y),axis(local.z)};
            };
            auto paint=[&](const Mesh& mesh,Transform t) {
                if (metres<2000.) buffer.draw(mesh,t,Paint::shadow);
                buffer.draw(mesh,t);
            };
            paint(spaceport::campus(),campus);
            if (metres<5000.) {
                paint(spaceport::sculpture(),locate(spaceport::exhibit(a.campusSeconds)));
                paint(spaceport::shuttle(),locate(spaceport::route(a.campusSeconds)));
            }
        }
        const double diameter=24*lens.focal/std::max(1.,norm(lens.eye-pose.base));
        if (diameter>.45) {
            static thread_local Site site;
            site.update(f.rocket?f.rocket->height():32.,diameter<83);
            if (diameter>=6) {
                buffer.draw(site.buildings,pose,Paint::shadow);
                buffer.draw(site.launch,pose,Paint::shadow);
            }
            buffer.draw(site.buildings,pose);
            buffer.draw(site.launch,pose);
            auto landing=pose;
            landing.base=pose.apply({90,0,0});
            buffer.draw(site.landing,landing);
        }
    }
    if (a.airframe || a.plane) {
        auto design=a.airframe?*a.airframe:a.plane->design;
        if (a.airframe && a.layout && a.layout->ghost) design.parts.push_back(*a.layout->ghost);
        static thread_local std::optional<solar::Aircraft> cached;
        static thread_local solar::Deflection controls{};
        static thread_local solar::Stress damage{};
        static thread_local Mesh airplane;
        static thread_local bool withGear=false;
        const bool stationary=bool(a.airframe);
        if(cached!=design || controls!=f.controls || damage!=f.damage || withGear!=stationary) {
            airplane.clear();
            aviation::airplane(airplane,design,f.controls,f.damage,stationary);
            cached=design;
            controls=f.controls;
            damage=f.damage;
            withGear=stationary;
        }
        // Wheel rotation changes much faster than the aerodynamic skin.
        // Rebuild only the three legs while taxiing on fixed controls.
        static thread_local Mesh legs;
        if (!stationary) {
            legs.clear();
            aviation::landingGear(legs,*a.plane);
            if (f.place.altitude<500) buffer.draw(legs,f.pose,Paint::shadow);
            buffer.draw(legs,f.pose);
        }
        if (f.place.altitude<500) buffer.draw(airplane,f.pose,Paint::shadow);
        buffer.draw(airplane,f.pose);
        if (!stationary && a.lights) {
            Mesh lamps;
            aviation::lights(lamps,*a.plane);
            buffer.draw(lamps,f.pose,Paint::glow);
        }
        return;
    }
    if (!a.exploring && !a.atCenter() && (!f.mapTerrain || f.rocket || f.hopper)) vehicle(buffer,a,f);
}

// A material point on the active rocket, including any hinges below its
// own stage. The solver uses +X along the stack, +Y east and +Z north.
V tankPoint(const Frame& f,int stage,V body) {
    V p{body.y,body.x,-body.z};
    for (int k=stage-1;k>=f.active;--k) {
        const auto [pitch,yaw]=f.bends[k];
        const auto height=f.rocket->height(f.active)-f.rocket->height(k+1);
        const Hinge pivot{{0,height,0},{-yaw,0,-pitch},std::hypot(pitch,yaw)/rad};
        p=pivot.apply(p);
    }
    return p;
}

void fuelSight(const Atlas& a,const Frame& f,const Lens& lens,NSSize size,double scale) {
    if (!a.showFuel || a.assembling() || f.follow() || f.onBooster || a.entry) return;
    V reference,actual;
    if (a.plane) {
        const auto& p=*a.plane;
        if (p.tanks.empty()) return;
        const auto index=std::size_t(a.fuelTank)%p.tanks.size();
        if (p.tanks[index].kg<=0.) return;
        // The aircraft already uses model axes (+X forward, +Y up, +Z right).
        reference=p.tankPosition(index);
        actual=reference+p.slosh.offset(index);
    } else if (f.rocket && (a.ascent || a.orbitalPilot())) {
        const auto body=a.ascent?a.ascent->body():a.orbital->pilot.body(*f.rocket,f.active);
        if (body.propellant.empty()) return;
        const auto& t=body.propellant[std::size_t(a.fuelTank)%body.propellant.size()];
        if (t.fuel<=0.) return;
        reference=tankPoint(f,t.stage,t.center-t.offset);
        actual=tankPoint(f,t.stage,t.center);
    } else return;

    // Through-skin marks at true projected locations. A magnified reticle
    // alongside the tank resolves travel even below one screen pixel.
    const V fixed=f.pose.apply(reference),moving=f.pose.apply(actual);
    const V c=lens.camera(fixed),d=lens.camera(moving);
    if (c.z<=.1 || d.z<=.1) return;
    const V base=lens.project(c),liquid=lens.project(d);
    const double x=base.x/scale,y=size.height-base.y/scale;
    if (x<0 || x>size.width || y<0 || y>size.height) return;
    constexpr Color aim=0x70deff,marker=0xffbd5b;
    using namespace drawing;
    dotAt(x,y,7,sky,.88);
    dotAt(x,y,5.6,aim,.94);
    dotAt(x,y,4.3,sky,1);
    dotAt(liquid.x/scale,size.height-liquid.y/scale,2.7,marker,1);
    if (size.width<420 || size.height<330) return;
    const double side=x<.55*size.width?1.:-1.;
    const double u=std::clamp(x+side*93.,52.,size.width-52.);
    const double v=std::clamp(y+37.,119.,size.height-93.);
    const auto offset=moving-fixed;
    const double distance=norm(offset);
    double range=a.plane?.05:.25;
    while (range<distance) range*=2.;
    line(x+6*side,y,u,v,aim,.65);
    dotAt(u,v,31,aim,.63);
    dotAt(u,v,30,sky,.94);
    dotAt(u,v,15,aim,.3);
    dotAt(u,v,14,sky,1.);
    line(u-25,v,u+25,v,aim,.48);
    line(u,v-25,u,v+25,aim,.48);
    const double dx=25*dot3(lens.right,offset)/range,dy=25*dot3(lens.up,offset)/range;
    line(u,v,u+dx,v+dy,marker,.95,1.8);
    dotAt(u+dx,v+dy,3.8,marker,1.);
    box(NSMakeRect(u-45,v-54,90,20),7,sky,.92);
    text([NSString stringWithFormat:@"%.1f mm",1000*distance],u,v-44,11,white,.5,true);
}

CGImageRef rasterImage(const Raster& buffer,int w,int h,bool transparent=false) {
    const unsigned* pixels=buffer.data();
    std::vector<unsigned> masked;
    if (transparent) {
        masked.assign(pixels,pixels+w*h);
        for (auto& pixel:masked) if (pixel==0xff000000u) pixel=0;
        pixels=masked.data();
    }
    auto data=CFDataCreate(nullptr,reinterpret_cast<const UInt8*>(pixels),4*w*h);
    auto provider=CGDataProviderCreateWithCFData(data);
    auto space=CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
    auto alpha=transparent?kCGImageAlphaPremultipliedFirst:kCGImageAlphaNoneSkipFirst;
    auto format=CGBitmapInfo(unsigned(kCGBitmapByteOrder32Little)|unsigned(alpha));
    auto image=CGImageCreate(w,h,8,32,w*4,space,format,provider,nullptr,true,kCGRenderingIntentDefault);
    CGColorSpaceRelease(space);
    CGDataProviderRelease(provider);
    CFRelease(data);
    return image;
}

NSRect exitRect(NSSize size) { return NSMakeRect(size.width-162,size.height-64,136,35); }
} // namespace

bool accelerated() { return usedGPU; }

void drawStation(three::Raster& buffer,const Atlas& a,const Transform& hub,int highlighted) {
    stationParts(a,a.stationLayout(),highlighted,hub,
        [&](const Mesh& part,const Transform& pose){buffer.draw(part,pose);});
}

void stationPreview(const Atlas& a,int socket,NSRect viewport) {
    if (NSIsEmptyRect(viewport)) return;
    auto assembly=a.stationLayout();
    if (a.stationJoined()) {
        const auto& o=*a.orbital;
        assembly.berth(o.pilot.dock.socket,a.shipId?a.shipId:a.nextShip,
                       o.pilot.body(*o.vehicle,o.active),o.vehicle->height(o.active));
    }
    const auto scale=std::min(2.,1500./std::max(NSWidth(viewport),NSHeight(viewport)));
    const int w=std::max(1,int(scale*NSWidth(viewport))),h=std::max(1,int(scale*NSHeight(viewport)));
    struct Preview {
        solar::Assembly assembly;
        int socket=-1,w=0,h=0;
        V ring{};
        CGImageRef image=nullptr;
        ~Preview() { if (image) CGImageRelease(image); }
    };
    static thread_local Preview last;
    if (!last.image || last.socket!=socket || last.assembly!=assembly || last.w!=w || last.h!=h) {
        // Show the selected hatch on the near side and frame the actual
        // silhouette. A single long module can move it well off center.
        const auto back=normalized({.49,socket%4==1?-.61:.61,socket%4==2?-.76:.76});
        const auto right=normalized(cross3({0,1,0},back));
        Lens lens{(assembly.chaserTurns()?145.:60.)*back,right,cross3(back,right),-1.*back,1.,0.,0.};
        double x0=0,x1=0,y0=0,y1=0;
        stationParts(a,assembly,socket,{},[&](const Mesh& part,const Transform& pose) {
            for (const auto& face:part.faces) for (const auto p:{face.a,face.b,face.c}) {
                const auto u=lens.project(lens.camera(pose.apply(p)));
                x0=std::min(x0,u.x); x1=std::max(x1,u.x);
                y0=std::min(y0,u.y); y1=std::max(y1,u.y);
            }
        });
        lens.focal=.92*std::min(w/(x1-x0),h/(y1-y0));
        lens.cx=.5*(w-lens.focal*(x0+x1));
        lens.cy=.5*(h-lens.focal*(y0+y1));
        if (assembly.free(socket)) last.ring=lens.project(lens.camera(mountPose(assembly,{},socket).base));
        Sky sky;
        sky.zenith=sky.horizon=0;
        sky.air=0;
        sky.sun=normalized(back+.67*lens.up-.44*right);
        Raster buffer;
        buffer.start(w,h,lens,sky);
        stationParts(a,assembly,socket,{},[&](const Mesh& m,const Transform& t){buffer.draw(m,t);});
        if (last.image) CGImageRelease(last.image);
        last.image=rasterImage(buffer,w,h,true);
        last.socket=socket;
        last.assembly=assembly;
        last.w=w;
        last.h=h;
    }
    if (last.image) CGContextDrawImage(drawing::context(),viewport,last.image);
    if (assembly.free(socket)) {
        const auto x=NSMinX(viewport)+NSWidth(viewport)*last.ring.x/w;
        const auto y=NSMaxY(viewport)-NSHeight(viewport)*last.ring.y/h;
        drawing::glow(x,y,21,0x5efad1,.54);
        drawing::dotAt(x,y,3,0x5efad1,1.);
    }
}

Lens hangarCamera(const Atlas& a,NSSize s) {
    const double scale=std::min({1.35,1700./s.width,1200./s.height});
    auto lens=camera(a,frame(a),int(s.width*scale),int(s.height*scale),scale);
    lens.cx/=scale;
    lens.cy/=scale;
    lens.focal/=scale;
    return lens;
}

// Render the flight terrain directly through the orbital camera. Transform
// the eye relative to Earth before reducing any coordinates to GPU floats.
static void drawWorld(const Atlas& a,NSSize size,const View* map) {
    if (size.width<1 || size.height<1) return;
    using Clock=std::chrono::steady_clock;
    static const bool trace=std::getenv("PERIHELION_PROFILE")!=nullptr;
    const auto begin=Clock::now();
    Frame f=map?Frame{}:frame(a);
    f.mapTerrain=map!=nullptr;
    const auto& bodies=map?a.mapBodies():a.plane?flightMap::bodies(a):a.orbital?a.orbital->time.run().state().bodies():a.bodies();
    const double t=flightMap::earthTime(a);
    auto fixed=[&](V p){return solar::earth::rotate(p,-t);};
    const V campus{solar::earthRadius,solar::Ground::campusEast,0};
    const V observer=map?fixed(map->eye-bodies[solar::earthIndex].position):campus;
    const bool atBase=(map && norm(observer-campus)<1350.) || a.atCenter();
    if (map || a.atCenter()) {
        f.place.up=normalized(atBase?campus:observer);
        f.place.east=std::abs(f.place.up.z)>.999999?
            normalized(cross3({0,1,0},f.place.up)):normalized(cross3({0,0,1},f.place.up));
        f.place.south=cross3(f.place.east,f.place.up);
        f.place.altitude=atBase?0.:std::max(0.,norm(observer)-solar::earthRadius);
    }
    const double scale=std::min({1.35,1700./size.width,1200./size.height});
    const int w=std::max(1,int(size.width*scale)),h=std::max(1,int(size.height*scale));
    // Put the live launch vehicle into the terrain depth buffer, with
    // the same stage, steering and plume as its flight camera. Convert
    // its body axes into this eye's tangent basis, not the rocket's.
    if (map && (a.plane || ((a.ascent || a.ground) && norm(observer-campus)<1.e5)) && !a.orbital && !a.entry) {
        auto flight=frame(a);
        if (!flight.follow() && !flight.recovery && flight.debris.pieces.empty()) {
            const auto view=f.place;
            const auto axis=[&](V d) {
                return f.local(d.x*flight.place.east+d.y*flight.place.up+d.z*flight.place.south);
            };
            const auto& p=flight.pose;
            const auto origin=f.local(solar::earthRadius*(flight.place.up-view.up));
            flight.focusOffset=origin+axis(flight.focusOffset);
            flight.pose={origin+axis(p.base),axis(p.x),axis(p.y),axis(p.z)};
            flight.place=view;
            flight.mapTerrain=true;
            f=std::move(flight);
        }
    }
    const Lens lens=map?Lens{f.local(observer-solar::earthRadius*f.place.up),f.local(fixed(map->right)),
        f.local(fixed(map->up)),f.local(fixed(map->forward)),map->focal*scale,
        map->cx*scale,(size.height-map->cy)*scale}:camera(a,f,w,h,scale);
    V solarDirection=normalized(bodies[0].position-bodies[f.place.body].position);
    if (f.place.body==3) solarDirection=solar::earth::rotate(solarDirection,-flightMap::earthTime(a));
    const bool studio=!map && (a.assembling() || a.atCenter());
    auto sky=atmosphere(f.place,studio?normalized({-.5,.81,.38}):f.local(solarDirection));
    if (a.assembling()) { sky.air=0; sky.stars=0; }
    sky.terrestrial=f.place.body==3;
    sky.studio=a.assembling();
    sky.hudHeight=a.cinematic?0.:size.height;
    sky.subject=f.onBooster?f.lower.base+.5*f.rocket->stages.front().height()*f.lower.y:
        a.plane?f.focusOffset:a.atCenter() || a.airframe?V{}:f.pose.base+.5*f.size*f.pose.y;
    sky.contactHeight=f.onBooster?f.recovery->terrainHeight:0.;
    const auto& active=f.onBooster?f.lower:f.pose;
    sky.plumeLight=active.base-1.6*active.y;
    sky.intensity=f.onBooster?std::clamp(f.recovery->thrust/f.rocket->stages.front().thrust(),0.,1.):f.power;
    sky.shadowRadius=a.exploring?0.:a.atCenter()?230.:std::max(11.,1.16*f.framing);
    if (atBase) {
        sky.subject=f.site().apply({solar::Ground::campusEast,0,0});
        sky.shadowRadius=230.;
    } else if (map) sky.shadowRadius=0.;
    if (f.stationTarget) {
        const auto delta=f.module.base-sky.subject;
        sky.subject=sky.subject+.5*delta;
        sky.shadowRadius=.5*norm(delta)+std::max(a.orbital->pilot.dock.assembly.chaserTurns()?65.:12.,.5*f.size+1.);
    }
    static const Mesh empty;
    const auto& field=!map && a.assembling()?empty:world::terrain(f.place,f.ground);
    const auto terrainDone=Clock::now();
    static thread_local Weather air;
    static thread_local GPU gpu;
    static thread_local bool metal=std::getenv("PERIHELION_CPU")==nullptr;
    usedGPU=false;
    CGImageRef bitmap=nullptr;
    auto context=drawing::context();
    const auto extent=CGContextConvertSizeToDeviceSpace(context,size);
    // Resolve to actual drawable pixels (Retina included) on the GPU.
    // Large print and export contexts can use the regular AppKit scaler.
    const bool direct=std::abs(extent.width*extent.height)<=5400000 &&
        std::abs(extent.width)>0 && std::abs(extent.height)>0;
    const int outW=direct?std::max(1,int(std::round(std::abs(extent.width)))):w;
    const int outH=direct?std::max(1,int(std::round(std::abs(extent.height)))):h;
    if (metal && gpu.start(w,h,lens,sky)) {
        render(gpu,a,f,lens,field,air);
        bitmap=gpu.copyFrame(outW,outH);
        usedGPU=bitmap!=nullptr;
    }
    if (!bitmap) {
        metal=false;
        static thread_local Raster buffer;
        air.update(w,h,f.place,lens,sky);
        buffer.start(w,h,lens,sky);
        render(buffer,a,f,lens,field,air);
        bitmap=rasterImage(buffer,w,h);
    }
    const auto drawn=Clock::now();
    CGContextDrawImage(context,CGRectMake(0,0,size.width,size.height),bitmap);
    CGImageRelease(bitmap);
    if (trace) {
        auto ms=[](auto t){return std::chrono::duration<double,std::milli>(t).count();};
        std::fprintf(stderr,"scene %dx%d %zu terrain faces at %.0f m | prep %.2f draw %.2f (GPU %.2f) present %.2f ms\n",
            w,h,field.faces.size(),lens.eye.y,ms(terrainDone-begin),ms(drawn-terrainDone),usedGPU?gpu.milliseconds():0.,
            ms(Clock::now()-drawn));
    }

    if (map || a.cinematic) return;
    if (!usedGPU) {
        NSGradient* shade=[[NSGradient alloc] initWithStartingColor:drawing::ink(0x020916,.94)
                                                       endingColor:drawing::ink(0x020916,0)];
        [shade drawInRect:NSMakeRect(0,size.height-134,size.width,134) angle:270];
        [shade drawInRect:NSMakeRect(0,0,size.width,144) angle:90];
    }
    fuelSight(a,f,lens,size,scale);
}

void draw(const Atlas& a,NSSize size) { drawWorld(a,size,nullptr); }
void drawTerrain(const Atlas& a,const View& view,NSSize size) { drawWorld(a,size,&view); }

Action pick(NSPoint p, NSSize size) {
    return NSPointInRect(p,exitRect(size))?Action::exitGround:Action::none;
}

void drawExplorer(const Atlas& a,NSSize size,Action hovered) {
    draw(a,size);
    using namespace drawing;
    text(@"SURFACE EXPLORER",28,size.height-35,11,cyan,0,true,2,true);
    text([NSString stringWithUTF8String:solar::initial[a.selected].name],26,size.height-68,24,white,0,false,0,true);
    auto rect=exitRect(size);
    box(rect,7,hovered==Action::exitGround?0x30556c:0x102336,.95);
    text(@"Return",NSMidX(rect),NSMidY(rect),13,white,.5);
    text(a.selected>=5 && a.selected<=8?@"Giant planet  /  illustrative solid proxy only":
        @"Illustrative terrain  /  solid surface",28,52,15,white);
    text(@"Drag to orbit     Scroll to zoom     Shift-drag to lift     C to recenter",28,26,12,cyan);
}
} // namespace viewer::landscape
