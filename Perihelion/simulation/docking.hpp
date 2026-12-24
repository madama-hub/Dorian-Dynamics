#pragma once
#include "actuators.hpp"
#include "earth.hpp"
#include "resources.hpp"
#include "state_io.hpp"

namespace solar {
// One service module, with its own attitude and thrusters. While free, d
// and u are target minus bus CM in non-rotating Earth-relative axes. Once
// joined, the timeline follows the common CM. The port is on each +X nose.
struct Docking {
    using V=perihelion::Vec3;
    using Q=Quaternion;
    static constexpr double arm=3.,dry=4200.,initialGap=24.;
    static constexpr Q faceBack{0,{0,0,1}};
    bool active=false,joined=false,assist=false,flyModule=false,release=false,link=true;
    bool rejected=false,station=false;
    V d{},u{},lever{},spinInput{},anchor{};
    Q alignment{};
    Attitude target{};
    Actuators jets{};
    PowerBus bus{};
    double lostEnergy=0,transferred=0,sharedJ=0;

    static double dot(V a,V b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
    static V cross(V a,V b) { return rotation::cross(a,b); }
    static V limit(V a,double max) { return norm(a)>max?(max/norm(a))*a:a; }
    double mass() const { return dry+jets.propellant; }
    double inertia() const { return mass()*3.5; } // spherical inertia proxy in kg m²
    static V port(const RocketBody& r,double length) { return V{length+.24,0,0}-r.center; }
    void start(const Attitude& pose,const RocketBody& r,double length,V position) {
        *this=Docking{};
        active=true;
        jets.rcs=true;
        jets.wheels=false;
        anchor=position;
        target.orientation=pose.orientation*faceBack;
        d=pose.orientation.rotate(port(r,length)+V{arm+initialGap,0,0});
    }
    V gap(const Attitude& a,const RocketBody& r,double length) const {
        return d+target.orientation.rotate({arm,0,0})-a.orientation.rotate(port(r,length));
    }
    V portSpeed(const Attitude& a,const RocketBody& r,double length) const {
        return u+target.orientation.rotate(cross(target.omega,{arm,0,0}))
                -a.orientation.rotate(cross(a.omega,port(r,length)));
    }
    double angle(const Attitude& a) const {
        return std::acos(std::clamp(-dot(a.orientation.rotate({1,0,0}),
                                         target.orientation.rotate({1,0,0})),-1.,1.));
    }
    // Parallel-axis theorem for a rigidly attached module. Keep the
    // bus tensor including its products of inertia and moving liquid.
    RocketBody combined(RocketBody a) const {
        const double total=a.mass+mass(),mu=a.mass*mass()/total;
        const auto [x,y,z]=lever;
        const double j=inertia();
        a.diagonal=a.diagonal+V{j+mu*(y*y+z*z),j+mu*(x*x+z*z),j+mu*(x*x+y*y)};
        a.offDiagonal=a.offDiagonal-mu*V{x*y,x*z,y*z};
        a.center=a.center+(mass()/total)*lever;
        a.mass=total;
        return a;
    }
    void attachPose(const Attitude& a) {
        d=a.orientation.rotate(lever);
        u=a.orientation.rotate(cross(a.omega,lever));
        target.orientation=(a.orientation*alignment).normalized();
        target.omega=alignment.conjugate().rotate(a.omega);
    }

    // An event changes the reference the timeline tracks. Components
    // stay continuous in physical space. Only the latch dissipates energy.
    struct Event { V shift{},dv{}; };
    Event latch(Attitude& a,const RocketBody& r) {
        const double share=mass()/(r.mass+mass()),mu=r.mass*share;
        const auto q=a.orientation.conjugate();
        lever=q.rotate(d);
        alignment=(q*target.orientation).normalized();
        const auto body=combined(r);
        const auto angular=r.momentum(a.omega)+inertia()*alignment.rotate(target.omega)
                           +mu*cross(lever,q.rotate(u));
        const double before=.5*(dot(a.omega,r.momentum(a.omega))+inertia()*dot(target.omega,target.omega)+mu*dot(u,u));
        Event change{share*d,share*u};
        a.omega=body.acceleration(angular,{});
        lostEnergy=before-.5*dot(a.omega,angular);
        joined=true;
        assist=flyModule=release=rejected=false;
        spinInput=jets.translation=jets.force=jets.torque={};
        attachPose(a);
        return change;
    }
    Event detach(const Attitude& a,const RocketBody& r) {
        attachPose(a);
        // Equal and opposite spring impulses along the line of centers.
        u=u+(.22/norm(d))*d;
        joined=release=assist=false;
        const double share=mass()/(r.mass+mass());
        return {(-share)*d,(-share)*u};
    }
    void supply(double dt,PowerBus& main,Actuators& thrusters) {
        if (!joined || !link) return;
        const bool exporting=bus.charge>main.charge;
        auto& rich=exporting?bus:main;
        auto& poor=exporting?main:bus;
        const double energy=std::min(dt*1200.,.5*(rich.charge-poor.charge));
        rich.charge-=energy;
        poor.charge+=energy;
        sharedJ+=exporting?energy:-energy;
        const double fluid=std::min({.5*dt,jets.propellant,Actuators::capacity-thrusters.propellant});
        jets.propellant-=fluid;
        thrusters.propellant+=fluid;
        transferred+=fluid;
    }
    // A real station holds position and aligns its port. The arriving
    // vehicle supplies the closing impulse through its own body-axis RCS.
    V chaserCommand(const Attitude& a,const RocketBody& r,double length) const {
        // Wait for the station to turn its nose before chasing the port.
        // Following its moving tip during a large slew wastes propellant.
        if (angle(a)>.095) return {};
        const auto axis=a.orientation.rotate({1,0,0});
        const auto offset=gap(a,r,length);
        const auto lateral=offset-dot(offset,axis)*axis;
        const double hold=norm(lateral)>.42?2.:-.13;
        const auto goal=limit(.23*(offset-hold*axis),.42);
        const auto acc=limit(1.25*(goal+portSpeed(a,r,length)),.96*Actuators::jetForce/r.mass);
        return (r.mass/Actuators::jetForce)*a.orientation.conjugate().rotate(acc);
    }
    Event step(double dt,Attitude& a,const RocketBody& r,double length,V primaryDv) {
        if (joined) {
            attachPose(a);
            return release?detach(a,r):Event{};
        }
        const auto initial=gap(a,r,length);
        V drive=jets.translation,rate=.32*spinInput;
        const V axis=a.orientation.rotate({1,0,0});
        if (assist) {
            // Close along the docking axis, taper speed within the last
            // few metres, and damp transverse drift before contact.
            const auto offset=gap(a,r,length);
            const auto lateral=offset-dot(offset,axis)*axis;
            const auto error=target.orientation.conjugate()*a.orientation*faceBack;
            rate=limit(1.2*error.rotation(),.28);
            const double standoff=norm(lateral)>.42 || angle(a)>.095 ? 2. : -.13;
            const auto desired=limit(.30*(standoff*axis-offset),.72);
            const auto cmd=limit(1.25*(desired-portSpeed(a,r,length)),.32);
            drive=station?V{}:(mass()/Actuators::jetForce)*target.orientation.conjugate().rotate(cmd);
        }
        if (!bus.online()) { drive={}; rate=target.omega; }
        const auto held=jets.translation;
        jets.translation=drive;
        const double m=mass();
        jets.advance((2.2*inertia())*(rate-target.omega),target.omega,0.,dt);
        jets.translation=held;
        const auto acc=(2./(mass()+m))*target.orientation.rotate(jets.force);
        const double j=inertia();
        target.advance(jets.torque,{j,j,j},dt);
        // Differential local gravity across the pair. The common solar
        // acceleration cancels. Hold the Earth anchor for one control tick.
        auto tide=[&](V x) {return earth::gravity(anchor+x)-earth::gravity(anchor);};
        const auto half=u+(.5*dt)*(acc+tide(d));
        d=d+dt*half;
        u=half+(.5*dt)*(acc+tide(d))-primaryDv;
        if (norm(d)>100000 || norm(anchor+d)<=earthRadius) {
            active=assist=flyModule=false;
            return {};
        }
        const auto error=gap(a,r,length),v=portSpeed(a,r,length);
        const double axial=dot(error,axis);
        if (axial>.2) rejected=false;
        // Sweep across the port plane so a fast approach cannot jump
        // over its narrow capture band within one 125 ms control tick.
        const double previous=dot(initial,axis);
        const bool crossing=previous>0 && axial<=0;
        const double fraction=crossing?previous/(previous-axial):1.;
        const auto encounter=initial+fraction*(error-initial);
        if (axial>.09 || (!crossing && axial<-.35) ||
            norm(encounter-dot(encounter,axis)*axis)>1.2 || dot(v,axis)>=0.) return {};
        const auto rateDelta=target.orientation.rotate(target.omega)-a.orientation.rotate(a.omega);
        if (norm(error)<.19 && norm(v)<=.32 && angle(a)<.09 && norm(rateDelta)<.06)
            return latch(a,r);
        // Failed contact. Equal and opposite impulses, restitution 0.2.
        assist=false;
        rejected=true;
        const V n=norm(d)>1.e-6?(1./norm(d))*d:axis;
        const auto relative=(-1.2*std::min(0.,dot(u,n)))*n;
        u=u+relative;
        if (crossing) d=d+((1.-fraction)*dt)*relative;
        return {{},(-mass()/(mass()+r.mass))*relative};
    }
    void write(StateWriter& w) const {
        w.flag(active);
        if (!active) return;
        for (bool b:{joined,assist,flyModule,release,link,rejected}) w.flag(b);
        for (auto v:{d,u,lever,anchor}) w.vector(v);
        for (auto q:{alignment,target.orientation}) {w.number(q.w); w.vector(q.v);}
        w.vector(target.omega);
        w.number(jets.propellant); w.vector(jets.force);
        w.number(lostEnergy); w.number(transferred); w.number(sharedJ);
        bus.write(w);
        w.flag(station);
    }
    void read(StateReader& in,bool persistent=true) {
        *this=Docking{};
        active=in.flag();
        if (!active) return;
        joined=in.flag(); assist=in.flag(); flyModule=in.flag(); release=in.flag(); link=in.flag(); rejected=in.flag();
        d=in.vector(); u=in.vector(); lever=in.vector(); anchor=in.vector();
        alignment={in.number(),in.vector()}; target.orientation={in.number(),in.vector()};
        target.omega=in.vector();
        jets.rcs=true; jets.wheels=false;
        jets.propellant=in.number(); jets.force=in.vector();
        lostEnergy=in.number(); transferred=in.number(); sharedJ=in.number();
        bus.read(in);
        station=persistent && in.flag();
        auto valid=[](Q q){return std::abs(std::hypot(q.w,norm(q.v))-1.)<1.e-8;};
        if (!(valid(alignment) && valid(target.orientation) && jets.valid() && norm(d)<=100000. &&
              norm(u)<1e5 && norm(anchor)>earthRadius && norm(anchor)<1.e16 && norm(target.omega)<10 &&
              norm(lever)<200 && transferred>=0 && transferred<=Actuators::capacity+1.e-8 &&
              (!joined || (norm(lever)>1 && !assist && !flyModule)) && (joined || !release)))
            throw std::invalid_argument("Invalid rendezvous state.");
    }
};
}
