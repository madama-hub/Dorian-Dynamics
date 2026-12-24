#pragma once
#include "assembly.hpp"
#include "earth.hpp"
#include "resources.hpp"
#include "state_io.hpp"

namespace solar {
// While free, d and u are target minus bus CM in non-rotating Earth-relative
// axes. Once joined, the timeline follows the common CM. The bus docks
// nose-first with one selected core port or the training target's nose.
struct Docking {
    using V=perihelion::Vec3;
    using Q=Quaternion;
    static constexpr double arm=Assembly::arm,dry=Assembly::dry,initialGap=24.;
    static constexpr Q faceBack=Assembly::faceBack;
    bool active=false,joined=false,assist=false,flyModule=false,release=false,link=true;
    bool rejected=false,station=false;
    Assembly assembly{};
    int socket=0;
    V d{},u{},lever{},spinInput{},anchor{};
    Q alignment{};
    Attitude target{};
    Actuators jets{};
    PowerBus bus{};
    double lostEnergy=0,transferred=0,sharedJ=0;

    static double dot(V a,V b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
    static V cross(V a,V b) { return rotation::cross(a,b); }
    static V limit(V a,double max) { return norm(a)>max?(max/norm(a))*a:a; }
    double mass() const { return station?assembly.mass(jets.propellant):dry+jets.propellant; }
    double inertia() const { return mass()*3.5; } // spherical training module only
    RocketBody targetBody() const {
        if (station) return assembly.body(jets.propellant);
        RocketBody b;
        b.mass=mass();
        b.diagonal=inertia()*V{1,1,1};
        return b;
    }
    V targetPort() const {
        return station?assembly.mount(socket)-targetBody().center:V{arm,0,0};
    }
    static V port(const RocketBody& r,double length) { return V{length+Assembly::noseExtension,0,0}-r.center; }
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
        return d+target.orientation.rotate(targetPort())-a.orientation.rotate(port(r,length));
    }
    V portSpeed(const Attitude& a,const RocketBody& r,double length) const {
        return u+target.orientation.rotate(cross(target.omega,targetPort()))
                -a.orientation.rotate(cross(a.omega,port(r,length)));
    }
    double angle(const Attitude& a) const {
        const auto axis=station?Assembly::axis(socket):V{1,0,0};
        return std::acos(std::clamp(-dot(a.orientation.rotate({1,0,0}),
                                         target.orientation.rotate(axis)),-1.,1.));
    }
    // Parallel-axis theorem for a rigidly attached module. Keep the
    // bus tensor including its products of inertia and moving liquid.
    RocketBody combined(RocketBody a) const {
        const auto b=targetBody();
        const double total=a.mass+b.mass,mu=a.mass*b.mass/total;
        const auto [x,y,z]=lever;
        V diagonal,offDiagonal;
        Assembly::rotated(b,alignment,diagonal,offDiagonal);
        a.diagonal=a.diagonal+diagonal+mu*V{y*y+z*z,x*x+z*z,x*x+y*y};
        a.offDiagonal=a.offDiagonal+offDiagonal-mu*V{x*y,x*z,y*z};
        a.center=a.center+(b.mass/total)*lever;
        a.mass=total;
        return a;
    }
    // Keep both hulls rigidly linked even as their mass centers migrate.
    // Old and new ship centers are expressed in the rocket model frame.
    void redistribute(V oldCenter,V newCenter,double previousFuel) {
        if (!joined) return;
        if (station && previousFuel!=jets.propellant)
            lever=lever+alignment.rotate(targetBody().center-assembly.body(previousFuel).center);
        lever=lever+(oldCenter-newCenter);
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
        const auto spin=targetBody().momentum(target.omega);
        const auto angular=r.momentum(a.omega)+alignment.rotate(spin)
                           +mu*cross(lever,q.rotate(u));
        const double before=.5*(dot(a.omega,r.momentum(a.omega))+dot(target.omega,spin)+mu*dot(u,u));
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
    // The arriving vehicle supplies the closing impulse through its
    // own body-axis RCS once the docking axes have aligned.
    V chaserCommand(const Attitude& a,const RocketBody& r,double length) const {
        // Following a moving tip during a large slew wastes propellant.
        if ((station && !assembly.free(socket)) || angle(a)>.095) return {};
        const auto axis=a.orientation.rotate({1,0,0});
        const auto offset=gap(a,r,length);
        const auto lateral=offset-dot(offset,axis)*axis;
        const double hold=norm(lateral)>.42?2.:-.13;
        const auto goal=limit(.23*(offset-hold*axis),.42);
        const auto acc=limit(1.25*(goal+portSpeed(a,r,length)),.96*Actuators::jetForce/r.mass);
        return (r.mass/Actuators::jetForce)*a.orientation.conjugate().rotate(acc);
    }
    static double demand(V torque) {
        const auto bounds=Actuators::jetMoment;
        return std::max({std::abs(torque.x)/bounds.x,std::abs(torque.y)/bounds.y,
                         std::abs(torque.z)/bounds.z});
    }
    static V slewRate(V error,const RocketBody& b) {
        const double theta=norm(error);
        if (theta<1.e-10) return 1.2*error;
        // Along the current correction axis, I n is the torque needed
        // per rad/s². Start braking with margin before omega²/(2 alpha)
        // reaches the remaining angle. Reserve part of the torque for
        // the gyroscopic term of an asymmetric assembly.
        const auto n=(1./theta)*error;
        const auto h=b.momentum(n);
        const double braking=std::sqrt(.75*theta/demand(h));
        const double gyro=demand(cross(n,h));
        const double maxRate=gyro>0?std::min(.28,std::sqrt(.45/gyro)):.28;
        return std::min({1.2*theta,braking,maxRate})*n;
    }
    V alignRate(const Attitude& a,const RocketBody& b) const {
        auto desired=a.orientation*faceBack;
        if (station) {
            // Keep a long arm or a docked vehicle out of the approach
            // corridor. Let the lighter incoming craft perform the turn.
            if (assembly.chaserTurns()) return {};
            desired=desired*Assembly::frame(socket).conjugate();
        }
        const auto error=(target.orientation.conjugate()*desired).rotation();
        return station?slewRate(error,b):limit(1.2*error,.28);
    }
    V chaserStick(const Attitude& a,const RocketBody& ship) const {
        if (!station || !assembly.free(socket) || !assembly.chaserTurns()) return {};
        const auto desired=target.orientation*Assembly::visitorFrame(socket);
        const auto error=(a.orientation.conjugate()*desired).rotation();
        // OrbitControl::step interprets a full stick as 20 degrees/s.
        // The usual wheel limits, SAS feedback and jet consumption apply.
        constexpr double rate=.3490658503988659;
        return (1./rate)*slewRate(error,ship);
    }
    void advanceTarget(double dt,const RocketBody& b,V rate) {
        const auto w=target.omega;
        if (!station) {
            jets.advance((2.2*inertia())*(rate-w),w,0.,dt);
            target.advance(jets.torque,inertia()*V{1,1,1},dt);
            return;
        }
        const auto h=b.momentum(w);
        auto torque=b.momentum(2.2*(rate-w))+cross(w,h);
        // Saturate all three demands together to keep the direction of
        // the requested torque, then pay the actual jet propellant cost.
        torque=(1./std::max(1.,demand(torque)))*torque;
        jets.advance(bus.online()?torque:V{},w,0.,dt);
        // Midpoint update in inertial angular momentum, with the tensor
        // frozen over this pulse. Exhaust leaves with its local spin.
        target.torque=jets.torque;
        constexpr int subdivisions=4; // same cadence as OrbitControl
        const double step=dt/subdivisions;
        auto angular=h;
        for (int i=0;i<subdivisions;++i) {
            const auto predict=Q::fromRotation((.5*step)*target.omega);
            const auto mid=b.acceleration(predict.conjugate().rotate(angular)+(.5*step)*jets.torque,{});
            const auto half=Q::fromRotation((.5*step)*mid),turn=half*half;
            angular=turn.conjugate().rotate(angular)+step*half.conjugate().rotate(jets.torque);
            target.orientation=(target.orientation*turn).normalized();
            target.omega=b.acceleration(angular,{});
        }
    }
    Event step(double dt,Attitude& a,const RocketBody& r,double length,V primaryDv) {
        if (joined) {
            attachPose(a);
            return release?detach(a,r):Event{};
        }
        if (station && !assembly.free(socket)) {
            rejected=true;
            assist=false;
            return {};
        }
        const auto b=targetBody();
        const auto initial=gap(a,r,length);
        V drive=jets.translation,rate=.32*spinInput;
        const V axis=a.orientation.rotate({1,0,0});
        if (assist) {
            // Close along the docking axis, taper speed within the last
            // few metres, and damp transverse drift before contact.
            rate=alignRate(a,b);
            drive={};
            if (!station) {
                const auto lateral=initial-dot(initial,axis)*axis;
                const double standoff=norm(lateral)>.42 || angle(a)>.095 ? 2. : -.13;
                const auto desired=limit(.30*(standoff*axis-initial),.72);
                const auto cmd=limit(1.25*(desired-portSpeed(a,r,length)),.32);
                drive=(mass()/Actuators::jetForce)*target.orientation.conjugate().rotate(cmd);
            }
        }
        if (!bus.online()) { drive={}; rate=target.omega; }
        const auto held=jets.translation;
        jets.translation=drive;
        const auto initialPose=target.orientation;
        advanceTarget(dt,b,rate);
        jets.translation=held;
        const auto acc=(2./(mass()+b.mass))*initialPose.rotate(jets.force);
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
