#include "flight_state.hpp"
#include "atmosphere.hpp"

namespace solar::flightState {
namespace {
using perihelion::Vec3;
constexpr std::uint64_t nanos=1'000'000'000;

void require(bool ok) {
    if (!ok) throw std::invalid_argument("Inconsistent flight state in save file.");
}

double bounded(StateReader& r,double lo,double hi) {
    const double n=r.number();
    require(lo<=n && n<=hi);
    return n;
}

bool onTick(double t,int hz) { return t*hz==std::floor(t*hz); }

// Pause is a transport policy, independent of the integrator's time residue.
// The same bytes describe a running flight and its paused restoration.
template<class Flight>
void writePhase(StateWriter& w,const Flight& f,bool debrisMoving=false) {
    w.word(int(f.phase));
    w.word(f.rate);
    w.flag(f.paused || debrisMoving || (f.phase!=Flight::Phase::ready && !f.done()));
}

template<class Flight>
void readPhase(StateReader& r,Flight& f,typename Flight::Phase last,int maxRate) {
    f.phase=static_cast<typename Flight::Phase>(r.integer(0,int(last)));
    f.rate=r.integer(0,maxRate);
    f.paused=r.flag();
    require(f.paused || f.phase==Flight::Phase::ready || f.done());
}

template<class Flight>
void writeTelemetry(StateWriter& w,const Flight& f) {
    w.number(f.load); w.number(f.peakLoad);
    w.number(f.dynamicPressure); w.number(f.peakQ);
    w.number(f.heatRate); w.number(f.peakHeatRate); w.number(f.heatLoad);
}

template<class Flight>
void readTelemetry(StateReader& r,Flight& f) {
    // Ascent peak load uses midpoint samples. An instantaneous separation
    // can change the displayed load before a new midpoint has been sampled.
    f.load=bounded(r,0,1e6); f.peakLoad=bounded(r,0,1e6);
    f.dynamicPressure=bounded(r,0,1e10); f.peakQ=bounded(r,f.dynamicPressure,1e10);
    f.heatRate=bounded(r,0,1e12); f.peakHeatRate=bounded(r,f.heatRate,1e12);
    f.heatLoad=bounded(r,0,1e16);
}

template<class Flight>
void verifyAir(Flight& f,double noseRadius,bool current) {
    const auto close=[](double stored,double expected) {
        return std::abs(stored-expected)<=1e-8*std::max(1.,expected);
    };
    const double v=f.speed(),h=f.altitude();
    const double q=atmosphere::pressure(h,v),flux=atmosphere::heating(h,v,noseRadius);
    if (current) require(close(f.dynamicPressure,q) && close(f.heatRate,flux));
    else {
        // Validate old instantaneous values against the old model first.
        // Past exposure is history; only the current sample is recomputed.
        const double rho=atmosphere::legacyDensity(h);
        require(close(f.dynamicPressure,.5*rho*v*v) &&
                close(f.heatRate,1.8e-4*std::sqrt(rho/noseRadius)*v*v*v));
        f.dynamicPressure=q;
        f.heatRate=flux;
        f.peakQ=std::max(f.peakQ,q);
        f.peakHeatRate=std::max(f.peakHeatRate,flux);
    }
}

void checkPosition(Vec3 p) {
    const double radius=norm(p);
    require(radius>=earthRadius-20000 && radius<2e8);
}
} // namespace

// Only this adapter may restore integrator clocks and private stage state.
struct Private {
    static void writeAscent(StateWriter& w,const Ascent& a) {
        w.word(a.active); w.word(int(a.failure));
        w.word(a.steps); w.word(a.fraction);
    }

    static void readAscent(StateReader& r,Ascent& a) {
        using Phase=Ascent::Phase;
        using Failure=Ascent::Failure;
        // attach rebuilds dry mass and reserved propellant from the actual
        // catalogue. The saved propellant replaces the full-tank value below.
        a.attach(r.integer(0,int(a.design.stages.size())-1));
        const auto failure=Failure(r.integer(0,int(Failure::count)-1));
        require((failure!=Failure::none)==(a.phase==Phase::failed));
        if (failure!=Failure::none) a.fail(failure);
        a.steps=r.integer(0,3600*a.hz);
        a.fraction=r.word();
        // A terminal frame can straddle insertion. Its remaining simulation
        // time belongs to the orbit, so taking the modulus here loses time.
        const auto limit=a.done()?3600*nanos*a.hz*a.rates.back():nanos;
        require(a.fraction<limit && (a.done() || a.seconds()<3600));
        if (a.phase==Phase::ready)
            require(a.steps==0 && a.fraction==0 && a.active==0);
        if (a.phase==Phase::booster) require(a.active==0);
        if (a.phase==Phase::upper) require(a.active>0);
        if (a.success()) require(a.steps>0 && a.steps%a.stepsPerWorld==0);
    }

    static void verifyAscent(Ascent& a,bool flexible) {
        using Phase=Ascent::Phase;
        const bool burning=a.phase==Phase::booster || a.phase==Phase::upper;
        require(a.fuel>=a.reserve && a.fuel<=a.design.fuel(a.active));
        if (a.waiting)
            require(burning && !a.design.automatic && std::abs(a.stageFuel()-a.recoveryReserve())<1.e-8 &&
                    a.active+1<int(a.design.stages.size()));
        else if (burning || a.phase==Phase::coast) require(a.stageFuel()>0);
        require(std::abs(a.thrust-a.commandedThrust(!flexible))<1e-6);
        if (!flexible && !a.done()) {
            a.thrust=a.commandedThrust();
            const auto loads=a.loads();
            a.load=norm(loads.thrustForce+loads.aeroForce)/(a.mass()*9.81);
        }
        require(a.stress.failed()==(a.failure==Ascent::Failure::structure));
        if (a.stress.failed()) a.fail(a.failure); // Restore the member-specific message.
        if (!a.active) require(a.lastSeparationTime==-1);
        else require(a.lastSeparationTime>=0 && onTick(a.lastSeparationTime,a.hz));
        if (!a.steps) {
            require(a.state.position==Vec3{earthRadius,0,0} &&
                    norm(a.state.velocity)<=a.active*DebrisField::separationSpeed &&
                    a.fuel==a.design.fuel(a.active));
        }
        if (a.success()) {
            const auto v=std::sqrt(initial[earthIndex].state.mu/norm(a.state.position));
            require(a.altitude()>=200000 && a.altitude()<=500000 &&
                    std::abs(a.radialSpeed())<1e-5 && std::abs(norm(earth::inertialVelocity(a.state,a.planeDegrees))-v)<1e-5);
        } else require(a.insertionDv==0);

        // The trace records each whole second plus contact or insertion.
        // A pilot abort occurs outside step() and adds no partial sample.
        const bool extra=a.done() && a.failure!=Ascent::Failure::aborted && a.steps%a.hz;
        require(a.path.size()==1+a.steps/a.hz+extra && a.path.front()==Vec3{earthRadius,0,0});
        if (extra || a.steps%a.hz==0) require(a.path.back()==a.state.position);
    }

    static void writeEntry(StateWriter& w,const EntryFlight& e) {
        w.word(e.fraction); w.number(e.t); w.number(e.deployedAt);
    }

    static void rebaseEntry(EntryFlight& e) { e.telemetry(); }

    static void readEntry(StateReader& r,EntryFlight& e) {
        using Phase=EntryFlight::Phase;
        e.fraction=r.integer(0,62'500'000-1);
        e.t=bounded(r,0,86400);
        e.deployedAt=bounded(r,-1,e.t);
        require(e.done() || onTick(e.t,16));
        if (e.phase==Phase::ready) require(e.t==0 && e.fraction==0);
        const bool deployed=e.deployedAt>=0;
        if (deployed) {
            require(onTick(e.deployedAt,16) && (e.phase==Phase::chute || e.done()));
            // Exclude orbital speeds with an open canopy, outside the
            // range in which the fixed-step drag integrator is stable.
            require(e.speed()<=1000 && e.altitude()<=20000+e.chuteHeight);
        } else require(e.deployedAt==-1 && e.phase!=Phase::chute);
        if (e.done()) require(e.altitude()<=20000 &&
                              e.success()==(deployed && e.speed()<=e.landingSpeed));
    }
};

void write(StateWriter& w,const Ascent& a) {
    writePhase(w,a,a.done() && !a.success() && (a.debris.moving() || a.booster.active()));
    Private::writeAscent(w,a);
    w.word(a.planeDegrees);
    w.vector(a.state.position); w.vector(a.state.velocity);
    w.flag(a.waiting); w.number(a.lastSeparationTime);
    w.number(a.fuel); w.number(a.thrust); w.number(a.insertionDv);
    writeTelemetry(w,a);
    w.number(a.attitude.orientation.w); w.vector(a.attitude.orientation.v);
    w.vector(a.attitude.omega); w.vector(a.attitude.torque);
    w.flag(a.autopilot); w.number(a.throttle);
    w.number(a.tilt); w.number(a.yaw); w.number(a.roll);
    w.number(a.pitchTarget); w.number(a.yawTarget); w.number(a.rollTarget);
    w.word(a.path.size());
    for (auto p:a.path) w.vector(p);
    w.flag(a.gimbalEnabled);
    w.number(a.deflection.gimbalY); w.number(a.deflection.gimbalZ);
    w.word(int(a.stress.member)); w.number(a.stress.ratio);
    w.word(a.stress.group+1); w.word(a.stress.copy);
    w.word(int(a.sas));
    if (a.sas==Ascent::SAS::direct) w.vector(a.stick);
    w.number(a.pitchRate); w.number(a.yawRate); w.number(a.rollRate);
    w.number(a.joint.pitch); w.number(a.joint.yaw);
    w.number(a.joint.pitchRate); w.number(a.joint.yawRate); w.number(a.joint.moment);
    a.debris.write(w);
    // v13. The full tank distribution is a deterministic function of
    // active stage and fuel, so there is no second mutable fuel ledger.
    for (const auto& j:a.joints) {
        w.number(j.pitch); w.number(j.yaw);
        w.number(j.pitchRate); w.number(j.yawRate); w.number(j.moment);
    }
    const auto& jets=a.jets;
    w.flag(jets.wheels); w.flag(jets.rcs); w.number(jets.propellant);
    w.vector(jets.momentum); w.vector(jets.force); w.vector(jets.torque); w.vector(jets.wheelTorque);
    // v14 stores the lateral mode independently of the fuel ledger.
    a.slosh.write(w);
    w.flag(a.recovery);
    if (a.recovery) a.booster.write(w);
    a.parts.write(w);
    a.resources.write(w);
}

Ascent readAscent(StateReader& r,const Rocket& design,bool modern,bool flexible,bool stack,bool sloshing,
                  bool recoverable,bool parts,bool systems) {
    require(design.valid());
    flexible=flexible && modern;
    stack=stack && flexible;
    Ascent a(design);
    readPhase(r,a,Ascent::Phase::failed,int(a.rates.size())-1);
    Private::readAscent(r,a);
    a.planeDegrees=r.integer(0,180);
    a.state={r.vector(),r.vector()};
    checkPosition(a.state.position);
    require(a.speed()<1e5);
    a.waiting=r.flag(); a.lastSeparationTime=bounded(r,-1,a.seconds());
    a.fuel=r.number(); a.thrust=r.number(); a.insertionDv=bounded(r,0,500);
    readTelemetry(r,a);
    // At contact and insertion the final position or velocity is adjusted
    // after the last in-flight thermal sample.
    if (!a.done()) verifyAir(a,1.,flexible);
    auto& q=a.attitude.orientation;
    q={r.number(),r.vector()};
    // Validate without normalizing. A second normalization can change a bit
    // and make an otherwise identical continuation diverge.
    require(std::abs(std::hypot(q.w,norm(q.v))-1)<1e-10);
    a.attitude.omega=r.vector(); a.attitude.torque=r.vector();
    // At separation the last recorded control torque can belong to the
    // preceding stack. Include all previously active booster groups.
    double axial=0,lateral=0;
    for (int i=0;i<a.stage();++i) {
        const double rated=design.stageThrust(i);
        axial=std::max(axial,.02*rated*2.2);
        lateral=std::max(lateral,.025*rated*design.height(i));
    }
    const auto torque=a.attitude.torque;
    require(norm(a.attitude.omega)<100);
    if (!stack) {
        require(std::abs(torque.x)<=axial+1e-6 && std::abs(torque.y)<=lateral+1e-6 &&
                std::abs(torque.z)<=lateral+1e-6);
        a.attitude.torque={}; // Legacy effort did not come from physical actuators.
    }
    a.autopilot=r.flag(); a.throttle=bounded(r,0,1);
    a.tilt=bounded(r,-180,180); a.yaw=bounded(r,-90,90); a.roll=bounded(r,-180,180);
    a.pitchTarget=bounded(r,-180,180); a.yawTarget=bounded(r,-90,90);
    a.rollTarget=bounded(r,-180,180);
    if (a.autopilot) require(a.throttle==1 && a.yawTarget==0 && a.rollTarget==0);
    a.path.resize(r.integer(1,3601));
    for (auto& p:a.path) { p=r.vector(); checkPosition(p); }
    if (modern) {
        a.gimbalEnabled=r.flag();
        a.deflection.gimbalY=r.number();
        a.deflection.gimbalZ=r.number();
        require(std::hypot(a.deflection.gimbalY,a.deflection.gimbalZ)<=a.gimbalLimit+1e-9);
        auto& s=a.stress;
        s.member=Member(r.integer(0,int(Member::fin)));
        s.ratio=bounded(r,0,1e9);
        s.group=r.integer(0,int(design.parts.size()))-1;
        s.copy=r.integer(0,7);
        if (s.group<0) {
            require(s.copy==0 && (s.member==Member::stage || s.member==Member::engine ||
                                 (s.member==Member::none && s.ratio==0)));
        } else {
            const auto& part=design.parts[s.group];
            require(part.stage>=a.stage()-1 && s.copy<part.copies &&
                    s.member==(part.kind==PartKind::fin?Member::fin:Member::mount));
        }
    }
    if (flexible) {
        a.sas=Ascent::SAS(r.integer(0,int(Ascent::SAS::direct)));
        if (a.sas==Ascent::SAS::direct)
            a.stick={bounded(r,-1,1),bounded(r,-1,1),bounded(r,-1,1)};
        a.pitchRate=bounded(r,-20,20); a.yawRate=bounded(r,-20,20); a.rollRate=bounded(r,-20,20);
        require(!a.autopilot || a.sas==Ascent::SAS::hold);
        if (a.sas!=Ascent::SAS::free) require(a.pitchRate==0 && a.yawRate==0 && a.rollRate==0);
        auto readJoint=[&](FlexJoint& j) {
            j.pitch=bounded(r,-2,2); j.yaw=bounded(r,-2,2);
            j.pitchRate=bounded(r,-100,100); j.yawRate=bounded(r,-100,100);
            j.moment=bounded(r,0,1e12);
        };
        readJoint(a.joint);
        if (a.stage()==int(a.design.stages.size())) require(a.joint==FlexJoint{});
        if (a.joint.failed()) require(a.stress.member==Member::stage && a.stress.ratio==a.joint.ratio());
        a.debris.read(r,design);
        if (a.debris.broken()) require(a.done() && a.stress.failed());
        if (a.debris.elapsed>0) require(a.done() && !a.success());
        for (const auto& p:a.debris.pieces) {
            if (p.kind==Fragment::Kind::spent) require(p.stage<a.stage()-1);
            if (p.kind==Fragment::Kind::core) require(p.stage==a.stage()-1);
        }
        if (a.done() && !a.success() && a.debris.moving()) require(a.paused);
        if (stack) {
            for (int i=0;i<int(a.joints.size());++i) {
                readJoint(a.joints[i]);
                if (i<a.stage()-1 || i+1>=int(design.stages.size())) require(a.joints[i]==FlexJoint{});
            }
            const int k=a.criticalJoint();
            if (k>=0) require(a.joints[k]==a.joint);
            auto& jets=a.jets;
            jets.wheels=r.flag(); jets.rcs=r.flag(); jets.propellant=r.number();
            jets.momentum=r.vector(); jets.force=r.vector();
            jets.torque=r.vector(); jets.wheelTorque=r.vector();
            require(jets.valid() && jets.torque==a.attitude.torque &&
                    norm(jets.torque-jets.wheelTorque)<=norm(Actuators::jetMoment)+1e-8);
            if (!a.seconds()) require(a.rcsUsed()==0 && jets.momentum==Vec3{});
            if (sloshing) a.slosh.read(r,a.body().propellant.size());
            if (sloshing && recoverable && (a.recovery=r.flag())) {
                require(design.stages.size()>1);
                a.booster.read(r,design);
                require(a.booster.launched()==(a.stage()>1) && a.booster.separatedAt<=a.seconds());
                if (!a.done() && a.booster.active())
                    require(std::abs(a.booster.separatedAt+a.booster.seconds()-a.seconds())<1e-7);
                for (const auto& p:a.debris.pieces)
                    require(p.kind!=Fragment::Kind::spent || p.stage!=0);
                if (a.done() && !a.success() && a.booster.active()) require(a.paused);
            }
        } else if (a.stage()<int(design.stages.size())) {
            // v12 tracked only the first remaining joint.
            a.joints[a.stage()-1]=a.joint;
        }
    }
    if (parts && stack && sloshing && recoverable) {
        a.parts.read(r,design,a.stage()-1);
        if (systems) a.resources.read(r,design,a.stage()-1,a.stageFuel());
        if (const auto* worst=a.parts.critical()) require(worst->usage()<1 || a.stress.failed());
    } else {
        a.parts.reset(design,a.stage()-1);
        if (a.success()) a.state.velocity=a.state.velocity-
            launchFrame(earth::spin(launchFrame(a.state.position,a.planeDegrees)),-a.planeDegrees);
    }
    Private::verifyAscent(a,flexible);
    return a;
}

void write(StateWriter& w,const Ground& g) {
    writePhase(w,g);
    w.flag(g.automatic); w.flag(g.approaching);
    w.word(g.steps); w.word(g.fraction);
    w.vector({g.x,g.y,g.z}); w.vector({g.vx,g.vy,g.vz});
    w.number(g.peak); w.number(g.fuel); w.number(g.throttle);
    w.number(g.tilt); w.number(g.bank);
}

Ground readGround(StateReader& r) {
    using Phase=Ground::Phase;
    Ground g;
    readPhase(r,g,Phase::crashed,int(g.rates.size())-1);
    g.automatic=r.flag(); g.approaching=r.flag();
    g.steps=r.integer(0,3600*g.hz); g.fraction=r.word();
    require(g.done() || g.fraction<nanos);
    const auto p=r.vector(),v=r.vector();
    require(norm(p)<1e6 && norm(v)<3000);
    g.x=p.x; g.y=p.y; g.z=p.z; g.vx=v.x; g.vy=v.y; g.vz=v.z;
    g.peak=bounded(r,0,1e6); g.fuel=bounded(r,0,g.capacity); g.throttle=bounded(r,0,1);
    g.tilt=bounded(r,-35,35); g.bank=bounded(r,-35,35);
    if (g.phase==Phase::ready) require(!g.paused && g.steps==0 && g.fraction==0);
    if (!g.steps) require(p==Vec3{} && v==Vec3{} && g.fuel==g.capacity && g.peak==0);
    if (g.done()) {
        const bool gentle=std::abs(g.vy)<=g.maxVertical && g.horizontalSpeed()<=g.maxLateral &&
                          g.attitude()<=g.maxTilt+1e-10;
        require(g.steps>0 && std::abs(g.height())<1e-6 && g.throttle==0 &&
                (g.phase==Phase::landed)==gentle);
    } else require(g.y<=g.peak && (!g.steps || g.height()>0));
    return g;
}

void write(StateWriter& w,const EntryFlight& e) {
    w.vector(e.state.position); w.vector(e.state.velocity);
    writePhase(w,e);
    Private::writeEntry(w,e);
    w.flag(e.valid);
    w.word(e.burn.delaySteps);
    w.number(e.burn.prograde); w.number(e.burn.radial); w.number(e.burn.normal);
    writeTelemetry(w,e);
    e.shield.write(w);
}

EntryFlight readEntry(StateReader& r,bool flexible,bool rotating,bool systems) {
    using Phase=EntryFlight::Phase;
    const auto p=r.vector(),v=r.vector();
    require(norm(p)>0 && norm(p)<1e15 && norm(v)<1e6);
    EntryFlight e({p,v});
    readPhase(r,e,Phase::crashed,e.rates.back());
    require(std::find(e.rates.begin(),e.rates.end(),e.rate)!=e.rates.end());
    // Older entries measured velocity in a still atmosphere. Preserve their
    // recorded airspeed when converting a descending capsule to inertial axes.
    if (!rotating && e.phase!=Phase::ready) e.state.velocity=v+earth::spin(p);
    Private::readEntry(r,e);
    const bool valid=r.flag();
    // Preserve the actual deorbit plan. Recomputing it from a descending
    // state would describe a different burn or yield an invalid plan.
    const Maneuver burn{r.integer(0,0),bounded(r,-3000,0),bounded(r,-3000,3000),bounded(r,0,0)};
    if (e.phase==Phase::ready) {
        require(e.valid==valid && std::abs(e.burn.prograde-burn.prograde)<1e-6 &&
                std::abs(e.burn.radial-burn.radial)<1e-6);
    } else {
        require(valid && burn.prograde<0 && e.altitude()>=-20000 &&
                e.altitude()<=2000001 && e.speed()<12000);
        if (e.phase==Phase::coast) require(e.altitude()>e.entryHeight);
        else require(e.altitude()<=e.entryHeight);
    }
    e.valid=valid;
    e.burn=burn;
    readTelemetry(r,e);
    if (systems) {
        e.shield.read(r);
        require(!e.shield.failed || (e.phase!=Phase::chute && !e.success()));
    }
    if (valid) {
        verifyAir(e,1.5,flexible);
        if (!flexible) Private::rebaseEntry(e);
    }
    require(e.load<=e.peakLoad);
    return e;
}
} // namespace solar::flightState
