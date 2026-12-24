#include "aircraft.hpp"
#include "earth.hpp"
#include <iostream>

using namespace solar;
using namespace std::chrono;

static void check(bool ok,const char* why) {
    if (!ok) throw std::runtime_error(why);
}

static std::string save(const PlaneFlight& f) {
    StateWriter w;
    aircraftState::write(w,f);
    return w.bytes;
}

static PlaneFlight read(const std::string& bytes) {
    StateReader r{bytes};
    auto f=aircraftState::readFlight(r);
    r.finish();
    return f;
}

static void runwayChecks() {
    PlaneFlight flight;
    const auto fixed=flight.earthFixed();
    // Recover pad-relative offsets using a ray through the local tangent
    // plane. The drawing and the physics must agree on both thresholds.
    check(std::abs(earthRadius*fixed.position.y/fixed.position.x+277.)<1e-8 &&
          std::abs(earthRadius*fixed.position.z/fixed.position.x+520.)<1e-8 &&
          std::abs(norm(fixed.position)-earthRadius)<1e-8,"Runway start location");
    check(runway::paved(-85.,-17.) && runway::paved(1125.,17.) &&
          !runway::paved(-85.01,0.) && !runway::paved(1125.01,0.) && !runway::paved(0.,17.01),
          "Incorrect 1210 by 34 m pavement");
    flight.x=534.; flight.z=3.; flight.y=72.;
    flight.vx=66.; flight.vy=1.5; flight.vz=-1.;
    auto inertial=[&](double dt) {
        auto shifted=flight;
        shifted.x+=dt*flight.vx; shifted.y+=dt*flight.vy; shifted.z+=dt*flight.vz;
        return earth::inertial(shifted.earthFixed(),20940.+dt);
    };
    const auto now=inertial(0.);
    auto diff=[&](double h) {
        const auto v=(.5/h)*(inertial(h).position-inertial(-h).position);
        return norm(v-now.velocity);
    };
    const auto coarse=diff(2.),fine=diff(1.);
    check(coarse>3*fine && fine<2e-6,"Sage Flats rotating-frame velocity");
    std::cout << "Position derivative error at 2 s and 1 s = " << coarse << " and " << fine << " m/s\n";

    auto f=PlaneFlight::finalApproach();
    check(f.fromApproach && f.landingGuide && !f.onWheels() && f.height()<f.y &&
          f.height()>50 && save(read(save(f)))==save(f),"Initial approach record and relief");
    auto manual=f;
    manual.setStick(.1,0,0);
    check(!manual.automatic && manual.fromApproach && read(save(manual)).fromApproach,
          "Manual takeover lost reset origin");
    f.advance(13500ms);
    auto loaded=read(save(f));
    check(loaded.paused && loaded.landingGuide,"Reopening an approach must preserve guidance");
    loaded.paused=false;
    loaded.advance(40s);
    while (!f.onWheels() && !f.done() && f.seconds()<40.) f.advance(8333334ns);
    check(f.onRunway() && f.phase==PlaneFlight::Phase::rollout && f.speed()>40 &&
          f.touchdownSpeed>0 && f.touchdownSpeed<landingGears[f.design.gear].maxSink,
          "Guided final missed the pavement or stopped on contact");
    const double contact=f.x;
    std::cout << "Approach first contact T+" << f.seconds() << " s, " << contact-runway::first
              << " m past threshold, sink " << f.touchdownSpeed << " m/s\n";
    f.advance(20s);
    check(f.success() && f.onRunway() && f.x>contact+100. && f.speed()==0. &&
          save(f)==save(loaded) && save(f)==save(read(save(f))),
          "Final braking, paused continuation or parked aircraft record");
    std::cout << "Stopped T+" << f.seconds() << " s, " << f.x-runway::first
              << " m past threshold, peak tire sink " << f.touchdownSpeed << " m/s\n";

    // A ridge away from the runway must be solid even above sea level.
    auto ridge=PlaneFlight::finalApproach();
    ridge.x=1800; ridge.z=1100; ridge.y=0;
    ridge.y=-ridge.height()-.5;
    ridge.advance(8333334ns);
    check(ridge.y>5 && ridge.phase==PlaneFlight::Phase::crashed,"Aircraft flew through the hills");
}

int main() {
    runwayChecks();
    PlaneFlight flight;
    flight.launch();
    flight.advance(8333334ns); // one 120 Hz step, at rest so q = 0
    const double burn=14500*2.4e-5/120;
    // At rest all three springs support the initial weight. Longitudinal
    // momentum from thrust goes into translation, wheel spin I*omega/r,
    // rolling resistance and 0.12 m/s² of bearing drag at each rim.
    const auto& gear=landingGears[flight.design.gear];
    double spin=0,load=0;
    for (int i=0;i<3;++i) {
        const auto& w=flight.wheels[i];
        check(w.contact && w.spin>0,"Wheel failed to spin up");
        const double rimMass=gear.mass*(i==0?.026:.057); // I/r²
        spin+=rimMass*(wheelRadius(flight.design,i)*w.spin+.12/120);
        load+=w.load;
    }
    check(std::abs(load-3260*9.81)<1e-8,"Initial suspension support");
    const double expected=((14500-gear.rolling*3260*9.81)/120-spin)/(3260-.5*burn);
    const double velocityError=flight.vx-expected;
    check(std::abs(velocityError)<1e-12 && std::abs(flight.fuel-(500-burn))<1e-10,
          "Initial runway acceleration or mass flow");
    const double stall=std::sqrt(2*3260*9.81/(1.225*24*1.45));
    check(std::abs(flight.design.stallSpeed()-stall)<1e-12,"Lift equals weight at stall");
    flight.advance(6123456789ns);
    const auto bytes=save(flight);
    StateReader r{bytes};
    auto restored=aircraftState::readFlight(r);
    r.finish();
    check(restored.paused && save(restored)==bytes,"Paused aircraft round trip");
    auto corrupt=bytes;
    corrupt[16]=3; // first component after both version fields
    try {
        StateReader bad{corrupt};
        aircraftState::readFlight(bad);
        throw std::runtime_error("Accepted unknown airframe");
    } catch (const std::invalid_argument&) {}
    restored.paused=false;
    restored.advance(11s);
    restored.advance(19s);
    flight.advance(30s);
    check(save(restored)==save(flight),"Aircraft continuation depends on callback boundaries");
    check(flight.phase==PlaneFlight::Phase::flying && flight.y>10 && flight.vy>0,"Guided takeoff");
    std::cout << "Stall " << stall << " m/s, first-step velocity error " << velocityError
              << " m/s, height after " << flight.seconds() << " s = " << flight.y << " m\n";
    flight.adjust(0,0,20);
    flight.advance(3s);
    check(flight.vz>0 && flight.heading>0 && flight.z>0,"Right bank should turn toward +Z");

    // Two identical approaches, the second just outside the runway edge.
    for (double offset:{0.,35.}) {
        PlaneFlight approach;
        approach.phase=PlaneFlight::Phase::flying;
        approach.automatic=false;
        approach.throttle=0;
        approach.y=.5; approach.z=offset;
        approach.vx=45; approach.vy=-2;
        approach.pitch=approach.pitchTarget=7;
        approach.setBrakes(true);
        for (int n=0;n<120 && approach.phase==PlaneFlight::Phase::flying;++n)
            approach.advance(8333334ns);
        check(approach.phase==PlaneFlight::Phase::rollout && approach.onWheels() &&
              approach.touchdownSpeed>0 && approach.touchdownSpeed<gear.maxSink &&
              approach.vx>40 && approach.vx<45,"Wheel contact must begin a rolling landing");
        const double contact=approach.x;
        approach.advance(20s);
        check(approach.done() && approach.success()==(offset==0) && approach.speed()==0 &&
              approach.x>contact+100 && approach.x<contact+350,"Runway rollout and stop");
        std::cout<<"After contact, lateral offset "<<offset<<" m, braking distance "
                 <<approach.x-contact<<" m\n";
    }
}
