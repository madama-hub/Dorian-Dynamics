#include "aircraft.hpp"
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

int main() {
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
