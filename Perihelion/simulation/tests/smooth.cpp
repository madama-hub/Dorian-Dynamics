#include "earth.hpp"
#include "flight_state.hpp"
#include <chrono>
#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace {
using namespace std::chrono;
using namespace solar;
using V=perihelion::Vec3;
void check(bool ok,const char* why) {
    if (!ok) throw std::runtime_error(why);
}

template<class T> std::string bytes(const T& flight) {
    StateWriter out;
    flightState::write(out,flight);
    return out.bytes;
}

// With J2, an equatorial, circular vacuum orbit is still an exact solution.
// The simulated launch frame rotates at the Earth's spin rate.
double circular(nanoseconds delta) {
    Ascent a;
    a.rate=0;
    a.launch();
    a.phase=Ascent::Phase::coast;
    a.thrust=0;
    const auto r=earthRadius+300000.;
    const auto scale=1.+1.5*earth::figure.j2*earthRadius*earthRadius/(r*r);
    const auto n=std::sqrt(initial[earthIndex].state.mu*scale/(r*r*r))-earth::omega;
    a.state={{r,0,0},{0,r*n,0}};
    a.advance(delta);
    const auto angle=n*duration<double>(delta).count();
    const auto exact=r*V{std::cos(angle),std::sin(angle),0};
    return norm(a.displayPose().state.position-exact);
}

void cadence() {
    Ascent a;
    a.rate=0;
    a.launch();
    a.advance(20s);
    auto unchanged=a;
    auto held=a.state.position,drawn=held;
    auto entry=EntryFlight(Orbit{}.insert());
    entry.rate=1;
    entry.launch(*burnNow(entry.state,entry.burn));
    auto prior=entry.state.position;
    auto unchangedEntry=entry;
    int fixed=0,smooth=0,returning=0;
    auto prev=0ns;
    for (int i=1;i<=60;++i) {
        const auto now=nanoseconds((1'000'000'000LL*i)/60);
        a.advance(now-prev);
        entry.advance(now-prev);
        prev=now;
        const auto pose=a.displayPose();
        const auto capsule=entry.displaySample();
        check(std::abs(a.seconds()+a.displayRemainder()-20.-duration<double>(now).count())<1.e-12 &&
              std::abs(capsule.seconds()-duration<double>(now).count())<1.e-12,"Incorrect sample time");
        fixed+=a.state.position!=held;
        smooth+=pose.state.position!=drawn;
        returning+=capsule.state.position!=prior;
        held=a.state.position;
        drawn=pose.state.position;
        prior=capsule.state.position;
    }
    unchanged.advance(1s);
    unchangedEntry.advance(1s);
    check(bytes(a)==bytes(unchanged),"Render cadence changed ascent state");
    check(bytes(entry)==bytes(unchangedEntry),"Render cadence changed entry state");
    check(fixed==8 && smooth==60 && returning==60,"Duplicate displayed positions at 1x");
    std::cout<<"Distinct positions for 60 requests in 1 s: held "<<fixed<<", ascent "<<smooth<<", entry "<<returning<<"\n";
    const auto boundary=a.displayPose();
    check(boundary.state==a.state && boundary.orientation.w==a.attitude.orientation.w &&
          boundary.orientation.v==a.attitude.orientation.v,"Boundary interpolation");
}

void insertion() {
    Ascent a;
    a.rate=0;
    a.setRecovery(true);
    a.launch();
    double jump=0,orientation=0,checksum=0;
    std::size_t count=0;
    steady_clock::duration sampleTime{};
    while (!a.done()) {
        a.advance(125ms-1ns);
        const auto before=steady_clock::now();
        const auto pose=a.displayPose();
        sampleTime+=steady_clock::now()-before;
        ++count;
        checksum+=pose.state.position.x;
        const auto stage=a.stage();
        a.advance(1ns);
        if (a.stage()!=stage) continue;
        jump=std::max(jump,norm(a.state.position-pose.state.position));
        orientation=std::max(orientation,norm((a.attitude.orientation.conjugate()*pose.orientation).rotation()));
    }
    std::cout<<"Ascent boundary maximum "<<jump<<" m, "<<orientation<<" rad, "
             <<duration<double,std::micro>(sampleTime).count()/count<<" us/sample\n";
    check(std::isfinite(checksum) && a.success() && a.displayRemainder()==0,"No orbital insertion");
    check(jump<.001 && orientation<.003,"Excessive boundary jump");
}

void recovery() {
    for (bool powered:{true,false}) {
        Ascent a;
        a.rate=0;
        a.setRecovery(powered);
        a.launch();
        a.advance(153040ms);
        const auto original=bytes(a);
        const auto pose=a.displayPose();
        const auto booster=a.displayBooster();
        const auto debris=a.displayDebris();
        if (powered) check(booster.active() && booster.state!=a.booster.state,"Frozen booster");
        else check(debris.moving() && debris.pieces.front().state!=a.debris.pieces.front().state,"Frozen debris");
        check(bytes(a)==original,"Sampling advanced live hardware");
        StateReader in{original};
        const auto reopened=flightState::readAscent(in,a.design);
        in.finish();
        check(pose.state==reopened.displayPose().state &&
              booster.state==reopened.displayBooster().state,"Sampling changed on reload");
        a.paused=true;
        a.advance(1s);
        check(pose.state==a.displayPose().state,"Pause changed playhead");
    }
}
}
int main() {
    try {
        std::cout<<std::setprecision(9);
        const auto coarse=circular(125ms-1ns),fine=circular(62500us),finer=circular(31250us);
        std::cout<<"Circular position error "<<coarse<<", "<<fine<<", "<<finer<<" m\n";
        check(coarse<.00001 && coarse>7.5*fine && fine>7.5*finer,"Circular convergence");
        cadence();
        insertion();
        recovery();
    } catch (const std::exception& e) {std::cerr<<e.what()<<'\n'; return 1;}
}
