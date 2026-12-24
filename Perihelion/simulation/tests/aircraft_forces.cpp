#include "aircraft.hpp"
#include "atmosphere.hpp"
#include <iostream>

namespace {
using namespace solar;
using namespace std::chrono_literals;
constexpr auto step=8333334ns; // one 120 Hz step, retaining a fractional tick

void check(bool valid,const char* why) {
    if (!valid) throw std::runtime_error(why);
}
PlaneFlight airborne(const Aircraft& d,double speed=75) {
    PlaneFlight f(d);
    f.phase=PlaneFlight::Phase::flying;
    f.automatic=false;
    f.throttle=0;
    f.y=250;
    f.vx=speed;
    return f;
}
std::string save(const PlaneFlight& f) {
    StateWriter out;
    aircraftState::write(out,f);
    return out.bytes;
}
void panels() {
    Aircraft d;
    d.parts.push_back({PartKind::wing,0,.5,0,.9,1});
    auto starboard=airborne(d);
    const auto c=centers(d);
    const double meanSpan=(12/3.7)*(2.6+2*1.1)/(3*(2.6+1.1));
    const double lever=.054*11+.9+meanSpan;
    const double expectedCG=130*lever/(3260+130);
    const double expectedCL=6*lever/(24+6);
    check(std::abs(c.mass.z-expectedCG)<1e-12 && std::abs(c.lift.z-expectedCL)<1e-12,
          "Tapered panel loading and mass centers");
    const double expected=(expectedCG-expectedCL)*atmosphere::pressure(250,75)*30*.21;
    starboard.advance(step);
    check(std::abs(starboard.moment.x-expected)<1e-8 && starboard.rollRate<0 && starboard.bank<0,
          "Starboard lift should raise the right wing");
    d.parts.front().angle=std::numbers::pi;
    auto port=airborne(d);
    port.advance(step);
    check(std::abs(port.moment.x+expected)<1e-8 && port.rollRate>0,"Port roll sign");
    d.parts.front().angle=.32;
    d.parts.front().copies=2;
    auto pair=airborne(d);
    pair.advance(500ms);
    check(std::abs(pair.moment.x)+std::abs(pair.moment.y)<1e-8 && std::abs(pair.bank)<1e-8 &&
          std::abs(pair.heading)<1e-8,"Mirrored panels generated lateral torque");
    std::cout << "Panel roll " << starboard.moment.x << " N m, analytical error "
              << starboard.moment.x-expected << " N m, paired bank " << pair.bank << " deg\n";
}

void engines() {
    Aircraft d;
    d.parts.push_back({PartKind::jet,0,.5,0,1.3,1});
    auto f=airborne(d,0);
    f.throttle=1;
    const double offset=.054*11+1.3+.56;
    const double burn=(14500*2.4e-5+6000*2.8e-5)/120;
    const double massPosition=offset*240/(3260+240-.5*burn);
    const double expected=6000*offset-(14500+6000)*massPosition;
    f.advance(step);
    // The reported airframe torque includes the liquid reaction. Initially
    // at rest, all internal angular impulse is the fuel's final r × mv.
    const auto cg=centers(d,1-.5*burn/d.capacity()).mass;
    double external=f.moment.y;
    for (size_t i=0;i<f.tanks.size();++i) {
        const auto r=f.tankPosition(i)+f.slosh.offset(i)-cg;
        const auto v=f.slosh.velocity(i);
        const double mass=f.tanks[i].capacity-.25*burn;
        external+=f.hz*mass*(r.z*v.x-r.x*v.z);
    }
    check(std::abs(external-expected)<1e-8 && f.heading<0 && f.yawRate<0,
          "Right jet should yaw the nose left");
    check(f.vz==0 && f.heading!=0,"Heading was forced to velocity azimuth");
    d.parts[0].copies=2;
    auto symmetric=airborne(d,0);
    symmetric.throttle=1;
    symmetric.advance(step);
    check(symmetric.moment.y==0 && symmetric.yawRate==0,"Paired engines should cancel yaw");
    std::cout << "Jet torque about +Y " << external << " N m, analytical error "
              << external-expected << " N m, yaw " << f.yawRate << " rad/s\n";
}

void balance() {
    Aircraft d;
    d.parts.push_back({PartKind::pod,0,.5,0,2,1});
    const auto full=centers(d),empty=centers(d,0);
    check(full.mass.z>empty.mass.z && empty.mass.z>0 && full.lift.z==0,"Tank depletion and lateral balance");
    auto pod=airborne(d);
    pod.advance(step);
    check(pod.moment.x>0 && pod.rollRate>0,"Heavy right wing did not drop");
    const auto bytes=save(pod);
    StateReader in{bytes};
    auto resumed=aircraftState::readFlight(in);
    in.finish();
    check(resumed.paused && bytes==save(resumed),"Angular checkpoint");
    resumed.paused=false;
    resumed.advance(51ms);
    resumed.advance(319ms);
    pod.advance(370ms);
    check(save(resumed)==save(pod),"Angular continuation changed on resume");
    std::cout << "Pod loaded and empty lateral offsets " << full.mass.z << " / " << empty.mass.z << " m\n";

    auto standard=airborne({});
    Aircraft forward;
    forward.wingStation+=.06;
    auto shifted=airborne(forward);
    standard.advance(step);
    shifted.advance(step);
    // Servos start at neutral and cannot supply instant trim at t=0.
    check(shifted.pitchRate>standard.pitchRate && shifted.pitchRate>0 &&
          shifted.moment.z>standard.moment.z,"Moving the wing forward must increase pitch-up torque");
    Aircraft shortTail;
    shortTail.tailStation=.47;
    auto reduced=airborne(shortTail);
    reduced.adjust(0,10);
    standard.adjust(0,10);
    standard.advance(100ms);
    reduced.advance(100ms);
    check(reduced.pitchRate<standard.pitchRate,"Moving the tail near the CG should reduce pitch authority");

    // Remove V3 controls and stress, then V2 rates, moment and strike.
    auto legacy=save(standard);
    legacy.resize(legacy.size()-(2+standard.loadResponse.size())*8); // remove V7 guidance and load response
    StateWriter fluid;
    standard.slosh.write(fluid);
    legacy.resize(legacy.size()-fluid.bytes.size()-(4+3*7)*8); // remove V6 gear and slosh
    legacy.resize(legacy.size()-(13+standard.tanks.size())*8); // remove V5 attitude, wheels and tanks
    legacy[0]=2;
    legacy.resize(legacy.size()-6*sizeof(double)-4*sizeof(std::uint64_t));
    StateReader previous{legacy};
    auto v2=aircraftState::readFlight(previous);
    previous.finish();
    check(v2.pitchRate==standard.pitchRate && v2.deflection==Deflection{} &&
          !v2.stress.failed(),"V2 flight import");
    legacy[0]=1;
    legacy.resize(legacy.size()-6*sizeof(double)-sizeof(std::uint64_t));
    StateReader old{legacy};
    auto imported=aircraftState::readFlight(old);
    old.finish();
    check(imported.paused && imported.pitch==standard.pitch && !imported.pitchRate,"Legacy flight import");
}

void strikes() {
    // At 20 degrees of bank the lowered tip projects 2.05 m down
    // from a pivot only 1.25 m above the nominal wheel datum.
    auto low=airborne({},50);
    low.y=.3;
    low.bank=low.bankTarget=20;
    auto high=low;
    high.y=1.5;
    high.advance(step);
    low.advance(step);
    check(!high.done() && low.done() && low.y>0 && low.strike==PlaneFlight::Strike::wing,
          "Wing strike before wheel contact");
    const auto record=save(low);
    StateReader in{record};
    check(save(aircraftState::readFlight(in))==record,"Wing strike checkpoint");
    in.finish();
    Aircraft d;
    d.parts={{PartKind::pod,0,.78,0,6,1}};
    auto pod=airborne(d,50);
    pod.bank=pod.bankTarget=12;
    pod.y=.25;
    pod.advance(step);
    check(pod.strike==PlaneFlight::Strike::tank,"Outboard fuel pod missed ground");
}

void takeoff() {
    // The clean mirrored installation in app/tests/clearance.cpp. Remove
    // only the port engine to measure how much the autopilot can correct.
    Aircraft d;
    d.parts.push_back({PartKind::jet,0,.78,0,2.1,2});
    PlaneFlight paired(d);
    d.parts.front().copies=1;
    PlaneFlight single(d);
    for (auto* f:{&paired,&single}) {
        f->launch();
        f->advance(24s);
        check(f->phase==PlaneFlight::Phase::flying && f->y>0,"Mounted aircraft takeoff");
        std::cout << "Extra jet count " << f->design.parts[0].copies << ", altitude at 24 s " << f->y
                  << " m, heading " << f->heading << " deg, lateral " << f->z << " m\n";
    }
    check(std::abs(paired.heading)+std::abs(paired.z)<1e-8,"Symmetric aircraft diverged");
    check(single.heading<0 && single.z<0,"Right jet did not yaw and turn the aircraft left");
}
} // namespace

int main() {
    panels();
    engines();
    balance();
    strikes();
    takeoff();
}
