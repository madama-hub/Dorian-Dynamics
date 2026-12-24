#include "aircraft.hpp"
#include "rocket.hpp"
#include "stability.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <stdexcept>
#include <string_view>

namespace {
using namespace solar;
using namespace std::chrono_literals;
void check(bool passes,const char* why) {
    if (!passes) throw std::runtime_error(why);
}

void analytic() {
    // I=2 kg m², k=8 N m/rad, c=2 N m s/rad: a damped oscillator
    // with an exact response for zero initial angular velocity.
    const PitchRig spring{2,0,1,1,
        [](double angle,double rate,double){return PitchLoad{6-8*angle-2*rate,{}};},
        [](double,double){return 0.;}};
    double previous=1.;
    for (int hz:{60,120,240}) {
        const auto result=disturb(spring,5,hz);
        check(result.damping && std::abs(*result.damping-.25)<1e-10,"Damping derivative");
        const double omega=std::sqrt(4.-.25);
        double error=0;
        for (const auto& p:result.fixed.points) {
            const double exact=3*std::exp(-.5*p.time)*
                (std::cos(omega*p.time)+.5*std::sin(omega*p.time)/omega);
            error=std::max(error,std::abs(exact-p.offset));
        }
        check(error<previous*.28,"Midpoint refinement failed");
        previous=error;
        std::cout << hz << " Hz peak oscillator error " << error << " deg\n";
    }
}

void traces(const PitchRig& rig,bool plane) {
    const auto test=disturb(rig,0);
    check(test.fixed.points.size()==961 && test.sas.points.size()==961,"Eight second history");
    check(test.sas.settled && !test.fixed.settled,"Assisted recovery");
    check(plane?test.damping && *test.damping>0:!test.damping,"Local damping");
    check(test.fixed.points.front().moment==test.sas.points.front().moment &&
          test.sas.points.front().offset==3.,"Different disturbance between trials");
    double prior=rig.initial;
    for (const auto& p:test.sas.points) {
        check(std::abs(p.actual)<=rig.travel+1e-12 && std::abs(p.actual-prior)<=rig.slew/120+1e-12,
              "Actuator limit");
        prior=p.actual;
    }
    for (const auto& p:test.fixed.points) {
        check(p.actual==rig.initial,"Fixed actuator moved");
        if (!plane) check(std::abs(p.offset-3.)<1e-10,"Bare symmetric core unexpectedly rotated");
    }
    check(plane?test.sas.points.front().command<0:test.sas.points.front().command>0,
          "Wrong actuator response sign");
    std::cout << (plane?"Aircraft":"Rocket") << " settled " << *test.sas.settled
              << " s, fixed final error " << test.fixed.points.back().offset << " deg";
    if (test.damping) std::cout << ", fixed damping " << *test.damping;
    std::cout << '\n';
    auto previous=test.sas;
    for (int hz:{240,480}) {
        const auto refined=disturb(rig,0,hz);
        double difference=0;
        for (size_t i=0;i<previous.points.size();++i)
            difference=std::max(difference,std::abs(previous.points[i].offset-refined.sas.points.at(2*i).offset));
        std::cout << hz << " Hz peak difference vs " << hz/2 << " Hz " << difference << " deg\n";
        previous=refined.sas;
    }
}

void limits() {
    Aircraft d;
    d.wingStation=.55;
    auto test=disturb(pitchRig(d,1,75,{}),0);
    check(!test.damping && test.fixed.points.at(60).offset>3,"Unstable wing incorrectly classified");
    auto overload=disturb(pitchRig(Aircraft{},1,140,{}),11);
    check(overload.fixed.stop==PitchTrace::Stop::overload &&
          overload.sas.points.size()==1 && !overload.sas.settled,"Exceeded structural limits");
    const auto still=disturb(pitchRig(Aircraft{},1,0,{}),0);
    check(!still.sas.settled && still.sas.points.back().offset==3,"Elevator authority at rest");
    Deflection side{};
    side.gimbalZ=RocketBody::gimbalLimit;
    const auto full=disturb(pitchRig(Rocket{},0,1,150,side),0);
    check(!full.sas.settled && full.sas.points.back().actual==0,"Gimbal cone exhausted");
    // Agreement with the static lab at the selected condition, including
    // transonic drag, offset propulsion, surface deflection and held fuel.
    Rocket rocket;
    rocket.parts={{PartKind::fin,0,.1,1.57,.1,2}};
    Deflection u{};
    u.gimbalY=-2.;
    const auto rig=pitchRig(rocket,0,.6,335,u);
    const auto staticPoint=analyze(rocket,0,.6,335,1,u);
    check(std::abs(staticPoint.moment+disturb(rig,1).biasMoment)<1e-6,
          "Rig balance differs from static rocket trial");
}

std::string save(const PlaneFlight& f) {
    StateWriter w;
    aircraftState::write(w,f);
    return w.bytes;
}

void pilot() {
    PlaneFlight f;
    f.launch();
    f.advance(26s);
    check(f.sas && f.automatic && !f.done(),"Guided climb");
    f.setSas(false);
    check(!f.automatic && !f.sas && f.pitchTarget==f.deflection.elevator &&
          f.bankTarget==f.deflection.aileron,"Disconnect jumped the controls");
    f.adjust(0,40,-40);
    f.rudder(10);
    f.advance(50ms);
    check(f.pitchTarget==25 && f.bankTarget==-20 && f.deflection.rudder==4.5,
          "Direct targets or slew");
    auto bytes=save(f);
    StateReader in{bytes};
    auto copy=aircraftState::readFlight(in);
    in.finish();
    check(copy.paused && !copy.sas && !copy.automatic && save(copy)==bytes,"Direct mode resume");
    copy.paused=false;
    copy.advance(170ms); f.advance(170ms);
    check(save(copy)==save(f),"Resumed direct pilot divergence");
    f.setSas(true);
    check(!f.automatic && f.sas && f.pitchTarget==f.pitch && f.bankTarget==f.bank &&
          f.rudderTarget==0,"Attitude capture");
    bytes=save(f);
    // V3 ends after the structural load fields. Keep its known prefix
    // independently of the variable-length V5 tank and V6 slosh records.
    StateWriter prefix;
    prefix.word(3);
    aircraftState::write(prefix,f.design);
    constexpr auto v3Words=6+6+11+7+10; // flags/clock, position/velocity, flight, rates/load, controls/stress
    bytes.resize(prefix.bytes.size()+v3Words*8);
    bytes.front()=3;
    StateReader old{bytes};
    const auto legacy=aircraftState::readFlight(old);
    old.finish();
    check(!legacy.automatic && legacy.sas && legacy.deflection==f.deflection,"Legacy manual flight");
    f.setSas(false);
    f.setAutopilot(true);
    check(f.automatic && f.sas,"Guidance failed to reconnect assistance");
}

void csv(std::string_view type,double speed,const PitchRig& rig,int hz) {
    const auto test=disturb(rig,0,hz);
    auto write=[&](std::string_view label,const PitchTrace& trace) {
        for (const auto& p:trace.points)
            std::cout << type << ',' << label << ',' << hz << ',' << speed << ',' << p.time
                      << ',' << p.offset << ',' << p.rate << ',' << p.command << ',' << p.actual
                      << ',' << p.moment << ',' << test.biasMoment << ',' << rig.inertia
                      << ',' << p.stress.ratio << '\n';
    };
    write("fixed",test.fixed);
    write("sas",test.sas);
}
} // namespace

int main(int argc,char** argv) {
    if (argc>1) {
        int hz=120;
        if (argc==3) {
            std::string_view value=argv[2];
            const auto end=value.data()+value.size();
            const auto parsed=std::from_chars(value.data(),end,hz);
            if (parsed.ec!=std::errc{} || parsed.ptr!=end) hz=0;
        }
        if (argc>3 || std::string_view(argv[1])!="--csv" || hz<30 || hz>1920) {
            std::cerr << "Usage: stability_tests [--csv [30..1920]]\n";
            return 2;
        }
        // Full fuel, rated thrust, reference incidence 0 degrees. In that
        // special case the measured pitch error equals angle of attack.
        std::cout << std::setprecision(17)
                  << "vehicle,control,hz,speed_m_s,time_s,alpha_deg,pitch_rate_deg_s,"
                     "command_deg,actual_deg,net_moment_Nm,rig_bias_Nm,inertia_kg_m2,load_ratio\n";
        csv("aircraft",75,solar::pitchRig(solar::Aircraft{},1,75,{}),hz);
        csv("rocket",150,solar::pitchRig(solar::Rocket{},0,1,150,{}),hz);
        return std::cout?0:1;
    }
    std::cout << std::setprecision(8);
    analytic();
    traces(solar::pitchRig(solar::Aircraft{},1,75,{}),true);
    traces(solar::pitchRig(solar::Rocket{},0,1,150,{}),false);
    limits();
    pilot();
}
