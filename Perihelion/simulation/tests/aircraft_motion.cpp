#include "aircraft.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <stdexcept>

namespace {
using namespace solar;
using namespace std::chrono_literals;
using V=perihelion::Vec3;
constexpr double pi=std::numbers::pi;

void check(bool valid,const char* why) {
    if (!valid) throw std::runtime_error(why);
}
std::string save(const PlaneFlight& f) {
    StateWriter w;
    aircraftState::write(w,f);
    return w.bytes;
}
PlaneFlight read(const std::string& bytes) {
    StateReader r{bytes};
    auto f=aircraftState::readFlight(r);
    r.finish();
    return f;
}
PlaneFlight vacuum(const Aircraft& d={}) {
    // At 160 km this local test atmosphere is vacuum. Uniform gravity
    // accelerates the CM but supplies no moment about it.
    PlaneFlight f(d);
    f.phase=PlaneFlight::Phase::flying;
    // Airborne struts are unloaded. Starting with the pad's compressed
    // springs would change the reference inertia on the first flight step.
    for (auto& wheel:f.wheels) {
        wheel.compression=0;
        wheel.contact=false;
    }
    f.y=160000;
    f.setSas(false);
    f.throttle=0;
    return f;
}

void poles() {
    // Bilateral symmetry makes Z a principal axis. With zero torque,
    // a constant body rate pi/2 rad/s makes exactly one loop in 4 s.
    auto f=vacuum();
    f.pitchRate=pi/2;
    double error=0;
    for (int i=1;i<=16;++i) {
        f.advance(250ms);
        const double a=i*pi/8;
        const V nose{std::cos(a),std::sin(a),0};
        const V up{-std::sin(a),std::cos(a),0};
        error=std::max({error,norm(f.orientation.rotate({1,0,0})-nose),
                        norm(f.orientation.rotate({0,1,0})-up)});
        if (i%4==0) {
            const auto bytes=save(f);
            const auto restored=read(bytes);
            check(restored.paused && save(restored)==bytes,"Checkpoint at vertical or inverted attitude");
        }
    }
    check(error<1e-11 && std::abs(f.y-(160000-9.81*8))<1e-7,"Closed-form free rotation");
    std::cout << "One 4 s vacuum loop, max axis error " << error << '\n';

    Aircraft d;
    d.parts={{PartKind::pod,0,.78,.26,2,1}};
    auto tumble=vacuum(d);
    tumble.pitchRate=.37; tumble.rollRate=.59; tumble.yawRate=-.22;
    const auto initial=tumble.angularMomentum();
    tumble.advance(8s);
    const double drift=norm(tumble.angularMomentum()-initial)/norm(initial);
    check(drift<1.e-4,"Free asymmetric tumble changed angular momentum");
    std::cout << "8 s asymmetric tumble, relative inertial angular momentum drift " << drift << '\n';
}

void controls() {
    for (int axis=0;axis<3;++axis) for (double s:{-1.,1.}) {
        auto f=vacuum();
        f.setWheels(true);
        f.setStick(axis==0?s:0,axis==1?s:0,axis==2?s:0);
        f.advance(500ms);
        const V expected=750.*V{axis==1?-s:0,axis==2?s:0,axis==0?-s:0};
        check(norm(f.jets.momentum-expected)<1.e-8,"Wheel impulse sign, magnitude or cross-axis request");
        const auto axisRate=axis==0?f.pitchRate:axis==1?f.rollRate:f.yawRate;
        check(s*axisRate>0,"Body control reversed");
        check(norm(f.angularMomentum())<.05,"Internal wheel torque changed total momentum");
        f.setStick(0,0,0);
        f.advance(500ms);
        check(f.deflection==Deflection{} && norm(f.jets.momentum-expected)<1.e-8,
              "Released surfaces or wheel still driven");
    }
    auto f=vacuum();
    f.setWheels(true); f.setStick(1,0,0);
    f.advance(3s);
    check(f.jets.saturation()==1 && norm(f.jets.wheelTorque)<1.e-9,"Wheel saturation");
    const auto bytes=save(f);
    const auto restored=read(bytes);
    check(restored.stick==V{} && restored.jets.wheels && save(restored)==bytes,"Saved held input or lost wheel state");
    f.setStick(-1,0,0);
    f.advance(1s);
    check(std::abs(f.jets.saturation()-.5)<1.e-10,"Wheel failed to unload");
}

void tanks() {
    PlaneFlight standard;
    standard.setTank(0,0);
    const double expected=-250*.57*6/(3260-250.);
    check(std::abs(standard.centers().mass.z-expected)<1.e-12,"Lateral CG with one wing tank empty");
    check(read(save(standard)).tanks==standard.tanks,"Unbalanced fuel at rollout");
    Aircraft d;
    d.parts={{PartKind::pod,0,.7,0,2,2}};
    PlaneFlight f(d);
    f.setTank(2,1); f.setTank(3,0);
    check(f.tanks.size()==4 && f.fuel==501,"Physical tank count or initial fill");
    f.launch();
    f.advance(2s);
    check(f.tanks[0].kg==250 && f.tanks[1].kg==250 &&
          std::abs(f.tanks[2].kg-(1-2*14500*2.4e-5))<1.e-12,"External feed order");
    auto restored=read(save(f));
    restored.paused=false;
    restored.advance(3s);
    f.advance(3s);
    check(save(restored)==save(f) && f.tanks[2].kg==0 && f.tanks[0].kg==f.tanks[1].kg &&
          std::abs(f.fuel-(501-5*14500*2.4e-5))<1.e-9,"Fuel continuity across manifold switch");
    // A v4 airborne record had scalar attitude and a single fuel quantity.
    // Use an airborne fixture because v4 constrained rollout to y=z=0.
    auto airborne=vacuum(d);
    airborne.setTank(2,f.tanks[2].kg);
    airborne.setTank(3,f.tanks[3].kg);
    airborne.setTank(0,f.tanks[0].kg);
    airborne.setTank(1,f.tanks[1].kg);
    airborne.advance(10ms);
    auto legacy=save(airborne);
    legacy.resize(legacy.size()-8*(2+airborne.loadResponse.size())); // V7 guidance and load response
    StateWriter fluid;
    airborne.slosh.write(fluid);
    legacy.resize(legacy.size()-fluid.bytes.size()-8*(13+airborne.tanks.size()+4+3*7));
    legacy.front()=4;
    const auto old=read(legacy);
    for (const auto& t:old.tanks)
        check(std::abs(t.kg/t.capacity-f.fuel/f.design.capacity())<1.e-13,"V4 uniform fill");
    std::cout << "One depleted wing tank, lateral CG " << standard.centers().mass.z << " m\n";
}

void flight() {
    PlaneFlight f;
    f.launch();
    f.advance(60s);
    f.adjust(1,0);
    for (int axis=0;axis<3;++axis) for (double s:{-1.,1.}) {
        auto trial=f;
        trial.setStick(axis==0?s:0,axis==1?s:0,axis==2?s:0);
        trial.advance(400ms);
        const auto rate=axis==0?trial.pitchRate:axis==1?trial.rollRate:trial.yawRate;
        check(s*rate>0,"Airborne control direction");
    }
    f.setStick(1,0,0);
    double angle=0,minNose=1,minAltitude=f.y;
    bool inverted=false,crossed=false;
    for (int i=0;i<2400 && !f.done();++i) {
        f.advance(10ms);
        angle+=f.pitchRate*.01;
        const auto nose=f.orientation.rotate({1,0,0});
        minNose=std::min(minNose,nose.x);
        minAltitude=std::min(minAltitude,f.y);
        crossed|=nose.y>.999;
        if (!inverted && nose.x<-.999) {
            check(f.orientation.rotate({0,1,0}).y<-.999,"Inverted axes");
            auto copy=read(save(f));
            check(copy.stick==V{} && copy.paused,"Held controls stayed latched on resume");
            copy.paused=false;
            copy.setStick(1,0,0);
            auto compare=f;
            copy.advance(300ms); compare.advance(300ms);
            check(save(copy)==save(compare),"Inverted continuation");
            inverted=true;
        }
        if (angle>=2*pi) break;
    }
    check(crossed && inverted && angle>=2*pi && !f.done(),"Powered flight through vertical");
    std::cout << "360 degree powered pitch at " << f.seconds()-60
              << " s, minimum nose X " << minNose << ", lowest height " << minAltitude << " m\n";
}

void turn() {
    // Bank into the turn, hold tilt without commanding yaw, then roll out.
    // The test checks both the nose direction and the actual velocity.
    PlaneFlight f;
    f.launch();
    f.advance(60s);
    f.setStick(0,1,0);
    f.advance(1500ms);
    f.setStick(0,0,0);
    auto slip=[&] {
        const auto v=f.orientation.conjugate().rotate({f.vx,f.vy,f.vz});
        return std::asin(v.z/f.speed())*180/pi;
    };
    double peak=0,latePeak=0;
    for (int i=1;i<=2375;++i) {
        f.advance(10ms);
        peak=std::max(peak,std::abs(slip()));
        if (i>1200) latePeak=std::max(latePeak,std::abs(slip()));
    }
    check(std::abs(f.bank-44)<2 && latePeak<2,"Uncoordinated or unstable banked turn");
    f.setStick(0,-1,0);
    f.advance(1500ms);
    f.setStick(0,0,0);
    f.advance(4s);
    const double track=std::atan2(f.vz,f.vx)*180/pi;
    check(!f.done() && f.y>150 && std::abs(f.bank)<2 && std::abs(f.heading)>178 &&
          std::abs(track)>178 && std::abs(slip())<1,"Failed aircraft reversal");
    std::cout << "Banked reversal at T+" << f.seconds() << " s, heading " << f.heading
              << ", track " << track << ", bank " << f.bank << ", slip " << slip()
              << ", peak slip " << peak << ", late peak " << latePeak << " deg, h " << f.y << " m\n";
}
} // namespace

int main() {
    std::cout << std::setprecision(9);
    poles();
    controls();
    tanks();
    flight();
    turn();
}
