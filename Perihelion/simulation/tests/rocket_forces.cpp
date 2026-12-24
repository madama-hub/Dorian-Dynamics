#include "ascent.hpp"

#include <chrono>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <stdexcept>
#include <string_view>

namespace {
using namespace solar;
using perihelion::Vec3;
using namespace std::chrono;

void check(bool ok,const char* why) {
    if (!ok) throw std::runtime_error(why);
}

void boosters() {
    Rocket r;
    r.parts={{PartKind::booster,0,0,0,1,1}};
    const auto wet=r.body(),dry=r.body(0,0);
    // At angle zero the nozzle is on the +z mesh side (-z in the body
    // frame). Subtract the moment of the entire thrust about the new CM.
    constexpr double lever=2.2+1+1.17;
    const double expected=-lever*(450000-6450000*20000./442000.);
    const auto force=wet.loads(wet.power,0,{});
    const double error=norm(force.thrustMoment-Vec3{0,expected,0});
    check(error<1e-8,"Booster line-of-thrust moment");
    // At full thrust the axial fastener force is the booster's own
    // thrust minus the share that accelerates its mass. Moving the root
    // outboard changes the lever arm with no change to the axial load.
    constexpr double axialLoad=450000.-6450000.*20000./442000.;
    auto mounted=[](const RocketBody& b) {
        RocketBody::Reactions details;
        b.loads(b.power,0,{},{},{},1.,&details);
        return details.surfaces[1].ratio;
    };
    auto longMount=r;
    longMount.parts[0].offset=3.;
    const double forceError=std::abs(mounted(wet)-axialLoad/2.4e6);
    const double bendingError=std::abs(mounted(longMount.body())-(3+1.17)*axialLoad/5.5e6);
    check(forceError<1.e-13 && bendingError<1.e-13,"Mount force and bending criteria");
    std::cout << "Booster mount force and bending ratio errors " << forceError << ", " << bendingError << '\n';
    const auto c=centers(r);
    check(c.power==6450000 && !c.hasLift && std::abs(c.mass.z-lever*20000/442000)<1e-12 &&
          std::abs(c.thrust.z-lever*450000/6450000)<1e-12 && std::abs(c.thrust.y)<1e-12,
          "Mesh frame or lower barrel limit");
    check(wet.mass==442000 && dry.mass==124000 && dry.center.z>wet.center.z &&
          wet.diagonal.x>dry.diagonal.x && wet.offDiagonal.y!=0,"Drain-dependent inertia");
    const Vec3 torque{2100,-7400,550};
    check(norm(wet.momentum(wet.acceleration(torque,{}))-torque)<1e-9,"Tensor inversion");
    Ascent single(r);
    single.rate=0; single.launch(); single.advance(125ms);
    check(single.attitude.omega.y<0 && single.state.velocity.z>0,"Offset thrust failed to steer stack");
    check(single.separate() && single.mass()==92000 && norm(single.loads().thrustMoment)==0,
          "Detached engine still exerting torque");
    r.parts[0].copies=2;
    const auto pair=r.body();
    const auto axial=pair.loads(pair.power,1.225,{200,0,0});
    check(norm(axial.thrustMoment)<1e-8 && norm(axial.aeroMoment)<1e-8,
          "Symmetry pair left a net axial-flow moment");
    std::cout << "Single booster " << force.thrustMoment.y << " N m, error " << error
              << ", pair residual " << norm(axial.thrustMoment) << " N m\n";
}

void fins() {
    Rocket r;
    r.parts={{PartKind::fin,0,0,0,0,2}};
    const auto low=r.body();
    const Vec3 flow{100,5,0};
    const auto load=low.loads(0,1.225,flow);
    const double area=2.9*(4.4+1.72)/2;
    const double expected=-1.225*norm(flow)*5*(2*area+.5*(9+2*.08));
    check(std::abs(load.aeroForce.y-expected)<1e-8 && load.aeroMoment.z>0,
          "Tail fins must turn the nose toward the flight path");
    check(low.loads(0,1.225,{},{1,0,0}).aeroMoment.x<0,"No rotational damping");
    check(norm(low.loads(0,0,flow).aeroForce)==0,"Aerodynamics in vacuum");
    r.parts[0].stage=1;
    r.parts[0].station=1;
    const auto high=r.body();
    check(high.loads(0,1.225,flow).aeroMoment.z<0 && centers(r).hasLift,
          "Forward fins did not reverse the restoring moment");
    std::cout << "Two fins lateral force " << load.aeroForce.y << " N, error "
              << load.aeroForce.y-expected << " N, aft moment " << load.aeroMoment.z << " N m\n";
}

void lossOfControl() {
    Rocket r;
    r.parts={{PartKind::dropTank,0,.15,0,6,1},{PartKind::dropTank,1,.05,.1,5,1}};
    Ascent flight(r);
    flight.launch();
    flight.advance(75s); // 4x
    const auto t=flight.attitude.torque;
    const double limit=.025*r.stageThrust(1)*r.height(1);
    check(flight.stage()==2 && flight.done() && !flight.success() &&
          std::string_view(flight.reason).starts_with("Spin") &&
          flight.angularRate()<=4*180/std::numbers::pi &&
          std::abs(t.y)<=limit && std::abs(t.z)<=limit && std::isfinite(flight.speed()),
          "Unbalanced upper stage escaped the torque or spin limit");
}
}

int main() {
    std::cout << std::setprecision(12);
    boosters();
    fins();
    lossOfControl();
}
