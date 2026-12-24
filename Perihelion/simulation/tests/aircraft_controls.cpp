#include "aircraft.hpp"
#include "atmosphere.hpp"
#include <iostream>

namespace {
using namespace solar;
using namespace std::chrono_literals;
constexpr auto tick=8333334ns;
constexpr double rad=std::numbers::pi/180.;

void check(bool valid,const char* why) {
    if (!valid) throw std::runtime_error(why);
}
PlaneFlight flight(double v=75,double pitch=0) {
    PlaneFlight f;
    f.automatic=false;
    f.throttle=0;
    f.phase=PlaneFlight::Phase::flying;
    f.y=250; f.vx=v;
    f.pitch=f.pitchTarget=pitch;
    return f;
}
std::string save(const PlaneFlight& f) {
    StateWriter out;
    aircraftState::write(out,f);
    return out.bytes;
}
PlaneFlight resume(const std::string& bytes) {
    StateReader r{bytes};
    auto f=aircraftState::readFlight(r);
    r.finish();
    check(save(f)==bytes,"Control checkpoint mismatch");
    return f;
}

void controls() {
    auto manual=flight();
    manual.adjust(0,30,50);
    manual.setFlaps(30);
    manual.rudder(90);
    manual.advance(tick);
    const auto& u=manual.deflection;
    check(u.elevator>0 && u.elevator<=80./120 && u.aileron>0 && u.aileron<=110./120 &&
          u.rudder==90./120 && manual.rudderTarget==25 && u.flap==10./120,
          "One-step actuator travel");
    manual.advance(185ms);
    auto imported=resume(save(manual));
    check(imported.paused && imported.deflection==manual.deflection &&
          imported.stress==manual.stress,"Paused partial servo travel");
    imported.paused=false;
    imported.advance(147ms);
    imported.advance(153ms);
    manual.advance(300ms);
    check(save(imported)==save(manual),"Different callbacks changed servo motion");
    manual.setAutopilot(true);
    check(manual.rudderTarget==0,"Autopilot inherited pilot yaw bias");

    PlaneFlight guided;
    guided.setFlaps(15);
    guided.launch();
    guided.advance(1500ms);
    check(std::abs(guided.deflection.flap-15)<1e-10,"Flap transit time");
    guided.advance(30s);
    check(!guided.done() && guided.y>50 && !guided.stress.failed(),"Guided flaps takeoff");
    guided.setFlaps(0);
    guided.advance(2s);
    check(guided.deflection.flap==0 && !guided.done(),"Flap retraction");

    auto stock=flight(),pitch=stock,roll=stock,yaw=stock,flaps=stock;
    pitch.deflection.elevator=10;
    roll.deflection.aileron=10;
    yaw.deflection.rudder=10;
    flaps.deflection.flap=15;
    for (auto* f:{&stock,&pitch,&roll,&yaw,&flaps}) f->advance(tick);
    check(pitch.pitchRate>stock.pitchRate && pitch.lift<stock.lift,"Elevator force and pitch");
    // Two outboard increments of opposite sign at ±0.38 span.
    const double rollMoment=atmosphere::pressure(250,75)*24*.25*(10*rad)*.38*12;
    check(std::abs(roll.moment.x-rollMoment)<1e-8 && roll.rollRate>0,"Aileron couple");
    check(stock.loadResponse[0]==stock.loadResponse[1] &&
          roll.loadResponse[0]<stock.loadResponse[0] && roll.loadResponse[1]>stock.loadResponse[1],
          "Aileron loading crossed wing roots");
    check(yaw.yawRate>0 && yaw.vz<0,"Tail side force and rudder yaw");
    check(flaps.lift>stock.lift && flaps.drag>stock.drag && flaps.moment.z<stock.moment.z,
          "Flap lift, drag and pitching moment");
    std::cout << "Aileron roll moment " << roll.moment.x << " N m, error "
              << roll.moment.x-rollMoment << " N m\n";
}

void stability() {
    Aircraft d;
    const auto base=analyze(d,1,75,0,{});
    d.wingStation=.55;
    const auto moved=analyze(d,1,75,0,{});
    check(base.slope<0 && moved.slope>0,"Measured static stability after moving wing");
    Deflection held{8,5,-4,15};
    const auto test=analyze(d,.75,75,5,held);
    const auto slope=[&](double halfWidth) {
        return (analyze(d,.75,75,halfWidth,held).moment-analyze(d,.75,75,-halfWidth,held).moment)/
               (2*halfWidth*rad);
    };
    const double coarse=std::abs(slope(.1)-test.slope),fine=std::abs(slope(.05)-test.slope);
    check(fine<coarse*.3 && fine<std::abs(test.slope)*1.e-5,"Fixed-control pitch derivative");
    auto f=flight(75,5);
    f.design=d;
    f.throttle=1;
    f.y=250; // keep the extended gear clear of the runway
    // Recover the static sea-level case, accounting for the midstep fuel draw.
    f.vx=75*std::sqrt(atmosphere::seaLevel/atmosphere::density(f.y));
    f.fuel=d.capacity()*.75+.5*d.thrust()*jets[0].fuelRate/f.hz;
    f.deflection=held;
    f.advance(tick);
    // The rig uses the 60 mm resting compression. In flight the wheels
    // hang lower, moving both the CG and the gear drag application point.
    const auto gear=landingGears[d.gear];
    const double mass=d.dryMass()+.75*d.capacity();
    const double drop=.06*gear.mass/mass;
    const double axial=f.thrust+f.lift*std::sin(5*rad)-f.drag*std::cos(5*rad);
    const double gearForce=-gear.dragArea*atmosphere::pressure(0,75)*std::cos(5*rad);
    double bench=f.moment.z+drop*axial-.06*gearForce;
    // Recover the external torque from angular impulse on the initially
    // stationary fuel. Both wing tanks have identical midpoint mass.
    const double cgY=centers(d,.75).mass.y-drop;
    for (size_t i=0;i<f.tanks.size();++i) {
        const double arm=f.tankPosition(i).y-cgY;
        bench-=f.hz*.375*d.capacity()*arm*f.slosh.velocity(i).x;
    }
    check(!f.onWheels() && std::abs(bench-test.moment)<1.e-7,"Flight and static load evaluation diverged");
    std::cout << "Stock and forward derivatives " << base.slope << ", " << moved.slope
              << " N m/rad, held-control errors at 0.1 and 0.05 deg "
              << coarse << ", " << fine << " N m/rad\n";
}

void overload() {
    // At 12 degrees the nonlinear wing now unloads enough for the tail
    // to become critical. Stay inside the exactly linear interval for the
    // independent bending calculation and test the tail separately.
    const auto tail=analyze(Aircraft{},1,110,12,{}).stress;
    check(tail.member==Member::tail && tail.failed(),"Nonlinear wing / tail load sharing");
    const auto low=analyze(Aircraft{},1,75,7,{}),high=analyze(Aircraft{},1,120,7,{});
    check(low.stress.member==Member::wing && !low.stress.failed() &&
          high.stress.member==Member::wing && high.stress.failed(),"Root load threshold");
    // One half-wing carries half the total, acting at the centroid of its
    // tapered area, with the lift normal projected onto the local vertical.
    const double arm=6*(1+2*.38)/(3*(1+.38));
    const double root=.5*atmosphere::pressure(0,120)*24*(.21+4.9*7*rad)*std::cos(7*rad)*arm;
    check(std::abs(high.stress.ratio-root/205000)<1.e-12,"Root bending analytical load");
    // The dynamic test starts in horizontal flow 250 m above the runway.
    // Pitch then evolves freely. A brief static overload should unload.
    auto mild=flight(120,7);
    double peak=0;
    for (int i=0;i<mild.hz;++i) {
        mild.advance(tick);
        peak=std::max(peak,mild.stress.ratio);
    }
    check(!mild.done() && peak>.5 && mild.stress.ratio<peak,"Wing did not ride out a pulse");
    // Stronger sustained demand crosses the threshold after several ticks.
    auto f=flight(145,7);
    f.advance(50ms);
    check(!f.done() && f.stress.ratio>0 && f.loadResponse[0]>0 && f.loadResponse[1]>0,
          "Wing response did not build independently");
    auto copy=resume(save(f));
    copy.paused=false;
    copy.advance(200ms);
    f.advance(200ms);
    check(f.stress.member==Member::wing && f.stress.failed() && f.phase==PlaneFlight::Phase::crashed &&
          f.y>0 && f.strike==PlaneFlight::Strike::none && save(copy)==save(f),
          "Delayed wing failure changed on resume");
    auto extreme=flight(160,7);
    extreme.advance(tick);
    check(extreme.done() && extreme.stress.failed(),"Gross overload did not rupture immediately");
    std::cout<<"Transient wing peak "<<peak<<", after 1 s "<<mild.stress.ratio
             <<", 145 m/s failure "<<f.seconds()<<" s, 160 m/s "<<extreme.seconds()<<" s\n";
    auto recovered=resume(save(f));
    recovered.advance(1s);
    check(save(recovered)==save(f),"Failed airframe continued flying");
    Aircraft extended;
    extended.parts.push_back({PartKind::wing,0,.7,0,5.,1});
    const auto mount=analyze(extended,1,75,10,{}).stress;
    check(mount.member==Member::mount && mount.group==0 && mount.copy==0 &&
          mount.failed(),"Long boom root failure");
    std::cout << "Wing root at 120 m/s " << root << " N m, ratios (75/120 m/s) "
              << low.stress.ratio << ", " << high.stress.ratio << '\n';
}
}
int main() {
    controls();
    stability();
    overload();
}
