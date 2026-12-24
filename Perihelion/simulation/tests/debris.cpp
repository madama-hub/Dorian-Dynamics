#include "ascent.hpp"
#include "earth.hpp"

#include <iostream>
#include <stdexcept>

namespace {
using namespace solar;
using V=perihelion::Vec3;
constexpr double dt=1./Ascent::hz;

void check(bool valid,const char* why) {
    if (!valid) throw std::runtime_error(why);
}

std::string bytes(const DebrisField& d) {
    StateWriter w;
    d.write(w);
    return w.bytes;
}

void replay(DebrisField d,const Ascent& a) {
    for (int i=0;i<27;++i) d.advance(dt,a);
    const auto file=bytes(d);
    StateReader r{file};
    DebrisField loaded;
    loaded.read(r,a.design);
    r.finish();
    for (int i=0;i<180;++i) {
        d.advance(dt,a);
        loaded.advance(dt,a);
    }
    check(bytes(loaded)==bytes(d),"Debris diverged after restore");
    StateReader truncated{std::string_view(file).substr(0,file.size()-1)};
    try { loaded.read(truncated,a.design); }
    catch (const std::invalid_argument&) {
        check(bytes(loaded)==bytes(d),"Failed decode changed existing field");
        return;
    }
    throw std::runtime_error("Truncated debris state accepted");
}

void separation() {
    Ascent a;
    a.launch();
    a.state={{earthRadius+14000,0,0},{-180,0,0}};
    a.terrain=[](V){return 123.;};
    const auto initial=a.state;
    const auto mass=a.mass();
    check(a.separate() && a.debris.pieces.size()==1,"Early separation");
    const auto& p=a.debris.pieces.front();
    check(a.state.position==initial.position && p.mass+a.mass()==mass,"Release mass and position");
    const auto error=norm(mass*initial.velocity-a.mass()*a.state.velocity-p.mass*p.state.velocity);
    check(error<1e-6 && std::abs(norm(p.state.velocity-a.state.velocity)-DebrisField::separationSpeed)<1e-10,
          "Release momentum or relative speed");
    a.debris.advance(dt,a);
    check(a.debris.elapsed==0,"Normal flight time counted twice");
    a.abort();
    a.debris.advance(dt,a);
    check(a.debris.elapsed==dt && !a.debris.broken(),"Spent stage clock did not continue after abort");
    replay(a.debris,a);
    for (int i=0;i<8000 && !p.landed;++i) a.debris.advance(dt,a);
    // A tilted barrel touches by its rim. Resolve the Earth center in
    // body axes and compute the minimum radial distance independently.
    const auto center=p.orientation.conjugate().rotate(p.state.position);
    const auto height=std::hypot(std::min(std::abs(center.x-p.aft),
        std::abs(center.x+p.length-p.aft)),std::hypot(center.y,center.z)-p.radius)-earthRadius;
    check(p.landed && !a.debris.moving() && p.speed()==0 && p.impactSpeed>0 &&
          std::abs(height-123)<1e-5,"Inclined terrain contact");
    const auto frozen=bytes(a.debris);
    a.debris.advance(dt,a);
    check(bytes(a.debris)==frozen,"Stopped stage drifted");
    std::cout << "Staging momentum residual " << error << " kg m/s, contact " << height
              << " m, impact " << p.impactSpeed << " m/s\n";
}

void breakup(Stress failure) {
    Rocket r;
    r.parts={{PartKind::fin,0,.4,0,0,2}};
    Ascent a(r);
    a.launch();
    a.state={{earthRadius+4800,0,0},{120,80,40}};
    a.attitude.omega={.01,.04,-.02};
    a.stress=failure;
    a.debris.fracture(a);
    check(a.debris.broken() && a.debris.pieces.size()==2,"Missing physical fragments");
    const auto& core=a.debris.pieces.front();
    const auto& loose=a.debris.pieces.back();
    const auto error=norm(a.mass()*a.state.velocity-core.mass*core.state.velocity-loose.mass*loose.state.velocity);
    check(error<1e-6 && a.mass()==core.mass+loose.mass,"Breakup lost mass or momentum");
    const auto start=core.state;
    a.debris.advance(dt,a);
    check(core.state!=start && loose.state.velocity!=core.state.velocity &&
          a.debris.elapsed==dt,"Stopped at failure sample");
    replay(a.debris,a);
}

void collisions() {
    // At the instant of impact compare a one-dimensional unequal-mass
    // collision against restitution and momentum, independently of drift.
    Fragment a,b;
    a.mass=200.; b.mass=400.;
    a.radius=b.radius=1.; a.length=b.length=2.; a.aft=b.aft=1.;
    a.state={{-1,0,0},{8.,0,0}};
    b.state={{1,0,0},{-1.,0,0}};
    const auto linear=[&]{return a.mass*a.state.velocity+b.mass*b.state.velocity;};
    const auto initial=linear();
    const double mean=initial.x/(a.mass+b.mass),e=DebrisField::restitution;
    check(DebrisField::collide(a,b) && !DebrisField::collide(a,b),"Normal impulse double counted");
    check(std::abs(a.state.velocity.x-(mean-6*e))<1.e-12 &&
          std::abs(b.state.velocity.x-(mean+3*e))<1.e-12,"Incorrect restitution");

    // Offset strike with slip. Compute conserved angular momentum around
    // the local origin, including the body spins in their principal axes.
    a.state={{-.8,-.6,0},{7.,3.,1.}};
    b.state={{.8,.6,0},{-.5,1.,-.3}};
    const auto before=linear();
    auto spin=[](const Fragment& p) {
        return p.orientation.rotate(rotation::product(p.omega,p.mass*V{.5,7./12,7./12}));
    };
    auto angular=[&] {
        return rotation::cross(a.state.position,a.mass*a.state.velocity)+
               rotation::cross(b.state.position,b.mass*b.state.velocity)+spin(a)+spin(b);
    };
    auto energy=[&] {
        const auto square=[](V v){return v.x*v.x+v.y*v.y+v.z*v.z;};
        const auto kinetic=[&](const Fragment& p){
            const auto w=p.orientation.rotate(p.omega),h=spin(p);
            return .5*(p.mass*square(p.state.velocity)+w.x*h.x+w.y*h.y+w.z*h.z);
        };
        return kinetic(a)+kinetic(b);
    };
    const auto L=angular();
    const auto K=energy();
    check(DebrisField::collide(a,b) && norm(a.omega)>.1 &&
          norm(linear()-before)<1.e-9 && norm(angular()-L)<1.e-9 &&
          energy()<K,"Glancing strike violated momentum or kinetic energy");
    std::cout<<"Offset strike residuals "<<norm(linear()-before)<<" kg m/s, "
             <<norm(angular()-L)<<" kg m2/s, dissipated "<<K-energy()<<" J\n";

    // A standard ascent step is long enough for the pieces to pass
    // completely through each other without intermediate collision checks.
    a.omega=b.omega={};
    a.mass=b.mass=100;
    a.state={{earthRadius+300000.,-5.,0.},{0.,100.,0.}};
    b.state={{earthRadius+300000.,5.,0.},{0.,-100.,0.}};
    DebrisField field;
    field.pieces={a,b};
    field.advance(dt,Ascent{});
    const auto& left=field.pieces.front();
    const auto& right=field.pieces.back();
    check(left.state.position.y<right.state.position.y &&
          std::abs(left.state.velocity.y+100*e)<.001 &&
          std::abs(right.state.velocity.y-100*e)<.001,"Fragments tunneled through each other");
}

double circularError(double step) {
    // At 300 km the model is vacuum. Compare against exact equatorial J2
    // motion over a fixed duration without borrowing the orbit solver.
    Ascent a;
    auto& p=a.debris.pieces.emplace_back();
    p.mass=13000;
    p.radius=2;
    p.length=24;
    p.aft=12;
    const double r=earthRadius+300000,rate=std::sqrt(initial[earthIndex].state.mu/(r*r*r)*
        (1+1.5*earth::figure.j2*earthRadius*earthRadius/(r*r)))-earth::omega;
    p.state={{r,0,0},{0,r*rate,0}};
    constexpr double t=1200;
    for (int i=0;i<int(t/step);++i) a.debris.advance(step,a);
    return norm(p.state.position-r*V{std::cos(rate*t),std::sin(rate*t),0});
}
} // namespace

int main() {
    try {
        separation();
        collisions();
        breakup({Member::fin,1.05,0,1});
        breakup({Member::engine,1.05});
        breakup({Member::stage,1.05});
        const auto coarse=circularError(dt),fine=circularError(dt/2);
        std::cout << "1200 s circular error at 8 and 16 Hz: " << coarse << " and " << fine << " m\n";
        check(fine<coarse*.30 && coarse<1.,"Gravity step convergence");
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
