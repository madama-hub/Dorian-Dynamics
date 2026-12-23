#include "rocket.hpp"
#include "attitude.hpp"

#include <algorithm>
#include <cmath>

namespace solar {
bool Stage::valid() const {
    return engine>=0 && engine<int(solar::engines.size()) && engines>=1 && engines<=5 &&
           tank>=0 && tank<int(solar::tanks.size()) && tanks>=1 && tanks<=5;
}

double Stage::dryMass() const {
    return valid() ? engines*solar::engines[engine].mass+tanks*solar::tanks[tank].dryMass : 0;
}
double Stage::capacity() const { return valid() ? tanks*solar::tanks[tank].capacity : 0; }
double Stage::thrust() const { return valid() ? engines*solar::engines[engine].thrust : 0; }
double Stage::exhaustSpeed() const { return valid() ? solar::engines[engine].exhaustSpeed : 0; }
double Stage::height() const { return valid() ? 3.+tanks*solar::tanks[tank].height+.8 : 0; }

namespace {
using perihelion::Vec3;
using rotation::cross;
constexpr double pi=std::numbers::pi;
constexpr double rootChord=4.4, tipChord=1.72, span=2.9;
constexpr double panelArea=.5*(rootChord+tipChord)*span;

double profileArea(PartKind kind) {
    return kind==PartKind::fin?.08:kind==PartKind::booster?1.15:1.;
}

// Parallel-axis term m (r² 1 - r rᵀ), with signed off-diagonal entries.
void shift(RocketBody& b,double m,Vec3 p) {
    const auto [x,y,z]=p;
    b.diagonal=b.diagonal+m*Vec3{y*y+z*z,x*x+z*z,x*x+y*y};
    b.offDiagonal=b.offDiagonal-m*Vec3{x*y,x*z,y*z};
}

void cylinder(RocketBody& b,double m,Vec3 p,double radius,double height) {
    b.mass+=m;
    b.center=b.center+m*p;
    const double transverse=m*(3*radius*radius+height*height)/12;
    b.diagonal=b.diagonal+Vec3{.5*m*radius*radius,transverse,transverse};
    shift(b,m,p);
}

struct StageBudget {
    double dry=0,capacity=0,thrust=0,exhaust=0;
};

StageBudget budget(const Rocket& rocket,int index) {
    if (index<0 || index>=int(rocket.stages.size())) return {};
    const auto& core=rocket.stages[index];
    StageBudget b{core.dryMass(),core.capacity(),core.thrust(),core.exhaustSpeed()};
    double extraThrust=0;
    for (const auto& a:rocket.parts) if (a.stage==index) {
        b.dry+=a.copies*(partMass(a.kind)-partFuel(a.kind));
        b.capacity+=a.copies*partFuel(a.kind);
        extraThrust+=a.copies*partThrust(a.kind);
    }
    // All engines throttle together and draw from a common stage pool.
    // Effective exhaust speed is total force divided by total mass flow.
    if (extraThrust>0 && b.exhaust>0) {
        const double flow=b.thrust/b.exhaust+extraThrust/2850.;
        b.thrust+=extraThrust;
        b.exhaust=b.thrust/flow;
    }
    return b;
}
}

double Rocket::stageDryMass(int index) const { return budget(*this,index).dry; }
double Rocket::stageCapacity(int index) const { return budget(*this,index).capacity; }
double Rocket::stageThrust(int index) const { return budget(*this,index).thrust; }
double Rocket::stageExhaustSpeed(int index) const { return budget(*this,index).exhaust; }

double Rocket::dragArea(int active) const {
    // Approximate Cd A in m². Ignore aerodynamic shadowing between mounts.
    double area=9.;
    for (const auto& a:parts) if (a.stage>=active) {
        area+=a.copies*profileArea(a.kind);
    }
    return area;
}

bool Rocket::valid() const {
    return module>=0 && module<int(modules.size()) && !stages.empty() && stages.size()<=4 && payload>=500 && payload<=10000 &&
        std::fmod(payload,500.)==0 && validAttachments(parts,int(stages.size())) &&
        std::all_of(stages.begin(),stages.end(),[](const Stage& s){ return s.valid(); });
}

double Rocket::mass(int active) const {
    if (active<0 || active>int(stages.size()) || !valid()) return 0;
    double kg=payload+modules[module].addedMass;
    for (int i=active;i<int(stages.size());++i) {
        const auto b=budget(*this,i);
        kg+=b.dry+b.capacity;
    }
    return kg;
}

double Rocket::fuel(int active) const {
    if (active<0 || active>=int(stages.size()) || !valid()) return 0;
    double kg=0;
    for (int i=active;i<int(stages.size());++i) kg+=stageCapacity(i);
    return kg;
}

double Rocket::twr(int active) const {
    const double kg=mass(active);
    return kg>0 && active<int(stages.size()) ? stageThrust(active)/(kg*9.81) : 0;
}

double Rocket::stageDeltaV(int index) const {
    const double wet=mass(index);
    if (!wet || index>=int(stages.size())) return 0;
    const auto b=budget(*this,index);
    // The dry stage is still attached at burnout. Its mass drops only when
    // computing the next stage's initial mass.
    return b.exhaust*std::log(wet/(wet-b.capacity));
}

double Rocket::deltaV(int active) const {
    if (active<0 || !valid()) return 0;
    double total=0;
    for (int i=active;i<int(stages.size());++i) total+=stageDeltaV(i);
    return total;
}

double Rocket::height(int active) const {
    if (active<0 || active>int(stages.size()) || !valid()) return 0;
    double meters=modules[module].height;
    for (int i=active;i<int(stages.size());++i) meters+=stages[i].height();
    return meters;
}

RocketBody Rocket::body(int active,double activeFill) const {
    RocketBody b;
    if (!valid() || active<0 || active>=int(stages.size()) || !std::isfinite(activeFill)) return b;
    activeFill=std::clamp(activeFill,0.,1.);
    std::array<double,4> base{};
    double top=0;
    // The core engine cluster, each tank and the payload are uniform solid
    // cylinders. Fuel drains uniformly within each tank of the active stage.
    for (int i=active;i<int(stages.size());++i) {
        base[i]=top;
        const auto& s=stages[i];
        const auto& tank=tanks[s.tank];
        const double kg=tank.dryMass+(i==active?activeFill:1.)*tank.capacity;
        cylinder(b,s.engines*engines[s.engine].mass,{top+1.5,0,0},2.2,3);
        for (int j=0;j<s.tanks;++j)
            cylinder(b,kg,{top+3+(j+.5)*tank.height,0,0},2.2,tank.height);
        top+=s.height();
    }
    cylinder(b,payload+modules[module].addedMass,{top+.5*modules[module].height,0,0},
             2.2,modules[module].height);
    b.surfaces.push_back({(1/b.mass)*b.center,9.});
    // The symmetric engine cluster acts through the origin at the base.
    b.power=stages[active].thrust();
    for (const auto& a:parts) if (a.stage>=active) {
        const bool fin=a.kind==PartKind::fin, booster=a.kind==PartKind::booster;
        const double h=stages[a.stage].height();
        const double length=std::min(h,fin?rootChord:booster?8.2:6.6);
        const double foot=base[a.stage]+std::clamp(a.station*h-.5*length,0.,h-length);
        const double massPerCopy=partMass(a.kind)-(a.stage==active?(1-activeFill)*partFuel(a.kind):0.);
        for (int j=0;j<a.copies;++j) {
            const double angle=a.angle+2*pi*j/a.copies;
            // Same clamp, ray and nozzle offset as attached.cpp, expressed
            // in the body frame {mesh.y, mesh.x, -mesh.z}.
            const Vec3 out{0,std::sin(angle),-std::cos(angle)};
            const Vec3 root=Vec3{foot+.5*length,0,0}+(2.2+a.offset)*out;
            if (fin) {
                // Chord-weighted mean span station for a tapered trapezoid.
                // Use the blade centroid for mass and quarter chord for force.
                constexpr double u=(rootChord+2*tipChord)/(3*(rootChord+tipChord));
                constexpr double chord=rootChord+(tipChord-rootChord)*u;
                const Vec3 centroid=root+Vec3{-1.04*u,0,0}+(span*u)*out;
                const Vec3 cp=centroid+Vec3{.25*chord,0,0};
                cylinder(b,massPerCopy,centroid,0,0);
                b.surfaces.push_back({cp,profileArea(a.kind),cross({1,0,0},out)});
                b.finCenter=b.finCenter+panelArea*cp;
                b.finArea+=panelArea;
            } else {
                const Vec3 point=root+1.17*out;
                cylinder(b,massPerCopy,point,booster?.98:1.,length);
                b.surfaces.push_back({point,profileArea(a.kind)});
                if (booster && a.stage==active) {
                    const double force=partThrust(a.kind);
                    b.thrustPoint=b.thrustPoint+force*(point-Vec3{.5*length,0,0});
                    b.power+=force;
                }
            }
        }
    }
    b.center=(1/b.mass)*b.center;
    shift(b,-b.mass,b.center);
    b.thrustPoint=(1/b.power)*b.thrustPoint;
    if (b.finArea>0) b.finCenter=(1/b.finArea)*b.finCenter;
    return b;
}

Centers centers(const Rocket& rocket,int active,double activeFill) {
    const auto body=rocket.body(active,activeFill);
    const auto mesh=[](Vec3 p) { return Vec3{p.y,p.x,-p.z}; };
    return {mesh(body.center),mesh(body.thrustPoint),mesh(body.finCenter),body.power,body.finArea>0};
}

Vec3 RocketBody::momentum(Vec3 w) const {
    const auto [xx,yy,zz]=diagonal;
    const auto [xy,xz,yz]=offDiagonal;
    return {xx*w.x+xy*w.y+xz*w.z,xy*w.x+yy*w.y+yz*w.z,xz*w.x+yz*w.y+zz*w.z};
}

Vec3 RocketBody::acceleration(Vec3 torque,Vec3 omega) const {
    // Euler's equation with the full symmetric inertia tensor. Solve the
    // positive-definite system by elimination, retaining products of inertia.
    auto [x,y,z]=torque-cross(omega,momentum(omega));
    const auto [xx,yy,zz]=diagonal;
    const auto [xy,xz,yz]=offDiagonal;
    const double d=yy-xy*xy/xx,e=yz-xz*xy/xx;
    y-=xy*x/xx;
    z=(z-xz*x/xx-e*y/d)/(zz-xz*xz/xx-e*e/d);
    y=(y-e*z)/d;
    x=(x-xy*y-xz*z)/xx;
    return {x,y,z};
}

RocketLoads RocketBody::loads(double thrust,double density,Vec3 airVelocity,Vec3 omega) const {
    RocketLoads result;
    // All engines are parallel and throttle together. This weighted nozzle
    // center gives precisely the sum of their individual moments.
    result.thrustMoment=cross(thrustPoint-center,{thrust,0,0});
    if (!(density>0)) return result;
    for (const auto& s:surfaces) {
        const auto arm=s.point-center;
        const auto v=airVelocity+cross(omega,arm);
        Vec3 force=(-.5*density*s.dragArea*norm(v))*v;
        if (s.normal!=Vec3{}) {
            // Thin plate normal force Cn = 2 sin(alpha), based on the
            // section flow. The resulting force opposes the normal motion.
            const double normal=v.y*s.normal.y+v.z*s.normal.z;
            force=force-(density*panelArea*std::hypot(v.x,normal)*normal)*s.normal;
        }
        result.aeroForce=result.aeroForce+force;
        result.aeroMoment=result.aeroMoment+cross(arm,force);
    }
    return result;
}
} // namespace solar
