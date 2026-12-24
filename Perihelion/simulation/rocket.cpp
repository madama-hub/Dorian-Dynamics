#include "rocket.hpp"
#include "attitude.hpp"
#include "atmosphere.hpp"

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

// Toy pressure thrust F = F_sl + A_exit (p_sl - p), with exit area
// chosen for a 2% vacuum gain. Shared factor preserves the rated mass
// flow and the core/booster thrust split at all ambient pressures.
double pressureFactor(double pressure) {
    return 1.+.02*(1-std::clamp(pressure/atmosphere::seaPressure,0.,1.));
}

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
double Rocket::stageThrust(int index,double pressure) const { return budget(*this,index).thrust*pressureFactor(pressure); }
double Rocket::stageExhaustSpeed(int index,double pressure) const { return budget(*this,index).exhaust*pressureFactor(pressure); }

double Rocket::dragArea(int active) const {
    // Approximate Cd A in m². Ignore aerodynamic shadowing between mounts.
    double area=9.;
    for (const auto& a:parts) if (a.stage>=active) {
        area+=a.copies*profileArea(a.kind);
    }
    return area;
}

bool Rocket::valid() const {
    return module>=0 && module<int(modules.size()) && (module!=stationModule || payload==stationPayload) &&
        !stages.empty() && stages.size()<=4 && payload>=500 && payload<=10000 &&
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

RocketBody Rocket::body(int active,double activeFill,double payloadUsed,const Slosh& slosh,
                        const TankLayout* layout) const {
    RocketBody b;
    if (!valid() || active<0 || active>=int(stages.size()) || !std::isfinite(activeFill) ||
        !(payloadUsed>=0 && payloadUsed<payload)) return b;
    activeFill=std::clamp(activeFill,0.,1.);
    const double radialCapacity=layout?stageCapacity(active)-stages[active].capacity():0.;
    const double sideFill=radialCapacity>0?std::clamp(layout->radial/radialCapacity,0.,1.):activeFill;
    std::array<double,4> base{};
    double top=0;
    // The feed manifold draws from core and radial banks in proportion to
    // installed capacity. Within the core the forward tanks drain first.
    // Axial settling sets each column's length. Its lateral mode moves the
    // liquid centroid independently of the fixed shell and drag surfaces.
    Vec3 displacementMoment{};
    auto liquid=[&](int i,int j,int group,int copy,double capacity,double fill,
                    Vec3 shell,double radius,double height) {
        const auto index=b.propellant.size();
        const bool mobile=fill>0 && fill<1;
        const auto offset=mobile?slosh.offset(index):Vec3{};
        const auto velocity=mobile?slosh.velocity(index):Vec3{};
        const auto center=shell-Vec3{.5*(1-fill)*height,0,0}+offset;
        const double fuel=fill*capacity;
        b.propellant.push_back({i,j,group,copy,fuel,capacity,center,radius,height,offset,velocity,
                                group<0?-1:int(b.surfaces.size())});
        displacementMoment=displacementMoment+fuel*offset;
        cylinder(b,fuel,center,radius,fill*height);
        return center;
    };
    for (int i=active;i<int(stages.size());++i) {
        base[i]=top;
        const auto& s=stages[i];
        const auto& tank=tanks[s.tank];
        cylinder(b,s.engines*engines[s.engine].mass,{top+1.5,0,0},2.2,3);
        for (int j=0;j<s.tanks;++j) {
            const Vec3 shell{top+3+(j+.5)*tank.height,0,0};
            double fill=i==active?std::clamp(s.tanks*activeFill-j,0.,1.):1.;
            if (layout && i==active) fill=std::clamp(j==0?layout->aft/tank.capacity:
                                                       layout->forward/tank.capacity-(j-1),0.,1.);
            cylinder(b,tank.dryMass,shell,2.2,tank.height);
            liquid(i,j,-1,0,tank.capacity,fill,shell,2.2,tank.height);
        }
        top+=s.height();
    }
    cylinder(b,payload+modules[module].addedMass-payloadUsed,{top+.5*modules[module].height,0,0},
             2.2,modules[module].height);
    b.surfaces.push_back({(1/b.mass)*(b.center-displacementMoment),9.});
    // The symmetric engine cluster acts through the origin at the base.
    b.power=b.corePower=stages[active].thrust();
    for (int group=0;group<int(parts.size());++group) {
        const auto& a=parts[group];
        if (a.stage<active) continue;
        const bool fin=a.kind==PartKind::fin, booster=a.kind==PartKind::booster;
        const double h=stages[a.stage].height();
        const double length=std::min(h,fin?rootChord:booster?8.2:6.6);
        const double foot=base[a.stage]+std::clamp(a.station*h-.5*length,0.,h-length);
        const double massPerCopy=partMass(a.kind)-(a.stage==active?(1-sideFill)*partFuel(a.kind):0.);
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
                b.surfaces.push_back({cp,profileArea(a.kind),cross({1,0,0},out),{},centroid});
                b.finCenter=b.finCenter+panelArea*cp;
                b.finArea+=panelArea;
            } else {
                const Vec3 point=root+1.17*out;
                const double capacity=partFuel(a.kind),radius=booster?.98:1.;
                const double fill=a.stage==active?sideFill:1.;
                const auto fluid=liquid(a.stage,-1,group,j,capacity,fill,point,radius,length);
                cylinder(b,partMass(a.kind)-capacity,point,radius,length);
                const auto centroid=point+(fill*capacity/massPerCopy)*(fluid-point);
                b.surfaces.push_back({point,profileArea(a.kind),{},{},centroid});
                if (booster && a.stage==active) {
                    const double force=partThrust(a.kind);
                    b.surfaces.back().rated=force;
                    b.thrustPoint=b.thrustPoint+force*(point-Vec3{.5*length,0,0});
                    b.power+=force;
                }
            }
            auto& surface=b.surfaces.back();
            surface.joint=Vec3{base[a.stage]+std::clamp(a.station*h,2.25,h-.18),0,0}+2.2*out;
            surface.group=group;
            surface.copy=j;
            surface.kg=massPerCopy;
        }
    }
    b.center=(1/b.mass)*b.center;
    shift(b,-b.mass,b.center);
    for (const auto& t:b.propellant)
        b.liquidMomentum=b.liquidMomentum+t.fuel*cross(t.center-b.center,t.velocity);
    b.thrustPoint=(1/b.power)*b.thrustPoint;
    if (b.finArea>0) b.finCenter=(1/b.finArea)*b.finCenter;
    return b;
}

bool RocketBody::advanceSlosh(Slosh& slosh,double dt,Vec3 specific,Vec3 omega,Vec3 alpha) {
    // Freeze the common vehicle acceleration for this substep. Each tank
    // sees its own Euler, centripetal and Coriolis terms in body coordinates.
    slosh.resize(propellant.size());
    Vec3 firstMoment{};
    bool moved=false;
    for (std::size_t i=0;i<propellant.size();++i) {
        auto& t=propellant[i];
        const auto r=t.center-center;
        const auto local=specific+cross(alpha,r)+cross(omega,cross(omega,r)+2.*t.velocity);
        slosh.advance(i,dt,t.fuel/t.capacity,t.radius,t.length,local);
        const auto& cell=slosh.cells[i];
        if (cell.offset==t.offset && cell.velocity==t.velocity) continue;
        moved=true;
        const auto delta=cell.offset-t.offset;
        // Remove the previous parallel-axis contribution, then add the
        // displaced one about the same reference point. Update CM last.
        shift(*this,-t.fuel,r);
        shift(*this,t.fuel,r+delta);
        firstMoment=firstMoment+t.fuel*delta;
        if (t.surface>=0) {
            auto& s=surfaces[t.surface];
            s.centroid=s.centroid+(t.fuel/s.kg)*delta;
        }
        t.center=t.center+delta;
        t.offset=cell.offset;
        t.velocity=cell.velocity;
    }
    if (!moved) return false;
    const auto displacement=(1/mass)*firstMoment;
    center=center+displacement;
    shift(*this,-mass,displacement);
    liquidMomentum={};
    for (const auto& t:propellant)
        liquidMomentum=liquidMomentum+t.fuel*cross(t.center-center,t.velocity);
    return true;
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

RocketLoads RocketBody::loads(double thrust,double density,Vec3 airVelocity,Vec3 omega,
                              Deflection deflection,double dragFactor,Reactions* details) const {
    RocketLoads result;
    if (!(power>0 && mass>0)) return result;
    const double throttle=thrust/power;
    const double degrees=std::hypot(deflection.gimbalY,deflection.gimbalZ);
    const double theta=std::min(degrees,gimbalLimit)*pi/180.;
    const double scale=degrees>0?std::sin(theta)/degrees:0.;
    // Start with all nozzles straight and replace just the core engines'
    // contribution. The thrust line passes through the pivot when tilted.
    const auto correction=(corePower*throttle)*Vec3{std::cos(theta)-1,
        scale*deflection.gimbalY,scale*deflection.gimbalZ};
    result.thrustForce=Vec3{thrust,0,0}+correction;
    result.thrustMoment=cross(thrustPoint-center,{thrust,0,0});
    result.thrustMoment=result.thrustMoment+cross(Vec3{pivot,0,0}-center,correction);
    auto consider=[&](Member member,double ratio,int group=-1,int copy=0) {
        if (ratio>result.stress.ratio) result.stress={member,ratio,group,copy};
    };
    // Fictional allowable loads. Gimbal frame carries lateral force and
    // stage skin carries profile drag. Evaluate the mounts separately.
    const double gimbal=std::hypot(correction.y,correction.z)/(.14*corePower);
    if (details) details->gimbal=gimbal;
    consider(Member::engine,gimbal);
    auto aerodynamic=[&](const Surface& s) {
        if (!(density>0)) return Vec3{};
        const auto arm=s.point-center;
        const auto v=airVelocity+cross(omega,arm);
        Vec3 force=(-.5*density*s.dragArea*dragFactor*norm(v))*v;
        if (s.normal!=Vec3{}) {
            // Thin plate normal force Cn = 2 sin(alpha), based on the
            // section flow. The resulting force opposes the normal motion.
            const double normal=v.y*s.normal.y+v.z*s.normal.z;
            force=force-(density*panelArea*std::hypot(v.x,normal)*normal)*s.normal;
        }
        return force;
    };
    for (size_t i=0;i<surfaces.size();++i) {
        const auto& s=surfaces[i];
        const auto force=aerodynamic(s);
        const double ratio=s.group<0?norm(force)/1.8e6:0.;
        if (details) details->surfaces.at(i)={force,ratio};
        result.aeroForce=result.aeroForce+force;
        result.aeroMoment=result.aeroMoment+cross(s.point-center,force);
        if (s.group<0) consider(Member::stage,ratio);
    }
    // Quasi-static joint reactions. Gravity acts equally on the vehicle and
    // each component, so use only the vehicle's specific acceleration here.
    const Vec3 acceleration=(1/mass)*(result.thrustForce+result.aeroForce);
    for (size_t i=0;i<surfaces.size();++i) {
        const auto& s=surfaces[i];
        if (s.group<0) continue;
        const Vec3 ownThrust{throttle*s.rated,0,0};
        const auto aero=details?details->surfaces[i].aero:aerodynamic(s);
        const auto inertial=ownThrust-s.kg*acceleration;
        const auto moment=cross(s.point-s.joint,aero)+cross(s.centroid-s.joint,inertial);
        const bool fin=s.normal!=Vec3{};
        const auto ratio=structure::mountLoad(norm(aero+inertial),norm(moment),
                                              fin?250000.:2.4e6,fin?420000.:5.5e6);
        if (details) details->surfaces[i].ratio=ratio;
        consider(fin?Member::fin:Member::mount,ratio,s.group,s.copy);
    }
    return result;
}

Stability analyze(const Rocket& rocket,int active,double fill,double speed,double alphaDeg,Deflection d) {
    const auto b=rocket.body(active,fill);
    if (!b.power || !std::isfinite(speed) || !std::isfinite(alphaDeg) || speed<0) return {};
    // Positive incidence is a nose-up rotation about +Z. In body coordinates
    // the same inertial velocity then has a negative +Y component.
    const auto sample=[&](double angle) {
        return b.loads(b.power,atmosphere::seaLevel,speed*Vec3{std::cos(angle),-std::sin(angle),0},{},d,
                       atmosphere::dragFactor(speed/atmosphere::sample(0).soundSpeed));
    };
    const auto selected=sample(alphaDeg*pi/180.);
    constexpr double h=1e-5; // radians, controls held fixed
    // Thrust torque is independent of incidence and cancels analytically.
    const double slope=(sample(h).aeroMoment.z-sample(-h).aeroMoment.z)/(2*h);
    return {slope,selected.thrustMoment.z+selected.aeroMoment.z,selected.stress};
}
} // namespace solar
