#include "debris.hpp"
#include "ascent.hpp"
#include "earth.hpp"
#include "atmosphere.hpp"

#include <algorithm>
#include <numbers>

namespace solar {
namespace {
using V=perihelion::Vec3;
using Kind=Fragment::Kind;
constexpr V nose{1,0,0};
constexpr double pi=std::numbers::pi;

double dot(V a,V b) { return a.x*b.x+a.y*b.y+a.z*b.z; }

void require(bool ok) {
    if (!ok) throw std::invalid_argument("Invalid rocket debris state.");
}

// A finite cylinder, including both end rims. Sample the terrain below each
// candidate contact in the same inclined Earth frame used for the launcher.
double clearance(const Fragment& p,const Ascent& a) {
    const V axis=p.orientation.rotate(nose);
    double lowest=1e30;
    for (double distance:{-p.aft,p.length-p.aft}) {
        const auto center=p.state.position+distance*axis;
        const auto side=dot(center,axis)*axis-center;
        const auto sideLength=norm(side);
        const auto rim=sideLength>1e-6?center+(p.radius/sideLength)*side:center;
        const double r=norm(rim);
        const auto terrain=a.terrain?a.terrain(launchFrame((1/r)*rim,a.planeDegrees)):0.;
        lowest=std::min(lowest,r-earthRadius-terrain);
    }
    return lowest;
}

// Gravity kick, dissipative drift, gravity kick. Freeze the air sample and
// projected area at the midpoint. For dv/dt = -k |v| v, the exact damping
// factor is 1/(1+k |v0| dt), so a light fin cannot reverse in dense air.
Fragment drift(const Fragment& p,double dt,double plane) {
    Fragment out=p;
    const auto halfKick=(.5*dt)*earth::rotatingAcceleration(p.state.position,p.state.velocity,plane);
    const auto v=p.state.velocity+halfKick;
    const double speed=norm(v);
    const auto air=atmosphere::sample(norm(p.state.position+(.5*dt)*v)-earthRadius);
    const auto half=p.orientation*Quaternion::fromRotation((.5*dt)*p.omega);
    const double axial=speed>0?std::min(1.,std::abs(dot(v,half.rotate(nose)))/speed):0.;
    const double side=std::sqrt(1-axial*axial);
    const double area=.85*pi*p.radius*p.radius*axial+1.05*2*p.radius*p.length*side;
    const double k=.5*air.density*atmosphere::dragFactor(speed/air.soundSpeed)*area/p.mass;
    const double u=dt*k*speed;
    const double scale=u>1e-9?std::log1p(u)/u:1.-.5*u;
    out.state.position=p.state.position+(dt*scale)*v;
    // Coriolis depends on velocity. Predict the end velocity to first
    // order for the second half-kick to retain second-order accuracy.
    const auto damped=(1./(1.+u))*v;
    out.state.velocity=damped+(.5*dt)*earth::rotatingAcceleration(out.state.position,damped+halfKick,plane);
    // Reduced-order tumble. Spin is inherited at release and decays with
    // aerodynamic damping. No random torques or frame-time dependence.
    out.omega=(1./(1.+.45*u))*p.omega;
    out.orientation=(p.orientation*Quaternion::fromRotation((.5*dt)*(p.omega+out.omega))).normalized();
    out.age+=dt;
    return out;
}

void tick(Fragment& p,double dt,const Ascent& a) {
    auto next=drift(p,dt,a.planeDegrees);
    if (next.altitude()<=15000 && clearance(next,a)<=0) {
        double lo=0,hi=dt;
        for (int i=0;i<28;++i) {
            const double mid=.5*(lo+hi);
            const auto trial=drift(p,mid,a.planeDegrees);
            if (clearance(trial,a)>0) lo=mid;
            else { hi=mid; next=trial; }
        }
        next.state.position=next.state.position-
            (clearance(next,a)/norm(next.state.position))*next.state.position;
        next.impactSpeed=next.speed();
        next.state.velocity={};
        next.omega={};
        next.landed=true; // perfectly inelastic first contact
    }
    p=next;
}

Fragment basePiece(const Ascent& a,int stage,Kind kind,double mass,double length,double radius,V origin) {
    Fragment p;
    p.kind=kind;
    p.stage=stage;
    p.mass=mass;
    p.length=length;
    p.radius=radius;
    p.aft=std::clamp(origin.x,0.,length);
    p.origin=origin;
    p.orientation=a.attitude.orientation;
    p.omega=a.attitude.omega;
    p.state={a.state.position+p.orientation.rotate(origin),a.state.velocity};
    return p;
}

V upperCenter(const Ascent& a,int k) {
    const auto& d=a.design;
    return k==int(d.stages.size())?V{.5*modules[d.module].height,0,0}:d.body(k,1,a.rcsUsed()).center;
}
} // namespace

int DebrisField::coreIndex() const {
    for (int i=0;i<int(pieces.size());++i) if (pieces[i].kind==Kind::core) return i;
    return -1;
}

bool DebrisField::moving() const {
    return std::any_of(pieces.begin(),pieces.end(),[](const auto& p){return !p.landed;});
}

void DebrisField::detach(Ascent& a,int k) {
    const auto& d=a.design;
    require(k>=0 && k+1<int(d.stages.size()) && k==a.stage()-1 && !broken());
    const double h=d.stages[k].height(),total=a.mass(),upper=d.mass(k+1)-a.rcsUsed(),spent=total-upper;
    const V upperOrigin=h*nose+upperCenter(a,k+1);
    const V center=(1./spent)*(total*a.body().center-upper*upperOrigin);
    Fragment p=basePiece(a,k,Kind::spent,spent,h,2.2,center);
    // Keep the tracked launch position continuous. The retained upper
    // stack's base is now the interface, so put the old stage beneath it.
    const V axis=p.orientation.rotate(nose);
    p.state.position=p.state.position-h*axis;
    // Equal and opposite spring impulses, J = reduced mass * relative speed.
    // Includes residual propellant when the pilot stages early.
    const V delta=separationSpeed*axis;
    p.state.velocity=a.state.velocity-(upper/total)*delta;
    a.state.velocity=a.state.velocity+(spent/total)*delta;
    pieces.push_back(p);
}

void DebrisField::fracture(Ascent& a) {
    if (broken()) return;
    const int k=a.stage()-1;
    const auto& d=a.design;
    const auto& stage=d.stages[k];
    const auto body=a.body();
    const auto& stress=a.stress;
    Fragment loose;
    V partCenter,release;
    double coreLength=d.height(k);
    if (stress.group>=0) {
        const auto it=std::find_if(body.surfaces.begin(),body.surfaces.end(),[&](const auto& s){
            return s.group==stress.group && s.copy==stress.copy;
        });
        require(it!=body.surfaces.end());
        const auto& part=d.parts[stress.group];
        const bool fin=part.kind==PartKind::fin;
        const double h=d.stages[part.stage].height();
        const double length=std::min(h,fin?4.4:part.kind==PartKind::booster?8.2:6.6);
        partCenter=it->centroid;
        loose=basePiece(a,part.stage,Kind::attachment,it->kg,length,fin?1.12:1.,partCenter);
        loose.group=stress.group;
        loose.copy=stress.copy;
        loose.aft=.5*length;
        const V out{0,partCenter.y,partCenter.z};
        release=(4./norm(out))*out;
    } else if (stress.member==Member::engine) {
        partCenter={1.5,0,0};
        loose=basePiece(a,k,Kind::engines,stage.engines*engines[stage.engine].mass,2.,2.,partCenter);
        release={-3.,0,0};
    } else {
        const auto* part=a.parts.critical();
        const int split=a.joint.failed()?a.criticalJoint():(part && part->usage()>=1.?part->stage:k);
        const V local=upperCenter(a,split+1);
        loose=basePiece(a,split+1,Kind::upper,d.mass(split+1)-a.rcsUsed(),d.height(split+1),2.2,local);
        V tip=a.state.position;
        coreLength=0.;
        for (int i=k;i<=split;++i) {
            const double h=d.stages[i].height();
            coreLength+=h;
            tip=tip+loose.orientation.rotate(h*nose);
            if (i+1==int(d.stages.size())) break;
            const auto& j=a.joints[i];
            const auto tilt=Quaternion::fromRotation({0,-j.yaw,j.pitch});
            loose.orientation=(loose.orientation*tilt).normalized();
            loose.omega=tilt.conjugate().rotate(loose.omega+V{0,-j.yawRate,j.pitchRate});
        }
        partCenter=coreLength*nose+local;
        loose.state.position=tip+loose.orientation.rotate(local);
        release={2.6,.2,0};
    }
    const double total=a.mass(),remaining=total-loose.mass;
    require(remaining>0 && loose.mass>0);
    const V retained=(1./remaining)*(total*body.center-loose.mass*partCenter);
    auto core=basePiece(a,k,Kind::core,remaining,coreLength,2.2,retained);
    // Rigid spin gives each center a different velocity. Add a separating
    // relative velocity, then split about the pre-failure momentum exactly.
    const auto attitude=a.attitude.orientation;
    const V relative=attitude.rotate(release+rotation::cross(a.attitude.omega,partCenter-retained));
    core.state.velocity=core.state.velocity-(loose.mass/total)*relative;
    loose.state.velocity=loose.state.velocity+(remaining/total)*relative;
    pieces.push_back(core);
    pieces.push_back(loose);
}

void DebrisField::advance(double dt,const Ascent& a) {
    if (!(dt>0) || !moving()) return;
    // The launcher clock already covers every normal powered or coast
    // step. Count additional time only while following a terminal sample.
    if (broken() || (a.done() && !a.success())) elapsed+=dt;
    for (auto& p:pieces) if (!p.landed) tick(p,dt,a);
}

void DebrisField::write(StateWriter& out) const {
    out.word(1);
    out.number(elapsed);
    out.word(pieces.size());
    for (const auto& p:pieces) {
        out.word(int(p.kind)); out.word(p.stage); out.word(p.group+1); out.word(p.copy);
        out.vector(p.state.position); out.vector(p.state.velocity);
        out.number(p.orientation.w); out.vector(p.orientation.v); out.vector(p.omega); out.vector(p.origin);
        out.number(p.mass); out.number(p.length); out.number(p.radius); out.number(p.aft);
        out.number(p.age); out.number(p.impactSpeed); out.flag(p.landed);
    }
}

void DebrisField::read(StateReader& in,const Rocket& d) {
    require(in.word()==1 && d.valid());
    DebrisField result;
    result.elapsed=in.number();
    const int n=int(d.stages.size()),count=in.integer(0,n+1);
    int last=-1,core=-1;
    for (int i=0;i<count;++i) {
        auto& p=result.pieces.emplace_back();
        p.kind=Kind(in.integer(0,int(Kind::upper)));
        p.stage=in.integer(0,p.kind==Kind::upper?n:n-1);
        p.group=in.integer(0,int(d.parts.size()))-1;
        p.copy=in.integer(0,7);
        p.state={in.vector(),in.vector()};
        p.orientation={in.number(),in.vector()};
        p.omega=in.vector(); p.origin=in.vector();
        p.mass=in.number(); p.length=in.number(); p.radius=in.number(); p.aft=in.number();
        p.age=in.number(); p.impactSpeed=in.number(); p.landed=in.flag();
        require(p.altitude()>-20000. && p.altitude()<1e15 && p.speed()<1e6 &&
                std::abs(std::hypot(p.orientation.w,norm(p.orientation.v))-1.)<1e-8 &&
                norm(p.omega)<1e4 && norm(p.origin)<512 && p.mass>0 && p.mass<=d.mass() &&
                p.length>0 && p.length<=d.height()+1e-6 && p.radius>0 && p.radius<=3 &&
                p.aft>=0 && p.aft<=p.length && p.age>=0 && p.age<1e10 &&
                p.impactSpeed>=0 && p.impactSpeed<1e6);
        if (p.landed) require(p.speed()==0 && norm(p.omega)==0 && p.altitude()<20000.);
        else require(p.impactSpeed==0);
        if (p.kind==Kind::spent) {
            require(core<0 && p.stage>last && p.stage+1<n);
            require(p.mass>=d.stageDryMass(p.stage)-1.e-6 &&
                    p.mass<=d.stageDryMass(p.stage)+d.stageCapacity(p.stage)+1.e-6);
            last=p.stage;
        } else if (p.kind==Kind::core) {
            require(core<0 && i==count-2 && p.stage>last);
            core=p.stage;
        } else {
            require(i==count-1 && core>=0 && p.stage>=core);
            if (p.kind==Kind::upper) require(p.stage>core);
            if (p.kind==Kind::engines) require(p.stage==core);
        }
        if (p.kind==Kind::attachment) {
            require(p.group>=0 && p.stage==d.parts[p.group].stage && p.copy<d.parts[p.group].copies);
        } else require(p.group==-1 && !p.copy);
    }
    require(result.elapsed>=0 && result.elapsed<1e10 && (count>0 || result.elapsed==0));
    *this=std::move(result);
}
} // namespace solar
