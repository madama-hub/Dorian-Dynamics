#include "rendezvous.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace solar {
namespace {
using perihelion::Tracer;
using perihelion::Vec3;
constexpr double tau=2*std::numbers::pi;
constexpr double floorRadius=earthRadius+140000;
constexpr int interval=225; // exactly eight world steps, including fractional starts
constexpr auto stepTime=std::chrono::nanoseconds(std::chrono::seconds(interval))/8;
constexpr int trials=288;   // forecast at most 18 h
constexpr int revolutions=12;

double dot(Vec3 a,Vec3 b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
Vec3 cross(Vec3 a,Vec3 b) {
    return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};
}

struct Seed {
    int seconds;
    Tracer goal;
    Vec3 normal;
    Vec3 burn;
    double score;
};

// Relative motion over one world step, approximated by a line segment.
// Check its interior too. At orbital speeds a close pass between samples
// could otherwise be invisible, particularly just before the braking burn.
double closest(Vec3 from,Vec3 to) {
    const auto d=to-from;
    const double length2=dot(d,d);
    if (length2==0) return norm(from);
    return norm(from+std::clamp(-dot(from,d)/length2,0.,1.)*d);
}

// Mean anomaly minus true anomaly without a 2*pi wrap at periapsis.
// Inputs are e*cos(nu), e*sin(nu), sqrt(1-e*e).
double correction(double x,double y,double beta) {
    return -2*std::atan2(y,1+beta+x)-beta*y/(1+x);
}

// Cheap two-body guesses only. In the plane of the two radii, an ellipse
// passing through both fixes e*cos(nu0)=l-1 and e*sin(nu0)=A+B*l, where
// l=p/r0 is the scaled semilatus rectum. With a trial mean-anomaly sweep
// we know a, so e^2=1-p/a gives a quadratic in l. Try the larger p branch.
void candidates(Tracer start,Tracer goal,int seconds,double mu,Vec3 offset,
                double clearance,std::vector<Seed>& seeds) {
    const double r=norm(start.position),s=norm(goal.position);
    const Vec3 x=(1/r)*start.position,u=(1/s)*goal.position;
    Vec3 z=cross(x,u);
    if (norm(z)<.22) return; // underdetermined plane near collinearity
    z=(std::copysign(1.,dot(z,cross(x,start.velocity)))/norm(z))*z;
    const Vec3 y=cross(z,x),v=cross(z,u);
    const double c=dot(x,u),d=dot(y,u);
    const double angle=std::atan2(d,c)+(d<0?tau:0);
    const double A=(1-c)/d,B=(c-r/s)/d;
    for (int turns=0;turns<=revolutions;++turns) {
        const double sweep=angle+turns*tau;
        double mean=sweep;
        for (int i=0;i<10;++i) {
            const double a=std::cbrt(mu*(seconds/mean)*(seconds/mean));
            const double b=1-A*B-.5*r/a;
            const double disc=b*b-(1+B*B)*A*A;
            if (!(disc>0)) break;
            const double l=(b+std::sqrt(disc))/(1+B*B);
            const double f=l-1,g=A+B*l,h=g*c+f*d;
            const double e=std::hypot(f,g);
            if (!(e<.5 && l>0)) break;
            const double beta=std::sqrt(1-e*e);
            const double next=sweep+correction(l*r/s-1,h,beta)-correction(f,g,beta);
            if (i<9 && std::abs(next-mean)>1e-8) {
                mean=next;
                continue;
            }
            // Leave room for periapsis changes when the full gravity field
            // replaces the point mass. Check the actual coast again below.
            if (l*r/(1+e)<floorRadius+15000 || std::abs(next-mean)>.005) break;
            const double speed=std::sqrt(mu/(r*l));
            const Vec3 departure=speed*(g*x+l*y)-start.velocity;
            const Vec3 arrival=goal.velocity-speed*(h*u+(l*r/s)*v);
            const double cost=norm(departure)+norm(arrival);
            // Rank an extra hour of flight like another 45 m/s of delta-v.
            // Prefer a different approach direction if this rough guess
            // crosses the station before braking. The replay check decides.
            const auto prior=offset+std::chrono::duration<double>(stepTime).count()*arrival;
            const double penalty=closest(offset,prior)<clearance ? 500 : 0;
            if (cost<5000) seeds.push_back({seconds,goal,z,departure,cost+seconds/80.+penalty});
            break;
        }
    }
}

// Shoot on the precise replay path. Use radius for the first residual:
// a large phase error alone should not look like a substantial radial miss.
Rendezvous refine(const Timeline& origin,const Seed& seed,const std::vector<Vec3>& station,double clearance) {
    const Vec3 target=seed.goal.position;
    const double radius=norm(target);
    const Vec3 tangent=(1/radius)*cross(seed.normal,target);
    auto evaluate=[&](Vec3 burn,Tracer& end,bool* clear=nullptr) {
        auto path=origin;
        if (!path.pulse(burn)) return false;
        Timeline::Ticks remainder=0;
        auto relative=path.displayCraft().position-station.front();
        for (int i=0;i<8*(seed.seconds/interval);++i) {
            path.advanceFlight(stepTime,remainder);
            end=path.displayCraft();
            if (!(norm(end.position)>floorRadius)) return false;
            if (clear) {
                const Vec3 next=end.position-station[i+1];
                if (closest(relative,next)<clearance) *clear=false;
                relative=next;
            }
        }
        return dot(end.position,target)>0;
    };
    auto residual=[&](Vec3 point) {
        return Vec3{norm(point)-radius,dot(point-target,tangent),dot(point-target,seed.normal)};
    };
    Vec3 burn=seed.burn;
    for (int iteration=0;iteration<7;++iteration) {
        Tracer end;
        bool clear=true;
        if (!evaluate(burn,end,&clear)) break;
        const double miss=norm(end.position-target);
        const Vec3 arrival=seed.goal.velocity-end.velocity;
        if (miss<.001) {
            if (clear && norm(arrival)>0 && norm(arrival)<5000)
                return {true,double(seed.seconds),burn,arrival,miss};
            break;
        }
        const Vec3 error=residual(end.position);
        constexpr double h=.0001; // m/s
        Vec3 jac[3];
        int i=0;
        for (Vec3 perturbation:{Vec3{h,0,0},Vec3{0,h,0},Vec3{0,0,h}}) {
            Tracer test;
            if (!evaluate(burn+perturbation,test)) return {};
            jac[i++]=(1/h)*(residual(test.position)-error);
        }
        // J*step = error, with the three perturbed columns of J above.
        const auto [a,b,c]=jac;
        const double determinant=dot(a,cross(b,c));
        if (!(std::abs(determinant)>1e-8*norm(a)*norm(b)*norm(c))) break;
        const Vec3 step=(1/determinant)*Vec3{dot(error,cross(b,c)),
                        dot(error,cross(c,a)),dot(error,cross(a,b))};
        if (!(norm(step)<500)) break;
        burn=burn-step;
    }
    return {};
}
} // namespace

Rendezvous rendezvous(const Timeline& chaser,const Timeline& station,Vec3 offset) {
    if (!chaser.run().inFlight() || !station.run().inFlight() ||
        chaser.currentTicks()!=station.currentTicks() || !std::isfinite(norm(offset))) return {};
    auto origin=chaser,track=station;
    origin.discardFuture();
    track.discardFuture();
    const auto start=origin.displayCraft();
    if (origin.run().flight()->burns.size()+2>maxBurns || !(norm(start.position)>floorRadius) ||
        !(norm(track.displayCraft().position)>floorRadius)) return {};
    const double mu=origin.run().state().bodies()[earthIndex].mu;
    const double clearance=std::min(20.,.75*norm(offset));
    std::vector<Seed> seeds;
    std::vector<Vec3> positions{track.displayCraft().position};
    positions.reserve(8*trials+1);
    Timeline::Ticks remainder=0;
    for (int i=1;i<=8*trials;++i) {
        if (Timeline::limit-track.currentTicks()<Timeline::ticksPerStep) break;
        track.advanceFlight(stepTime,remainder);
        auto goal=track.displayCraft();
        if (!(norm(goal.position)>floorRadius)) break;
        positions.push_back(goal.position);
        if (i%8) continue;
        goal.position=goal.position+offset;
        if (norm(goal.position)>floorRadius)
            candidates(start,goal,(i/8)*interval,mu,offset,clearance,seeds);
    }
    std::sort(seeds.begin(),seeds.end(),[](auto& a,auto& b){return a.score<b.score;});
    for (std::size_t i=0;i<std::min<std::size_t>(6,seeds.size());++i) {
        auto result=refine(origin,seeds[i],positions,clearance);
        if (result.valid) return result;
    }
    return {};
}
} // namespace solar
