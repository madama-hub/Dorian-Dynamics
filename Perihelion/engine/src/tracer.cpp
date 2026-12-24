#include "perihelion/tracer.hpp"

#include <stdexcept>

namespace perihelion {
namespace {
Vec3 field(double mu, Vec3 d) {
    const double r2=d.x*d.x+d.y*d.y+d.z*d.z;
    if (!(r2>0)) throw std::domain_error("Singular test-particle gravity");
    return (mu/(r2*std::sqrt(r2)))*d;
}
}

Tracer circularOrbit(double mu, double radius, double inclination) {
    if (!(mu>0 && radius>0 && std::isfinite(mu) && std::isfinite(radius) &&
          std::isfinite(inclination))) throw std::invalid_argument("Invalid circular orbit");
    const double speed=std::sqrt(mu/radius);
    return {{radius,0,0},{0,speed*std::cos(inclination),speed*std::sin(inclination)}};
}

Vec3 ZonalGravity::correction(double mu,Vec3 p) const {
    if (!j2) return {};
    const double r2=p.x*p.x+p.y*p.y+p.z*p.z;
    if (!(r2>0)) throw std::domain_error("Singular zonal gravity");
    const double z=5*p.z*p.z/r2;
    const double k=1.5*mu*j2*radius*radius/(r2*r2*std::sqrt(r2));
    return k*Vec3{p.x*(z-1),p.y*(z-1),p.z*(z-3)};
}

Vec3 relativeGravity(const Bodies& sources, std::size_t primary, Vec3 position, double dt,
                     ZonalGravity figure) {
    const auto& origin=sources.at(primary);
    Vec3 acc=field(-origin.mu,position)+figure.correction(origin.mu,position);
    for (std::size_t j=0;j<sources.size();++j) {
        if (j==primary) continue;
        const auto& b=sources[j];
        // Drift the distant sources only within this solar step. The next
        // step takes a fresh sample from the unaffected planetary solver.
        const auto d=(b.position-origin.position)+dt*(b.velocity-origin.velocity);
        acc=acc+(field(b.mu,d-position)-field(b.mu,d));
    }
    return acc;
}

Tracer coast(Tracer s, const Bodies& sources, std::size_t primary, double seconds,
             unsigned subdivisions, double surface, ZonalGravity figure) {
    if (!subdivisions || !(seconds>=0 && std::isfinite(seconds)))
        throw std::invalid_argument("Invalid coast interval");
    const double h=seconds/subdivisions;
    auto gravityAt=[&](Vec3 r,double t){ return relativeGravity(sources,primary,r,t,figure); };
    for (unsigned k=0;k<subdivisions;++k) {
        if (surface>0 && norm(s.position)<=surface) break;
        // Classical RK4 for the local first-order system (r',v') = (v,a).
        const double t=k*h;
        const auto v1=s.velocity, a1=gravityAt(s.position,t);
        const auto v2=v1+(.5*h)*a1, a2=gravityAt(s.position+(.5*h)*v1,t+.5*h);
        const auto v3=v1+(.5*h)*a2, a3=gravityAt(s.position+(.5*h)*v2,t+.5*h);
        const auto v4=v1+h*a3, a4=gravityAt(s.position+h*v3,t+h);
        s.position=s.position+(h/6)*(v1+2*(v2+v3)+v4);
        s.velocity=s.velocity+(h/6)*(a1+2*(a2+a3)+a4);
    }
    return s;
}
} // namespace perihelion
