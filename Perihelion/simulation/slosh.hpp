#pragma once

#include "state_io.hpp"
#include <algorithm>
#include <vector>

namespace solar {
// One damped lateral free-surface mode per tank. Offset and velocity
// describe the centroid of the entire liquid mass, in body axes (m, m/s).
// The tank axis points from the floor toward the ullage. Gravity cancels
// in free fall, so the forcing input is local *specific* acceleration.
struct Slosh {
    using Vec3=perihelion::Vec3;
    struct Cell {
        Vec3 offset{},velocity{};
        bool operator==(const Cell&) const = default;
    };
    std::vector<Cell> cells;

    void resize(std::size_t n) { cells.resize(n); }
    Vec3 offset(std::size_t i) const { return i<cells.size()?cells[i].offset:Vec3{}; }
    Vec3 velocity(std::size_t i) const { return i<cells.size()?cells[i].velocity:Vec3{}; }
    bool active() const {
        return std::any_of(cells.begin(),cells.end(),[](const Cell& c){ return c!=Cell{}; });
    }
    double excursion() const {
        double d=0;
        for (const auto& c:cells) d=std::max(d,norm(c.offset));
        return d;
    }

    void advance(std::size_t i,double dt,double fill,double radius,double length,
                 Vec3 acceleration,Vec3 axis={1,0,0}) {
        if (i>=cells.size()) resize(i+1);
        auto& c=cells[i];
        if (!(fill>1e-8 && fill<1.-1e-8 && radius>0 && length>0)) {
            c={}; // No moving liquid, or no free surface.
            return;
        }
        if (!(dt>0)) return;
        auto dot=[](Vec3 a,Vec3 b){ return a.x*b.x+a.y*b.y+a.z*b.z; };
        const double axial=dot(acceleration,axis);
        const Vec3 lateral=acceleration-axial*axis;
        if (lateral==Vec3{} && c==Cell{}) return;

        // First antisymmetric mode in a circular tank. k R is the first
        // positive root of J1'. A small residual stiffness represents
        // capillarity and baffling in coast, not an artificial gravity.
        const double depth=fill*length,k=1.84118/radius;
        const double wave=k*std::tanh(k*depth);
        const double w2=.24*.24+std::abs(axial)*wave;
        const double w=std::sqrt(w2);
        // For a gently tilted planar surface, the static centroid shift
        // is -a_lat R²/(4 g depth). Taper the mobile fraction near full
        // and cap it for shallow liquid behind the model's baffles.
        const double mobile=std::min(.55,wave*radius*radius/(4*depth))*
                            std::min(1.,(1.-fill)/.15);
        const auto equilibrium=(-mobile/w2)*lateral;
        const double zeta=.23+.17*std::abs(2*fill-1);
        const double decay=zeta*w,wd=w*std::sqrt(1-zeta*zeta);
        const double e=std::exp(-decay*dt),cs=e*std::cos(wd*dt),sn=e*std::sin(wd*dt)/wd;
        // Exact solution for a constant load over this physical substep.
        const auto x=c.offset-equilibrium,v=c.velocity;
        c.offset=equilibrium+cs*x+sn*(v+decay*x);
        c.velocity=cs*v-sn*(w2*x+decay*v);
        c.offset=c.offset-dot(c.offset,axis)*axis;
        c.velocity=c.velocity-dot(c.velocity,axis)*axis;
        const double travel=.72*radius*(1.-fill);
        const double d=norm(c.offset);
        if (d>travel) {
            // Inelastic wall limit. Tangential motion survives contact.
            const auto normal=(1./d)*c.offset;
            c.offset=travel*normal;
            c.velocity=c.velocity-std::max(0.,dot(c.velocity,normal))*normal;
        }
        if (norm(c.offset)<1.e-9 && norm(c.velocity)<1.e-9) c={};
    }

    void write(StateWriter& out) const {
        out.word(cells.size());
        for (const auto& c:cells) { out.vector(c.offset); out.vector(c.velocity); }
    }
    void read(StateReader& in,std::size_t maxCells) {
        cells.resize(in.integer(0,int(maxCells)));
        for (auto& c:cells) {
            c={in.vector(),in.vector()};
            if (norm(c.offset)>5. || norm(c.velocity)>500.)
                throw std::invalid_argument("Invalid liquid motion in saved flight.");
        }
    }
    bool operator==(const Slosh&) const = default;
};
} // namespace solar
