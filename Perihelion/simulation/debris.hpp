#pragma once

#include "attitude.hpp"
#include "flight.hpp"
#include "rocket.hpp"
#include "state_io.hpp"

namespace solar {
struct Ascent;

// Same Earth-relative axes as Ascent::state. The tracked point is the piece's
// mass center. 'origin' is the vector from mesh base to that point expressed
// in rocket body axes (+X nose, +Y east, +Z north), before the plane rotation.
struct Fragment {
    enum class Kind { spent,core,attachment,engines,upper };
    Kind kind=Kind::spent;
    int stage=0,group=-1,copy=0;
    perihelion::Tracer state{};
    Quaternion orientation{};
    perihelion::Vec3 omega{},origin{};
    double mass=0,length=0,radius=0,aft=0; // kg, m, m, m from aft face to center
    double age=0,impactSpeed=0;
    bool landed=false;
    double altitude() const { return norm(state.position)-earthRadius; }
    double speed() const { return norm(state.velocity); }
};

struct DebrisField {
    static constexpr double separationSpeed=.8; // m/s relative spring release
    static constexpr double restitution=.18,friction=.35;
    static bool collide(Fragment& a,Fragment& b);
    std::vector<Fragment> pieces;
    double elapsed=0; // seconds simulated beyond a failed or aborted ascent
    int coreIndex() const;
    bool broken() const { return coreIndex()>=0; }
    bool moving() const;
    void detach(Ascent&,int stage);
    void fracture(Ascent&);
    void advance(double dt,const Ascent&);
    void write(StateWriter&) const;
    void read(StateReader&,const Rocket&);
};
} // namespace solar
