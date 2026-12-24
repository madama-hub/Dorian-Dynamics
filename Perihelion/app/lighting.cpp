#include "lighting.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace viewer::three {
namespace {
struct Air { Color sky,horizon; double opacity; };
constexpr Air presets[]{
    {0,0,0},{0x030615,0x101324,0},{0xab5930,0xffd692,1.},
    {0x03427f,0xbddff7,1.},{0x915043,0xf5b382,.68},
    {0x8c5344,0xfbd3ae,1},{0x977154,0xf4dfb8,1},
    {0x397d91,0xaddeea,1},{0x1d437f,0x6ab4e4,1},{0x030615,0x101324,0}
};

double smooth(double t) { t=std::clamp(t,0.,1.); return t*t*(3-2*t); }

// Small vertical optical-depth table for the artistic sky. A second,
// shallower extinction falloff keeps haze visible along the limb.
double transmission(double h) {
    static const auto table=[] {
        std::array<double,129> t{};
        for (int i=0;i<int(t.size());++i)
            t[i]=std::exp(-.65*std::exp(-i/16.)-.35*std::exp(-i/8.));
        return t;
    }();
    const double k=std::clamp(h/1000.,0.,127.);
    return std::lerp(table[int(k)],table[int(k)+1],k-int(k));
}
}

Sky atmosphere(const world::Location& loc,V sun) {
    const auto& p=presets[loc.body];
    const double h=std::max(0.,loc.altitude),r=world::radius(loc.body);
    const double horizon=std::sqrt(1-std::pow(r/(r+h),2));
    const auto solar=sun.y+horizon;
    const auto daylight=smooth((solar+.14)/.28);
    const auto dusk=smooth(1-std::abs(solar)/.24);
    const auto vacuum=1-p.opacity*(1-smooth((transmission(h)-.37)/.625));
    const auto twilight=fade(0x0b1633,p.sky,daylight);
    const auto rim=fade(fade(0x101832,p.horizon,daylight),0xffb378,.92*dusk);
    // Let the horizon go warm at dusk without washing the entire range
    // in the same pink. Shorter paths through the foreground stay cool.
    const auto haze=loc.body==3 ?
        fade(fade(0x0d1d39,0x80afce,daylight),0xbd96a2,.42*dusk) : rim;
    Sky sky{fade(twilight,0x010207,vacuum),fade(rim,0x010208,vacuum),
            fade(haze,loc.body==3?0x5482b8:p.horizon,vacuum),std::max(vacuum,1-daylight)*(.98-.68*daylight),
            (loc.body==3?2360.:1800.)+h*3.,sun,h,r,p.opacity,daylight};
    // Project in body-fixed coordinates. Reduce the planet-sized offset
    // in double precision before narrowing to floats on the GPU.
    sky.east=loc.east;
    sky.up=loc.up;
    sky.south=loc.south;
    sky.textureOrigin={std::remainder(r*loc.up.x,32768.),std::remainder(r*loc.up.y,32768.),
                       std::remainder(r*loc.up.z,32768.)};
    return sky;
}
} // namespace viewer::three
