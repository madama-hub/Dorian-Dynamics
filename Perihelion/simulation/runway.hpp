#pragma once

#include "flight.hpp"
#include "ground.hpp"
#include <algorithm>
#include <cmath>

namespace solar::runway {
// Sage Flats, on the meridian through the campus taxiway. Coordinates
// are in metres from the live rocket pad, east and south positive.
inline constexpr double campusOffset=183.,east=Ground::campusEast+campusOffset;
inline constexpr double halfLength=605.,halfWidth=17.,startSouth=halfLength-85.;
inline constexpr double first=startSouth-halfLength,last=startSouth+halfLength;
inline constexpr double slope=.0524077792830412; // tangent of three degrees
inline constexpr double aimPoint=first+115.;
inline constexpr bool paved(double x,double z) {
    return x>=first && x<=last && z>=-halfWidth && z<=halfWidth;
}

// Aircraft local +X north, +Y up, +Z east. Project the plane's horizontal
// coordinates onto Earth, differentiating that same projection for velocity.
// The map applies Earth's spin and heliocentric translation afterwards.
inline perihelion::Vec3 tangent(double x,double z) {
    return {earthRadius,east+z,x-startSouth};
}
inline perihelion::Tracer fixed(perihelion::Vec3 p,perihelion::Vec3 v={}) {
    const auto b=tangent(p.x,p.z);
    const double r=norm(b);
    const auto up=(1./r)*b;
    const perihelion::Vec3 d{0,v.z,v.x};
    const double radial=d.y*up.y+d.z*up.z;
    return {(earthRadius+p.y)*up,v.y*up+((earthRadius+p.y)/r)*(d-radial*up)};
}

// Blend the natural hills into a low valley along both extended centre
// lines. Terrain still rises outside the approaches. The strip mesh sits
// above the graded earth to keep the painted threshold visible.
inline double valley(double e,double s,double natural) {
    const auto smooth=[](double t) {
        t=std::clamp(t,0.,1.);
        return t*t*(3.-2.*t);
    };
    const double away=std::abs(s)-halfLength;
    const double across=std::abs(e-east);
    const double width=65.+std::clamp(.17*away,0.,480.);
    const double blend=smooth((across-width)/(2.*width));
    const double along=smooth((away-9500.)/4000.);
    const double grade=-.12+.011*std::max(0.,away-115.);
    // The circuit also needs room for a banked turn. Leave the deep
    // valleys intact and lower the hilltops around the airfield.
    const double circuit=grade+48.+.032*across;
    const double ridge=smooth((across-1650.)/1600.);
    const double hills=std::lerp(std::min(natural,circuit),natural,ridge);
    const double strip=std::lerp(std::min(natural,grade),hills,blend);
    return std::lerp(strip,natural,along);
}
} // namespace solar::runway
