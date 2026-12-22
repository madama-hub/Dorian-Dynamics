#pragma once

#include "display.hpp"

namespace viewer::lunarView {
inline constexpr int earth = 3, moon = 9;

// A derived point for the camera and the annual guide. It never exerts gravity.
inline perihelion::Body center(const perihelion::Bodies& b) {
    const auto& a=b[earth];
    const auto& m=b[moon];
    const double mu=a.mu+m.mu, f=m.mu/mu;
    return {mu, a.position+f*(m.position-a.position), a.velocity+f*(m.velocity-a.velocity)};
}

inline Vec3 cross(Vec3 a, Vec3 b) {
    return {a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x};
}
inline Vec3 unit(Vec3 a) { return (1/norm(a))*a; }

// Geometry of the two-body ellipse tangent to the current relative state.
// The renderer can sample this curve without advancing the simulation.
struct Ellipse {
    Vec3 x, y, e;
    double p{};
    Ellipse(Vec3 r, Vec3 v, double mu) {
        const auto h=cross(r,v);
        if (!norm(h) || !norm(r)) return;
        x=unit(r);
        y=unit(cross(h,x));
        e=(1/mu)*cross(v,h)-x;
        p=dot(h,h)/mu;
    }
    bool bound() const { return p>0 && norm(e)<1; }
    Vec3 point(double c,double s) const {
        const auto u=c*x+s*y;
        return (p/(1+dot(e,u)))*u;
    }
};

inline double panelBottom(NSSize size) { return std::max(148.,size.height-486.); }
inline double markerRadius(int i, const View& view, double depth) {
    if (depth<=1e6) return 0;
    return i==earth ? std::clamp(view.focal*6.2e7/depth,13.,83.)
                    : std::clamp(view.focal*1.88e7/depth,6.,32.);
}
struct Layout {
    Pixel a, m, sun;
    double earthRadius{}, moonRadius{}, earthOpacity=1;
    bool behind=false;
    NSRect moonLabel{}, earthLabel{};
};
Layout layout(const Atlas& atlas, const View& view, NSSize size);
void overview(const Atlas& atlas, NSSize size);
void draw(const Atlas& atlas, const View& view, NSSize size);
} // namespace viewer::lunarView
