#include "spheres.hpp"

#include <cmath>

namespace viewer {
namespace {
// A repeatable 3D noise field evaluated on the sphere, with no texture seam.
double hash(int x, int y, int z) {
    unsigned int h = unsigned(x)*1597334677u ^ unsigned(y)*3812015801u ^ unsigned(z)*2798796415u;
    h = (h ^ (h>>16))*2246822519u;
    h = (h ^ (h>>13))*3266489917u;
    return double(h ^ (h>>16))/4294967296.0;
}
double smooth(double t) { return t*t*(3-2*t); }
double mix(double a, double b, double t) { return a+(b-a)*t; }
double noise(Vec3 p) {
    int x = int(std::floor(p.x)), y = int(std::floor(p.y)), z = int(std::floor(p.z));
    double u = smooth(p.x-x), v = smooth(p.y-y), w = smooth(p.z-z);
    auto slice = [&](int k) {
        return mix(mix(hash(x,y,k),hash(x+1,y,k),u),
                   mix(hash(x,y+1,k),hash(x+1,y+1,k),u),v);
    };
    return mix(slice(z),slice(z+1),w);
}

// Procedural colors for orientation only. No map, spin or terrain data.
Vec3 planetary(Vec3 n, Surface surface, double facing, Vec3 sun) {
    const double light = std::sqrt(std::max(0.,dot(n,sun)));
    const double edge = (1-facing)*(1-facing);
    const double relief = .55*noise(4*n)+.30*noise(9*n)+.15*noise(23*n);
    if (surface==Surface::moon) {
        const double rock = 106+124*relief+36*noise(56*n);
        return (rock*(.24+1.02*light)+21*edge)*Vec3{1.,.98,.93};
    }
    const double land = smooth(std::clamp((relief-.48)*24.,0.,1.));
    const Vec3 ocean = {10,72,162}, coast = {68,145,120};
    const double cloud = .66*noise({6*n.x,6*n.y,12*n.z+3*relief})+.34*noise(25*n);
    const double cover = smooth(std::clamp(4.5*(cloud-.48),0.,1.));
    const Vec3 base = ocean+land*(coast-ocean);
    return (.17+1.04*light)*(base+cover*(Vec3{246,251,255}-base))
           + edge*(.55+.58*light)*Vec3{60,161,242};
}

Vec3 material(Vec3 n, int index, double facing, Vec3 sun) {
    double clouds = .52*noise(4*n)+.27*noise(9*n)+.14*noise(19*n)+.07*noise(55*n);
    double bands = std::sin(35*n.z + 11*clouds + 1.8*std::sin(8*n.x));
    double veins = noise({14*n.x,14*n.y,84*n.z+6*clouds});
    double t = std::clamp(.19*bands + .46*veins + 1.2*clouds - .30, 0., 1.);
    const auto rgb=tint[index];
    const Vec3 dye{double(rgb>>16),double((rgb>>8)&255),double(rgb&255)};
    const Vec3 dark = index == 0 ? Vec3{125,48,21} : index==1 ? Vec3{9,52,101} :
                      Vec3{dye.x*dye.x/560,dye.y*dye.y/560,dye.z*dye.z/560};
    const Vec3 light = index == 0 ? Vec3{255,220,161} : index==1 ? Vec3{166,237,251} :
                       .76*dye+Vec3{61,61,61};
    const Vec3 rim = index == 0 ? Vec3{255,159,68} : index==1 ? Vec3{93,198,255} : dye;
    const Vec3 color = dark + t*(light-dark);
    const double diffuse = std::max(0.,dot(n,sun));
    const double edge = 1-facing;
    const double haze = edge*edge*edge*(.5+.32*diffuse);
    return (.14 + 1.13*std::sqrt(diffuse))*color + haze*rim;
}
} // namespace

Globe globe(const View& view, Vec3 point, int index, double height) {
    Pixel p = view.project(point);
    if (p.depth < 1e5) return {p,0,0,index};
    // Visual glyphs for point masses. Keep all legible at the zoom limits.
    const double size = std::clamp(view.focal*(index == 0 ? 6.4e6 : 4.1e6)/p.depth,
                                   index == 0 ? 6.0 : 4.0, height*.32);
    return {p, size*p.depth/view.focal, size, index};
}

void shade(const View& view, const Globe& body, Vec3 point, double halfWidth,
           std::uint8_t* pixels, int side) {
    const Vec3 toCenter = point - view.eye;
    const double r = body.radius;
    const double increment = 2*halfWidth/side;
    // Stylized distant light from the upper left of the view.
    const Vec3 sun = body.surface!=Surface::sandbox ? body.sunlight : (-.70)*view.right + .52*view.up - .49*view.forward;
    for (int j = 0; j < side; ++j) {
        const double y = body.center.y + halfWidth - (j+.5)*increment;
        for (int i = 0; i < side; ++i) {
            const double x = body.center.x - halfWidth + (i+.5)*increment;
            const Vec3 d = view.ray(x,y);
            const double along = dot(toCenter,d);
            const Vec3 perpendicular = along*d - toCenter;
            const double discriminant = r*r-dot(perpendicular,perpendicular);
            if (discriminant <= 0 || along <= 0) continue;
            const double chord = std::sqrt(discriminant);
            const Vec3 normal = (1/r)*(perpendicular - chord*d);
            const Vec3 c = body.surface==Surface::sandbox ? material(normal,body.index,chord/r,sun)
                : planetary(normal,body.surface,chord/r,sun);
            auto* p = pixels + 4*(j*side+i);
            p[0] = std::uint8_t(std::clamp(c.x,0.,255.));
            p[1] = std::uint8_t(std::clamp(c.y,0.,255.));
            p[2] = std::uint8_t(std::clamp(c.z,0.,255.));
            p[3] = 255;
        }
    }
}
} // namespace viewer
