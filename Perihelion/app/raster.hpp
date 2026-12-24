#pragma once

#include "mesh.hpp"

namespace viewer::three {
inline double dot3(V a,V b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
inline V cross3(V a,V b) { return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x}; }
inline V normalized(V v) {
    const double n=dot3(v,v);
    return n>1e-20?(1/std::sqrt(n))*v:V{};
}
Color fade(Color a,Color b,double t);

// A pinhole camera in local metres. The buffer uses top-to-bottom scanlines.
// Only the view and color buffers depend on window resolution.
struct Lens {
    V eye,right,up,forward;
    double focal,cx,cy;
    V camera(V p) const {
        const V v=p-eye;
        return {dot3(v,right),dot3(v,up),dot3(v,forward)};
    }
    V project(V p) const {
        const double inv=1/p.z;
        return {cx+focal*p.x*inv,cy-focal*p.y*inv,inv};
    }
};

struct Sky {
    Color zenith=0x1465b1, horizon=0xc6e5f4, haze=0xadd3e1;
    double stars=0, fogRange=2900;
    V sun{.58,.74,.34};
    double altitude=0,radius=6378137,air=1,light=1;
    V east{},up{},south{},textureOrigin{};
    V subject{};                 // local metres at the center of the shadow volume
    double shadowRadius=0;       // half width in metres, zero disables the pass
    double contactHeight=0;      // tangent plane for software shadows
    bool terrestrial=false,studio=false;
    V plumeLight{};
    double intensity=0,hudHeight=0;
};

struct Transform {
    V base{}, x{1,0,0}, y{0,1,0}, z{0,0,1};
    V apply(V p) const { return base+p.x*x+p.y*y+p.z*z; }
};

enum class Paint { solid, terrain, glow, shadow, exhaust, interior, dust };
struct Weather;
class Raster {
    int width{},height{};
    std::vector<float> depth;
    std::vector<unsigned> pixels;
    Lens lens;
    Sky sky;
    void paint(const Face&,Paint);
    void triangle(V a,V b,V c,Color color,Paint mode);
public:
    void start(int w,int h,Lens camera,Sky atmosphere);
    void weather(const Weather&);
    void draw(const Mesh&,const Transform& pose={},Paint mode=Paint::solid);
    const unsigned* data() const { return pixels.data(); }
};
} // namespace viewer::three
