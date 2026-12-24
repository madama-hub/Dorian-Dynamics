#include "raster.hpp"
#include "weather.hpp"

#include <algorithm>
#include <cstdint>

namespace viewer::three {
namespace {

constexpr double nearClip=.22;
constexpr Color rgb(double r,double g,double b) {
    auto byte=[](double v){return unsigned(std::clamp(v,0.,255.));};
    return byte(r)<<16 | byte(g)<<8 | byte(b);
}
Color shade(Color c,V n,bool terrain,V sun) {
    const double direct=std::max(0.,dot3(n,sun));
    const double base=terrain?.62:.5+.1*n.y;
    return rgb((c>>16&255)*(base+.61*direct),
               (c>>8&255)*(base+.57*direct+.014),
               (c&255)*(base+.46*direct+.09));
}
}

Color fade(Color a, Color b,double t) {
    t=std::clamp(t,0.,1.);
    return rgb((a>>16&255)*(1-t)+(b>>16&255)*t,
               (a>>8&255)*(1-t)+(b>>8&255)*t,
               (a&255)*(1-t)+(b&255)*t);
}

void Raster::start(int w,int h,Lens camera,Sky atmosphere) {
    lens=camera;
    sky=atmosphere;
    width=w;
    height=h;
    pixels.resize(w*h);
    depth.assign(w*h,0.f);
    for (int j=0;j<h;++j) {
        const double y=lens.forward.y+(lens.cy-j)*lens.up.y/lens.focal;
        const double t=std::sqrt(std::clamp(y*1.25,0.,1.));
        auto color=fade(sky.horizon,sky.zenith,t);
        std::fill_n(pixels.data()+j*w,w,color|0xff000000);
    }
    // Deterministic directions on a distant sphere stay fixed when zooming.
    if (sky.stars>.02) {
        static const auto stars=[] {
            std::vector<V> result;
            std::uint32_t seed=73;
            auto random=[&] {seed=1664525u*seed+1013904223u;return seed/2147483648.-1;};
            for (int i=0;i<8500;++i) {
                V v{random(),random(),random()};
                if (dot3(v,v)<1.) result.push_back(normalized(v));
            }
            return result;
        }();
        int i=0;
        for (auto v:stars) {
            ++i;
            const auto eye=lens.camera(lens.eye+v);
            if (eye.z<=.12) continue;
            const auto p=lens.project(eye);
            if (p.x>=0 && p.x<w && p.y>=0 && p.y<h)
                pixels[int(p.y)*w+int(p.x)]=fade(0x243450,0xe9f9ff,sky.stars*(.2+.07*(i%11)))|0xff000000;
        }
    }
}

void Raster::triangle(V a,V b,V c,Color color,Paint mode) {
    // Projected 1/z varies linearly across a triangle. Interpolate it along
    // both edges and across each span. Larger values win the depth test.
    if (a.y>b.y) std::swap(a,b);
    if (b.y>c.y) std::swap(b,c);
    if (a.y>b.y) std::swap(a,b);
    if (c.y-a.y<1e-8 || c.y<.5 || a.y>height-.5) return;
    auto edge=[](double v,int cap) {return int(std::clamp(std::ceil(v-.5),0.,double(cap)));};
    const int top=edge(a.y,height),bottom=edge(c.y,height), split=edge(b.y,height);
    const V full=(1/(c.y-a.y))*(c-a);
    const bool shadow=mode==Paint::shadow;
    for (int pass=0;pass<2;++pass) {
        const int from=pass?split:top,to=pass?bottom:split;
        if (from>=to) continue;
        const V s=pass?b:a,e=pass?c:b;
        const V small=(1/(e.y-s.y))*(e-s);
        V start=a+(from+.5-a.y)*full,end=s+(from+.5-s.y)*small;
        for(int y=from;y<to;++y,start=start+full,end=end+small) {
            V l=start,r=end;
            if (r.x<l.x) std::swap(r,l);
            const int begin=edge(l.x,width),finish=edge(r.x,width);
            if (begin>=finish) continue;
            const double dz=(r.z-l.z)/(r.x-l.x);
            double z=l.z+(begin+.5-l.x)*dz;
            auto* row=depth.data()+y*width;
            auto* out=pixels.data()+y*width;
            for (int x=begin;x<finish;++x,z+=dz) {
                if (float(z)<=row[x]) continue;
                if (mode==Paint::exhaust) {
                    const auto prev=out[x];
                    const double a=(color>>24)/255.;
                    out[x]=0xff000000|rgb(((prev>>16)&255)+a*((color>>16)&255),
                        ((prev>>8)&255)+a*((color>>8)&255),(prev&255)+a*(color&255));
                    continue;
                }
                if (shadow) {
                    const unsigned orig=out[x];
                    out[x]=((orig&0xfefefe)>>1)+0xff0a1220;
                } else out[x]=color|0xff000000;
                row[x]=float(z);
            }
        }
    }
}

void Raster::paint(const Face& f,Paint mode) {
    const V a=lens.camera(f.a),b=lens.camera(f.b),c=lens.camera(f.c);
    const double nearest=std::min({a.z,b.z,c.z}), furthest=std::max({a.z,b.z,c.z});
    if (furthest<nearClip) return;
    const auto x=furthest/lens.focal;
    if (std::min({a.x,b.x,c.x})>(width-lens.cx)*x || std::max({a.x,b.x,c.x})< -lens.cx*x ||
        std::min({a.y,b.y,c.y})>lens.cy*x || std::max({a.y,b.y,c.y})< (lens.cy-height)*x) return;
    Color lit=f.color;
    if (mode==Paint::solid || mode==Paint::terrain || mode==Paint::interior) {
        auto n=normalized(cross3(f.b-f.a,f.c-f.a));
        if (dot3(n,lens.eye-f.a)<0) n=-1.*n;
        const bool terrain=mode==Paint::terrain;
        lit=shade(lit,n,terrain,sky.sun);
        const auto center=(1./3)*(f.a+f.b+f.c);
        const V radial=normalized(center+V{0,sky.radius,0});
        const double day=terrain?std::clamp(.5+dot3(sky.sun,radial)*3.,0.,1.):sky.light;
        lit=fade(0x0b1628,lit,.16+.84*day);
        const double distance=std::max(0.,(a.z+b.z+c.z)/3.-130.);
        const double high=std::clamp((sky.altitude-5000.)/70000.,0.,1.);
        const auto haze=fade(0x06102a,sky.haze,day);
        const double rim=terrain?std::pow(1-std::clamp(dot3(radial,normalized(lens.eye-center)),0.,1.),2):0;
        lit=fade(lit,haze,sky.air*std::lerp(.92*(1-std::exp(-distance/sky.fogRange)),.73*rim,high));
    }
    if (nearest>=nearClip) {
        triangle(lens.project(a),lens.project(b),lens.project(c),lit,mode);
        return;
    }
    // Clip at the near plane before dividing. This matters when an orbiting
    // camera moves through a pad structure, or the ground extends behind it.
    V vertices[4];
    int count=0;
    V last=c;
    for (V v:{a,b,c}) {
        if ((last.z>=nearClip)!=(v.z>=nearClip)) {
            const double t=(nearClip-last.z)/(v.z-last.z);
            vertices[count++]=lens.project(last+t*(v-last));
        }
        if (v.z>=nearClip) vertices[count++]=lens.project(v);
        last=v;
    }
    for (int i=2;i<count;++i) triangle(vertices[0],vertices[i-1],vertices[i],lit,mode);
}

void Raster::weather(const Weather& layer) {
    layer.over(pixels.data(),width,height);
}

void Raster::draw(const Mesh& mesh,const Transform& pose,Paint mode) {
    const auto sun=sky.sun;
    if (mode==Paint::shadow && sun.y<.03) return;
    auto position=[&](V v) {
        auto p=pose.apply(v);
        if (mode==Paint::shadow) {
            p=p-((p.y-sky.contactHeight)/sun.y)*sun;
            p.y=sky.contactHeight+.07;
        }
        return p;
    };
    for (const auto& face:mesh.faces) {
        // Pad paint and road surfaces receive shadows, never cast their own.
        if (mode==Paint::shadow && std::max({face.a.y,face.b.y,face.c.y})<.08) continue;
        paint({position(face.a),position(face.b),position(face.c),face.color},mode);
    }
}
} // namespace viewer::three
