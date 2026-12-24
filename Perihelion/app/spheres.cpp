#include "spheres.hpp"
#include "world.hpp"
#include <numbers>

#include <cmath>
#include <cstring>
#include <dispatch/dispatch.h>
#include <mutex>
#include <simd/simd.h>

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

// Body-fixed map tiles. Sample the same geography in the tiny Moon/Earth
// markers and the resolved map. No simulation state is read by the workers.
using F4=simd::float4;
using Byte4=simd::uchar4;
constexpr double pi=std::numbers::pi;

template<class F> void strips(int count,F run) {
    if (count<120) {
        for (int j=0;j<count;++j) run(j);
        return;
    }
    const int groups=std::min(count,32);
    auto slice=[&](size_t k) {
        for (int j=int(k)*count/groups;j<int(k+1)*count/groups;++j) run(j);
    };
    dispatch_apply_f(groups,dispatch_get_global_queue(QOS_CLASS_USER_INITIATED,0),&slice,
        [](void* f,size_t k){ (*static_cast<decltype(slice)*>(f))(k); });
}

float sat(float v) { return std::clamp(v,0.f,1.f); }
float ramp(float v) { v=sat(v); return v*v*(3-2*v); }
F4 tintRGB(unsigned color) {
    return F4{float(color>>16),float((color>>8)&255),float(color&255),0};
}
Byte4 pack(F4 c) {
    return __builtin_convertvector(simd_clamp(c+.5f,0.f,255.f),Byte4);
}

struct Texture {
    int width=0;
    std::vector<Byte4> pixels;
    explicit Texture(int w=0):width(w),pixels(w*w/2) {}
    F4 at(int i,int j) const {
        return __builtin_convertvector(pixels[j*width+(i&(width-1))],F4);
    }
    // X spans one revolution and wraps. Y spans pole to pole and clamps.
    F4 sample(float u,float v,bool repeat=false) const {
        const float x=(u+1)*width-.5f;
        const int mask=width/2-1;
        const float y=repeat?(v+1)*(width/2)-.5f:std::clamp(v*(width/2)-.5f,0.f,float(mask));
        const int i=int(x),j=int(y)&mask,k=repeat?((j+1)&mask):std::min(j+1,mask);
        const float dx=x-i,dy=y-int(y);
        const F4 p=at(i,j),q=at(i,k);
        return (1-dy)*(p+dx*(at(i+1,j)-p))+dy*(q+dx*(at(i+1,k)-q));
    }
};

// The chart has fixed clouds for repeatable comparisons. A sheared field of
// bands curves around a few storm centers. All scales are periodic in longitude.
float weather(float u,float v) {
    auto field=[](float x,float y,int frequency) {
        x*=frequency; y*=frequency;
        const int i=int(std::floor(x)),j=int(std::floor(y));
        const float t=ramp(x-i),s=ramp(y-j);
        auto h=[&](int a,int b) {
            unsigned k=unsigned(a&(frequency-1))*0x9e3779b9u+unsigned(b)*0x85ebca6bu;
            k=(k^(k>>16))*0x7feb352du;
            k=(k^(k>>15))*0x846ca68bu;
            return k*(2.f/4294967296.f)-1.f;
        };
        return (1-s)*((1-t)*h(i,j)+t*h(i+1,j))+s*((1-t)*h(i,j+1)+t*h(i+1,j+1));
    };
    struct Vortex {float u,v,r;};
    constexpr Vortex cyclones[]={{.303f,.64f,.043f},{.823f,.632f,.065f},
                                {.119f,.27f,.08f},{.681f,.35f,.047f}};
    float x=u,y=.5f*v;
    float band=0;
    for (auto c:cyclones) {
        const float a=x-c.u,b=y-.5f*c.v;
        const float r2=(a*a+b*b)/(c.r*c.r);
        if (r2>=1) continue;
        const float r=std::sqrt(r2);
        const float turn=(v>.5f?3.7f:-3.7f)*(1-r)*(1-r);
        const float co=std::cos(turn),si=std::sin(turn);
        x=c.u+co*a-si*b;
        y=.5f*c.v+si*a+co*b;
        band=.30f*(1-r)-.9f*ramp(1-13*r);
    }
    const float w=.017f*field(x,y,16)+.003f*field(x,y,64)+.001f*field(x,y,256);
    y=2.3f*(y+w);
    const float density=.48f*field(x,y,32)+.33f*field(x,y,64)+.27f*field(x,y,128)
                       +.23f*field(x,y,256)+.21f*field(x,y,512)+.15f*field(x,y,1024);
    return ramp((density+band+.025f)*1.65f)*ramp(12.f*std::min(v,1-v));
}

F4 albedo(int id,Vec3 n) {
    auto c=tintRGB(world::surfaceColor(id,n));
    if (id==3) c*=c.z>c.x+44.f?F4{.39,.64,.85,0}:F4{.84,.85,.85,0};
    if (id==9 || id==1 || id==4) c.w=127.f+.045f*(world::height(id,n)-1450.);
    return c;
}

struct SurfaceMap {
    std::vector<Texture> levels;
    void bake(int id) {
        const int width=id==3 || id==9?1024:512;
        Texture base(width);
        std::vector<Vec3> equator(width);
        for (int i=0;i<width;++i) {
            const auto lon=2*pi*((i+.5)/width-.5);
            equator[i]={std::cos(lon),std::sin(lon),0};
        }
        strips(width/2,[&](int j) {
            const double v=(2*j+1.)/width,lat=pi*(v-.5);
            const double z=std::sin(lat),radius=std::cos(lat);
            for (int i=0;i<width;++i) {
                const auto n=radius*equator[i]+Vec3{0,0,z};
                auto c=albedo(id,n);
                if (id==3) c.w=255*weather((i+.5f)/width,v);
                base.pixels[j*width+i]=pack(c);
            }
        });
        levels.emplace_back(std::move(base));
        // Box-filter the smaller maps once. Tiny distant bodies then fetch
        // area averages rather than changing texels each time a pixel moves.
        for (int side=width/2;side>=32;side/=2) {
            const auto& parent=levels.back();
            Texture child(side);
            for (int j=0;j<side/2;++j) for (int i=0;i<side;++i) {
                const int x=i*2,y=j*2;
                child.pixels[j*side+i]=pack(.25f*(parent.at(x,y)+parent.at(x+1,y)+
                    parent.at(x,y+1)+parent.at(x+1,y+1)));
            }
            levels.emplace_back(std::move(child));
        }
    }
};

const Texture& atlas(int id,double density) {
    static std::array<SurfaceMap,10> maps;
    static std::array<std::once_flag,10> init;
    std::call_once(init[id],[id] { maps[id].bake(id); });
    for (const auto& t:maps[id].levels) if (t.width<=density*9 || t.width==32) return t;
    return maps[id].levels.back();
}

// Fine contrast is a reusable periodic noise tile. Warp the sampling point
// in both directions so enlarged coastlines don't resolve into square texels.
const Texture& detailTile() {
    static const Texture texture=[]{
        std::array<Texture,4> levels{Texture(256),Texture(128),Texture(64),Texture(32)};
        unsigned seed=1371467u;
        auto next=[&] {
            seed=1664525u*seed+1013904223u;
            return std::uint8_t(seed>>24);
        };
        for (auto& level:levels) for (auto& pixel:level.pixels)
            pixel=Byte4{next(),next(),next(),next()};
        Texture tile(256);
        strips(128,[&](int j) {
            for (int i=0;i<256;++i) {
                const float u=(i+.5f)/256,v=(j+.5f)/128;
                auto octave=[&](int k) { return levels[k].sample(u,v,true); };
                tile.pixels[j*256+i]=pack(.19f*octave(0)+.26f*octave(1)+.32f*octave(2)+.23f*octave(3));
            }
        });
        return tile;
    }();
    return texture;
}

// Near a craft the visible patch can be smaller than one global texel.
// Resample the actual surface on a dyadic cube grid. Snapping the origin
// to whole texels keeps features still during pans and limits rebuilds.
struct CloseMap {
    Texture map{256};
    int body=-1;
    Vec3 axis{},a{},b{};
    double span=0,x=0,y=0;
    float blend=0,clouds=0;

    void update(int id,Vec3 delta,double distance) {
        blend=id==3 || id==9 || id==4 || id==1?ramp((1.55-distance)*2.5):0;
        if (!blend || distance<=1.) { blend=0; return; }
        clouds=.82f*ramp((distance-1.001)*11);
        const Vec3 up=(-1./distance)*delta;
        const double major=std::max({std::abs(up.x),std::abs(up.y),std::abs(up.z)});
        const auto side=std::abs(up.x)==major?Vec3{up.x/major,0,0}:
                        std::abs(up.y)==major?Vec3{0,up.y/major,0}:Vec3{0,0,up.z/major};
        const double width=std::exp2(std::ceil(std::log2(std::max(1.e-7,2.4*(distance-1)))));
        a={side.z,side.x,side.y}; b={side.y,side.z,side.x};
        const auto snap=[&](Vec3 p) { return std::round(8*dot(up,p)/(major*width))*.125*width; };
        const double u=snap(a),v=snap(b);
        if (body==id && side==axis && span==width && x==u && y==v) return;
        axis=side; body=id; span=width; x=u; y=v;
        strips(map.width/2,[&](int j) {
            const auto row=axis+(y+span*((2*j+1.)/map.width-.5))*b;
            for (int i=0;i<map.width;++i) {
                const auto p=row+(x+span*((i+.5)/map.width-.5))*a;
                const auto n=(1/std::sqrt(dot(p,p)))*p;
                auto c=albedo(id,n);
                if (body==3) {
                    const float u=.5+std::atan2(n.y,n.x)/(2*pi);
                    const float v=.5+std::asin(std::clamp(n.z,-1.,1.))/pi;
                    c.w=255*weather(u,v);
                }
                map.pixels[j*map.width+i]=pack(c);
            }
        });
    }

    float sample(Vec3 n,const Texture& tile,F4& color) const {
        const double d=dot(n,axis);
        if (d<=0) return 0;
        const float u=(dot(n,a)/d-x)/span,v=(dot(n,b)/d-y)/span;
        const float mix=blend*ramp((.495f-std::max(std::abs(u),std::abs(v)))*8.f);
        if (mix<=0) return 0;
        const F4 noise=(tile.sample(8*(u+.5f),8*(v+.5f),true)-127.5f)*.015f;
        color=map.sample(.5f+u+.0016f*noise.x,.5f+v+.0032f*noise.y);
        color.xyz*=1.f+.094f*noise.z;
        if (body==3) color.w*=clouds*(1+.36f*noise.w);
        return mix;
    }
};

F4 planetColor(const Texture& tex,const Texture& tile,const CloseMap& patch,float weight,
               int id,Vec3 n,Vec3 sun,float facing) {
    F4 c{},grain{};
    const float local=patch.blend>0?patch.sample(n,tile,c):0;
    float u=0,v=0;
    if (local<1) {
        u=.5f+std::atan2(float(n.y),float(n.x))/(2.f*std::numbers::pi_v<float>);
        v=.5f+std::asin(std::clamp(float(n.z),-1.f,1.f))/std::numbers::pi_v<float>;
        const float detail=weight*ramp(facing*4.f)*ramp(12.f*std::min(v,1-v));
        if (detail>.001f)
            grain=detail*(tile.sample(14*u,14*v,true)-127.5f)*.015f;
        auto base=tex.sample(u+.00060f*grain.x,v+.0012f*grain.y);
        base.xyz*=1.f+.053f*grain.z;
        c=local*c+(1-local)*base;
    }
    if (id==0) return (.76f+.54f*facing)*c;
    const float mu=dot(n,sun);
    const float solar=std::sqrt(std::max(0.f,mu));
    if (id==3) {
        const float cloud=sat(c.w/255+.19f*grain.w*ramp(c.w*.027f));
        const float day=ramp((mu+.12f)*4.3f);
        const float dusk=day*(1-ramp((mu+.01f)*4));
        const float exposure=.13f+.19f*day+.80f*solar;
        const F4 cirrus=F4{237,245,255,0}*(1.f+.075f*grain.z);
        c=(1-cloud)*c+cloud*cirrus;
        c=exposure*c+(1-day)*F4{2,5,11,0};
        c+=dusk*(.7f+cloud)*F4{26,3,-12,0};
        // A grazing ray crosses a longer column of air. The low blue
        // shoulder is broad and the white core hugs the tangent line.
        const float slant=1-facing;
        const float haze=slant*(.32f+.68f*slant);
        const float lit=.045f+.96f*ramp((mu+.17f)*3.2f);
        const F4 rim=lit*(F4{33,129,249,0}+haze*haze*F4{158,99,10,0});
        return c*(1-.82f*haze)+haze*rim;
    }
    float light=.155f+.965f*solar;
    if (local<1 && (id==1 || id==4 || id==9)) {
        // Shallow relief comes from the same height field as the flight mesh.
        // Project its finite differences onto the local east and north axes.
        const float du=1.f/tex.width;
        const float east=(n.x*sun.y-n.y*sun.x),north=sun.z-n.z*mu;
        const float slope=east*(tex.sample(u+du,v).w-c.w)+north*(tex.sample(u,v+2*du).w-c.w);
        light*=1.f-(1-local)*std::clamp(slope*.004f,-.5f,.64f);
    }
    return c*light;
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

void shadeMap(const View& view,int id,Vec3 center,Vec3 sun,double radius,const MapTile& tile) {
    // All ray math stays in doubles and planet radii. Form the perpendicular
    // directly to retain accuracy for nearly tangent rays and small bodies.
    const Vec3 delta=(1./radius)*(center-view.eye);
    const double distance=norm(delta);
    const double density=view.focal*tile.w/tile.width/std::max(.01,distance-1);
    const auto& tex=atlas(id,density);
    const auto& tileNoise=detailTile();
    const float detail=ramp((density-120.)/250.);
    static thread_local CloseMap local;
    local.update(id,delta,distance);
    const auto& patch=local;
    const auto right=(tile.width/(tile.w*view.focal))*view.right;
    const auto down=(-tile.height/(tile.h*view.focal))*view.up;
    const auto corner=view.forward+((tile.left-view.cx)/view.focal)*view.right+
                      ((tile.top-view.cy)/view.focal)*view.up;
    strips(tile.h,[&](int j) {
        const auto start=corner+(j+.5)*down;
        auto* row=tile.pixels+4*j*tile.w;
        for (int i=0;i<tile.w;++i) {
            const auto ray=start+(i+.5)*right;
            const auto d=dot(delta,ray);
            if (d<=0) continue;
            const double rr=1/dot(ray,ray);
            const auto off=(d*rr)*ray-delta;
            const double disc=1-dot(off,off);
            F4 color;
            if (disc>0) {
                const auto n=off-std::sqrt(disc*rr)*ray;
                color=planetColor(tex,tileNoise,patch,detail,id,n,sun,std::sqrt(disc));
                color.w=255;
            } else if (id==3 && disc>-.13) {
                // Approximate the thin atmospheric shell beyond the solid
                // limb. Use premultiplied alpha so the stars show through.
                const float day=ramp((dot(off,sun)+.17f)*3.2f);
                const float halo=std::exp(67.f*float(disc)),core=halo*halo*halo;
                const float alpha=.94f*halo+.06f*core;
                color=(.045f+.95f*day)*(halo*F4{24,102,227,0}+core*F4{163,118,28,0});
                color.w=255*alpha;
            } else continue;
            const auto p=pack(color);
            std::memcpy(row+4*i,&p,4);
        }
    });
}

void shade(const View& view, const Globe& body, Vec3 point, double halfWidth,
           std::uint8_t* pixels, int side) {
    const Vec3 toCenter = point - view.eye;
    const double r = body.radius;
    const double increment = 2*halfWidth/side;
    if (body.surface!=Surface::sandbox)
        return shadeMap(view,body.surface==Surface::moon?9:3,point,body.sunlight,r,
            {body.center.x-halfWidth,body.center.y+halfWidth,2*halfWidth,2*halfWidth,pixels,side,side});
    // Stylized distant light from the upper left of the view.
    const Vec3 sun = (-.70)*view.right + .52*view.up - .49*view.forward;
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
            const Vec3 c = material(normal,body.index,chord/r,sun);
            auto* p = pixels + 4*(j*side+i);
            p[0] = std::uint8_t(std::clamp(c.x,0.,255.));
            p[1] = std::uint8_t(std::clamp(c.y,0.,255.));
            p[2] = std::uint8_t(std::clamp(c.z,0.,255.));
            p[3] = 255;
        }
    }
}
} // namespace viewer
