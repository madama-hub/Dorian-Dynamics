#include "weather.hpp"

#include <algorithm>
#include <cmath>
#include <dispatch/dispatch.h>

namespace viewer::three {
namespace {
template<class F> void rows(int count,F run) {
    // Limit scheduling overhead, including when a bitmap is drawn offscreen.
    const int groups=std::min(count,24);
    auto slice=[&](size_t k) {
        for(int y=int(k)*count/groups;y<int(k+1)*count/groups;++y) run(y);
    };
    dispatch_apply_f(groups,dispatch_get_global_queue(QOS_CLASS_USER_INITIATED,0),&slice,
        [](void* f,size_t k){(*static_cast<decltype(slice)*>(f))(k);});
}
float sat(float v) { return std::clamp(v,0.f,1.f); }
float smooth(float t) { t=sat(t); return t*t*(3-2*t); }
float range(float a,float b,float x) { return smooth((x-a)/(b-a)); }
float mix(float a,float b,float t) { return a+(b-a)*t; }

float hash(unsigned x,unsigned y) {
    unsigned i=0x9e3779b9u*x+0x85ebca6bu*y+73191;
    i^=i>>16; i*=0x7feb352du; i^=i>>15; i*=0x846ca68bu; i^=i>>16;
    return float(int(i))*(1.f/2147483648.f);
}
float noise(float u,float v,int period) {
    const int x=int(std::floor(u)),y=int(std::floor(v)),mask=period-1;
    const auto a=smooth(u-x),b=smooth(v-y);
    return mix(mix(hash(x&mask,y&mask),hash((x+1)&mask,y&mask),a),
               mix(hash(x&mask,(y+1)&mask),hash((x+1)&mask,(y+1)&mask),a),b);
}

// Generate a seamless, band-limited turbulence tile once. Two independent
// displacements break up the grid. The small octaves give ragged edges.
class Turbulence {
    static constexpr int side=Weather::cloudSide,mask=side-1;
public:
    std::vector<float> tile=std::vector<float>(side*side);
    Turbulence() {
        rows(side,[&](int y) {
            for(int x=0;x<side;++x) {
                float u=float(x)/side,v=float(y)/side;
                const float dx=.035f*noise(8*u,8*v,8)+.008f*noise(32*u,32*v,32);
                const float dy=.037f*noise(8*v+3,8*u+5,8)+.009f*noise(32*v,32*u+7,32);
                u+=dx; v+=dy;
                float sum=0,weight=.62f;
                for(int k=16;k<=512;k*=2) {
                    sum+=weight*noise(k*u,k*v,k);
                    weight*=.63f;
                }
                tile[side*y+x]=sum;
            }
        });
    }
    float operator()(float x,float y) const {
        const int i=int(std::floor(x)),j=int(std::floor(y));
        const int a=(j&mask)*side,b=((j+1)&mask)*side;
        const int l=i&mask,r=(i+1)&mask;
        return mix(mix(tile[a+l],tile[a+r],x-i),mix(tile[b+l],tile[b+r],x-i),y-j);
    }
};
const Turbulence& turbulence() {
    static const Turbulence tile;
    return tile;
}

// Blend three projections rather than stretching one longitude texture
// across both poles. The coordinates rotate with the planet, never the lens.
float field(const Turbulence& t,V n,float scale) {
    const float x=n.x,y=n.y,z=n.z;
    const float a=x*x,b=y*y,c=z*z;
    // Let nearly edge-on projections fall to zero continuously. Near the
    // launch meridian this fetches one projection instead of all three.
    const float yz=std::max(0.f,a*a-.002f),zx=std::max(0.f,b*b-.002f),
                xy=std::max(0.f,c*c-.002f);
    float sum=0;
    if (yz>0) sum+=yz*t(y*scale,z*scale+143);
    if (zx>0) sum+=zx*t(z*scale,x*scale+719);
    if (xy>0) sum+=xy*t(x*scale,y*scale+367);
    return sum/(xy+zx+yz);
}

// Shared by the orbital globe and the atmospheric shell. At planetary
// distances the map only resolves these two broad turbulence octaves.
float fronts(float broad,float medium,float far) {
    return (.33f+.45f*far)*broad+.62f*medium;
}

struct Layer {
    float r=0,g=0,b=0,a=0;
    void add(float red,float green,float blue,float alpha) {
        r=mix(r,std::min(red,255.f),alpha); g=mix(g,std::min(green,255.f),alpha);
        b=mix(b,std::min(blue,255.f),alpha);
        a+=alpha*(1-a);
    }
    unsigned pack() const {
        auto byte=[](float v){return unsigned(std::clamp(v+.5f,0.f,255.f));};
        return byte(255*a)<<24|byte(r)<<16|byte(g)<<8|byte(b);
    }
};

struct SkyRays {
    const world::Location& loc;
    const Sky& sky;
    const Turbulence& tile;
    double radius,eyeR,limb;
    float high;
    V sun; // Sun direction in the same body frame as the density field
    V planet(V v) const { return v.x*loc.east+v.y*loc.up+v.z*loc.south; }
    unsigned sample(V d) const {
        const float elevation=float(d.y+limb);
        const float angle=std::max(0.f,elevation);
        const float below=std::max(0.f,-elevation);
        const float air=sky.air;
        Layer out;
        // A cloud deck at a fixed geometric height. Solve |eye + t*d|² =
        // (R+H)². The nearer root is visible from orbit, the farther from
        // below. Never draw clouds on the opposite side of the solid planet.
        if (loc.body==3) {
            constexpr double top=Weather::deckHeight;
            const double b=eyeR*d.y, c=(eyeR-radius-top)*(eyeR+radius+top);
            const double disc=b*b-c;
            if (disc>0 && (c<0 ? elevation>=0 : b<0)) {
                const double hit=c<0 ? std::sqrt(disc)-b : c/(std::sqrt(disc)-b);
                const V local=(1/(radius+top))*(hit*d+V{0,eyeR,0});
                const V n=planet(local);
                const float mu=dot3(local,sky.sun);
                const float day=range(-.16f,.17f,mu);
                const float slant=std::abs(dot3(d,local));
                const float distance=hit;
                // Large weather fronts, smaller cumulus and wispy edges.
                // Suppress subpixel frequencies at grazing incidence.
                const float far=range(55000,370000,distance);
                const float footprint=distance/std::max(.22f,slant);
                const float fine=1-range(210000,880000,footprint);
                const float near=1-range(18000,90000,footprint);
                const float broad=field(tile,n,4900);
                const float medium=field(tile,n,24700);
                const float detail=fine>0?field(tile,n,109000):0;
                const float wisps=near>0?field(tile,n,490000):0;
                const float density=fronts(broad,medium,far)+
                    .53f*fine*detail+.40f*near*wisps;
                const float cover=range(-.11f,.43f,density);
                const float above=range(-720,850,eyeR-radius-top);
                const float haze=range(0,55000,distance)*(1-above);
                const float fade=range(65,950,distance)*range(.0f,.12f,slant+.04f);
                const float opacity=fade*cover*(.98f-.56f*haze);
                // Project the shadow onto the spherical datum. Trace the
                // ground hit back toward the Sun to find the cloud that
                // actually blocks the light. The coarser field softens it.
                if (c>0 && mu>.035f && elevation<-.018f && opacity<.96f) {
                    const double groundC=(eyeR-radius)*(eyeR+radius);
                    const double farHit=groundC/(std::sqrt(std::max(0.,b*b-groundC))-b);
                    const V ground=farHit*d+V{0,eyeR,0};
                    const double along=dot3(ground,sky.sun);
                    const double gap=top*(2*radius+top);
                    const double towardSun=gap/(std::sqrt(along*along+gap)+along);
                    const V shadow=planet((1/(radius+top))*(ground+towardSun*sky.sun));
                    const float mask=fronts(field(tile,shadow,4900),field(tile,shadow,24700),far);
                    out.add(6,16,40,.35f*range(-.02f,.55f,mask)*range(.035f,.25f,mu)*
                            range(.018f,.2f,below)*range(0,8000,eyeR-radius-top));
                }
                if (opacity>.001f) {
                    // A short second density probe toward the Sun gives
                    // illuminated tops and shaded lee faces. This is a
                    // relief approximation on a shell, not a volume march.
                    const V slope=sun-mu*n;
                    const float nearby=near*wisps,relief=fine*detail;
                    const float ahead=field(tile,n+.0018*slope,24700);
                    const float occlusion=.61f*(medium-ahead)+.30f*relief+.20f*nearby;
                    const float edge=1-cover;
                    const float shade=sat(.45f+.32f*density+occlusion+.26f*edge);
                    const float warm=range(.35f,-.04f,mu);
                    const float glint=range(.70f,1.f,dot3(d,sky.sun))*edge;
                    const float light=mix(.43f,1.08f,shade)*mix(.85f,1.f,above)+.34f*glint;
                    out.add(mix(22,255*light+26*warm,day),mix(32,238*light+17-29*warm,day),
                            mix(56,188*light+70-69*warm,day),opacity);
                }
            }
        }
        // Optical thickness increases toward tangency. Use the actual
        // tangent of the spherical datum, so the band bows with the globe.
        if (high>0 && elevation>-.55f && elevation<.25f) {
            const V normal=normalized(V{0,1,0}+limb*d);
            const float mu=dot3(normal,sky.sun);
            const float daylight=range(-.23f,.16f,mu);
            const float twilight=range(.17f,0,std::abs(mu+.03f));
            const float light=.08f+.92f*daylight;
            const float rim=std::exp(-angle*34.f-below*9.5f);
            const float core=std::exp(-angle*80.f-below*29.f);
            if (loc.body==3) {
                out.add(21*light,113*light,244*light,.97f*air*high*rim);
                out.add((187+68*twilight)*light,(229-70*twilight)*light,
                        (255-143*twilight)*light,.98f*air*high*core);
            } else {
                out.add((sky.haze>>16)*light,((sky.haze>>8)&255)*light,
                        (sky.haze&255)*light,air*high*(.65f*rim+.35f*core));
            }
        }
        return out.pack();
    }
};
}

float Weather::cloudCover(V n) {
    const auto& t=turbulence();
    return range(-.11f,.43f,fronts(field(t,n,4900),field(t,n,24700),1.f));
}

const std::vector<float>& Weather::cloudTile() { return turbulence().tile; }

// Repeatable grain and slope at several spatial frequencies. The GPU
// builds its own mip chain so subpixel relief disappears in the distance.
const std::vector<unsigned>& Weather::surfaceTile() {
    static const auto material=[] {
        std::vector<unsigned> result(tileSide*tileSide);
        auto rock=[](int x,int y) {
            const float u=float(x)/tileSide,v=float(y)/tileSide;
            const float a=noise(8*u,8*v,8);
            return .39f*a+.42f*noise(32*u+a,32*v+a,32)+.28f*noise(128*u,128*v,128)
                +.25f*noise(256*u,256*v,256)+.21f*hash(x&511,y&511);
        };
        // Compute the scalar field once. Wrapped finite differences also
        // give a seamless slope on the boundary of the repeating tile.
        std::vector<float> heights(tileSide*tileSide);
        rows(tileSide,[&](int y){
            for(int x=0;x<tileSide;++x) heights[y*tileSide+x]=rock(x,y);
        });
        rows(tileSide,[&](int y){
            for(int x=0;x<tileSide;++x) {
                const auto f=heights[y*tileSide+x];
                const auto sx=heights[y*tileSide+(x+1)%tileSide]-f;
                const auto sy=heights[((y+1)%tileSide)*tileSide+x]-f;
                const auto channel=[](float v){return unsigned(255*sat(.5f+v));};
                result[y*tileSide+x]=channel(f*.72f)|(channel(sx)<<8)|(channel(sy)<<16)|0xff000000;
            }
        });
        return result;
    }();
    return material;
}

void Weather::update(int w,int h,const world::Location& loc,const Lens& lens,const Sky& sky) {
    // A parked craft, paused shot or overlay redraw reuses the exact ray
    // image. No frame counter or tolerance influences a replay.
    if (width && w==outputWidth && h==outputHeight && loc==lastLocation &&
        lens.eye==lastLens.eye && lens.right==lastLens.right && lens.up==lastLens.up &&
        lens.forward==lastLens.forward && lens.focal==lastLens.focal && lens.cx==lastLens.cx &&
        lens.cy==lastLens.cy && sky.sun==lastSky.sun && sky.air==lastSky.air &&
        sky.haze==lastSky.haze && sky.radius==lastSky.radius) return;
    width=height=0;
    if (sky.air<=0) return;
    const double r=sky.radius,eye=std::max(r,r+lens.eye.y);
    const float high=range(2500,26500,eye-r);
    if (loc.body!=3 && high<=0) return;
    outputWidth=w; outputHeight=h;
    lastLens=lens; lastSky=sky; lastLocation=loc;
    const auto sun=sky.sun.x*loc.east+sky.sun.y*loc.up+sky.sun.z*loc.south;
    const SkyRays rays{loc,sky,turbulence(),r,eye,std::sqrt((eye-r)*(eye+r))/eye,high,sun};
    width=(w+1)/2; height=(h+1)/2;
    pixels.resize(width*height);
    const V right=(w/(width*lens.focal))*lens.right;
    rows(height,[&](int y) {
        const auto start=lens.forward+((lens.cy-(y+.5)*h/height)/lens.focal)*lens.up-
                         (lens.cx/lens.focal)*lens.right;
        for(int x=0;x<width;++x)
            pixels[y*width+x]=rays.sample(normalized(start+(x+.5)*right));
    });
}

void Weather::over(unsigned* image,int w,int h) const {
    if (!width) return;
    // Bilinear reconstruction with premultiplied channels for the software path.
    auto blend=[](unsigned a,unsigned b,unsigned t) {
        const unsigned m=0x00ff00ff;
        auto pair=[&](unsigned x,unsigned y){return (((x&m)*(256-t)+(y&m)*t)>>8)&m;};
        return pair(a,b)|(pair(a>>8,b>>8)<<8);
    };
    rows(h,[&](int y) {
        float v=std::clamp((y+.5f)*height/h-.5f,0.f,float(height-1));
        const auto* top=pixels.data()+int(v)*width;
        const auto* bottom=int(v)+1<height?top+width:top;
        for(int x=0;x<w;++x) {
            float u=std::clamp((x+.5f)*width/w-.5f,0.f,float(width-1));
            const int i=int(u),j=std::min(i+1,width-1);
            const unsigned k=(u-i)*256;
            const auto p=blend(blend(top[i],top[j],k),blend(bottom[i],bottom[j],k),(v-int(v))*256);
            if(p) image[y*w+x]=0xff000000|((p&0xffffff)+
                (blend(image[y*w+x],0,p>>24)&0xffffff));
        }
    });
}
} // namespace viewer::three
