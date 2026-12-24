#include "world.hpp"
#include "raster.hpp"
#include "../simulation/relief.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <vector>

namespace viewer::world {
V downrangeUp() {
    const double theta=downrangeMetres/radius(3);
    return {std::cos(theta),std::sin(theta),0};
}

double padDistance(V earthRelative) {
    const auto up=(1./norm(earthRelative))*earthRelative;
    return radius(3)*norm(up-downrangeUp());
}

namespace {
// Approximate display radii in metres. Earth uses the orbital solver's datum.
// The giants are illustrative cloud decks, not physical landing surfaces.
constexpr double radii[]{695700000,2439700,6051800,6378137,3389500,
                         69911000,58232000,25362000,24622000,1737400};
constexpr double degrees=180/std::numbers::pi;
double dot(V a,V b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
double squared(V a) { return dot(a,a); }
V unit(V a) { return (1/std::sqrt(squared(a)))*a; }
using solar::relief::saturate;
using solar::relief::range;
using solar::relief::smooth;
Color mix(Color a,Color b,double t) {
    t=saturate(t);
    const auto channel=[&](unsigned shift) {
        const double x=(a>>shift)&255,y=(b>>shift)&255;
        return unsigned(x+(y-x)*t+.5)<<shift;
    };
    return channel(16)|channel(8)|channel(0);
}
Color average(Color a, Color b, Color c) {
    // All three sums fit ten bits. Keep channel arithmetic independent.
    return (((a>>16)+(b>>16)+(c>>16))/3)<<16 |
           ((((a>>8)&255)+((b>>8)&255)+((c>>8)&255))/3)<<8 |
           ((a&255)+(b&255)+(c&255))/3;
}

using solar::relief::scramble;
using solar::relief::noise;
using solar::relief::random01;

struct Surface { double elevation; Color color; };

// Broken bands of high cloud. They affect reflected color alone, never the
// contact field. The 2D chart uses this low-cost approximation only.
double clouds(V n) {
    const double bend=.085*noise(7*n)+.016*noise(28*n);
    const V layer{n.x,n.y,2.8*(n.z+bend)};
    const double fronts=.64*noise(15*layer)+.29*noise(35*layer)+.17*noise(91*n);
    const double wisps=.62*noise(64*layer)+.38*noise(177*n);
    return .52*range(.13,.57,fronts)+.19*range(.17,.72,wisps);
}
constexpr Color cirrus=0xf6fcff;

Surface earth(V n) {
    const double shore=solar::relief::continents(n);
    const double latitude=std::abs(n.z);
    const double ice=range(.94,1.0,latitude+.03*noise(21*n));
    if (shore<=0) {
        const double shelf=std::exp(.64*shore);
        const Color water=mix(0x123165,0x36699e,.39+.32*noise(10*n)+.2*noise(31*n));
        return {0,mix(mix(water,0x45c0c6,shelf),0xe2f3ff,ice)};
    }

    const V p=solar::earthRadius*n;
    const auto [rock,hills,grain,rough,level]=solar::relief::land(n,shore);
    const double dry=range(-.34,.4,noise(8*n)+.46-.13*std::abs(29-degrees*std::asin(latitude)));
    const double scatter=.47+.23*rock+.23*grain+.11*rough+.22*hills;
    Color land=mix(0x24654e,0x9fad58,scatter);
    land=mix(land,mix(0xb78b50,0xedd28d,scatter),dry);
    land=mix(land,0xaa906c,range(550,2100,level));
    land=mix(0xe4cc91,land,range(0,.22,shore));
    const double cap=std::max(ice,range(2600,3750,level+1200*latitude+440*hills));
    land=mix(land,0xf2f7fa,cap);

    // In the local patch the rendering and touchdown simulation share a
    // single terrain function. Blend by physical distance, never camera height.
    if (n.x>.99999) {
        const double x=p.y,z=-p.z,d=std::sqrt(x*x+z*z);
        if (d<11500.) {
            const double local=solar::Ground::terrain(x,z);
            const double w=range(3200,11500,d);
            // Cooler forest hollows and sun-dried grass on the exposed
            // ridges, driven by the same world-fixed fields as the hills.
            Color site=mix(0x204b40,0xb7aa65,.47+.41*grain+.19*rough);
            // Mottled mountain bands follow the relief. The surveyed
            // elevation and both pad contact models remain untouched.
            if (d>850) {
                const double strata=noise({x/230.,z/200.,local/67.});
                const double stone=range(72,465,local+163*grain+76*strata);
                const Color ridge=mix(0x313d3c,0xa19a85,.41+.38*strata+.23*rough);
                site=mix(site,ridge,stone);
                site=mix(site,0xcacac0,range(530,870,local+170*strata+111*rough));
            }
            if (x>=-125 && x<=170 && z>=-90 && z<=12 &&
                (z<=-12 || x<=12 || x>=78)) site=mix(0x87909b,0xa5abb2,.5+rough*.25);
            const auto east=x-solar::Ground::campusEast;
            const double extent=std::max(std::abs(east)/194.,std::abs(z)/126.);
            if (extent<1.43) {
                const double band=.5+.5*std::cos(.043*east+.019*z);
                site=mix(mix(0x466948,0x809952,band),site,range(1.,1.43,extent));
            }
            land=mix(site,land,w);
        }
    }
    // Graded apron with a smooth shoulder. Contact and mesh queries
    // both use this fixed patch of the terrain, including on a replay.
    if (std::abs(n.z)<.0006 && n.x>.99) {
        const double metres=6378137.*norm(n-downrangeUp());
        const double shoulder=range(22.,64.,metres);
        const auto meadow=mix(0x153f38,0xc2ae63,.49+.34*grain+.18*rough);
        land=mix(0x78838b,mix(meadow,land,range(950,3700,metres)),shoulder);
    }
    return {level,land};
}

// Round bowls with a raised rim and a smooth ejecta apron. Crater centers
// stay in their own 3D cells, so adjacent cube faces see the same crater.
double crater(V p,double spacing) {
    const V q=(1/spacing)*p+V{.44,.63,.52};
    const V k{std::floor(q.x),std::floor(q.y),std::floor(q.z)};
    const unsigned seed=unsigned(int(k.x))*86069u+unsigned(int(k.y))*53681u+unsigned(int(k.z))*97429u;
    const V c=k+V{.39+.22*random01(seed),.39+.22*random01(seed+1),.39+.22*random01(seed+2)};
    const double r=.14+.18*random01(seed+3);
    const double d=std::sqrt(squared(q-c))/r;
    if (d>=1.2) return 0;
    const double lip=range(.66,1,d)*(1-range(1,1.2,d));
    return spacing*r*(.083*lip-.22*(1-range(.18,1,d)));
}

Surface sample(int body,V n) {
    if (body==3) return earth(n);
    if (body==0) return {0,mix(0xffaf3d,0xffe6a1,.58+noise(24*n))};
    const V p=radii[body]*n;
    const double broad=noise(8*n)+.38*noise(23*n);
    if (body>=5 && body<=8) {
        constexpr Color dark[]{0xa56440,0xb28959,0x479aa3,0x2545a6};
        constexpr Color light[]{0xffe5bc,0xf7dfab,0xa7e8e1,0x61bbef};
        const double bands=.53+.27*std::sin(n.z*43+1.6*broad)+.20*std::sin(n.z*122+3*broad);
        return {0,mix(dark[body-5],light[body-5],bands)};
    }
    const double basins=noise((1./91000.)*p);
    const double ridge=1.-std::abs(noise((1./37000.)*p));
    const double detail=noise((1./350.)*p)+.38*noise((1./34.)*p);
    double relief=1450+640*broad+440*basins+375*ridge*ridge+53*detail;
    const double pattern=.49+.24*broad+.20*basins+.14*detail;
    Color shade;
    if (body==1 || body==9) {
        const double scars=crater(p,65000)+crater(p,8100)+crater(p,760)+crater(p,160);
        relief+=scars;
        if (n.x>.9999) {
            const double r=std::hypot(p.y-33,p.z-75)/53.;
            relief+=10*range(.76,1,r)*(1-range(1,1.32,r))-12*(1-range(.48,.97,r));
        }
        shade=mix(body==1?0x655549:0x444956,body==1?0xc1ac92:0xc9ccd2,pattern);
        shade=mix(shade,0xe2e1d8,.47*range(40,290,scars));
    } else if (body==4) {
        relief+=crater(p,24000)+crater(p,800);
        shade=mix(0x863724,0xe49758,pattern);
        shade=mix(shade,0xece1cf,range(.94,1.,std::abs(n.z)+.037*basins));
    } else {
        shade=mix(0xaa5e2e,0xfbb353,pattern);
    }
    return {relief,shade};
}

// Every cube face uses the same dyadic lattice, so even corners shared by
// three faces have one identity. The two free coordinates occupy 27 bits each.
using Key=std::uint64_t;
Key keyFor(V p) {
    auto code=[](double t){return Key((t+1.)*33554432.);};
    auto pair=[&](Key side,double a,double b){return (side<<54)|(code(a)<<27)|code(b);};
    if (std::abs(p.x)==1) return pair(p.x>0?1:2,p.y,p.z);
    if (std::abs(p.y)==1) return pair(p.y>0?3:4,p.z,p.x);
    return pair(p.z>0?5:6,p.x,p.y);
}
unsigned slotFor(Key k) {
    return scramble(unsigned(k)^scramble(unsigned(k>>32)));
}

struct Sample {
    Key key=0;
    V position{};
    Color color=0;
};
struct Vertex {
    V cube{},point{};
    Color color=0;
    V normal{};
};
struct Cell { int a,b,c,d; Color abc,cda; };

// Keep the level-of-detail choices fixed between nearby views. Choose a
// canonical frame on a power-of-two grid so the same shot after rewind
// depends only on the current state. Only the mesh refinement uses this
// position. The actual eye, surface positions and contact queries stay live.
Location anchor(const Location& view) {
    const double r=radius(view.body);
    const double clearance=std::max(0.,view.altitude-height(view.body,view.up));
    const double step=std::clamp(std::exp2(std::floor(std::log2(2.+clearance/128.))),2.,r/256.);
    const auto snap=[&](double v){ return std::round(v*r/step); };
    const V up=unit({snap(view.up.x),snap(view.up.y),snap(view.up.z)});
    const auto east=std::abs(up.z)>.999 ? unit({0,-up.z,up.y}) : unit({-up.y,up.x,0});
    const V south{east.y*up.z-east.z*up.y,east.z*up.x-east.x*up.z,east.x*up.y-east.y*up.x};
    // A vertical ascent reuses the same ground positions. Within the first
    // 8 m of clearance change only the LOD estimate needs to stay fixed.
    const double verticalStep=std::max(8.,step);
    return {view.body,up,east,south,verticalStep*std::round(view.altitude/verticalStep)};
}

class Globe {
    // Surface samples are cached independently of the observer and transformed
    // in double precision before submission. A collision just evicts one entry.
    std::vector<Sample> cache=std::vector<Sample>(131072);
    std::vector<Vertex> vertices=std::vector<Vertex>(65536);
    std::vector<Key> keys=std::vector<Key>(65536);
    std::vector<Cell> cells;
    Mesh mesh;
    Location observer{},live{};
    struct Mapped { V point; unsigned packed; };
    using Index=std::uint16_t;
    std::vector<Index> used;
    std::vector<std::array<Index,3>> triangles;
    std::vector<Mapped> mapped=std::vector<Mapped>(65536);
    std::vector<three::Face> foliage;
    static constexpr V ring[]{
        {1,0,0},{.809,0,.588},{.309,0,.951},{-.309,0,.951},{-.809,0,.588},
        {-1,0,0},{-.809,0,-.588},{-.309,0,-.951},{.309,0,-.951},{.809,0,-.588}
    };
    using Leaf=std::array<std::uint8_t,3>;
    std::vector<Leaf> leafNormals;
    struct Root { V normal; Surface ground; };
    std::vector<Root> roots=std::vector<Root>(8192);
    // A small local index links a plant to the visible surface at its root.
    // 64 x 12 m covers the 370 m vegetation radius in every direction.
    static constexpr int bins=64;
    struct Link { int face,next; };
    std::array<int,bins*bins> first{};
    std::vector<Link> links;
    // Local soft canopy footprints in metres. Filled only while generating
    // a grove and baked into its terrain colors before the next reprojection.
    static constexpr int grid=136;
    std::array<float,grid*grid> canopy{};
    V center{};
    double R=0,h2=0,limit=0,detail=0,fog2=0,thinning=0;
    bool valid=false,showRunway=false;

    int lookup(Key key,unsigned slot) const {
        int i=int(slot&65535u);
        while (keys[i] && keys[i]!=key) i=(i+1)&65535;
        return i;
    }
    V local(V p) const {
        return {dot(p,observer.east),dot(p,observer.up)-R,dot(p,observer.south)};
    }
    double lodDistanceSquared(V cube) const {
        auto d2=squared(cube-center)+h2;
        if (showRunway && cube.x==1.) {
            // Keep the 34 m strip clear in the overhead map. Otherwise
            // metre-high hills at the corners of a single coarse cell can
            // interpolate straight across the pavement. Apply this bound
            // to both cell splitting and the vertex morph.
            const double x=std::max(0.,std::abs(cube.y-solar::runway::east/R)-65./R);
            const double z=std::max(0.,std::abs(cube.z)-(solar::runway::halfLength+70.)/R);
            d2=std::min(d2,x*x+z*z+(235./R)*(235./R));
        }
        if (thinning<=0) return d2;
        // On Earth the far terrain contributes primarily its silhouette.
        // Roll off angular detail beyond six haze lengths, with the same
        // continuous criterion for edge morphing and cell subdivision.
        const auto t=d2/(d2+fog2);
        return d2*(1+thinning*t*t);
    }
    // Reproject from the unmodified anchor every time. Applying a sequence
    // of incremental motions would introduce drift and make rewind depend
    // on how many frames had been displayed.
    struct Projection {
        V x,y,z,origin;
        V direction(V v) const { return v.x*x+v.y*y+v.z*z; }
        V point(V v) const { return origin+direction(v); }
    };
    Projection projection(const Location& view) const {
        auto rotate=[&](V v) {
            return V{dot(v,view.east),dot(v,view.up),dot(v,view.south)};
        };
        return {rotate(observer.east),rotate(observer.up),rotate(observer.south),
                rotate(R*(observer.up-view.up))};
    }
    void projectVertices(const Location& view) {
        const auto frame=projection(view);
        for (Index i:used) {
            const auto& v=vertices[i];
            mapped[i]={frame.point(v.point),three::packNormal(frame.direction(v.normal))};
        }
    }
    void projectFoliage(const Location& view) {
        if (foliage.empty()) return;
        const auto frame=projection(view);
        auto count=mesh.firstFoliage;
        for (const auto& f:foliage)
            mesh.faces[count++]={frame.point(f.a),frame.point(f.b),frame.point(f.c),f.color};
        // All leafy trees share these 22 normal directions. Rotate the small
        // palette once rather than recomputing normals for each leaf fan.
        if (leafNormals.empty()) return;
        std::array<unsigned,23> palette{};
        for (int i=0;i<10;++i) {
            palette[1+i]=three::packNormal(frame.direction(ring[i]+V{0,.53,0}));
            palette[11+i]=three::packNormal(frame.direction(ring[i]-V{0,.43,0}));
        }
        palette[21]=three::packNormal(frame.y);
        palette[22]=three::packNormal(-1.*frame.y);
        mesh.normals.resize(mesh.firstFoliage+leafNormals.size());
        count=mesh.firstFoliage;
        for (const auto [a,b,c]:leafNormals)
            mesh.normals[count++]={palette[a],palette[b],palette[c]};
    }
    void reproject(const Location& view) {
        projectVertices(view);
        for (size_t t=0;t<triangles.size();++t) {
            const auto [i,j,k]=triangles[t];
            const auto &a=mapped[i],&b=mapped[j],&c=mapped[k];
            mesh.faces[t]={a.point,b.point,c.point,mesh.faces[t].color};
            mesh.normals[t]={a.packed,b.packed,c.packed};
        }
        projectFoliage(view);
    }
    int vertex(V cube,int a=0,int b=0,double side=0) {
        const auto key=keyFor(cube);
        const auto hash=slotFor(key);
        const int i=lookup(key,hash);
        if (keys[i]) return i;
        keys[i]=key;
        // Include split-edge vertices of cells later culled by the limb.
        // A visible coarse neighbor can still use their shared edge.
        used.push_back(Index(i));
        auto& world=cache[hash&(cache.size()-1)];
        if (world.key!=key) {
            const V n=unit(cube);
            const auto s=sample(observer.body,n);
            world={key,(R+s.elevation)*n,s.color};
        }
        auto& v=vertices[i];
        v={cube,local(world.position),world.color};
        if (side>0) {
            // A new midpoint starts exactly on the coarse edge. The 0.75
            // margin exceeds the center-to-corner distance of half a square.
            const double distance=std::sqrt(lodDistanceSquared(cube));
            const double w=smooth((detail-.75-distance/side)*.5);
            if (w<1) {
                const auto midpoint=.5*(vertices[a].point+vertices[b].point);
                v.point=midpoint+w*(v.point-midpoint);
                v.color=mix(mix(vertices[a].color,vertices[b].color,.5),v.color,w);
            }
        }
        return i;
    }
    int middle(int a,int b,double side) {
        return vertex(.5*(vertices[a].cube+vertices[b].cube),a,b,side);
    }
    int extra(int a,int b) const {
        const Key key=keyFor(.5*(vertices[a].cube+vertices[b].cube));
        const int i=lookup(key,slotFor(key));
        return keys[i]?i:-1;
    }
    Color tint(int a,int b,int c) const {
        return average(vertices[a].color,vertices[b].color,vertices[c].color);
    }

    static constexpr unsigned maxCells=25600;
    void divide(int a,int b,int c,int d,double side,double blend=1,Color parent1=0,Color parent2=0) {
        if (cells.size()>maxCells) return;
        const V p=.5*(vertices[a].cube+vertices[c].cube);
        // Keep a conservative angular margin beyond the geometric limb for
        // peaks and the orbiting chase camera, independent of camera heading.
        const double margin=limit+.8*side;
        if (2-2*dot(unit(p),observer.up)>margin*margin) return;
        const double distance2=lodDistanceSquared(p);
        const double span=side*detail;
        if (distance2>=span*span || side<=1./8388608.) {
            const Color abc=mix(parent1,tint(a,b,c),blend),cda=mix(parent2,tint(c,d,a),blend);
            cells.push_back({a,b,c,d,abc,cda});
            return;
        }
        const int ab=middle(a,b,side),bc=middle(b,c,side),cd=middle(c,d,side);
        const int da=middle(d,a,side),mid=middle(a,c,side);
        const double w=smooth(.5*(detail-std::sqrt(distance2)/side));
        const Color abc=tint(a,b,c),cda=tint(c,d,a);
        divide(a,ab,mid,da,side*.5,w,abc,cda);
        divide(ab,b,bc,mid,side*.5,w,abc,abc);
        divide(mid,bc,c,cd,side*.5,w,abc,cda);
        divide(da,mid,cd,d,side*.5,w,cda,cda);
    }

    void face(V n,V u,V v) {
        divide(vertex(n-u-v),vertex(n+u-v),vertex(n+u+v),vertex(n-u+v),2);
    }
    void patch(int a,int b,int c,Color color) {
        auto emit=[&](int i,int j,int k) {
            const auto &p=mapped[i],&q=mapped[j],&r=mapped[k];
            // Write one entry per face. Mesh::tri also appends a flat
            // color once a color stream exists, which would desync it here.
            triangles.push_back({Index(i),Index(j),Index(k)});
            mesh.faces.push_back({p.point,q.point,r.point,color});
            mesh.normals.push_back({p.packed,q.packed,r.packed});
            mesh.colors.push_back({vertices[i].color,vertices[j].color,vertices[k].color});
        };
        // A shared split criterion with detail > 3 limits neighboring levels
        // to a 2:1 ratio. Subdivide only edges with a finer neighbor.
        const int ab=extra(a,b),bc=extra(b,c);
        if (ab<0 && bc<0) { emit(a,b,c); return; }
        if (ab>=0) emit(a,ab,c);
        const auto start=ab>=0?ab:a;
        if (bc>=0) {
            emit(start,b,bc);
            emit(start,bc,c);
        } else emit(start,b,c);
    }

    void shadeUnderTrees() {
        for (Index i:used) {
            auto& v=vertices[i];
            if (std::abs(v.point.x)>390 || std::abs(v.point.z)>390) continue;
            const double x=v.point.x/6.+grid/2,z=v.point.z/6.+grid/2;
            const auto* row=&canopy[int(z)*grid+int(x)];
            const float dx=x-int(x),dz=z-int(z);
            const float shade=std::lerp(std::lerp(row[0],row[1],dx),
                                        std::lerp(row[grid],row[grid+1],dx),dz);
            v.color=mix(v.color,0x0e2925,.72*std::min(1.f,shade));
        }
        for (size_t t=0;t<triangles.size();++t) {
            const auto [i,j,k]=triangles[t];
            const auto& p=vertices[i].point;
            if (std::abs(p.x)>480 || std::abs(p.z)>480) continue;
            mesh.colors[t]={vertices[i].color,vertices[j].color,vertices[k].color};
            mesh.faces[t].color=tint(i,j,k);
        }
    }

    static int bin(double x) {
        return std::clamp(int(x/12.+bins/2),0,bins-1);
    }
    void indexSoil() {
        first.fill(-1);
        links.clear();
        links.reserve(24000);
        for (int t=0;t<int(triangles.size());++t) {
            const auto [i,j,k]=triangles[t];
            const auto a=vertices[i].point;
            if (std::abs(a.x)>500 || std::abs(a.z)>500) continue;
            const auto b=vertices[j].point,c=vertices[k].point;
            const int west=bin(std::min({a.x,b.x,c.x})),east=bin(std::max({a.x,b.x,c.x}));
            const int north=bin(std::min({a.z,b.z,c.z})),south=bin(std::max({a.z,b.z,c.z}));
            for (int z=north;z<=south;++z) for (int x=west;x<=east;++x) {
                auto& index=first[z*bins+x];
                links.push_back({t,index});
                index=int(links.size())-1;
            }
        }
    }
    V planted(V root) const {
        if (observer.body!=3) return root;
        // Interpolate the actual displayed triangle, including LOD morph
        // and campus grading. This never changes the collision surface.
        const auto tile=bin(root.z)*bins+bin(root.x);
        for (int p=first[tile];p>=0;p=links[p].next) {
            const auto [i,j,k]=triangles[links[p].face];
            const auto a=vertices[i].point,u=vertices[j].point-a,v=vertices[k].point-a;
            const auto d=root-a;
            const double area=u.x*v.z-u.z*v.x;
            if (std::abs(area)<1.e-10) continue;
            const double s=(d.x*v.z-d.z*v.x)/area;
            if (s<0 || s>1) continue;
            const double t=(u.x*d.z-u.z*d.x)/area;
            if (t<0 || t+s>1) continue;
            root.y=a.y+s*u.y+t*v.y;
            break;
        }
        return root;
    }

    // These are visual meshes rooted in the body frame. The physics
    // terrain remains the sole contact surface. Keep their face streams in
    // lockstep so reprojecting never has to regenerate a branch or rock.
    void detailFace(V a,V b,V c,Cover kind,Color ca,Color cb,Color cc,Leaf normals={}) {
        const auto tag=unsigned(kind)<<24;
        foliage.push_back({a,b,c,average(ca,cb,cc)});
        mesh.colors.push_back({ca|tag,cb|tag,cc|tag});
        leafNormals.push_back(normals);
    }
    void footprint(V base,double h) {
        const double x=base.x/6.+grid/2,z=base.z/6.+grid/2;
        const double radius=.9+.091*h;
        for (int j=int(z)-2;j<=int(z)+2;++j) for (int i=int(x)-2;i<=int(x)+2;++i) {
            const auto attenuation=1.-((i-x)*(i-x)+(j-z)*(j-z))/(radius*radius);
            if (attenuation>0 && unsigned(i)<grid && unsigned(j)<grid)
                canopy[grid*j+i]+=.083*h*attenuation;
        }
    }

    // Two crossed, tapered strips for the trunk or the fork of a branch.
    void branch(V base,V tip,double width,Color bark) {
        const auto end=mix(bark,0x211e15,.32);
        const auto side=tip-base;
        const double dx=side.x,dy=side.y,dz=side.z;
        const V x=width*unit({dy,-dx,0}),z=width*unit({0,-dz,dy});
        detailFace(base-x,base+x,tip,Cover::bark,bark,bark,end);
        detailFace(base-z,base+z,tip,Cover::bark,bark,bark,end);
    }

    // A clump comprises staggered rings or two fans. Each branch has its own
    // light-facing tips, darker underside and an irregular outer profile.
    // Individual leaf gaps are cut in the Metal material at close range.
    void clump(V center,double radius,double height,unsigned key,Color color,
               Cover kind,int stride) {
        const int offset=int(key%10);
        const auto shade=mix(color,0x0b231f,.53);
        const auto tip=mix(color,0xced06a,.31);
        const auto leader=center+V{0,.48*height,0}+.16*radius*ring[offset];
        const auto foot=center-V{0,.48*height,0};
        struct Sprig { V p; Color c; std::uint8_t normal; };
        auto sprig=[&](int i) {
            const auto j=(i+offset)%10;
            const auto r=radius*(.80+.35*random01(key+41+i));
            const auto rise=height*(stride==1?(i%2?.24:-.23):0.)+
                            height*.23*(random01(key+17+i)-.5);
            return Sprig{center+r*ring[j]+V{0,rise,0},
                mix(shade,tip,.22+.61*random01(key+83+i)),
                std::uint8_t((rise>0?1:11)+j)};
        };
        if (stride==1) {
            // Staggering the two belts gives the larger leader a round
            // shoulder with the same twenty faces as two ten-sided fans.
            auto a=sprig(8),b=sprig(9);
            for (int i=0;i<10;i+=2) {
                const auto c=sprig(i),d=sprig(i+1);
                detailFace(b.p,d.p,leader,kind,b.c,d.c,tip,{b.normal,d.normal,21});
                detailFace(a.p,b.p,c.p,kind,a.c,b.c,c.c,{a.normal,b.normal,c.normal});
                detailFace(b.p,c.p,d.p,kind,b.c,c.c,d.c,{b.normal,c.normal,d.normal});
                detailFace(a.p,c.p,foot,kind,a.c,c.c,shade,{a.normal,c.normal,22});
                a=c; b=d;
            }
            return;
        }
        auto prev=sprig(10-stride);
        for (int i=0;i<10;i+=stride) {
            const auto next=sprig(i);
            detailFace(prev.p,next.p,leader,kind,prev.c,next.c,tip,{prev.normal,next.normal,21});
            detailFace(prev.p,next.p,foot,kind,prev.c,next.c,shade,{prev.normal,next.normal,22});
            prev=next;
        }
    }

    void treeCrown(V base,double h,double distance,unsigned seed) {
        footprint(base,h);
        const auto drift=(.025+.095*random01(seed+12))*h*ring[(seed+3)%10];
        const auto width=h*(.20+.14*random01(seed+13));
        const auto bark=mix(0x34281c,0x786146,random01(seed+18));
        const bool close=distance<133,mid=distance<223;
        const bool leafy=random01(seed+56)>.39;
        const auto trunk=base+drift+V{0,h*(leafy?.68:.88),0};
        const auto foot=base-V{0,.20*h,0};
        branch(foot,trunk,h*(leafy?.029:.021),bark);
        if (leafy) {
            const auto color=mix(0x154738,0x8c9649,random01(seed+5));
            const auto top=trunk+V{0,.06*h,0};
            const double crown=width*(.96+.34*random01(seed+34));
            clump(top,crown,h*(mid?.54:.64),seed+401,color,Cover::broadleaf,distance<276?1:2);
            // Separate leaders grow in a spiral around the trunk. As the
            // tree recedes the outer lobes shrink gradually into the core.
            const int leaders=close?5:mid?3:1;
            for (int k=0;k<leaders;++k) {
                const auto key=seed+503+107*k;
                const double fade=1-range(k>=3?110:k?190:265,k>=3?133:k?223:320,distance);
                const double size=(.60+.35*random01(key))*fade;
                if (size<.08) continue;
                const auto outward=ring[(seed+3*k)%10];
                const auto fork=foot+(.53+.13*random01(key+6))*(trunk-foot);
                const auto outer=base+.73*drift+(.91+.25*random01(key+9))*width*outward+
                    V{0,h*(.48+.23*random01(key+3)),0};
                const auto end=top+fade*(outer-top);
                branch(fork,end,.015*h*fade,bark);
                clump(end,size*crown,.48*h*size,key+1,
                      mix(color,0x0b3529,.12+.24*random01(key+4)),Cover::broadleaf,2);
            }
            return;
        }

        // Conifer boughs droop at the outer edge. The troughs twist around
        // the stem between whorls so the foliage has gaps on every side.
        const auto color=mix(0x0e3734,0x658449,random01(seed+5));
        const auto shade=mix(color,0x082421,.58);
        const auto tips=mix(color,0xaaba64,.25);
        const int tiers=close?6:mid?4:2;
        for (int layer=0;layer<tiers;++layer) {
            const auto key=seed+193*layer;
            const double t=double(layer)/tiers;
            const auto center=base+t*drift+V{0,h*(.11+.77*t),0};
            const auto peak=base+drift+V{0,h*(1.-(tiers-layer-1)*.70/tiers),0};
            const double radius=width*(1-.83*t)*(.81+.30*random01(key+53));
            const int stride=close?1:2;
            auto tip=[&](int i) {
                const auto r=radius*((i%2?.75:.96)+.47*random01(key+11+i));
                return center+r*ring[(key+i)%10]+V{0,h*(.125*random01(key+30+i)-.06),0};
            };
            const auto light=mix(color,tips,.30+.70*t);
            auto last=tip(10-stride);
            for (int i=0;i<10;i+=stride) {
                const auto point=tip(i);
                const auto a=std::uint8_t(1+(key+i+10-stride)%10);
                const auto b=std::uint8_t(1+(key+i)%10);
                detailFace(last,point,peak,Cover::needles,mix(shade,light,.52),
                           mix(shade,light,.23+.69*random01(key+80+i)),light,{a,b,21});
                last=point;
            }
        }
    }

    void scrub(V base,double h,unsigned seed) {
        const auto green=mix(0x284837,0x979351,random01(seed+12));
        const double reach=(.64+.42*random01(seed+3))*h;
        clump(base+V{0,.21*h,0},reach,h,seed,green,Cover::shrub,2);
        // Low side growth on larger bushes gives patches uneven edges.
        if (h>1.10) {
            const auto side=planted(base+.90*reach*ring[seed%10])+V{0,.18*h,0};
            clump(side,.75*reach,.74*h,seed+7,mix(green,0x7d7933,.24),Cover::shrub,2);
        }
    }

    // A broken slab with an inclined cap, sunk into its footing. Offset
    // fragments use the same parent hue as the weathered outcrop.
    void stone(V base,double size,Color surface,unsigned seed) {
        const auto top=base+V{.11*size,size*(.21+.53*random01(seed+5)),.14*size};
        const auto shade=mix(surface,0x291e18,.52),light=mix(surface,0xbaa886,.36);
        auto rim=[&](int i) {
            const auto d=ring[(seed+i)%10];
            return top+size*V{d.x*(.47+.31*random01(seed+i)),.21*d.z+.13*d.x,.49*d.z};
        };
        auto foot=[&](int i) {
            return base+size*(ring[(seed+i)%10]-V{0,.58,0});
        };
        auto a=foot(8),b=rim(8);
        for (int i=0;i<10;i+=2) {
            const auto c=foot(i),d=rim(i);
            detailFace(a,b,c,Cover::stone,shade,surface,shade);
            detailFace(c,b,d,Cover::stone,shade,surface,surface);
            detailFace(b,d,top,Cover::stone,light,light,surface);
            a=c; b=d;
        }
    }

    void scatterFace(V axis,V e,V s,double above,bool low=false) {
        // Fixed cells on the same six faces as the terrain. Discard samples
        // outside a face and compensate for the denser grid near the corners.
        const V up=observer.up;
        const double cosine=dot(up,axis);
        if (cosine<.57) return;
        const double cell=low?8.:32.,reach=low?167.:370.;
        if (above>=reach) return;
        const double radial=R/cosine;
        const int half=1+int(std::ceil((reach+12)/(cell*cosine*cosine)));
        const int ix=int(std::floor(radial*dot(e,up)/cell));
        const int iz=int(std::floor(radial*dot(s,up)/cell));
        if ((std::max(std::abs(ix),std::abs(iz))-half-1)*cell>R) return;
        for (int i=ix-half;i<=ix+half;++i) for (int j=iz-half;j<=iz+half;++j) {
            const unsigned id=unsigned(i)*513133u+unsigned(j)*913313u+(low?361441u:1901u);
            if (low && random01(id+10)>.29) continue;
            const double dx=(i+random01(id))*cell,dz=(j+random01(id+1))*cell;
            if (std::abs(dx)>R || std::abs(dz)>R) continue;
            const auto n=unit(R*axis+dx*e+dz*s);
            const double scale=dot(axis,n);
            if (random01(id+6)>scale*scale*scale) continue;
            if (squared(n-up)*R*R+above*above>(reach+12)*(reach+12)) continue;
            // Adjacent trees form little stands with clearings between
            // them. Every root has its own terrain sample, even on a slope.
            const bool grove=observer.body==3 && random01(id+2)>.24;
            const int count=low?2+int(3*random01(id+4)):grove?2+int(5*random01(id+4)):1;
            for (int k=0;k<count;++k) {
                const auto seed=id+k*1301u;
                const double spread=low?6.:19.;
                const double x=dx+(k?spread*(random01(seed)-.5):0);
                const double z=dz+(k?spread*(random01(seed+1)-.5):0);
                if (std::abs(x)>R || std::abs(z)>R) continue;
                const auto root=k?unit(R*axis+x*e+z*s):n;
                const double d=std::sqrt(squared(root-up)*R*R+above*above);
                if (d>=reach) continue;
                Surface field;
                if (observer.body==3) {
                    // Keep the entire paved shoulder of the recovery site
                    // clear, including the brush and stone scatter pass.
                    if (squared(root-downrangeUp())*R*R<(low?46*46:54*54)) continue;
                    if (root.x>.99) {
                        const double east=root.y*R,south=-root.z*R;
                        const double x=east-solar::Ground::campusEast;
                        if ((std::abs(x)<204 && std::abs(south)<135) ||
                            (std::abs(east-solar::runway::east)<solar::runway::halfWidth+45 &&
                             std::abs(south)<solar::runway::halfLength+375)) continue;
                        if (east>=-133 && east<=178 && south>=-96 && south<=17) continue;
                        if (!low && south<70 && std::abs(east)<105 && south>=0) continue;
                    }
                    auto& stored=roots[scramble(seed)&(roots.size()-1)];
                    if (stored.normal!=root) stored={root,earth(root)};
                    field=stored.ground;
                    if (field.elevation<=.15 || field.elevation>2600) continue;
                } else field=sample(observer.body,root);
                const V base=planted(local((R+field.elevation)*root));
                const auto rock=mix(field.color,0x776a57,.70);
                if (low) {
                    // Irregular herbaceous margins and broken stone share
                    // a shorter draw distance than the woodland behind.
                    const double h=(.47+1.04*random01(seed+125))*(k?.81:1.10)*(1-range(98,reach,d));
                    if (h<.18) continue;
                    if (grove) scrub(base,h,seed);
                    else stone(base,h,rock,seed);
                    if (!k) footprint(base,2.2*h);
                    continue;
                }
                const bool tree=grove && (field.color>>16)<((field.color>>8)&255)+16;
                if (k && !tree) continue;
                const double size=(tree?8.9:2.35)*(.50+random01(seed+3))*(1-range(230,reach,d));
                if (size<.25) continue;
                if (tree) {
                    treeCrown(base,size,d,seed);
                    if (d<185 && (k==0 || random01(seed+700)<.44))
                        scrub(planted(base+.14*size*ring[seed%10]),.18*size,seed+718);
                } else {
                    stone(base,size,rock,seed);
                    if (d<202) stone(planted(base+.86*size*ring[seed%10]),size*.60,rock,seed+303);
                }
            }
        }
    }

public:
    const Mesh& build(const Location& camera,bool anchored=false) {
        if (valid && !anchored && live==camera) return mesh;
        const auto location=anchor(camera);
        const auto& view=anchored?location:camera;
        if (valid && observer==location) {
            if (live.up!=view.up || live.east!=view.east || live.south!=view.south)
                reproject(view);
            live=view;
            return mesh;
        }
        if (observer.body!=location.body) std::fill(cache.begin(),cache.end(),Sample{});
        observer=location;
        live=view;
        valid=true;
        const V up=location.up;
        R=radius(location.body);
        const double heightAboveDatum=std::max(0.,location.altitude);
        const double above=std::max(0.,heightAboveDatum-height(location.body,up));
        center=(1/std::max({std::abs(up.x),std::abs(up.y),std::abs(up.z)}))*up;
        showRunway=location.body==3 && heightAboveDatum<45000. &&
            squared(center-V{1,0,0})*R*R<45000.*45000.;
        const double distance=std::clamp((28.+range(125,600,above)*above)/R,1.e-7,1.);
        h2=distance*distance;
        const double fog=6*(2360+3*heightAboveDatum)/R;
        fog2=fog*fog;
        thinning=observer.body==3?3.*(1.-range(2200,14000,heightAboveDatum)):0.;
        limit=std::sqrt(2*heightAboveDatum/(R+heightAboveDatum))+std::sqrt(21000/R);
        // Estimate the number of distance doublings to the horizon. Reuse
        // close-range detail for a denser globe as the observer moves away.
        const double octaves=std::max(2.2,std::log2(limit/distance)+.5);
        detail=std::sqrt(2020/octaves);
        cells.reserve(maxCells+1);
        used.reserve(30000);
        for (;;) {
            cells.clear();
            used.clear();
            std::fill(keys.begin(),keys.end(),0);
            for (double sign:{-1.,1.}) {
                face({sign,0,0},{0,sign,0},{0,0,1});
                face({0,sign,0},{0,0,sign},{1,0,0});
                face({0,0,sign},{sign,0,0},{0,1,0});
            }
            if (cells.size()<=maxCells) break;
            detail*=.91;
        }
        // Smooth a patch using unit normals of its incident cells. A coarse
        // neighbor must not dominate merely because it covers more area.
        mesh.clear();
        foliage.clear();
        leafNormals.clear();
        triangles.clear();
        triangles.reserve(60000);
        mesh.normals.reserve(60000);
        for (const auto& cell:cells) {
            auto &a=vertices[cell.a],&b=vertices[cell.b],&c=vertices[cell.c],&d=vertices[cell.d];
            const V x=c.point-a.point,y=d.point-b.point;
            V n{x.y*y.z-x.z*y.y,x.z*y.x-x.x*y.z,x.x*y.y-x.y*y.x};
            if (squared(n)<1e-24) continue;
            n=unit(n);
            if (dot(n,a.point+V{0,R,0})<0) n=-1.*n;
            for (auto v:{&a,&b,&c,&d}) v->normal=v->normal+n;
        }
        projectVertices(view);
        mesh.faces.reserve(60000);
        mesh.colors.reserve(60000);
        for (const auto& cell:cells) {
            patch(cell.a,cell.b,cell.c,cell.abc);
            patch(cell.c,cell.d,cell.a,cell.cda);
        }
        if (above<370 && observer.body!=0 && (observer.body<5 || observer.body==9)) {
            if (observer.body==3) indexSoil();
            canopy.fill(0);
            for (bool low:{false,true}) {
                if (low && observer.body!=3) continue;
                for (double sign:{-1.,1.}) {
                    scatterFace({sign,0,0},{0,1,0},{0,0,-1},above,low);
                    scatterFace({0,sign,0},{0,0,1},{-1,0,0},above,low);
                    scatterFace({0,0,sign},{1,0,0},{0,-1,0},above,low);
                }
            }
            if (observer.body==3) shadeUnderTrees();
        }
        mesh.firstFoliage=foliage.empty()?0:mesh.faces.size();
        mesh.faces.resize(mesh.faces.size()+foliage.size());
        projectFoliage(view);
        return mesh;
    }
    three::Transform pose(const Location& view) const {
        const auto map=projection(view);
        return {map.origin,map.x,map.y,map.z};
    }
};
} // namespace

double radius(int body) { return radii[body]; }
Color surfaceColor(int body,V n) { return sample(body,n).color; }
Color mapColor(int body,V n) {
    const auto c=surfaceColor(body,n);
    return body==3 ? mix(c,cirrus,clouds(n)) : c;
}
double height(int body,V n) { return sample(body,n).elevation; }

static Globe& localGlobe() {
    static thread_local Globe globe;
    return globe;
}

const Mesh& terrain(const Location& location) {
    return localGlobe().build(location);
}

const Mesh& terrain(const Location& location,three::Transform& pose) {
    auto& globe=localGlobe();
    const auto& mesh=globe.build(location,true);
    pose=globe.pose(location);
    return mesh;
}
} // namespace viewer::world
