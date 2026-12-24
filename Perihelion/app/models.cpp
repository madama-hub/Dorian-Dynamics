#include "models.hpp"
#include "docking.hpp"
#include "attached.hpp"
#include "effects.hpp"
#include "finishes.hpp"

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <numbers>

namespace viewer::three {
namespace {
constexpr double tau=2*std::numbers::pi;
constexpr Color porcelain=0xf5f6ef, frost=0xdce5ee, enamel=0xe6e9e5, ocean=0x398fd4;
constexpr Color amber=0xffac44, coral=0xf46443, mint=0x5efad1;
constexpr Color alloy=finish::metal(0x9caec2),steel=finish::metal(0x64778b);
constexpr Color copper=finish::metal(0xd28049),weld=finish::metal(0x778490);
constexpr Color nickel=finish::polished(0xb9c4cd),glass=finish::glazing(0x1e547b);
constexpr Color carbon=finish::matte(0x172638),basalt=finish::matte(0x304359),rubber=finish::matte(0x192331);

V radial(double r,double y,double angle) {
    return {r*std::sin(angle),y,r*std::cos(angle)};
}

// Revolve a continuous profile about +y. Each station colors the preceding
// segment. Equal heights form rings, zero radii form properly closed ends.
struct Ring { double y,r; Color color=0; };
void turn(Mesh& m,V origin,int n,std::initializer_list<Ring> rings,const Hinge* joint=nullptr) {
    for (int i=0;i<n;++i) {
        const auto a=radial(1,0,tau*i/n), b=radial(1,0,tau*(i+1)/n);
        auto previous=*rings.begin();
        for (auto k=rings.begin()+1;k!=rings.end();++k) {
            const V lo=origin+V{0,previous.y,0},hi=origin+V{0,k->y,0};
            const auto p=lo+previous.r*a,q=lo+previous.r*b;
            const auto r=hi+k->r*b,s=hi+k->r*a;
            // Normals follow the slope of each revolved strip. Preserve
            // hard breaks at the tank bands, engine lip and heat shield.
            const V rise{0,previous.r-k->r,0};
            auto point=[&](V v){ return joint?joint->apply(v):v; };
            auto normal=[&](V v){ return packNormal(joint?joint->rotate(v):v); };
            const auto na=normal((k->y-previous.y)*a+rise);
            const auto nb=normal((k->y-previous.y)*b+rise);
            if (previous.r>0) m.smoothTri(point(p),point(q),point(r),k->color,na,nb,nb);
            if (k->r>0) m.smoothTri(point(p),point(r),point(s),k->color,na,nb,na);
            previous=*k;
        }
    }
}

void panel(Mesh& m,V base,double angle,double radius,double height,double width,Color c) {
    const auto p=base+radial(radius,0,angle);
    const auto t=radial(width*.5,0,angle+tau*.25);
    const V up{0,height,0};
    m.quad(p-t,p+t,p+t+up,p-t+up,c);
}

// Painted stencils use the same local axes on the vehicle skin, hangar wall
// and pad. Each digit occupies one unit square about its center.
void stencil(Mesh& m,V center,V right,V up,int digit,Color c) {
    constexpr int mask[]{0x3f,0x06,0x5b,0x4f,0x66};
    auto stripe=[&](int bit,double x,double y,double w,double h) {
        if (!(mask[digit]&(1<<bit))) return;
        const auto p=center+x*right+y*up;
        const auto a=(w*.5)*right,b=(h*.5)*up;
        m.quad(p-a-b,p+a-b,p+a+b,p-a+b,c);
    };
    stripe(0,0,.43,.70,.14);
    stripe(1,.38,.225,.24,.39);
    stripe(2,.38,-.225,.24,.39);
    stripe(3,0,-.43,.70,.14);
    stripe(4,-.38,-.225,.24,.39);
    stripe(5,-.38,.225,.24,.39);
    stripe(6,0,0,.70,.12);
}

void hullMark(Mesh& m,double r,double y,double h,int sides,int number,Color trim) {
    // Keep digits just above two adjacent flat facets of the cylinder.
    const double inset=r+.012;
    const double width=std::min(h*.58,1.54*r*std::sin(tau/(2*sides)));
    for (int j=0;j<4;++j) for (int i=0;i<2;++i) {
        const double a=tau*(j*.25+(i+.5)/sides);
        stencil(m,radial(inset,y,a),radial(width,0,a+tau*.25),{0,h,0},i?number:0,basalt);
        panel(m,{0,y-h*.69,0},a,inset,h*.08,width,trim);
    }
}

// Painted geometry uses tank coordinates. Each strip spans at most one
// facet, keeping the outer paint on the hull even when seen edge-on.
// The diagonal split in the mark is a rising trajectory through a D.
void insignia(Mesh& m,double angle,double y,double size,Color trim) {
    auto stripe=[&](double x0,double x1,double lo0,double lo1,double hi0,double hi1,Color c) {
        const int steps=std::max(1,int(std::ceil((x1-x0)*size/.4)));
        auto point=[&](double u,double a,double b) {
            return radial(2.212,y+size*std::lerp(a,b,u),angle+size*std::lerp(x0,x1,u)/2.2);
        };
        auto lo=point(0,lo0,lo1),hi=point(0,hi0,hi1);
        for (int i=1;i<=steps;++i) {
            const auto nextLo=point(double(i)/steps,lo0,lo1),nextHi=point(double(i)/steps,hi0,hi1);
            if (nextHi==nextLo) m.tri(lo,nextLo,hi,c);
            else m.quad(lo,nextLo,nextHi,hi,c);
            lo=nextLo;
            hi=nextHi;
        }
    };
    stripe(-.48,-.29,-.23,-.09,.5,.5,carbon);
    stripe(-.29,.04,.32,.32,.5,.5,carbon);
    stripe(.04,.21,.32,.265,.5,.463,carbon);
    stripe(.21,.41,.265,.356,.463,.356,carbon);
    stripe(-.26,.04,-.5,-.5,-.32,-.32,carbon);
    stripe(.04,.23,-.5,-.45,-.32,-.22,carbon);
    stripe(.23,.48,-.45,-.20,-.22,.13,carbon);
    stripe(-.59,.60,-.60,.31,-.34,.31,trim);
}

// The registration on the middle tank reads along the vehicle axis.
// Chamfered strokes stay legible on a distant chase camera.
void wordmark(Mesh& m,double angle,double y,double scale) {
    auto stroke=[&](int i,double x0,double y0,double x1,double y1) {
        const auto dx=x1-x0,dy=y1-y0;
        const double inv=.085/std::hypot(dx,dy);
        auto point=[&](double x,double h,double side) {
            return radial(2.214,y+scale*(i-.5*5+x+dy*inv*side),
                          angle-scale*(h-dx*inv*side)/2.2);
        };
        const int steps=std::max(1,int(std::ceil(std::abs(dy)*scale/.40)));
        V a=point(x0,y0,-1),b=point(x0,y0,1);
        for (int k=1;k<=steps;++k) {
            const double x=x0+dx*k/steps,h=y0+dy*k/steps;
            const V c=point(x,h,-1),d=point(x,h,1);
            m.quad(a,c,d,b,carbon);
            a=c;
            b=d;
        }
    };
    stroke(0,-.31,-.48,-.31,.48);
    stroke(0,.31,-.25,.31,.25);
    for (double s:{-1.,1.}) {
        stroke(0,-.31,.40*s,.18,.40*s);
        stroke(0,.12,.42*s,.33,.23*s);
        stroke(1,-.16,.40*s,.16,.40*s);
        stroke(1,.31*s,-.25,.31*s,.25);
        for (double t:{-1.,1.})
            stroke(1,.12*t,.42*s,.33*t,.23*s);
    }
    stroke(2,-.31,-.48,-.31,.48);
    stroke(2,-.31,.40,.25,.40);
    stroke(2,.25,.46,.25,-.04);
    stroke(2,-.31,.015,.25,.015);
    stroke(2,.035,.02,.36,-.45);
    stroke(3,0,-.43,0,.43);
    for (double s:{-1.,1.}) stroke(3,-.24,.40*s,.24,.40*s);
    stroke(4,-.37,-.46,-.03,.45);
    stroke(4,.03,.45,.37,-.46);
    stroke(4,-.24,-.17,.24,-.17);
    for (double x:{-.31,.31}) stroke(5,x,-.48,x,.48);
    stroke(5,-.31,.43,.31,-.43);
}

void engine(Mesh& m,V origin,double radius,int sides,Color trim,solar::Deflection def={}) {
    const auto joint=gimbal(origin,def);
    turn(m,origin,sides,{
        {.90,0},{.9,.45*radius,finish::matte(0x080f1c)},{.14,.84*radius,finish::matte(0x241d24)},
        {0,.91*radius,finish::metal(0x68423a)},{0,radius,nickel},{.075,radius,trim},
        {.16,.975*radius,finish::metal(0x594a44)},{.38,.89*radius,finish::metal(0x74625c)},
        {.53,.81*radius,finish::metal(0x46434a)},{.58,.81*radius,nickel},
        {.70,.72*radius,finish::metal(0x625054)},{.88,.59*radius,finish::metal(0x413b44)},
        {1.38,.38*radius,carbon},{1.59,.48*radius,copper},{1.68,.54*radius,alloy},
        {1.96,.48*radius,steel}
    },&joint);
    // Two pairs of hydraulic struts connect a fixed thrust plate to the
    // moving throat. Every bell has its own bearing at the same axial level.
    for (int i=0;i<4;++i) {
        const double a=tau*(i+.5)/4;
        const V fixed=origin+radial(.83*radius,1.94,a);
        const V moving=joint.apply(origin+radial(.53*radius,.97,a));
        const V sleeve=fixed+.55*(moving-fixed);
        // Adjacent lengths share a bore. Omit their hidden end caps.
        const V axis=normalized(moving-fixed),u=normalized(cross3(axis,V{0,0,1})),v=cross3(axis,u);
        const V rim=sleeve+.09*(moving-fixed);
        V p=radius*u;
        for (int j=1;j<=6;++j) {
            const V q=radius*(std::cos(j*tau/6)*u+std::sin(j*tau/6)*v);
            m.quad(fixed+.068*p,fixed+.068*q,sleeve+.068*q,sleeve+.068*p,steel);
            m.quad(sleeve+.068*p,sleeve+.068*q,rim+.068*q,rim+.068*p,amber);
            m.quad(rim+.068*p,rim+.068*q,rim+.044*q,rim+.044*p,carbon);
            m.quad(rim+.044*p,rim+.044*q,moving+.044*q,moving+.044*p,nickel);
            p=q;
        }
    }
}

// Two sets of radial and axial nozzles, plus tangential nozzles on the
// north/south pods. The glow and the hardware share these dimensions.
constexpr double podRadius=2.43,portLength=.35,lowBank=2.42;
double highBank(const solar::Stage& s) { return s.height()-.47; }
void reactionPorts(Mesh& m,V base,const solar::Stage& stage) {
    for (double y:{lowBank,highBank(stage)}) for (V side:{V{1,0,0},V{-1,0,0},V{0,0,1},V{0,0,-1}}) {
        const auto center=base+V{0,y,0}+podRadius*side;
        m.box(center-.11*side,{.56,.52,.56},steel);
        m.box(center,{.47,.43,.47},basalt);
        m.box(center+V{0,.137,0},{.484,.052,.484},amber);
        auto nozzle=[&](V axis) {
            const V end=center+portLength*axis;
            const V u=axis.y?V{1,0,0}:V{0,1,0},v=cross3(axis,u);
            V a=u;
            for (int i=1;i<=6;++i) {
                const V b=std::cos(i*tau/6)*u+std::sin(i*tau/6)*v;
                const V foot=center+.22*axis;
                m.quad(foot+.077*a,foot+.077*b,end+.124*b,end+.124*a,alloy);
                m.quad(end+.124*a,end+.124*b,end+.099*b,end+.099*a,nickel);
                m.tri(end+.099*a,end+.099*b,end-.073*axis,finish::matte(0x0b121e));
                a=b;
            }
        };
        nozzle(side);
        nozzle({0,y==lowBank?-1.:1.,0});
        if (side.z!=0) {
            nozzle({1,0,0});
            nozzle({-1,0,0});
        }
    }
}

void stageMesh(Mesh& m,const solar::Stage& stage,double y,bool topMounted,bool selected,int number=0,
               solar::Deflection def={},solar::Stress stress={},bool missingBells=false) {
    constexpr Color tankTrim[]{0x168fc6,0xf19232,0x7185cf,0x129783};
    constexpr Color motorTrim[]{copper,0x50c5ff,0xd7b5ee,coral};
    const Color trim=selected?mint:tankTrim[stage.tank];
    const Color motor=selected?mint:motorTrim[stage.engine];
    const int sides=stage.engines>3?10:stage.engines>1?14:24;
    const V base{0,y,0};
    const auto first=m.faces.size();
    if (!missingBells) for (int i=0;i<stage.engines;++i)
        engine(m,base+bell(stage,i),bellRadius(stage),sides,motor,def);
    if (stress.failed() && stress.group<0 && stress.member==solar::Member::engine)
        fracture(m,first,{base+V{0,1.67,0},{1,0,1},26.},{1.6,-1.4,1.1},1.7);
    if (topMounted) {
        // An open lattice connects this thrust frame to the lower stage.
        for (int i=0;i<8;++i)
            m.beam(base+radial(2.07,i%2?1.99:0,tau*i/8),
                   base+radial(2.07,i%2?0:1.99,tau*(i+1)/8),.105,alloy,4);
    }
    turn(m,base,24,{
        {1.90,0},{1.90,2.14,carbon},{2.04,2.20,steel},
        {2.61,2.20,rubber},{2.75,2.20,motor},{3.0,2.2,carbon}
    });
    const auto h=solar::tanks[stage.tank].height;
    for (int i=0;i<stage.tanks;++i) {
        const V foot{0,y+3+i*h,0};
        const double band=std::min(.49,h*.12);
        const Color paint=selected?0xd4fff5:i%2?enamel:porcelain;
        // Make the main thrust skirt and intermediate tank joints distinct.
        // The small edge bevel catches the Sun as the vehicle rolls.
        turn(m,foot,32,{
            {0,2.20},{band*.66,2.2,i?nickel:carbon},{band,2.2,trim},
            {h-.37,2.20,paint},{h-.27,2.20,alloy},
            {h-.19,2.235,nickel},{h-.09,2.235,basalt},{h,2.2,carbon}
        });
        // Keep the manufacturer mark clear of the service panels.
        constexpr double front=tau*3/32;
        for (const double a:{front,front+tau*.5}) {
            if (i==stage.tanks-1 && h>=4.)
                insignia(m,a,foot.y+h*.69,std::min(2.51,.306*h),trim);
            else if (stage.tanks>=2 && i==(stage.tanks-1)/2 && h>=7.)
                wordmark(m,a,foot.y+h*.50,std::min(1.29,.115*h));
        }
        if (h>4.) for (double level:{.14,.86}) {
            const double b=h*level;
            turn(m,foot,32,{{b,2.206},{b+.032,2.206,finish::metal(0xaab4bd)}});
        }
        for (int j=0;j<4;++j) {
            const double a=tau*(j+.81)/4;
            const V socket=foot+V{0,h*.47,0};
            panel(m,socket,a,2.205,.69,.52,alloy);
            panel(m,socket+V{0,.052,0},a,2.22,.58,.42,frost);
            panel(m,socket+V{0,.33,0},a,2.24,.09,.19,carbon);
            panel(m,socket+V{0,.14,0},a,2.24,.052,.25,coral);
            const double b=tau*(j+.94)/4;
            panel(m,socket,b,2.207,.52,.45,weld);
            for (int k=0;k<3;++k) panel(m,socket+V{0,.069+k*.15,0},b,2.218,.084,.35,carbon);
            // Alternating black/white roll references at the engine skirt.
            if (i==0 && h>=4.) {
                for (int k=0;k<4;++k) {
                    const double t=tau*(j*.25+(k+.5)/32);
                    const V p=foot+V{0,band,0};
                    panel(m,p,t,2.196,h*.14-band,.424,carbon);
                    panel(m,p+V{0,.065,0},t,2.207,.11,.418,k==0?amber:trim);
                }
            }
        }
        if (number && i==stage.tanks-1)
            hullMark(m,2.2,foot.y+h*.32,std::min(1.36,h*.205),16,number,trim);
    }
    const auto collar=y+3+stage.tanks*h;
    for (double offset:{-2.18,2.18}) {
        m.box({offset,.5*(y+3+collar),0},{.19,stage.tanks*h,.28},alloy);
        m.box({offset*1.04,.5*(y+3+collar),0},{.046,stage.tanks*h,.14},selected?mint:steel);
        for (int i=0;i<stage.tanks;++i)
            m.box({offset*1.018,y+3+i*h+.22,0},{.24,.16,.34},basalt);
    }
    turn(m,{0,collar,0},32,{
        {0,2.2},{.46,2.2,carbon},{.56,2.2,trim},
        {.77,2.2,steel},{.80,2.2,nickel},{.80,0,carbon}
    });
    reactionPorts(m,base,stage);
}

// Sloped glazing sits in a dark, continuous pressure band.
void capsule(Mesh& m,V origin) {
    turn(m,origin,24,{
        {0,0},{0,2.16,carbon},{.34,2.20,basalt},{.49,2.19,amber},
        {1.56,1.98,porcelain},{2.06,1.83,frost},{2.84,1.55,carbon},
        {3.68,1.16,porcelain},{4.32,.81,frost},{4.60,.55,porcelain},
        {4.68,.46,steel},{4.93,.44,carbon},{5,.32,alloy},{5,0,frost}
    });
    for (int i=0;i<12;++i) {
        const double a=tau*(i-.35)/12,b=tau*(i+.35)/12;
        m.quad(origin+radial(1.862,2.16,a),origin+radial(1.862,2.16,b),
               origin+radial(1.649,2.74,b),origin+radial(1.649,2.74,a),glass);
        m.quad(origin+radial(1.695,2.64,a),origin+radial(1.695,2.64,b),
               origin+radial(1.66,2.74,b),origin+radial(1.66,2.74,a),finish::glazing(0x487899));
        // Heat shield fasteners and dark reaction-control ports.
        const double d=tau*i/12;
        panel(m,origin+V{0,.095,0},d,2.197,.115,.22,weld);
        if (i%3==0) {
            const auto outlet=origin+radial(2.01,1.25,d);
            const auto nozzle=radial(.104,0,d);
            m.cylinder(outlet,outlet+nozzle,.24,.215,alloy,8);
            m.cylinder(outlet+nozzle,outlet+1.11*nozzle,.163,.16,carbon,8);
        }
    }
}

void fin(Mesh& m,double angle,double low,double high,double tip,double sweep) {
    // Thin, solid swept control surface with a colored leading edge.
    const V n=radial(.13,0,angle+tau*.25);
    const V a=radial(1.96,low,angle),b=radial(tip,low+.18,angle),
            c=radial(tip,high-sweep,angle),d=radial(1.96,high,angle);
    m.quad(a+n,b+n,c+n,d+n,basalt);
    m.quad(a-n,d-n,c-n,b-n,steel);
    m.quad(a-n,b-n,b+n,a+n,carbon);
    m.quad(c+n,b+n,b-n,c-n,carbon);
    m.quad(d+n,c+n,c-n,d-n,amber);
}

} // namespace

Transform aircraftPose(V groundPoint,solar::Quaternion q,double pivot) {
    const V up=q.rotate({0,1,0});
    return {groundPoint+pivot*(V{0,1,0}-up),q.rotate({1,0,0}),up,q.rotate({0,0,1})};
}

std::vector<RcsJet> reactionJets(const solar::Stage& stage,V center,V force,V torque) {
    // Allocate the delivered force and torque to visible ports. This is a
    // display equivalent, not a second propellant or saturation model.
    auto mesh=[](V b) -> V { return {b.y,b.x,-b.z}; };
    const V f=mesh(force),moment=mesh(torque)+cross3(mesh(center),f);
    const double hi=highBank(stage),lo=lowBank;
    // For radial jets, Mx = y Fz and Mz = -y Fx about the stage base.
    const double upperX=(-moment.z-lo*f.x)/(hi-lo);
    const double upperZ=(moment.x-lo*f.z)/(hi-lo);
    std::vector<RcsJet> jets;
    auto emit=[&](double y,V side,V exhaust,double amount) {
        if (std::abs(amount)<1.e-9) return;
        const V p=V{0,y,0}+podRadius*side+(portLength+.008)*exhaust;
        jets.push_back({p,exhaust,std::abs(amount)});
    };
    for (double y:{lo,hi}) {
        const double fx=y==hi?upperX:f.x-upperX, fz=y==hi?upperZ:f.z-upperZ;
        V x{-std::copysign(1.,fx),0,0},z{0,0,-std::copysign(1.,fz)};
        emit(y,x,x,fx);
        emit(y,z,z,fz);
        for (double s:{-1.,1.}) {
            // Pure roll. The two tangential jets at each level cancel
            // each other's translation and transverse moment.
            const double spin=s*moment.y/(4*podRadius);
            emit(y,{0,0,s},{-std::copysign(1.,spin),0,0},spin);
            if ((f.y>0)==(y==lo)) {
                const V axis{0,y==lo?-1.:1.,0};
                emit(y,{0,0,s},axis,f.y/4);
                emit(y,{s,0,0},axis,f.y/4);
            }
        }
    }
    return jets;
}

void fireJets(Mesh& m,const std::vector<RcsJet>& jets,double seconds) {
    for (const auto& jet:jets) {
        const V u=jet.exhaust.y!=0?V{1,0,0}:V{0,1,0},v=cross3(jet.exhaust,u);
        const double power=std::min(1.,std::sqrt(jet.force/800.));
        const double pulse=1+.06*std::sin(51*seconds+jet.exit.y);
        for (int layer=0;layer<2;++layer) {
            const double length=(.5+3.4*power)*pulse*(layer?.56:1.);
            auto ring=[&](int side,double t) {
                const double a=tau*side/8;
                const double r=(layer?.082:.105)+t*(layer?.073:.39)*power;
                return jet.exit+(t*length)*jet.exhaust+r*(std::cos(a)*u+std::sin(a)*v);
            };
            auto tint=[&](double t) {
                return (layer?0xd9fcffu:0x7bbaffu)|(unsigned((layer?204:115)*power*(1-t)*(1-t))<<24);
            };
            for (int k=0;k<4;++k) for (int i=0;i<8;++i) {
                const double lo=.25*k,hi=.25*(k+1);
                const auto a=ring(i,lo),b=ring(i+1,lo),c=ring(i+1,hi),d=ring(i,hi);
                const auto start=tint(lo),end=tint(hi);
                m.faces.push_back({a,b,c,tint(.5*(lo+hi))});
                m.colors.push_back({start,start,end});
                m.faces.push_back({a,c,d,tint(.5*(lo+hi))});
                m.colors.push_back({start,end,end});
            }
        }
    }
}

V bell(const solar::Stage& s,int i) {
    if (s.engines==1 || (s.engines==5 && i==4)) return {};
    constexpr double spacing[]{0,0,1.02,1.09,1.22,1.4};
    const int count=std::min(s.engines,4);
    const double offset=count==2 ? tau*.25 : count==4 ? tau*.125 : 0.;
    return radial(spacing[s.engines],0,offset+tau*i/count);
}

double bellRadius(const solar::Stage& s) {
    constexpr double clearance[]{0,1.36,.96,.89,.79,.64};
    constexpr double expansion[]{.94,1.,.88,.98};
    return clearance[s.engines]*expansion[s.engine];
}

void spentStage(Mesh& m,const solar::Stage& stage) {
    if (stage.valid()) stageMesh(m,stage,0,false,false,1);
}

void station(Mesh& m,V center,bool deployArrays) {
    // Pressure vessel, observation band and a recessed forward hatch. Both
    // stacked and free-flight drawings share the same port datum.
    constexpr Color beacon=finish::lamp(0x5efad1);
    if (deployArrays) {
        // The aft cover clears at deployment. Side collars telescope
        // out of the launch envelope, perpendicular to the array spars.
        turn(m,center,32,{{-2.89,0},{-2.89,.76,carbon},{-3,.76,nickel},
            {-3,.98,amber},{-2.86,.98,steel},{-2.86,.93,carbon},{-2.69,.93,basalt},
            {-2.64,1.58,alloy},{-2.61,1.76,steel}});
        for (int side:{-1,1}) {
            const Hinge joint(center,{1,0,0},side*90.);
            turn(m,center,24,{{1.10,1.23},{1.81,1.23,steel},{1.94,1.17,alloy},
                {2.01,1.17,copper},{2.31,.91,porcelain},{2.44,.91,nickel},
                {2.50,.86,carbon},{2.79,.86,basalt},{2.87,.98,alloy},
                {3,.98,amber},{3,.76,nickel},{2.88,.76,basalt},{2.88,0,carbon}},&joint);
        }
    } else turn(m,center,32,{{-3,0},{-3,1.58,carbon},{-2.85,1.76,steel},{-2.61,1.76,basalt}});
    turn(m,center,32,{
        {-2.61,1.76},
        {-2.51,1.76,copper},{-2.15,1.67,frost},{-2.05,1.67,nickel},
        {-.76,1.67,porcelain},{-.65,1.73,alloy},{.11,1.73,basalt},
        {.22,1.67,steel},{1.25,1.67,enamel},{1.35,1.68,copper},
        {1.88,1.68,carbon},{1.96,1.68,nickel},{2.47,1.05,porcelain},
        {2.55,.90,steel},{2.83,.90,carbon},{2.87,.98,alloy},
        {3,.98,amber},{3,.76,nickel},{2.88,.76,basalt},{2.88,0,carbon}
    });
    for (int i=0;i<16;++i) {
        const auto angle=i*tau/16;
        panel(m,center+V{0,1.43,0},angle,1.686,.37,.45,glass);
        panel(m,center+V{0,1.74,0},angle,1.69,.06,.45,finish::glazing(0x669ec8));
        if (i%4==0) panel(m,center+V{0,2.7,0},angle,.913,.09,.26,beacon);
        if (i%4!=0) panel(m,center+V{0,-2.05,0},angle,1.676,1.29,.032,alloy);
    }
    // Orient the serial and running lights toward the two broadside views.
    if (!deployArrays) for (double front:{-1.,1.}) {
        for (int i=0;i<2;++i)
            stencil(m,center+V{front*(i-.5)*.30,-.27,front*1.74},
                    {front*.23,0,0},{0,.49,0},i,frost);
        for (double x:{-.53,.53})
            m.box(center+V{x,-.27,front*1.66},{.12,.08,.04},beacon);
    }
    for (double side:{-1.,1.}) {
        auto point=[&](double x,double y,double z=0.) { return center+V{side*x,y,z}; };
        m.beam(point(1.62,-.25),point(1.92,-.25),.34,alloy,12);
        if (!deployArrays) {
            // Stacked panel packs fit inside the launcher's 2.2 m radius.
            m.box(point(1.91,-.25),{.40,3.54,.92},steel);
            for (int k=0;k<8;++k)
                m.box(point(2.115,-1.72+k*.42),{.02,.37,.79},glass);
            for (double y:{-1.81,-.25,1.31})
                m.box(point(1.91,y),{.44,.095,.99},amber);
            continue;
        }
        // A central spar carries two blankets. Each side is visible when
        // orbiting the vehicle, even with back-face culling enabled.
        m.beam(point(1.92,-.25),point(2.3,-.25),.245,copper,12);
        m.box(point(6.6,-.25),{8.62,.16,.17},nickel);
        for (double sign:{-1.,1.}) {
            const double y=-.25+sign*1.24;
            m.box(point(6.84,y),{8.12,2.16,.063},alloy);
            for (double x:{2.81,10.87}) m.box(point(x,y),{.094,2.33,.115},copper);
            for (int col=0;col<10;++col) for (int row=0;row<3;++row) {
                const double x=3.276+col*.792,h=y+(row-1)*.696;
                const auto cell=finish::glazing((col+row)%3?0x1c3970:0x29508e);
                for (double face:{-1.,1.}) {
                    const auto p=point(x,h,face*.034);
                    const V dx{face*.386,0,0},dy{0,.338,0};
                    m.quad(p-dx-dy,p+dx-dy,p+dx+dy,p-dx+dy,cell);
                }
            }
        }
        m.box(point(10.98,-.25),{.16,.18,.18},side<0?finish::lamp(0xff5634):beacon);
    }
}

Transform stationPort(const Transform& hub,int socket) {
    // Frame::rigid maps mesh (x,y,z) to body (y,x,-z). Use the same
    // turnaround as the docking servo so the visitor becomes a module
    // without flipping its window band or swapping Zenith with Nadir.
    const auto q=solar::Assembly::frame(socket)*solar::Docking::faceBack;
    auto axis=[&](V p){ return p.y*hub.x+p.x*hub.y-p.z*hub.z; };
    return {hub.base+axis(solar::Assembly::port(socket)),axis(q.rotate({0,1,0})),
            axis(q.rotate({1,0,0})),axis(q.rotate({0,0,-1}))};
}

const Mesh& stationSegment(int module,bool selected) {
    // Static geometry is shared by the flight camera and Mission Control.
    // Only the rigid transforms depend on the orbit and mass distribution.
    static const auto rings=[] {
        std::array<Mesh,2> m;
        for (int active:{0,1}) {
            const auto trim=active?finish::lamp(mint):steel;
            turn(m[active],{},24,{{0,.97},{0,1.12,trim},{.13,1.12,trim},
                {.16,1.02,alloy},{.19,.89,basalt}});
            for (int i=0;i<8;++i)
                panel(m[active],{0,.17,0},i*tau/8,.95,.18,.19,i%2?carbon:trim);
        }
        return m;
    }();
    if (!module) return rings[selected];
    static const auto parts=[] {
        std::array<Mesh,solar::modules.size()> models;
        // Survey opens its instrument enclosure into a glazed observatory.
        auto& lab=models[1];
        const auto h=solar::modules[1].height;
        turn(lab,{},24,{{-h+.07,0},{-h+.07,.91,glass},{-h,.91,basalt},{-h,1.14,nickel},
            {-h+.35,1.72,glass},
            {-h+.43,1.76,alloy},{-4.81,2.13,glass},{-4.72,2.14,nickel},
            {-4.53,2.14,mint},{-4.43,2.10,steel},{-2.12,2.10,porcelain},
            {-1.95,2.10,mint},{-1.83,2.10,steel},{-.61,1.02,frost},
            {-.48,.95,steel},{-.19,.95,carbon},{-.12,1.02,copper},{0,1.02,alloy}});
        for (int i=0;i<12;++i) {
            const auto angle=tau*i/12;
            const auto corner=angle+tau/24;
            lab.beam(radial(1.20,-h+.05,corner),radial(1.73,-h+.38,corner),.046,nickel);
            lab.beam(radial(1.73,-h+.38,corner),radial(2.10,-4.78,corner),.05,alloy);
            panel(lab,{0,-3.93,0},angle,2.11,1.24,.79,basalt);
            panel(lab,{0,-3.84,0},angle,2.12,1.06,.62,glass);
            panel(lab,{0,-3.08,0},angle,2.13,.14,.62,finish::glazing(0x74bce4));
        }
        // Cargo sheds its fairing. A ribbed service shell encloses the
        // delivered stores, with gold retaining bands and feed lines.
        auto& depot=models[2];
        const auto length=solar::modules[2].height;
        turn(depot,{},24,{{-length,0},{-length,1.09,basalt},{-6.98,1.57,alloy},
            {-6.41,2.03,frost},{-6.29,2.14,steel},{-6.02,2.14,amber},
            {-5.91,2.04,copper},{-2.09,2.04,enamel},{-1.98,2.14,copper},
            {-1.71,2.14,amber},{-1.59,2.03,steel},{-.68,1.18,alloy},
            {-.48,.97,steel},{-.19,.97,carbon},{-.12,1.02,copper},{0,1.02,alloy}});
        for (int i=0;i<12;++i) {
            const auto angle=tau*i/12;
            depot.beam(radial(2.07,-6.03,angle),radial(2.07,-1.98,angle),.085,i%3?alloy:copper);
            panel(depot,{0,-4.32,0},angle+tau/24,2.06,.64,.78,i%3?basalt:amber);
        }
        station(models[solar::stationModule],{0,-.5*solar::modules[solar::stationModule].height,0},false);
        return models;
    }();
    return parts.at(module);
}

static void assemble(Mesh& m,const solar::Rocket& design,int active,int selected,
                     solar::Deflection def,solar::Stress stress,BendChain bends,
                     const solar::Fragment* lost,bool deployArrays=false) {
    if (!design.valid() || active<0 || active>int(design.stages.size())) return;
    double y=0;
    const bool split=lost && lost->kind==solar::Fragment::Kind::upper;
    const int limit=split?lost->stage:int(design.stages.size());
    if (limit<active || limit>int(design.stages.size())) return;
    std::array<std::size_t,4> above{};
    std::array<double,4> height{};
    for (int i=active;i<limit;++i) {
        const auto& stage=design.stages[i];
        const auto first=m.faces.size();
        stageMesh(m,stage,y,i>active,i==selected,i+1,i==active?def:solar::Deflection{},
                  i==active?stress:solar::Stress{},
                  i==active && lost && lost->kind==solar::Fragment::Kind::engines);
        attached::stage(m,design,i,y,stress,lost?lost->group:-1,lost?lost->copy:0);
        if (stress.failed() && stress.member==solar::Member::stage && i==active)
            fracture(m,first,{{0,y+stage.height(),0},{1,0,1},10.},{.3,-1.7,1.1},2.);
        y+=stage.height();
        above[i]=m.faces.size();
        height[i]=y;
    }
    if (split) m.cylinder({0,y-.09,0},{0,y+.016,0},2.23,2.18,finish::matte(0x563e33),24);
    else if (design.module==0) capsule(m,{0,y,0});
    else if (design.module==1) {
        turn(m,{0,y,0},32,{{0,0},{0,2.2,carbon},{.36,2.2,steel},{.52,2.2,mint},
            {2.6,2.2,frost},{2.74,2.18,alloy},{3.92,1.81,glass},{4.12,1.7,steel},
            {5.4,.58,porcelain},{5.62,.31,carbon},{5.80,0,mint}});
        for(int i=0;i<6;++i) {
            double a=tau*i/6;
            panel(m,{0,y+.87,0},a,2.23,1.35,1.25,steel);
            for(int j=0;j<4;++j) panel(m,{0,y+.92+j*.315,0},a,2.24,.27,1.10,glass);
        }
    } else if (design.module==solar::stationModule) {
        station(m,{0,y+.5*solar::modules[design.module].height,0},deployArrays);
    } else {
        turn(m,{0,y,0},32,{{0,0},{0,2.2,carbon},{.3,2.2,basalt},{1.25,2.66,alloy},
            {1.5,2.66,amber},{4.45,2.66,enamel},{4.66,2.66,amber},{5.5,2.35,porcelain},
            {6.85,.85,frost},{7.2,0,steel}});
        for (double a:{0.,tau*.5})
            panel(m,{0,y+1.5,0},a,2.67,2.95,.12,basalt);
    }
    // Work nose to tail: each lower hinge carries all higher displacements
    // and their local frames. Body (0,-yaw,pitch) maps to (-yaw,0,-pitch).
    for (int k=limit-2;k>=active;--k) {
        const auto [pitch,yaw]=bends[k];
        const V pivot{0,height[k],0};
        const Hinge joint{pivot,{-yaw,0,-pitch},std::hypot(pitch,yaw)*360/tau};
        if (pitch!=0 || yaw!=0) for (std::size_t i=above[k];i<m.faces.size();++i) {
            auto& f=m.faces[i];
            f.a=joint.apply(f.a);
            f.b=joint.apply(f.b);
            f.c=joint.apply(f.c);
            if (i<m.normals.size()) for (auto& n:m.normals[i]) if (n) {
                const V v{double(n&1023)-512,double((n>>10)&1023)-512,double(n>>20)-512};
                n=packNormal(joint.rotate(v));
            }
        }
        auto fold=[&](int side,int row) {
            const double a=tau*side/24,t=.25*row;
            const V bottom=pivot+radial(2.22,-.20,a);
            const V top=joint.apply(pivot+radial(2.21,.17,a));
            return (1-t)*bottom+t*top+radial(row%2?.052:0.,0,a);
        };
        for (int i=0;i<24;++i) for (int j=0;j<4;++j) {
            m.quad(fold(i,j),fold(i+1,j),fold(i+1,j+1),fold(i,j+1),
                   i%6==0?amber:j%2?steel:alloy);
        }
    }
}

void rocket(Mesh& m,const solar::Rocket& d,int active,int selected,
            solar::Deflection def,solar::Stress stress,BendChain bends,bool deployArrays) {
    assemble(m,d,active,selected,def,stress,bends,nullptr,deployArrays);
}

void fragmentMesh(Mesh& m,const solar::Rocket& d,const solar::Fragment& piece,
                  const solar::Fragment* companion,BendChain bends) {
    using Kind=solar::Fragment::Kind;
    const auto k=piece.stage;
    if (piece.kind==Kind::upper) return rocket(m,d,k,-1,{},{},bends);
    if (piece.kind==Kind::core && companion) {
        assemble(m,d,k,-1,{},{},bends,companion);
        if (companion->kind==Kind::engines)
            m.cylinder({0,1.87,0},{0,1.91,0},2.12,2.12,finish::matte(0x543b32),16);
        return;
    }
    if (piece.kind==Kind::attachment && companion) {
        const double y=d.height(companion->stage)-d.height(k);
        attached::loosePart(m,d,piece.group,piece.copy,y);
        return;
    }
    const auto& s=d.stages[k];
    if (piece.kind==Kind::engines) {
        for (int i=0;i<s.engines;++i) engine(m,bell(s,i),bellRadius(s),12,copper);
        m.cylinder({0,1.88,0},{0,2.,0},2.13,2.08,steel,16);
        return;
    }
    if (s.valid()) stageMesh(m,s,0,false,false,k+1);
    attached::stage(m,d,k);
}

void returnCapsule(Mesh& m) { capsule(m,{}); }

void hopper(Mesh& m) {
    engine(m,{0,2.45,0},1.18,16,copper);
    turn(m,{},24,{
        {4.3,0},{4.3,2.05,basalt},{4.58,2.24,steel},{5.96,2.24,carbon},
        {6.35,2.24,amber},{6.58,2.24,basalt},{10.12,2.24,porcelain},
        {10.26,2.24,alloy},{18.35,2.24,frost},{18.52,2.24,alloy},
        {21,2.24,porcelain},{22.55,2.24,carbon},{22.92,2.24,mint},
        {25.58,2.24,frost},{26.88,2.15,porcelain},{28.47,1.89,porcelain},
        {29.96,1.39,porcelain},{31.12,.8,porcelain},{32,0,steel}
    });
    hullMark(m,2.24,14.4,1.31,24,1,coral);
    for (int k=0;k<4;++k) {
        const double a=tau*(k+.5)/4;
        const V top=radial(2.07,8.35,a),foot=radial(4.2,.22,a);
        m.beam(top,foot,.23,carbon,8);
        m.beam(top+.20*(foot-top),top+.66*(foot-top),.249,nickel,8);
        m.beam(top+.62*(foot-top),top+.68*(foot-top),.268,amber,8);
        m.beam(radial(1.85,4.33,a),foot,.16,alloy);
        for (const double side:{-.35,.35})
            m.beam(radial(2.15,5.3,a+side),foot,.11,basalt);
        m.cylinder(foot-V{0,.22,0},foot,.74,.57,carbon,8);
        panel(m,{0,12,0},a,2.25,4.6,.59,steel);
        panel(m,{0,12.12,0},a,2.265,4.32,.43,porcelain);
        panel(m,{0,21.32,0},a,2.25,.78,.62,glass);
        const double b=tau*k/4;
        fin(m,b,5.04,11.38,3.8,4.25);
        fin(m,b,19.5,23.94,3.47,2.4);
        const V hatch=radial(2.09,26.45,b);
        const V out=radial(.23,0,b);
        m.cylinder(hatch,hatch+out,.78,.73,basalt,12);
        m.cylinder(hatch+out,hatch+1.23*out,.57,.53,glass,12);
    }
}

namespace {
void truss(Mesh& m,double h,bool simplified) {
    constexpr double x=-8.8,z=-1.5,w=1.84;
    const int bays=std::clamp(int(h/5.8),3,simplified?4:10);
    const double deck=.91*h, rise=deck/bays;
    // Open lattice with a separate enclosed lift, alternating double braces
    // and service platforms. Keep both swing arms clear of the stack envelope.
    for (double i:{-w,w}) {
        for (double j:{-w,w})
            m.box({x+i,.5*deck,z+j},{.42,deck,.42},basalt);
    }
    m.box({x-.81,.5*deck,z},{1.37,deck,2.25},steel);
    m.box({x-.81,.5*deck,z+1.14},{.52,deck,.13},amber);
    for (int k=0;k<bays;++k) {
        const double a=rise*k,b=a+rise;
        m.box({x,b,z},{4.51,.27,4.52},k%3==0?amber:steel);
        for (double i:{-w,w}) {
            m.beam({x-w,a,z+i},{x+w,b,z+i},.16,steel,4);
            m.beam({x+i,a,z-w},{x+i,b,z+w},.16,steel,4);
            if (simplified) continue;
            m.beam({x+w,a,z+i},{x-w,b,z+i},.13,basalt,4);
            m.beam({x+i,a,z+w},{x+i,b,z-w},.13,basalt,4);
        }
        if (!simplified && (k%2==0 || k==bays-1)) {
            // Thin amber handrails on the inspection landings.
            m.box({x,b+.91,z+2.18},{4.35,.067,.067},amber);
            for (double dx:{-2.12,0.,2.12})
                m.box({x+dx,b+.51,z+2.18},{.063,.82,.063},nickel);
            m.box({x-.81,b-.49,z+1.23},{.78,.44,.09},glass);
        }
    }
    if (!simplified) {
        m.cylinder({x-w,.3,z-2.18},{x-w,deck,z-2.18},.16,.16,alloy,6);
        m.cylinder({x-w+.42,.3,z-2.18},{x-w+.42,deck,z-2.18},.12,.12,coral,6);
    }
    for (double level:{.32,.76}) {
        const double arm=level*h;
        m.box({-4.86,arm,z},{4.8,.46,1.42},steel);
        m.box({-4.86,arm+.25,z},{4.8,.14,1.43},amber);
        for (double side:{z-.58,z+.58})
            m.beam({x+w,arm-.09*h,side},{-2.75,arm,side},.16,basalt,4);
        m.box({-2.53,arm,z},{.52,1.15,1.66},basalt);
        if (!simplified) {
            for (double side:{z-.58,z+.58}) {
                m.box({-4.86,arm+1.1,side},{4.3,.063,.063},amber);
                for (int i=0;i<4;++i)
                    m.box({-6.92+i*1.35,arm+.71,side},{.07,.79,.07},alloy);
            }
            for (int i=0;i<3;++i)
                m.box({-2.53,arm-.29+.29*i,z+.84},{.36,.1,.036},i==1?amber:nickel);
        }
    }
    m.box({x,deck+.48,z},{4.24,.75,3.8},basalt);
    m.box({x,deck+1,z},{4.47,.31,3.96},coral);
    m.box({x,deck+1.19,z},{4.45,.09,3.96},porcelain);
    m.beam({x-.65,deck+1,z},{x-.65,1.06*h,z},.12,steel);
    m.beam({x+.73,deck+1,z},{x+.73,h,z},.11,alloy);
    m.box({x-.65,1.06*h,z},{.42,.39,.42},finish::lamp(coral));
    for (int i=0;i<5;++i)
        m.box({-11.5+i*1.1,.4,-4.2},{.93,.78,.61},i%2?steel:amber);
}

void strip(Mesh& m,double x0,double x1,double z0,double z1,double y,Color color) {
    m.quad({x0,y,z0},{x0,y,z1},{x1,y,z1},{x1,y,z0},color);
}

void roads(Mesh& m,bool simplified) {
    strip(m,-124,168,-29,-20,.03,basalt);
    if (!simplified) {
        for (double z:{-28.7,-20.4}) strip(m,-124,168,z,z+.18,.05,frost);
        for (int x=-121;x<=162;x+=7) strip(m,x,x+3.3,-24.62,-24.38,.05,amber);
        strip(m,10,26,-40,-29,.03,weld);
        for (int i=0;i<=4;++i) strip(m,10.+4*i,10.16+4*i,-39,-31,.05,enamel);
        strip(m,10,26,-39,-38.8,.05,amber);
    }
    for (const double x:{0.,90.}) {
        strip(m,x-3.4,x+3.4,-20,-12,.03,basalt);
        for (double offset:{-3.1,2.85}) strip(m,x+offset,x+offset+.22,-20,-12,.05,amber);
    }
    for (const double x:{-68.,124.}) {
        strip(m,x-19,x+19,-42,-29,.03,steel);
        for (double offset:{-11.,0.,11.}) strip(m,x+offset,x+offset+.18,-40,-29,.05,porcelain);
    }
}

// A 5.8 m equipment truck parked in the maintenance lot makes the height of
// the launch tower legible. All wheels sit outside the central apron.
void truck(Mesh& m,V p) {
    m.box(p+V{0,.68,0},{2.04,.45,5.8},rubber);
    m.box(p+V{0,1.24,1.68},{2.17,.92,2.38},amber);
    m.box(p+V{0,1.99,1.63},{2.07,.76,2.16},glass);
    m.box(p+V{0,2.39,1.64},{2.2,.15,2.3},enamel);
    m.box(p+V{0,2.55,1.59},{1.15,.18,.4},coral);
    m.box(p+V{0,1.45,-1.23},{2.25,1.33,3.3},enamel);
    m.box(p+V{0,1.12,-1.23},{2.28,.22,3.32},ocean);
    m.box(p+V{0,.98,2.90},{.97,.25,.12},carbon);
    for (double side:{-1.,1.}) {
        m.box(p+V{side*.73,1.03,2.91},{.46,.21,.08},finish::lamp(0xfff0cc));
        m.box(p+V{side*1.02,1.98,2.68},{.081,.72,.084},amber);
        for (double dz:{-1.89,1.88}) {
            const auto hub=p+V{side*.85,.47,dz};
            m.cylinder(hub,hub+V{side*.32,0,0},.43,.43,rubber,8);
            m.cylinder(hub+V{side*.32,0,0},hub+V{side*.35,0,0},.21,.21,nickel,6);
        }
    }
}

void hangar(Mesh& m,double x,double z,double h,Color trim,bool simplified) {
    m.box({x,h*.5,z},{38,h,22},frost);
    m.box({x,1.15,z},{38.3,2.3,22.26},steel);
    m.box({x,h-.94,z},{38.32,.64,22.32},trim);
    m.box({x,h+.14,z},{39,.38,23},basalt);
    for (int i=-1;i<=1;++i) {
        const double bay=x+11*i;
        m.box({bay,(h-2.6)*.5,z+11.18},{9.5,h-2.6,.39},basalt);
        m.box({bay,(h-3.04)*.5,z+11.41},{8.86,h-3.04,.17},alloy);
        m.box({bay,.51*h,z+11.53},{8.86,.13*h,.16},glass);
        m.box({bay,h-2.52,z+11.53},{9.86,.22,.71},trim);
        m.box({bay,h+.95,z-4.5},{5.4,1.27,3.84},alloy);
        m.box({bay,h+1.62,z-4.5},{5.7,.29,4.17},porcelain);
        if (!simplified) {
            // Recessed roll-up door seams and individual clerestory panes.
            for (int k=1;k<11;++k) {
                const double y=k*(h-3.04)/11;
                if (std::abs(y-.51*h)<.08*h) continue;
                m.quad({bay-4.4,y,z+11.52},{bay+4.4,y,z+11.52},
                       {bay+4.4,y+.055,z+11.52},{bay-4.4,y+.055,z+11.52},weld);
            }
            for (int k=-2;k<=2;++k) {
                const double px=bay+k*1.64;
                m.quad({px,.446*h,z+11.64},{px+.12,.446*h,z+11.64},
                       {px+.12,.574*h,z+11.64},{px,.574*h,z+11.64},nickel);
            }
            m.box({bay,h+.96,z-2.54},{4.8,.82,.11},basalt);
            for (int k=0;k<3;++k)
                m.box({bay,h+.73+.22*k,z-2.46},{4.8,.08,.08},nickel);
            m.box({bay-4.91,1.3,z+11.36},{.25,2.6,.38},amber);
            m.box({bay+4.91,1.3,z+11.36},{.25,2.6,.38},amber);
        }
    }
    m.box({x+19.15,.59*h,z},{.37,.17*h,21},glass);
    if (!simplified) {
        const auto side=x<0?1.:-1.;
        for (int digit=0;digit<2;++digit)
            stencil(m,{x+side*19.06,.375*h,z+side*(1.15-2.3*digit)},
                    {0,0,-1.85*side},{0,.206*h,0},digit?(x<0?1:2):0,basalt);
        for (int k=0;k<8;++k)
            strip(m,x-16.5+4.7*k,x-16.35+4.7*k,z-11,z+11,h+.35,weld);
    }
}

void storage(Mesh& m,V base,double h,Color accent,bool simplified) {
    turn(m,base,simplified?6:12,{
        {0,3.52},{.8,3.52,basalt},{1.18,3.18,steel},
        {h*.65,3.18,frost},{h*.71,3.18,accent},{h-.6,3.18,porcelain},
        {h,3.02,alloy},{h+.77,2.5,frost},{h+1.32,1.51,porcelain},
        {h+1.53,0,frost}
    });
    m.box(base+V{2.7,.5*h,1.8},{.26,h,.22},steel);
    m.box(base+V{0,h+1.5,0},{.91,.56,.91},basalt);
}

void mast(Mesh& m,double x,double z,double h) {
    m.cylinder({x,0,z},{x,h,z},.32,.11,basalt,6);
    m.box({x,h,z},{3.92,1.33,.58},steel);
    for (double i:{-1.23,0.,1.23}) m.box({x+i,h,z+.32},{.98,1.,.18},finish::lamp(0xffedb5));
}
} // namespace

void pad(Mesh& m,double rocketHeight,bool landing,bool simplified) {
    const Color trim=landing?mint:amber;
    const int sides=simplified?16:32;
    turn(m,{},sides,{{-.58,12},{.01,12,steel},{.01,0,finish::matte(0x414f61)}});
    // Thin paint layers sit just above the apron, with a bright outer guide,
    // a broken inner approach ring, and short bars marking the four axes.
    turn(m,{},sides,{{.024,11.44},{.024,10.96,trim}});
    turn(m,{},sides,{{.026,5.25},{.026,5.,porcelain}});
    if (!simplified) {
        // Scorched central insert surrounded by expansion joints. Alternate
        // a few apron tones without adding per-pixel texture lookups.
        turn(m,{},24,{{.014,4.91},{.014,3.8,finish::matte(0x3c495b)},{.014,2.4,finish::matte(0x343d49)},
                      {.014,1.8,finish::matte(0x2d353d)},{.014,0,finish::matte(0x242c38)}});
        for (int k=0;k<32;++k) {
            const auto a=tau*k/32,b=tau*(k+1)/32;
            const Color tint=finish::matte(k%7==2?0x48576a:k%3?0x435164:0x3e4c5d);
            m.quad(radial(10.91,.013,a),radial(10.91,.013,b),
                   radial(5.32,.013,b),radial(5.32,.013,a),tint);
            const auto edge=radial(.033,0,a+tau*.25);
            const auto p=radial(5.32,.017,a),q=radial(10.91,.017,a);
            m.quad(p-edge,q-edge,q+edge,p+edge,basalt);
            if (k%4==2) {
                const auto ring=radial(9.4,.022,a);
                m.cylinder(ring,ring+V{0,.028,0},.26,.26,rubber,6);
                m.cylinder(ring+V{0,.028,0},ring+V{0,.04,0},.18,.18,steel,6);
            }
        }
        for (double d:{-1.,1.}) for (int i=0;i<2;++i)
            stencil(m,{d*(i-.5)*1.24,.043,d*6.46},{d*.97,0,0},{0,0,-1.62*d},
                    i?(landing?2:1):0,porcelain);
    }
    for (int i=0;i<24;++i) {
        const double a=tau*i/24,d=tau/84;
        m.quad(radial(8,.027,a),radial(8,.027,a+d),
               radial(7.7,.027,a+d),radial(7.7,.027,a),frost);
        if (i%6==0) {
            const V edge=radial(.26,0,a+tau*.25);
            const V p=radial(8.29,.032,a),q=radial(10.47,.032,a);
            m.quad(p-edge,q-edge,q+edge,p+edge,trim);
        }
        if (!simplified && i%3==0 && (landing || i!=18)) {
            const auto p=radial(11.57,0,a);
            m.box(p+V{0,.23,0},{.43,.45,.43},carbon);
            m.box(p+V{0,.55,0},{.46,.21,.46},finish::lamp(trim));
        }
    }
    if (!landing) truss(m,rocketHeight,simplified);
}

void port(Mesh& m,bool simplified) {
    roads(m,simplified);
    hangar(m,-68,-53,13,amber,simplified);
    hangar(m,124,-53,9,ocean,simplified);
    if (!simplified) truck(m,{16,0,-34.8});
    // Oxygen and fuel storage on opposite service aprons, linked by pipes.
    for (int i=0;i<3;++i) {
        const double x=-45.+10*i;
        storage(m,{x,0,-6},i==2?9:13,i==2?amber:ocean,simplified);
        m.beam({x,1.65,-4},{x,1.65,.5},.24,alloy);
    }
    m.beam({-45,1.65,.5},{-12,1.65,.5},.26,frost,8);
    m.beam({-45,1.08,.5},{-12,1.08,.5},.21,amber,8);
    for (int i=0;i<5;++i) m.box({-43.+7*i,.82,.5},{.38,1.65,.61},steel);
    for (int i=0;i<3;++i) {
        const double x=118.+8*i;
        const int sides=simplified?6:12;
        m.cylinder({x,3.4,-15.},{x,3.4,1.},2.75,2.75,frost,sides);
        m.cylinder({x,3.4,1.},{x,3.4,2.7},2.75,1.08,alloy,sides);
        if (!simplified) {
            m.cylinder({x,3.4,2.7},{x,3.4,3.1},.61,.61,ocean,8);
            for (double z:{-12.,-2.})
                m.cylinder({x,3.4,z-.23},{x,3.4,z+.23},2.79,2.79,weld,12);
        }
        for (double z:{-12.,-2.}) m.box({x,.71,z},{5.08,1.41,.84},basalt);
    }
    // A control room with wraparound glazing above a stepped operations block.
    m.box({32,2.8,-69},{35,5.6,14},frost);
    m.box({32,4.15,-69},{35.26,1.43,14.24},glass);
    m.box({32,5.8,-69},{36,.43,15},steel);
    turn(m,{42,0,-69},8,{
        {5.9,3.2},{16.2,2.56,alloy},{17.3,5.31,basalt},
        {17.65,5.35,amber},{20.5,5.92,glass},{20.9,6.32,carbon},
        {21.4,6.32,frost},{21.4,0,steel}
    });
    m.beam({42,21,-69},{42,28,-69},.15,steel);
    m.box({42,28,-69},{.54,.5,.54},finish::lamp(coral));
    if (!simplified) {
        // Window mullions and an antenna cluster at the operations block.
        for (int i=0;i<=13;++i) {
            const double x=15.1+i*2.6;
            m.quad({x,3.44,-61.86},{x+.12,3.44,-61.86},
                   {x+.12,4.86,-61.86},{x,4.86,-61.86},alloy);
        }
        for (int i=0;i<8;++i) {
            const double a=tau*i/8;
            const V origin={42,0,-69};
            m.beam(origin+radial(5.37,17.64,a),origin+radial(5.94,20.5,a),.097,nickel,4);
        }
        for (const double x:{-19.,26.,69.,108.}) mast(m,x,-16,11);
        for (const double x:{-94.,75.,154.}) mast(m,x,-33,14);
    }
}

} // namespace viewer::three
