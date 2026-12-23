#include "placement.hpp"
#include "attached.hpp"
#include "drawing.hpp"
#include "landscape.hpp"
#include <numbers>

namespace viewer::placement {
using namespace drawing;
using namespace three;
using solar::Attachment;
using solar::Aircraft;
using solar::PartKind;
using Edit=Atlas::LayoutEdit;
namespace {
constexpr double pi=std::numbers::pi;
constexpr Color mint=0x75edc1,amber=0xffc674,panel=0x0a1728,cell=0x172b42;
constexpr std::array counts{1,2,3,4,6,8};
constexpr std::array stations{&Aircraft::wingStation,&Aircraft::jetStation,&Aircraft::gearStation,
                               &Aircraft::tankStation,&Aircraft::tailStation};
NSString* name(PartKind p) { return @[@"Fin",@"Booster",@"Side tank",@"Wing panel",@"Jet pod",@"Fuel pod"][int(p)]; }
NSString* fixedName(int i) { return @[@"Main wing",@"Jet pair",@"Main gear",@"Tank pair",@"Tail"][i-1]; }
const auto& groups(const Atlas& a) { return a.airframe?a.airframe->parts:a.blueprint->parts; }
auto& groups(Atlas& a) { return a.airframe?a.airframe->parts:a.blueprint->parts; }
double length(const Aircraft& d) { return solar::airframes[d.airframe].length; }
double center(const Aircraft& d) { return solar::landingGears[d.gear].height+.1; }
double wrap(double a) { return std::remainder(a,2*pi); }
V anchor(const Atlas& a,const Attachment& p,int copy) {
    return a.airframe?attached::anchor(*a.airframe,p,copy):attached::anchor(*a.blueprint,p,copy);
}
Edit::Revision current(const Atlas& a) {
    Edit::Revision r{groups(a),{},a.layout->selected,a.layout->stock};
    if (a.airframe) for(int i=0;i<5;++i) r.stations[i]=(*a.airframe).*stations[i];
    return r;
}
void select(Atlas& a,int index=-1,int stock=0) {
    auto& e=*a.layout;
    e.selected=index;
    e.stock=stock;
    e.ghost.reset();
    e.tool=-1;
    e.copy=0;
    if (index>=0) e.copies=groups(a)[index].copies;
}
void restore(Atlas& a,const Edit::Revision& r) {
    groups(a)=r.parts;
    if (a.airframe) for(int i=0;i<5;++i) (*a.airframe).*stations[i]=r.stations[i];
    select(a,r.selected,r.stock);
}
void remember(Atlas& a,const Edit::Revision& before) {
    auto& e=*a.layout;
    const auto now=current(a);
    if(before.parts==now.parts && before.stations==now.stations) return;
    if(e.undo.size()==64) e.undo.erase(e.undo.begin());
    e.undo.push_back(before);
    e.redo.clear();
}

struct Area {
    double w,h,side,bottom,top;
    explicit Area(NSSize s):w(s.width),h(s.height),side(std::clamp(.19*w,176.,224.)),
        bottom(std::max(80.,(h-440.)*.5)),top(std::min(h-bottom,h-109.)) {}
    bool inside(NSPoint p) const {
        return p.x>side+16 && p.x<w-side-16 && p.y>77 && p.y<h-70;
    }
};

struct Projection {
    Lens lens;
    double height;
    Projection(const Atlas& a,NSSize s):lens(landscape::hangarCamera(a,s)),height(s.height) {}
    NSPoint screen(V p) const {
        auto q=lens.camera(p);
        if (q.z<.1) return {-500,-500};
        const auto v=lens.project(q);
        return {v.x,height-v.y};
    }
    V ray(NSPoint p) const {
        return normalized(lens.forward+((p.x-lens.cx)/lens.focal)*lens.right+
                           ((p.y+lens.cy-height)/lens.focal)*lens.up);
    }
};

// A mouse position defines a ray. Intersect the near side of the hull or,
// outside its silhouette, use the point on the ray nearest the vehicle axis.
// The distance beyond the skin becomes the length of the attachment strut.
Attachment project(const Atlas& a,NSPoint p,NSSize size,Attachment part,int copy=0) {
    const Projection view(a,size);
    const auto ray=view.ray(p);
    const auto& edit=*a.layout;
    const bool plane=bool(a.airframe);
    const V origin=plane?V{0,center(*a.airframe),0}:V{};
    const V axis=plane?V{1,0,0}:V{0,1,0};
    const V eye=view.lens.eye-origin;
    const V u=eye-dot3(eye,axis)*axis,v=ray-dot3(ray,axis)*axis;
    const auto vv=dot3(v,v);
    // Looking down a rocket's axis leaves depth ambiguous. Retain the
    // selected axial position and edit the polar coordinates in its plane.
    if (!plane && vv<.075 && std::abs(ray.y)>.25) {
        double y=part.station*a.blueprint->stages[part.stage].height();
        for(int i=0;i<part.stage;++i) y+=a.blueprint->stages[i].height();
        const auto hit=eye+((y-eye.y)/ray.y)*ray;
        part.angle=wrap(std::atan2(hit.x,hit.z)-copy*2*pi/part.copies);
        part.offset=std::clamp(std::hypot(hit.x,hit.z)-2.2,0.,6.);
        if (edit.snap) {
            part.angle=std::round(part.angle*12/pi)*pi/12;
            part.offset=std::round(part.offset*4)/4;
        }
        return part;
    }
    if (vv<1.e-7) return part;
    const double closest=std::max(.01,-dot3(u,v)/vv),r=norm(u+closest*v);
    double radius=plane?length(*a.airframe)*.054:2.2;
    for (int pass=0;pass<(plane?3:1);++pass) {
        const double t=closest-std::sqrt(std::max(0.,radius*radius-r*r)/vv);
        const V hit=eye+t*ray;
        const double extent=std::hypot(plane?hit.y:hit.x,hit.z);
        double angle=std::atan2(plane?hit.y:hit.x,hit.z);
        double axial=plane?hit.x+.5*length(*a.airframe):hit.y;
        if (edit.snap) {
            angle=std::round(angle*12/pi)*pi/12;
            axial=std::round(axial*4)/4;
        }
        if (plane) {
            part.station=std::clamp(axial/length(*a.airframe),0.,1.);
            part.angle=wrap(copy?pi-angle:angle);
            radius=attached::radius(*a.airframe,part.station,part.angle);
        } else {
            const auto& stages=a.blueprint->stages;
            part.stage=0;
            while (part.stage+1<int(stages.size()) && axial>stages[part.stage].height())
                axial-=stages[part.stage++].height();
            part.station=std::clamp(axial/stages[part.stage].height(),0.,1.);
            part.angle=wrap(angle-copy*2*pi/part.copies);
        }
        part.offset=std::clamp(extent-radius,0.,6.);
        if (edit.snap) part.offset=std::round(part.offset*4)/4;
    }
    return part;
}

struct Mark {
    int index,stock,copy,side;
    NSPoint at;
};
std::vector<Mark> handles(const Atlas& a,NSSize size) {
    const Projection view(a,size);
    std::vector<Mark> result;
    if (a.airframe) for(int k=1;k<=5;++k) for(int s:{1,-1})
        result.push_back({-1,k,0,s,view.screen(attached::handle(*a.airframe,k,s))});
    int index=0;
    for(auto& part:groups(a)) {
        for(int i=0;i<part.copies;++i) result.push_back({index,0,i,1,view.screen(anchor(a,part,i))});
        ++index;
    }
    return result;
}
std::optional<Mark> nearest(const Atlas& a,NSPoint p,NSSize size) {
    double d=15;
    std::optional<Mark> best;
    for(auto& m:handles(a,size)) {
        double r=std::hypot(p.x-m.at.x,p.y-m.at.y);
        if(r<=d) {d=r;best=m;}
    }
    return best;
}
void preview(Atlas& a,NSPoint p,NSSize size) {
    auto& e=*a.layout;
    e.ghost.reset();
    if(e.tool<0 || groups(a).size()>=solar::maxAttachments || !Area(size).inside(p)) return;
    Attachment part{PartKind(e.tool),a.airframe?0:a.selectedStage,.5,0,0,e.copies};
    e.ghost=project(a,p,size,part);
}
void nudge(Atlas& a,Action action) {
    auto& e=*a.layout;
    const int sign=(action==Action::partForward || action==Action::partRight || action==Action::partOut)?1:-1;
    if (e.stock) {
        auto field=stations[e.stock-1];
        auto& v=(*a.airframe).*field;
        if (action==Action::partReset) v=Aircraft{}.*field;
        else if(action==Action::partForward || action==Action::partBack)
            v=std::clamp(v+sign*(e.snap?.25:.05)/length(*a.airframe),0.,1.);
        return;
    }
    if(e.selected<0) return;
    auto& part=groups(a)[e.selected];
    double extent=a.airframe?length(*a.airframe):a.blueprint->stages[part.stage].height();
    if (action==Action::partLeft || action==Action::partRight)
        part.angle=wrap(part.angle+sign*(e.snap?15.:5.)*pi/180.);
    if (action==Action::partForward || action==Action::partBack)
        part.station=std::clamp(part.station+sign*(e.snap?.25:.05)/extent,0.,1.);
    if (action==Action::partIn || action==Action::partOut)
        part.offset=std::clamp(part.offset+sign*(e.snap?.25:.1),0.,6.);
}
} // namespace

// An illustrative full-tank centroid. Core stages use separate engine and
// tank centroids. Bolt-on hardware uses its mounting point as its centroid.
V balance(const Atlas& a) {
    double total=0;
    V sum{};
    auto add=[&](double kg,V p){ sum=sum+kg*p; total+=kg; };
    if (a.airframe) {
        const auto& d=*a.airframe;
        const double L=length(d),y=center(d);
        auto at=[&](double u){return V{(u-.5)*L,y,0};};
        add(solar::airframes[d.airframe].mass,at(.5));
        add(solar::wings[d.wing].mass,at(d.wingStation));
        add(solar::jets[d.engine].mass,at(d.jetStation));
        add(solar::landingGears[d.gear].mass,at(d.gearStation));
        add(solar::tails[d.tail].mass,at(d.tailStation));
        const auto& tank=solar::airTanks[d.tank];
        add(tank.mass+tank.capacity,at(d.tankStation));
    } else {
        const auto& r=*a.blueprint;
        double y=0;
        for (auto& s:r.stages) {
            const double motors=s.engines*solar::engines[s.engine].mass;
            add(motors,{0,y+1.5,0});
            add(s.dryMass()+s.capacity()-motors,{0,y+3+s.tanks*solar::tanks[s.tank].height*.5,0});
            y+=s.height();
        }
        auto& m=solar::modules[r.module];
        add(r.payload+m.addedMass,{0,y+m.height*.5,0});
    }
    for (const auto& part:groups(a)) for(int i=0;i<part.copies;++i)
        add(solar::partMass(part.kind),anchor(a,part,i));
    return (1./total)*sum;
}

bool perform(Atlas& a,Action action) {
    if (!a.assembling()) return false;
    if (action==Action::placeParts && !a.layout) {
        a.layout.emplace();
        return true;
    }
    if (!a.layout) return false;
    auto& e=*a.layout;
    auto& items=groups(a);
    if (action==Action::partCancel && (e.tool>=0 || e.beforeDrag)) {
        if (e.beforeDrag) restore(a,*e.beforeDrag);
        e.beforeDrag.reset();
        e.tool=-1; e.ghost.reset(); e.fromTray=false;
        return true;
    }
    if (action==Action::placeParts || action==Action::partCancel || action==Action::exitGround) {
        a.layout.reset();
        return true;
    }
    if (action==Action::fit || action==Action::resetView) return false;
    if (e.beforeDrag) return true;
    if(action==Action::partTopView || action==Action::partSideView) {
        const bool top=action==Action::partTopView;
        a.chase={0,top?1.52:0.,top && a.blueprint?.73:1.,0};
        return true;
    }
    if (action>=Action::partA && action<=Action::partC) {
        select(a);
        if(items.size()<solar::maxAttachments)
            e.tool=(a.airframe?3:0)+int(action)-int(Action::partA);
        return true;
    }
    if(action==Action::partSelect) { select(a); return true; }
    if(action==Action::partSnap) { e.snap=!e.snap; return true; }
    if(action==Action::partBalance) { e.balance=!e.balance; return true; }
    if(action==Action::partUndo || action==Action::partRedo) {
        auto& from=action==Action::partUndo?e.undo:e.redo;
        auto& to=action==Action::partUndo?e.redo:e.undo;
        if(!from.empty()) {
            to.push_back(current(a));
            restore(a,from.back());
            from.pop_back();
        }
        return true;
    }
    if (action==Action::partNext || action==Action::partPrev) {
        const int n=int(items.size()),count=n+(a.airframe?5:0);
        if (!count) return true;
        const int i=e.stock?n+e.stock-1:e.selected;
        const int next=(i+(action==Action::partNext?1:-1)+count)%count;
        if (next<n) select(a,next);
        else select(a,-1,next-n+1);
        return true;
    }
    const auto old=current(a);
    if(action>=Action::partSym1 && action<=Action::partSymCycle) {
        const int options=a.airframe?2:6;
        const int i=action==Action::partSymCycle?
            (int(std::find(counts.begin(),counts.end(),e.copies)-counts.begin())+1)%options:
            int(action)-int(Action::partSym1);
        if(i>=options) return true;
        e.copies=counts[i];
        if(e.selected>=0) items[e.selected].copies=e.copies;
        if(e.ghost) e.ghost->copies=e.copies;
    } else if (action==Action::partDelete && e.selected>=0) {
        items.erase(items.begin()+e.selected);
        select(a);
    } else if(action==Action::partDuplicate && e.selected>=0 && items.size()<solar::maxAttachments) {
        int kind=int(items[e.selected].kind);
        select(a);
        e.tool=kind;
    } else if(action>=Action::partForward && action<=Action::partReset) nudge(a,action);
    remember(a,old);
    return true;
}

bool down(Atlas& a,Action hit,NSPoint p,NSSize size) {
    auto& e=*a.layout;
    e.start=p;
    e.moving=false;
    e.fromTray=hit>=Action::partA && hit<=Action::partC;
    if(e.fromTray) {
        perform(a,hit);
        return true;
    }
    if (!Area(size).inside(p)) return false;
    if(e.tool>=0) { preview(a,p,size); return true; }
    if(auto h=nearest(a,p,size)) {
        select(a,h->index,h->stock);
        e.copy=h->copy;
        e.side=h->side;
        e.grab={h->at.x-p.x,h->at.y-p.y};
        e.beforeDrag=current(a);
        return true;
    }
    return false;
}

bool hover(Atlas& a,NSPoint p,NSSize size) {
    if (a.layout->tool<0) return false;
    preview(a,p,size);
    return true;
}

void drag(Atlas& a,NSPoint p,NSSize size) {
    auto& e=*a.layout;
    if (std::hypot(p.x-e.start.x,p.y-e.start.y)>2) e.moving=true;
    if(e.tool>=0) {preview(a,p,size);return;}
    if(!e.moving || !e.beforeDrag) return;
    if (e.stock) {
        // Original paired hardware moves on a rail parallel to +X. Use the
        // handle's own depth, so the far wing follows the same mouse delta.
        auto& d=*a.airframe;
        const auto field=stations[e.stock-1];
        const Projection view(a,size);
        const auto origin=attached::handle(d,e.stock,e.side)-(d.*field)*V{length(d),0,0};
        const auto lo=view.screen(origin),hi=view.screen(origin+V{length(d),0,0});
        const double x=hi.x-lo.x,y=hi.y-lo.y;
        const double t=std::clamp(((p.x+e.grab.x-lo.x)*x+(p.y+e.grab.y-lo.y)*y)/
                                  std::max(1.,x*x+y*y),0.,1.);
        const auto z0=view.lens.camera(origin).z,z1=view.lens.camera(origin+V{length(d),0,0}).z;
        const double value=t*z0/std::max(.01,(1-t)*z1+t*z0);
        d.*field=std::clamp(e.snap?std::round(value*length(d)*4)/(length(d)*4):value,0.,1.);
    } else if (e.selected>=0) {
        auto& prev=groups(a)[e.selected];
        prev=project(a,{p.x+e.grab.x,p.y+e.grab.y},size,prev,e.copy);
    }
}
void up(Atlas& a,NSPoint p,NSSize size) {
    auto& e=*a.layout;
    drag(a,p,size);
    if(e.beforeDrag) {
        if (!Area(size).inside(p)) restore(a,*e.beforeDrag);
        else remember(a,*e.beforeDrag);
        e.beforeDrag.reset();
    } else if(e.ghost) {
        const auto old=current(a);
        auto& parts=groups(a);
        if (a.blueprint) a.selectedStage=e.ghost->stage;
        parts.push_back(*e.ghost);
        select(a,int(parts.size())-1);
        remember(a,old);
    } else if (e.fromTray && e.moving) select(a);
    e.fromTray=false;
    e.moving=false;
}

namespace {
struct UI {
    NSSize size;
    Action hovered=Action::none;
    NSPoint location{};
    bool painting=false;
    Action hit=Action::none;
    void button(Action act,NSRect r,NSString* title,bool chosen=false,bool enabled=true,Color accent=cyan) {
        if(!painting) {
            if(enabled && NSPointInRect(location,r)) hit=act;
            return;
        }
        const bool hot=enabled && act==hovered;
        box(r,7,chosen?0x174355:hot?0x2d4960:cell,enabled?.99:.45,chosen?.42:.15);
        text(title,NSMidX(r),NSMidY(r),12,enabled?(chosen?accent:white):0x65768a,.5,false,0,true);
        if (chosen) line(NSMinX(r)+7,r.origin.y+1,NSMaxX(r)-7,r.origin.y+1,accent,1,1.8);
    }
};

void controls(const Atlas& a,UI& ui) {
    const auto [w,h]=ui.size;
    if (!a.layout) {
        const auto rect=NSMakeRect(w*.5-98,a.airframe?92:80,196,36);
        ui.button(Action::placeParts,rect,@"Place parts     P",true,true,mint);
        if (ui.painting) symbol(@"move.3d",NSMinX(rect)+23,NSMidY(rect),15,mint);
        return;
    }
    const Area area(ui.size);
    const auto& e=*a.layout;
    const auto& all=groups(a);
    const auto n=int(all.size());
    const bool plane=bool(a.airframe),selected=e.selected>=0,stock=e.stock!=0;
    const auto left=16.,b=area.bottom,t=area.top,p=area.side,right=w-p-left;
    const auto x=left+12,z=right+12,span=p-24.;
    const auto row=(t-b-182)/3;
    const auto count=plane?2:6;
    if (ui.painting) {
        box(NSMakeRect(14,h-66,w-28,52),13,panel,.97,.17);
        text(plane?@"Aircraft hangar":@"Rocket hangar",31,h-40,18,white,0,false,0,true);
        text(@"PLACE PARTS",194,h-41,11,cyan,0,true,1,true);
        if(w>=1010) text(@"Rotate by dragging empty space",326,h-41,12,dim);
        box(NSMakeRect(left,b,p,t-b),14,panel,.96,.18);
        box(NSMakeRect(right,b,p,t-b),14,panel,.96,.18);
        text(@"ATTACHMENTS",x,t-22,11,cyan,0,true,1,true);
        text([NSString stringWithFormat:@"%d / 32",n],x+span,t-22,10,dim,1,true);
        text(@"Symmetry",x,b+119,13,white,0,false,0,true);
        text(@"X",x+span,b+119,12,dim,1,true);
    }
    ui.button(Action::partUndo,NSMakeRect(w-428,h-56,60,32),@"Undo",false,!e.undo.empty());
    ui.button(Action::partRedo,NSMakeRect(w-362,h-56,60,32),@"Redo",false,!e.redo.empty());
    ui.button(Action::fit,NSMakeRect(w-296,h-56,51,32),@"Fit");
    ui.button(Action::save,NSMakeRect(w-239,h-56,87,32),@"Save   ⌘S");
    ui.button(Action::placeParts,NSMakeRect(w-146,h-56,118,32),@"Done   ↵",true,true,mint);
    const double sideWidth=(p-6)*.5;
    ui.button(Action::partSideView,NSMakeRect(left,t+8,sideWidth,28),@"Side view");
    ui.button(Action::partTopView,NSMakeRect(left+sideWidth+6,t+8,sideWidth,28),@"Top view");
    for(int i=0;i<3;i++) {
        const auto k=PartKind(i+(plane?3:0));
        const auto act=Action(int(Action::partA)+i);
        const auto r=NSMakeRect(x,t-40-(i+1)*row+5,span,row-6);
        const bool active=int(k)==e.tool;
        ui.button(act,r,@"",active,n<solar::maxAttachments);
        if(ui.painting) {
            auto g=NSMidY(r);
            const Color accent=i==0?cyan:i==1?amber:mint;
            const double icon=x+18;
            if (i==0) {
                auto path=[NSBezierPath bezierPath];
                [path moveToPoint:{icon-9,g-10}];
                [path lineToPoint:{icon+10,g-5}];
                [path lineToPoint:{icon+10,g+2}];
                [path lineToPoint:{icon-9,g+11}];
                [path closePath];
                [ink(accent,.24) setFill];[path fill];
                [ink(accent,1) setStroke];[path stroke];
            } else {
                box(NSMakeRect(icon-6,g-10,12,22),5,accent,.65);
                box(NSMakeRect(icon-6,g-4,12,2),1,panel,.69);
                if (i==1) {
                    line(icon-4,g-7,icon-7,g-13,accent,1,2);
                    line(icon+4,g-7,icon+7,g-13,accent,1,2);
                    line(icon-7,g-13,icon+7,g-13,accent,1,2);
                }
            }
            text(name(k),x+35,g+8,13,white,0,false,0,true);
            text([NSString stringWithFormat:@"%d",i+1],x+span-10,g+8,11,dim,1,true);
            NSString* spec=@[@"150 kg  ·  fixed",@"450 kN  ·  20 t",@"16 t fuel",@"+6 m²  ·  130 kg",@"6 kN  ·  240 kg",@"170 kg fuel"][int(k)];
            text(spec,x+35,g-10,11,accent);
        }
    }
    const double pitch=(span+3)/count;
    for(int i=0;i<count;++i) ui.button(Action(int(Action::partSym1)+i),
        NSMakeRect(x+i*pitch,b+72,pitch-3,32),plane?(i?@"Mirror":@"Single"):[NSString stringWithFormat:@"%d",counts[i]],
        counts[i]==e.copies);
    ui.button(Action::partSnap,NSMakeRect(x,b+31,span,31),e.snap?@"Snap  15°   ·   25 cm":@"Free placement   G",e.snap);
    if (ui.painting) text(plane?@"Mirror across fuselage":@"Copies around each stage",x+span*.5,b+16,10,dim,.5);
    const auto* part=e.ghost?&*e.ghost:selected?&all[e.selected]:nullptr;
    const bool movable=selected || stock;
    const double lineStep=std::min(57.,(t-b-210)/3);
    const double first=t-106;
    if (ui.painting) {
        text(@"INSPECTOR",z,t-22,11,cyan,0,true,1,true);
        NSString* title=part?name(part->kind):stock?fixedName(e.stock):e.tool>=0?name(PartKind(e.tool)):@"Select a part";
        text(title,z,t-49,16,white,0,false,0,true);
        NSString* sub=part?[NSString stringWithFormat:@"%d × %.0f kg",part->copies,solar::partMass(part->kind)]:
            stock?@"Paired assembly":e.tool>=0?@"Click to mount":plane?@"Drag a blue handle":@"Drag from the tray";
        text(sub,z,t-70,11,dim,0,true);
        if (part && !plane) text([NSString stringWithFormat:@"S%d",part->stage+1],z+span,t-49,12,mint,1,true,0,true);
    }
    const double station=part?part->station:stock?(*a.airframe).*stations[e.stock-1]:0;
    const double u=plane?length(*a.airframe):part?a.blueprint->stages[part->stage].height():1.;
    for(int i=0;i<3;++i) {
        const double y=first-i*lineStep;
        const bool applies=part || (stock && i==0);
        if(ui.painting) {
            NSString* val=!applies?@"—":i==0?[NSString stringWithFormat:@"%.2f m",station*u]:
                i==1?[NSString stringWithFormat:@"%.1f°",part->angle*180/pi]:
                [NSString stringWithFormat:@"%.2f m",part->offset];
            text(i==0?(plane?@"From tail":@"From stage base"):i==1?@"Angle":@"Offset",z,y+12,11,dim);
            text(val,z+span*.5,y-9,12,applies?white:dim,.5,true,0,true);
        }
        ui.button(i==0?Action::partBack:i==1?Action::partLeft:Action::partIn,NSMakeRect(z,y-22,29,25),@"−",false,movable && applies);
        ui.button(i==0?Action::partForward:i==1?Action::partRight:Action::partOut,NSMakeRect(z+span-29,y-22,29,25),@"+",false,movable && applies);
    }

    const bool any=plane || n;
    ui.button(Action::partPrev,NSMakeRect(z,b+86,31,28),@"‹",false,any);
    ui.button(Action::partNext,NSMakeRect(z+span-31,b+86,31,28),@"›",false,any);
    if(ui.painting) {
        const int idx=stock?n+e.stock:e.selected+1;
        text(movable?[NSString stringWithFormat:@"%d / %d",idx,n+(plane?5:0)]:@"Cycle   ⇥",
             z+span*.5,b+100,11,dim,.5,true);
    }
    if(stock) ui.button(Action::partReset,NSMakeRect(z,b+49,span,29),@"Reset position");
    else {
        ui.button(Action::partDuplicate,NSMakeRect(z,b+49,span*.5-3,29),@"Copy  D",false,selected && n<solar::maxAttachments);
        ui.button(Action::partDelete,NSMakeRect(z+span*.5+3,b+49,span*.5-3,29),@"Delete",false,selected);
    }
    ui.button(Action::partBalance,NSMakeRect(z,b+12,span,29),@"Mass center   C",e.balance,true,amber);
    if (!ui.painting) return;
    box(NSMakeRect(14,14,w-28,53),13,panel,.97,.16);
    const auto mass=plane?a.airframe->mass():a.blueprint->mass();
    text([NSString stringWithFormat:@"%.0f kg",mass],29,41,14,mint,0,true,0,true);
    text(plane?[NSString stringWithFormat:@"Stall %.1f m/s",a.airframe->stallSpeed()]:
               [NSString stringWithFormat:@"TWR %.2f",a.blueprint->twr()],144,41,13,white,0,true,0,true);
    NSString* tip=e.tool>=0?@"Click to place   ·   Esc cancels":
                  stock?@"Drag along the fuselage   ·   ↑ ↓ fine adjustment":
                  selected?@"Drag to move   ·   ← → rotate   ·   [ ] offset":
                  n>=solar::maxAttachments?@"32 groups reached   ·   Delete one to add more":
                  @"Drag a part onto the vehicle   ·   X cycles symmetry";
    if(part && plane && part->copies==2 && std::abs(std::cos(part->angle))<.035)
        text(@"Mirrored parts overlap   ·   Rotate with ← →",w-29,41,12,amber,1);
    else if (part && plane && anchor(a,*part,0).y+std::sin(part->angle)*
        (part->kind==PartKind::wing?3.24:.55)<.20)
        text(@"Check runway clearance   ·   Rotate with ← →",w-29,41,12,amber,1);
    else text(tip,w-29,41,12,white,1);
}

void overlay(const Atlas& a,NSSize size) {
    const auto& e=*a.layout;
    const Projection view(a,size);
    const auto frame=Area(size);
    const auto g=context();
    CGContextSaveGState(g);
    CGContextClipToRect(g,NSMakeRect(frame.side+16,77,frame.w-2*frame.side-32,frame.h-147));
    if (e.balance) {
        const auto p=view.screen(balance(a));
        const double x=p.x,y=p.y;
        dotAt(x,y,10,panel,.96);
        dotAt(x,y,7,amber,1);
        dotAt(x,y,4,panel,1);
        line(x-13,y,x+13,y,amber,1,1.5);
        line(x,y-13,x,y+13,amber,1,1.5);
    }
    const auto points=handles(a,size);
    for(const auto& m:points) {
        const bool hot=m.index==e.selected && m.stock==e.stock && e.tool<0;
        const double x=m.at.x,y=m.at.y;
        const auto c=hot?mint:m.stock?cyan:white;
        dotAt(x,y,hot?8:6,panel,.88);
        dotAt(x,y,hot?6:4,c,hot?1:.86);
        dotAt(x,y,hot?2.8:1.75,panel,.96);
    }
    if (e.ghost) {
        for(int i=0;i<e.copies;++i) {
            const auto v=view.screen(anchor(a,*e.ghost,i));
            dotAt(v.x,v.y,8,panel,.96);dotAt(v.x,v.y,6,mint,1);
            dotAt(v.x,v.y,3,panel,1);
        }
    }
    if (e.stock || e.selected>=0 || e.ghost) {
        const auto& group=e.ghost;
        auto p=e.stock?attached::handle(*a.airframe,e.stock,e.side):
            anchor(a,group?*group:groups(a)[e.selected],0);
        const auto src=view.screen(p);
        const auto x=src.x+(src.x<size.width*.5?-1:1)*86;
        const auto y=src.y+(src.y<size.height*.5?1:-1)*36;
        if (x>frame.side+80 && x<size.width-frame.side-80 && y>94 && y<size.height-100) {
            line(src.x,src.y,x,y,mint,.95,1.2);
            box(NSMakeRect(x-55,y-13,110,26),7,panel,.94,.18);
            text(e.stock?fixedName(e.stock):name(group?group->kind:groups(a)[e.selected].kind),
                 x,y,12,mint,.5,false,0,true);
        }
    }
    CGContextRestoreGState(g);
}
} // namespace
void draw(const Atlas& a,NSSize s,Action hot) {
    if (a.layout) overlay(a,s);
    UI ui{s,hot,{},true};
    controls(a,ui);
}
Action pick(const Atlas& a,NSPoint p,NSSize size) {
    UI ui{size,Action::none,p};
    controls(a,ui);
    if(ui.hit!=Action::none || !a.layout || !Area(size).inside(p)) return ui.hit;
    if(a.layout->tool>=0) return Action::partCanvas;
    if(nearest(a,p,size)) return Action::partHandle;
    return Action::none;
}
} // namespace viewer::placement
