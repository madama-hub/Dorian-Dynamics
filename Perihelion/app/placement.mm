#include "placement.hpp"
#include "attached.hpp"
#include "centers.hpp"
#include "clearance.hpp"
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
constexpr Color mint=0x89f2ca,amber=0xffd183,panel=0x101822,muted=0xb6c4d1;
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

namespace {
using Contacts=std::vector<clearance::Conflict>;
constexpr Color danger=0xff8c79,violet=0xc6adff;

// The candidate includes every symmetry copy of the ghost. Never mutate
// the saved design or the undo stack in response to a hover.
struct Inspection {
    solar::Centers points;
    Contacts hits;
    double mass,metric,lever;
    bool empty;
    explicit Inspection(const Atlas& a):empty(a.layout && a.layout->emptyPreview) {
        const double fill=empty?0.:1.;
        auto candidate=[&](auto vehicle) {
            if (a.layout && a.layout->ghost) vehicle.parts.push_back(*a.layout->ghost);
            hits=clearance::check(vehicle);
            return vehicle;
        };
        if (a.airframe) {
            const auto d=candidate(*a.airframe);
            points=solar::centers(d,fill);
            mass=d.mass()-(1-fill)*d.capacity();
            metric=d.stallSpeed()*std::sqrt(mass/d.mass());
        } else {
            const auto d=candidate(*a.blueprint);
            const int active=a.layout?a.layout->previewStage:0;
            points=solar::centers(d,active,fill);
            mass=d.mass(active)-(1-fill)*d.stageCapacity(active);
            metric=d.twr(active)*d.mass(active)/mass;
            // The solver discards spent stages. The editor keeps the entire
            // stack visible, so put the preview back into assembly coordinates.
            for (int k=0;k<active;++k) {
                const double h=d.stages[k].height();
                points.mass.y+=h;
                points.thrust.y+=h;
                points.lift.y+=h;
            }
        }
        const auto r=points.thrust-points.mass;
        lever=std::hypot(a.airframe?r.y:r.x,r.z);
    }
    bool blocked(int id,int copy) const {
        return std::any_of(hits.begin(),hits.end(),[&](const auto& c) {
            return (c.first==id && c.firstCopy==copy) || (c.second==id && c.secondCopy==copy);
        });
    }
};
NSString* describe(const Atlas& a,int id,int copy) {
    if (id<=-6) return @[@"Nose gear",@"Cockpit",@"Runway"][-id-6];
    if (id<0) return fixedName(-id);
    const auto& g=groups(a);
    const auto& p=id<int(g.size())?g[id]:*a.layout->ghost;
    return [NSString stringWithFormat:@"%@ %d.%d",name(p.kind),id+1,copy+1];
}
bool review(Atlas& a) {
    const auto hits=a.airframe?clearance::check(*a.airframe):clearance::check(*a.blueprint);
    if (hits.empty()) return false;
    if (!a.layout) a.layout.emplace();
    auto& e=*a.layout;
    if (e.beforeDrag) return true;
    const int currentID=e.stock?-e.stock:e.selected>=0?e.selected:-99;
    // Visit each editable group once, even if several copies touch.
    std::vector<int> ids;
    for (const auto& c:hits) for (int id:{c.first,c.second})
        if (id>=-5 && std::find(ids.begin(),ids.end(),id)==ids.end()) ids.push_back(id);
    if (!ids.empty()) {
        auto i=std::find(ids.begin(),ids.end(),currentID);
        if (i!=ids.end()) ++i;
        const int id=i==ids.end()?ids.front():*i;
        select(a,id<0?-1:id,id<0?-id:0);
    }
    return true;
}
} // namespace

V balance(const Atlas& a) { return Inspection(a).points.mass; }

bool perform(Atlas& a,Action action) {
    if (!a.assembling()) return false;
    if (action==Action::partBalance) { a.showCenters=!a.showCenters; return true; }
    if (action==Action::partConflict || (action==Action::buildLaunch && !a.layout))
        return review(a);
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
    if(action==Action::partFuel) { e.emptyPreview=!e.emptyPreview; a.showCenters=true; return true; }
    if(action==Action::partStage) {
        if (a.blueprint) {
            e.previewStage=(e.previewStage+1)%int(a.blueprint->stages.size());
            a.showCenters=true;
        }
        return true;
    }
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
    void button(Action act,NSRect r,NSString* title,bool chosen=false,bool enabled=true,Color accent=mint) {
        if(!painting) {
            if(enabled && NSPointInRect(location,r)) hit=act;
            return;
        }
        const bool hot=enabled && act==hovered;
        const bool done=act==Action::placeParts && chosen;
        const double radius=std::min(NSHeight(r)*.5,NSWidth(r)*.5);
        const bool floating=act==Action::partTopView || act==Action::partSideView ||
                            act==Action::partStage || act==Action::partFuel;
        if (floating) box(r,radius,panel,.86,.16);
        if (done) box(r,radius,hot?0xadffdf:mint,1);
        else if (chosen || hot) box(r,title.length?radius:12,chosen?accent:white,chosen?.19:.13);
        else if (!floating && act!=Action::partUndo && act!=Action::partRedo && act!=Action::save &&
                 act!=Action::fit && act!=Action::testControls && act!=Action::placeParts)
            box(r,title.length?radius:12,white,enabled?.065:.025);
        const auto color=!enabled?0x687686:done?sky:chosen?accent:white;
        text(title,NSMidX(r),NSMidY(r),NSHeight(r)>=30 && NSWidth(r)>88?13:12,
             color,.5,false,0,true);
    }
};

void controls(const Atlas& a,UI& ui,const Inspection* data=nullptr) {
    const auto [w,h]=ui.size;
    if (!a.layout) {
        const double y=a.airframe?92:80;
        const double cell=std::min(119.,.108*w);
        if (ui.painting) box(NSMakeRect(w*.5-1.5*cell-2,y-4,3*cell+4,44),22,panel,.90,.16);
        ui.button(Action::testControls,NSMakeRect(w*.5-1.5*cell+2,y,cell-4,36),@"Flight lab");
        ui.button(Action::placeParts,NSMakeRect(w*.5-.5*cell+2,y,cell-4,36),@"Place parts");
        ui.button(Action::partBalance,NSMakeRect(w*.5+.5*cell+2,y,cell-4,36),@"Centers",a.showCenters);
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
        box(NSMakeRect(14,h-62,191,44),22,panel,.86,.16);
        text(plane?@"Aircraft parts":@"Rocket parts",33,h-40,17,white,0,false,0,true);
        box(NSMakeRect(279,h-62,std::min(w-718,132.),44),22,panel,.86,.16);
        box(NSMakeRect(w-432,h-62,418,44),22,panel,.86,.16);
        box(NSMakeRect(left,b,p,t-b),19,panel,.89,.16);
        if (selected || e.ghost) box(NSMakeRect(right,b,p,t-b),19,panel,.89,.16);
        else {
            if (stock) box(NSMakeRect(right,t-142,p,142),19,panel,.89,.16);
            else if (e.tool>=0) box(NSMakeRect(right,t-74,p,74),19,panel,.89,.16);
            box(NSMakeRect(right,b,p,plane || n?126.:53.),19,panel,.89,.16);
        }
        text(@"Attachments",x+3,t-22,14,white,0,false,0,true);
        if (n>=28) text([NSString stringWithFormat:@"%d / 32",n],x+span-3,t-22,11,amber,1);
        text(@"Symmetry",x+3,b+119,13,white,0,false,0,true);
    }
    ui.button(Action::testControls,NSMakeRect(282,h-56,std::min(w-716,126.),32),@"Flight lab");
    ui.button(Action::partUndo,NSMakeRect(w-428,h-56,60,32),@"Undo",false,!e.undo.empty());
    ui.button(Action::partRedo,NSMakeRect(w-362,h-56,60,32),@"Redo",false,!e.redo.empty());
    ui.button(Action::fit,NSMakeRect(w-296,h-56,51,32),@"Fit");
    ui.button(Action::save,NSMakeRect(w-239,h-56,87,32),@"Save");
    ui.button(Action::placeParts,NSMakeRect(w-146,h-56,118,32),@"Done",true,true,mint);
    const double sideWidth=(p-6)*.5;
    if (!plane) ui.button(Action::partStage,NSMakeRect(right,t+8,sideWidth,28),
        [NSString stringWithFormat:@"Stage %d",e.previewStage+1],e.previewStage>0,a.blueprint->stages.size()>1);
    NSString* fuel=plane?(e.emptyPreview?@"Empty tanks":@"Full tanks"):
        (e.emptyPreview?@"Empty":@"Full");
    const double fuelWidth=plane?p:sideWidth;
    ui.button(Action::partFuel,NSMakeRect(right+p-fuelWidth,t+8,fuelWidth,28),fuel,e.emptyPreview,true,amber);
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
            NSString* spec=@[@"150 kg",@"450 kN  ·  20 t",@"16 t fuel",@"+6 m²  ·  130 kg",@"6 kN  ·  240 kg",@"170 kg fuel"][int(k)];
            text(spec,x+35,g-10,11,muted);
        }
    }
    const double pitch=(span+3)/count;
    for(int i=0;i<count;++i) ui.button(Action(int(Action::partSym1)+i),
        NSMakeRect(x+i*pitch,b+72,pitch-3,32),plane?(i?@"Mirror":@"Single"):[NSString stringWithFormat:@"%d",counts[i]],
        counts[i]==e.copies);
    ui.button(Action::partSnap,NSMakeRect(x,b+31,span,31),e.snap?@"Snap 15° · 25 cm":@"Free placement",e.snap);
    const auto* part=e.ghost?&*e.ghost:selected?&all[e.selected]:nullptr;
    const bool movable=selected || stock;
    const double lineStep=std::min(57.,(t-b-210)/3);
    const double first=t-106;
    if (ui.painting && (part || stock || e.tool>=0)) {
        NSString* title=part?name(part->kind):stock?fixedName(e.stock):name(PartKind(e.tool));
        text(title,z+2,t-26,15,white,0,false,0,true);
        if (part) {
            text([NSString stringWithFormat:@"%d × %.0f kg",part->copies,solar::partMass(part->kind)],
                 z+2,t-49,12,muted);
            if (!plane) text([NSString stringWithFormat:@"S%d",part->stage+1],z+span-2,t-26,12,mint,1);
        } else if (!stock) text(@"Click to attach",z+2,t-49,12,muted);
        if (part || stock) line(z,t-69,z+span,t-69,white,.1);
    }
    const double station=part?part->station:stock?(*a.airframe).*stations[e.stock-1]:0;
    const double u=plane?length(*a.airframe):part?a.blueprint->stages[part->stage].height():1.;
    for(int i=0;i<3;++i) {
        const double y=first-i*lineStep;
        const bool applies=part || (stock && i==0);
        if (!applies) continue;
        if(ui.painting) {
            NSString* val=i==0?[NSString stringWithFormat:@"%.2f m",station*u]:
                i==1?[NSString stringWithFormat:@"%.1f°",part->angle*180/pi]:
                [NSString stringWithFormat:@"%.2f m",part->offset];
            text(i==0?(plane?@"From tail":@"From stage base"):i==1?@"Angle":@"Offset",z,y+12,11,dim);
            text(val,z+span*.5,y-9,12,white,.5,true,0,true);
        }
        ui.button(i==0?Action::partBack:i==1?Action::partLeft:Action::partIn,NSMakeRect(z,y-22,29,25),@"−",false,movable);
        ui.button(i==0?Action::partForward:i==1?Action::partRight:Action::partOut,NSMakeRect(z+span-29,y-22,29,25),@"+",false,movable);
    }

    if (plane || n) {
        ui.button(Action::partPrev,NSMakeRect(z,b+86,31,28),@"‹");
        ui.button(Action::partNext,NSMakeRect(z+span-31,b+86,31,28),@"›");
        if (ui.painting) {
            const int idx=stock?n+e.stock:e.selected+1;
            text(movable?[NSString stringWithFormat:@"%d / %d",idx,n+(plane?5:0)]:@"Browse",
                 z+span*.5,b+100,11,muted,.5);
        }
    }
    if(stock) ui.button(Action::partReset,NSMakeRect(z,b+49,span,29),@"Reset position");
    else if (selected) {
        ui.button(Action::partDuplicate,NSMakeRect(z,b+49,span*.5-3,29),@"Copy",false,n<solar::maxAttachments);
        ui.button(Action::partDelete,NSMakeRect(z+span*.5+3,b+49,span*.5-3,29),@"Delete");
    }
    ui.button(Action::partBalance,NSMakeRect(z,b+12,span,29),@"Centers",a.showCenters,true,mint);
    const NSRect reviewButton=NSMakeRect(w-167,25,137,31);
    if (!ui.painting) {
        if (NSPointInRect(ui.location,reviewButton) &&
            !(plane?clearance::check(*a.airframe):clearance::check(*a.blueprint)).empty())
            ui.hit=Action::partConflict;
        return;
    }
    const auto& d=*data;
    const double footer=!d.hits.empty()?w-28:a.showCenters?(w>=1090?746:536):274;
    box(NSMakeRect(14,14,footer,53),21,panel,.89,.16);
    text([NSString stringWithFormat:@"%.0f kg",d.mass],33,41,14,white,0,false,0,true);
    if (!d.hits.empty()) {
        const int focus=e.ghost?n:e.stock?-e.stock:selected?e.selected:-99;
        const auto i=std::find_if(d.hits.begin(),d.hits.end(),[&](const auto& c) {
            return c.first==focus || c.second==focus;
        });
        const auto& c=i==d.hits.end()?d.hits.front():*i;
        text([NSString stringWithFormat:@"%@   ×   %@",describe(a,c.first,c.firstCopy),describe(a,c.second,c.secondCopy)],
            147,50,13,danger,0,false,0,true);
        text(@"Parts overlap",147,32,11,white);
        ui.button(Action::partConflict,reviewButton,[NSString stringWithFormat:@"Review  ·  %zu",d.hits.size()],
                  true,!e.ghost,danger);
        return;
    }
    if (plane) text([NSString stringWithFormat:@"Stall %.1f m/s",d.metric],144,41,13,white,0,true,0,true);
    else if (!d.empty) text([NSString stringWithFormat:@"TWR %.2f",d.metric],144,41,13,white,0,true,0,true);
    else text(@"Burnout",144,41,13,white,0,true,0,true);
    if (a.showCenters) {
        const auto moment=d.points.power*d.lever;
        NSString* status=moment<.01?@"Thrust through mass center":
            [NSString stringWithFormat:@"Thrust offset %.1f mm",1000*d.lever];
        text(status,304,50,12,moment<.01?mint:amber,0,false,0,true);
        text([NSString stringWithFormat:@"Rated torque %.3f kN·m",moment*.001],304,32,11,white,0,true);
        if (w>=1090) {
            const auto delta=d.points.lift-d.points.mass;
            const auto ahead=plane?delta.x:delta.y;
            text(plane?@"Lift relative to mass":@"Fin lift relative to mass",547,50,12,violet,0,false,0,true);
            NSString* label=d.points.hasLift?[NSString stringWithFormat:@"%.2f m %@",std::abs(ahead),
                ahead<0?@"aft":@"forward"]:@"No fins attached";
            text(label,547,32,11,white,0,true);
        }
    }

}

// Project the actual centers through the same lens as the hardware.
// Separate the captions in screen space, never the force application points.
void drawCenters(const Atlas& a,const Projection& view,const solar::Centers& c,NSRect frame) {
    const bool plane=bool(a.airframe);
    const auto mass=view.screen(c.mass),thrust=view.screen(c.thrust),lift=view.screen(c.lift);
    const auto axis=plane?V{1,0,0}:V{0,1,0};
    const auto foot=c.thrust+dot3(c.mass-c.thrust,axis)*axis;
    const auto end=view.screen(foot+(plane?2.5:5.)*axis);
    const auto nearest=view.screen(foot);
    if (c.power>0 && thrust.x>=0 && end.x>=0) {
        auto g=context();
        CGContextSaveGState(g);
        const CGFloat dash[]{5,5};
        CGContextSetLineDash(g,0,dash,2);
        line(thrust.x,thrust.y,end.x,end.y,mint,.95,1.6);
        CGContextRestoreGState(g);
        line(nearest.x,nearest.y,mass.x,mass.y,amber,1,2);
        const auto theta=std::atan2(end.y-thrust.y,end.x-thrust.x);
        if (std::hypot(end.y-thrust.y,end.x-thrust.x)>18)
            for (double t:{theta-.48,theta+.48})
                line(end.x,end.y,end.x-9*std::cos(t),end.y-9*std::sin(t),mint,1,2.4);
    }
    const double span=std::min(NSWidth(frame)*.33,plane?146.:118.);
    const double mid=NSMidX(frame);
    auto tag=[&](NSPoint p,NSString* title,Color color,int side,double offset) {
        if (!NSPointInRect(p,frame)) return;
        const double x=mid+side*span;
        const double y=std::clamp(p.y+offset,NSMinY(frame)+16,NSMaxY(frame)-16);
        const auto edge=x-side*36;
        line(p.x,p.y,edge,y,panel,.76,3);
        line(p.x,p.y,edge,y,color,1,1.35);
        box(NSMakeRect(x-37,y-12,74,24),7,panel,.98,.25);
        text(title,x,y,12,color,.5,false,0,true);
    };
    if (c.hasLift) tag(lift,plane?@"Lift":@"Fin lift",violet,1,plane?78:35);
    tag(mass,@"Mass",amber,-1,plane?73:30);
    if (c.power>0) {
        // Avoid overlapping the other label on the same side in an end-on view.
        const auto other=plane?mass:lift;
        const double low=NSMinY(frame)+16,high=NSMaxY(frame)-16;
        const double otherY=std::clamp(other.y+(plane?73:35),low,high);
        double labelY=std::clamp(thrust.y-(plane?75:27),low,high);
        if ((plane || c.hasLift) && std::abs(labelY-otherY)<30)
            labelY=otherY+(otherY-low>=30?-30:30);
        tag(thrust,@"Thrust",mint,plane?-1:1,labelY-thrust.y);
        dotAt(thrust.x,thrust.y,7,panel,1);
        dotAt(thrust.x,thrust.y,5,mint,1);
    }
    if (c.hasLift) {
        auto diamond=[NSBezierPath bezierPath];
        [diamond moveToPoint:{lift.x,lift.y+12}];
        [diamond lineToPoint:{lift.x+12,lift.y}];
        [diamond lineToPoint:{lift.x,lift.y-12}];
        [diamond lineToPoint:{lift.x-12,lift.y}];
        [diamond closePath];
        [ink(panel) setStroke]; diamond.lineWidth=4; [diamond stroke];
        [ink(violet) setStroke]; diamond.lineWidth=2.5; [diamond stroke];
    }
    const double x=mass.x,y=mass.y;
    dotAt(x,y,7.5,panel,.95);
    dotAt(x,y,6,amber,1);
    dotAt(x,y,3.8,panel,1);
    line(x-10,y,x+10,y,amber,1,1.5);
    line(x,y-10,x,y+10,amber,1,1.5);
}

void overlay(const Atlas& a,NSSize size,const Inspection& d) {
    const Projection view(a,size);
    const auto [w,h]=size;
    const auto m=std::clamp(.016*w,12.,24.);
    const auto inset=a.layout?Area(size).side+16:a.airframe?std::clamp(.233*w,198.,248.)+14:
        std::clamp(.325*w-m,232.,318.)+m;
    const double low=a.layout?77:a.airframe?132:120;
    const auto frame=NSMakeRect(inset,low,w-2*inset,h-low-(a.layout || a.airframe?70:m+104));
    const auto g=context();
    CGContextSaveGState(g);
    CGContextClipToRect(g,frame);
    if (a.showCenters) drawCenters(a,view,d.points,frame);
    for (const auto& c:d.hits) {
        const auto [x,y]=view.screen(c.point);
        dotAt(x,y,14,danger,.28);
        dotAt(x,y,9,0x621e26,.93);
        line(x-4,y-4,x+4,y+4,danger,1,2.2);
        line(x+4,y-4,x-4,y+4,danger,1,2.2);
    }
    if (!a.layout) { CGContextRestoreGState(g); return; }
    const auto& e=*a.layout;
    const auto points=handles(a,size);
    for(const auto& m:points) {
        const bool hot=m.index==e.selected && m.stock==e.stock && e.tool<0;
        const double x=m.at.x,y=m.at.y;
        const bool overlap=d.blocked(m.stock?-m.stock:m.index,m.stock?int(m.side<0):m.copy);
        const auto c=overlap?danger:hot?mint:m.stock?cyan:white;
        dotAt(x,y,hot?8:6,panel,.88);
        dotAt(x,y,hot?6:4,c,hot?1:.86);
        dotAt(x,y,hot?2.8:1.75,panel,.96);
    }
    if (e.ghost) {
        for(int i=0;i<e.copies;++i) {
            const auto v=view.screen(anchor(a,*e.ghost,i));
            dotAt(v.x,v.y,8,panel,.96);dotAt(v.x,v.y,6,d.blocked(int(groups(a).size()),i)?danger:mint,1);
            dotAt(v.x,v.y,3,panel,1);
        }
    }
    CGContextRestoreGState(g);
}
} // namespace
void draw(const Atlas& a,NSSize s,Action hot) {
    const Inspection result(a);
    overlay(a,s,result);
    UI ui{s,hot,{},true};
    controls(a,ui,&result);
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
