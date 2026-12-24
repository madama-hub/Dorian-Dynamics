#include "pause_menu.hpp"
#include "snapshot_file.hpp"
#include "hud.hpp"

namespace viewer::pauseUI {
using namespace drawing;
bool running(const Display& d) {
    if (!d.atlas) return !d.preview && !d.playback.paused();
    const auto& a=*d.atlas;
    if (a.atCenter() || a.controlOpen || a.assembling() || a.exploring || a.plan || a.draft) return false;
    return a.flyingView()?history::playing(a):!a.time.paused();
}

namespace {
struct Row {
    int id;
    NSRect rect;
    NSString* title;
    NSString* hint=nil;
    bool on=false;
};
struct Layout {
    NSRect panel;
    NSString *title,*context;
    std::vector<Row> rows;
    Layout(const Menu& m,const Display& d,NSSize size) {
        const auto* a=d.atlas?&*d.atlas:nullptr;
        const bool main=m.page==Page::home, help=m.page==Page::controls, edit=m.page==Page::groups;
        const bool files=fileActionsAllowed(d);
        const bool home=a && (!a->atCenter() || a->controlOpen);
        const double w=help?710:edit?460:main?316:392;
        const double h=main?104+44*(4+files*2+home):help?454:edit?434:210;
        const double x=std::round((size.width-w)*.5), y=std::round((size.height-h)*.5), top=y+h;
        panel=NSMakeRect(x,y,w,h);
        auto add=[&](int id,NSString* name,NSString* hint=nil){
            rows.push_back({id,NSMakeRect(x+20,top-119-44*rows.size(),w-40,38),name,hint});
        };
        if (main) {
            title=@"Paused";
            context=!a?@"Orbit lab":a->assembling()?@"Hangar":a->controlOpen?@"Mission Control":
                a->atCenter()?@"Sage Flats":a->flightMap?@"Flight map":a->plane?@"Runway 36":
                a->flyingView()?@"Flight":@"Tracking";
            add(resume,@"Resume",@"esc");
            if (files) {
                add(save,a && a->assembling()?@"Save design…":flightSnapshot(d)?@"Save flight…":@"Save snapshot…",@"⌘ S");
                add(open,@"Open…",@"⌘ O");
            }
            add(controls,@"Controls",@"›");
            add(groups,@"Action groups",@"›");
            if (home) add(leave,@"Space Center");
            add(quit,@"Quit Perihelion");
        } else if (edit || help) {
            title=edit?@"Action groups":@"Flight controls";
            context=edit?[NSString stringWithFormat:@"Set %d of 5",m.bank+1]:@"Mac";
            rows.push_back({back,NSMakeRect(x+20,y+18,w-40,36),@"Back",@"esc"});
            if (help) return;
            rows.push_back({previous,NSMakeRect(x+20,top-109,80,32),@"Previous"});
            rows.push_back({next,NSMakeRect(x+w-100,top-109,80,32),@"Next"});
            for (int i=0;i<10;++i)
                rows.push_back({digit+i,NSMakeRect(x+21+42*i,top-159,39,34),
                    [NSString stringWithFormat:@"%d",(i+1)%10],nil,i==m.slot});
            NSString* names[count]={@"Gear / legs",@"Cycle flaps",@"Lights",@"SAS",@"Guidance",@"RCS",
                                   @"Reaction wheels",@"Gimbal",@"Cut throttle",@"Generator"};
            for (int i=0;i<count;++i)
                rows.push_back({command+i,NSMakeRect(x+20+(i%2)*214,top-207-38*(i/2),206,32),
                    names[i],nil,bool(m.banks[m.bank][m.slot]&(1u<<i))});
        } else {
            const bool exiting=m.page==Page::quit, loading=m.page==Page::load;
            title=exiting?@"Quit Perihelion?":loading?@"Load quicksave?":@"Return to Space Center?";
            context=loading?@"This replaces the current session.":exiting?@"Save any edits you want to keep.":
                a && a->assembling()?@"Unsaved design changes will be lost.":
                a && a->flyingView() && !a->orbital?@"This ends the current flight.":
                a && (a->draft || a->plan || a->entry)?@"This cancels the current preview or return.":@"You’ll return to Sage Flats.";
            add(back,@"Cancel",@"esc");
            add(accept,exiting?@"Quit":loading?@"Load quicksave":@"Space Center");
        }
    }
};

void reference(NSRect p) {
    struct Key { NSString *key,*meaning; };
    const Key keys[]={
        {@"Space",@"Launch / stage"},{@"W S   A D   Q E",@"Pitch, yaw, roll"},
        {@"⇧ / Ctrl   Z X",@"Throttle, full / cut"},{@"G   B   U",@"Gear, brakes, lights"},
        {@"T   F   R",@"SAS, hold to invert, RCS"},{@"H N   J L   I K",@"Translate"},
        {@"⌥ + axis   ⌥ X",@"Trim / reset"},{@"Caps Lock",@"Precision mode"},
        {@"⌥ G   ⌥ F",@"Guidance, flaps"},{@"⌥ V   ⌥ T",@"Gimbal, SAS mode"},
        {@"⌥ L   ⌫",@"Stage lock, abort"},{@"1 … 0   F6 F7",@"Groups, switch set"},
        {@"M   [ ]",@"Map, switch vehicle"},{@"C   V   `",@"Camera, cycle, reset"},
        {@"← ↑ ↓ →",@"Orbit camera"},{@"⌥ ⌫   ⌥ ↩",@"Docking / staging mode"},
        {@"Space in dock",@"Translate / rotate"},{@"O   ⌥ [ ]",@"Dock, choose port"},
        {@"⌥ B   P",@"Plan burn, deorbit"},{@", .   /",@"Warp down / up, reset"},
        {@"⌥ ,   ⌥ .",@"Rewind, latest"},{@"F1 F2 F3 F4",@"Capture, HUD, data, labels"},
        {@"F5   F9",@"Quicksave, load"},{@"F10 F11 F12",@"Heat gauges, heat, forces"}
    };
    for (int i=0;i<24;++i) {
        double x=p.origin.x+26+337*(i/12), y=NSMaxY(p)-89-25*(i%12);
        text(keys[i].key,x,y,12,hud::mint,0,true);
        text(keys[i].meaning,x+125,y,13,white);
    }
}
}
void draw(const Menu& m,const Display& d,NSSize size) {
    const Layout layout(m,d,size);
    const auto p=layout.panel;
    const bool confirm=m.page==Page::leave || m.page==Page::quit || m.page==Page::load;
    box(NSMakeRect(0,0,size.width,size.height),0,0x03070e,.54);
    box(p,23,hud::panel,.98,.17);
    const auto x=NSMinX(p)+26, y=NSMaxY(p)-40;
    text(layout.title,x,y,22,white,0,false,-.45,true);
    if (confirm) text(layout.context,x,y-24,13,hud::muted);
    else text(layout.context,NSMaxX(p)-26,y,13,hud::mint,1);
    if (m.page==Page::controls) reference(p);
    if (m.page==Page::groups) text(@"Choose a key and its actions",NSMidX(p),y-53,13,hud::muted,.5);
    for (const auto& r:layout.rows) {
        bool small=r.id>=previous;
        const bool strong=r.id==resume;
        const auto c=hud::control(r.rect,{.hot=m.selected==r.id,.selected=r.on,.primary=strong,.raised=true,.radius=10});
        if (m.selected==r.id && !strong) box(r.rect,10,hud::mint,.05,.22);
        text(r.title,small?NSMidX(r.rect):NSMinX(r.rect)+14,NSMidY(r.rect),small?13:14,
             r.id==accept?hud::danger:c,small?.5:0,false,0,strong || r.on);
        if (r.hint) text(r.hint,NSMaxX(r.rect)-14,NSMidY(r.rect),13,strong?c:hud::muted,1);
    }
}
int pick(const Menu& m,const Display& d,NSSize s,NSPoint p) {
    const Layout l(m,d,s);
    for (const auto& r:l.rows) if (NSPointInRect(p,r.rect)) return r.id;
    return none;
}
int step(const Menu& m,const Display& d,int direction) {
    const Layout l(m,d,{800,540});
    const int n=int(l.rows.size());
    for (int i=0;i<n;++i) if (l.rows[i].id==m.selected) return l.rows[(n+i+direction)%n].id;
    return l.rows[0].id;
}
NSString* label(const Menu& m,const Display& d) {
    const Layout l(m,d,{800,540});
    for (const auto& r:l.rows) if (r.id==m.selected)
        return [NSString stringWithFormat:@"%@. %@. Use arrows to select, Return to choose and Escape to go back.",l.title,r.title];
    return l.title;
}
}
