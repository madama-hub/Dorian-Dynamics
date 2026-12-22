#include "display.hpp"
#include "spheres.hpp"

#include <random>

namespace viewer {
namespace {
using Color = unsigned;
constexpr Color sky = 0x05080e, white = 0xf1f6fc, dim = 0x96a7bf, cyan = 0x79dffb;
constexpr Color tint[] = {0xffb875,cyan};
NSColor* ink(Color c, double a = 1) {
    return [NSColor colorWithSRGBRed:(c>>16)/255. green:((c>>8)&255)/255.
                               blue:(c&255)/255. alpha:a];
}
CGContextRef context() { return NSGraphicsContext.currentContext.CGContext; }

void line(double x, double y, double u, double v, Color c, double a, double width = 1) {
    auto g = context();
    CGContextSetStrokeColorWithColor(g,ink(c,a).CGColor);
    CGContextSetLineWidth(g,width);
    CGContextMoveToPoint(g,x,y);
    CGContextAddLineToPoint(g,u,v);
    CGContextStrokePath(g);
}

void box(NSRect r, double radius, Color c, double opacity, double border = 0) {
    NSBezierPath* p = [NSBezierPath bezierPathWithRoundedRect:r xRadius:radius yRadius:radius];
    [ink(c,opacity) setFill];
    [p fill];
    if (border > 0) {
        [ink(white,border) setStroke];
        [p setLineWidth:.8];
        [p stroke];
    }
}

void dotAt(double x, double y, double r, Color c, double alpha) {
    CGContextSetFillColorWithColor(context(),ink(c,alpha).CGColor);
    CGContextFillEllipseInRect(context(),CGRectMake(x-r,y-r,2*r,2*r));
}

void text(NSString* s, double x, double y, double size, Color color,
          double align = 0, bool mono = false, double spacing = 0, bool bold = false) {
    auto weight = bold ? NSFontWeightSemibold : NSFontWeightRegular;
    NSFont *font = mono ? [NSFont monospacedSystemFontOfSize:size weight:weight]
                        : [NSFont systemFontOfSize:size weight:weight];
    auto attrs = @{NSFontAttributeName:font, NSForegroundColorAttributeName:ink(color),
                   NSKernAttributeName:@(spacing)};
    NSSize bounds = [s sizeWithAttributes:attrs];
    [s drawAtPoint:NSMakePoint(x-align*bounds.width,y-bounds.height/2) withAttributes:attrs];
}

void symbol(NSString* name, double x, double y, double size, Color c) {
    NSImage* image = [NSImage imageWithSystemSymbolName:name accessibilityDescription:nil];
    auto config = [NSImageSymbolConfiguration configurationWithPaletteColors:@[ink(c)]];
    image = [image imageWithSymbolConfiguration:config];
    double k = size/std::max(image.size.width,image.size.height);
    double w = image.size.width*k, h = image.size.height*k;
    [image drawInRect:NSMakeRect(x-w/2,y-h/2,w,h)];
}

void glow(double x, double y, double radius, Color c, double alpha) {
    NSGradient* gradient = [[NSGradient alloc] initWithStartingColor:ink(c,alpha)
                                                       endingColor:ink(c,0)];
    [gradient drawFromCenter:{x,y} radius:0 toCenter:{x,y} radius:radius options:0];
}

void skyDome(const View& view, NSSize size) {
    [ink(sky) setFill];
    NSRectFill(NSMakeRect(0,0,size.width,size.height));
    glow(size.width*.53,size.height*.52,size.width*.63,0x243450,.26);
    // Directions live on a unit sky sphere. Panning and distance do not move the stars.
    static const auto stars = [] {
        std::mt19937 gen(731);
        std::uniform_real_distribution<double> u(0,1);
        std::vector<Vec3> directions;
        for (int i=0; i<27000; ++i) {
            double a=6.28318530718*u(gen), z=2*u(gen)-1, s=std::sqrt(1-z*z);
            directions.push_back({s*std::cos(a),s*std::sin(a),z});
        }
        return directions;
    }();
    int i=0;
    for (auto v: stars) {
        ++i;
        const double depth = dot(v,view.forward);
        if (depth <= 0) continue;
        double x = view.cx+view.focal*dot(v,view.right)/depth;
        double y = view.cy+view.focal*dot(v,view.up)/depth;
        if (x<0 || y<0 || x>size.width || y>size.height) continue;
        const auto color = i%11==0 ? 0xffe6c1 : i%5==0 ? 0xb9dbff : 0xe7eeff;
        if (i%43==0) glow(x,y,4.2,color,.12);
        dotAt(x,y,(i%43==0 ? 1.0 : .35+(i%6)*.06),color,.14+(i%9)*.055);
    }
}

void paths(const Playback& clock, const View& view, NSSize size) {
    const auto& guide = clock.guide();
    double phase = std::fmod(clock.displayedStep()/clock.stepsPerOrbit(),1.0);
    for (int i=0; i<2; ++i) {
        auto a = view.project(guide.front()[i]);
        for (std::size_t k=1; k<guide.size(); ++k) {
            const auto b = view.project(guide[k][i]);
            if (a.depth>1e5 && b.depth>1e5 &&
                std::min(a.x,b.x)<size.width && std::max(a.x,b.x)>0 &&
                std::min(a.y,b.y)<size.height && std::max(a.y,b.y)>0) {
                double lag = std::fmod(phase+1-double(k)/(guide.size()-1),1.);
                double bright = std::exp(-lag*6);
                if (bright>.22) line(a.x,a.y,b.x,b.y,tint[i],.09*bright,5);
                line(a.x,a.y,b.x,b.y,tint[i],.37+.62*bright,1+bright*.85);
            }
            a = b;
        }
    }
}

void drawBody(const View& view, const Globe& b, Vec3 point, NSSize size) {
    auto [x,y,z] = b.center;
    const double r = b.size;
    if (!r || x < -2*r || x > size.width+2*r || y < -2*r || y > size.height+2*r) return;
    glow(x,y,r*3.1,tint[b.index],.14);
    glow(x,y,r*1.35,tint[b.index],.31);
    const double half = r*1.43;
    const int side = std::clamp(int(half*4.5), 32, 512);
    std::vector<std::uint8_t> pixels(4*side*side);
    shade(view,b,point,half,pixels.data(),side);
    auto space = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
    auto bitmap = CGBitmapContextCreate(pixels.data(),side,side,8,side*4,space,
                                        kCGImageAlphaPremultipliedLast);
    auto image = CGBitmapContextCreateImage(bitmap);
    CGContextDrawImage(context(),CGRectMake(x-half,y-half,half*2,half*2),image);
    CGImageRelease(image);
    CGContextRelease(bitmap);
    CGColorSpaceRelease(space);
}

void bodyName(const Globe& b, NSSize size, Pixel center, double speed) {
    auto [x,y,z] = b.center;
    if (!b.size || x < 0 || x > size.width || y<0 || y>size.height) return;
    double side = x < center.x ? -1 : 1;
    const double anchor = b.size+14;
    if (x + side*(anchor+125) < 15 || x + side*(anchor+125)>size.width-15) side = -side;
    double X = x+side*(anchor+17), Y = y+(y>size.height-230 ? -1 : 1)*std::max(37.,anchor*.8);
    if (Y<140 || Y>size.height-65) return;
    NSRect caption = NSMakeRect(side<0 ? X-87 : X-4,Y-26,92,38);
    if (NSPointInRect(NSMakePoint(center.x,center.y), NSInsetRect(caption,-8,-8)) ||
        NSMaxX(caption)>size.width-12 || NSMinX(caption)<10 ||
        ((NSMaxY(caption)>size.height-185 && NSMinX(caption)<268) || (NSMaxX(caption)>size.width-244 && NSMaxY(caption)>size.height-171)) ||
        (NSMaxX(caption)>size.width-76 && NSMinY(caption)<255)) return;
    line(x+.85*side*b.size,y+std::copysign(.79*b.size,Y-y),X-8*side,Y,tint[b.index],.52);
    dotAt(X-8*side,Y,1.6,tint[b.index],1);
    box(caption,5,sky,.76);
    text(b.index==0 ? @"Primary" : @"Secondary",X,Y+1,13,white,side<0,false,0,true);
    text([NSString stringWithFormat:@"%.0f m/s",speed],X,Y-16,10.5,tint[b.index],side<0,true);
}

struct Button {
    Action action;
    NSRect rect;
    NSString* icon;
};

constexpr double rail = 154;

std::array<Button,12> buttons(NSSize size) {
    double x = size.width*.5;
    return {{
        {Action::reset, NSMakeRect(x-211,27,38,38), @"arrow.counterclockwise"},
        {Action::back, NSMakeRect(x-163,27,38,38), @"backward.end.fill"},
        {Action::rewind, NSMakeRect(x-115,27,38,38), @"backward.fill"},
        {Action::play, NSMakeRect(x-67,27,38,38), @"pause.fill"},
        {Action::step, NSMakeRect(x-19,27,38,38), @"forward.end.fill"},
        {Action::slower, NSMakeRect(x+54,27,38,38), @"minus"},
        {Action::faster, NSMakeRect(x+173,27,38,38), @"plus"},
        {Action::zoomIn, NSMakeRect(size.width-68,168,38,38), @"plus.magnifyingglass"},
        {Action::zoomOut, NSMakeRect(size.width-68,127,38,38), @"minus.magnifyingglass"},
        {Action::fit, NSMakeRect(size.width-68,86,38,38), @"scope"},
        {Action::help, NSMakeRect(size.width-68,25,38,38), @"questionmark"},
        {Action::trails, NSMakeRect(size.width-68,209,38,38), @"circle.dotted"}
    }};
}

NSRect fileButton(NSSize size, Action a) {
    return NSMakeRect(size.width-(a==Action::save ? 207 : 115),size.height-157,82,30);
}

NSRect editButton(NSSize size) {
    return NSMakeRect(32,size.height-174,223,36);
}

struct EditorButton { Action action; NSRect rect; NSString *name; };

std::array<EditorButton,8> editorButtons(NSSize size) {
    const double top = size.height-136;
    return {{
        {Action::lessE,NSMakeRect(44,top-76,26,26),@"−"},
        {Action::moreE,NSMakeRect(238,top-76,26,26),@"+"},
        {Action::lessI,NSMakeRect(44,top-158,26,26),@"−"},
        {Action::moreI,NSMakeRect(238,top-158,26,26),@"+"},
        {Action::circle,NSMakeRect(46,top-210,89,29),@"Circle"},
        {Action::example,NSMakeRect(143,top-210,119,29),@"0.50   /   30°"},
        {Action::cancel,NSMakeRect(46,top-356,78,35),@"Cancel"},
        {Action::apply,NSMakeRect(132,top-356,130,35),@"Start orbit"}
    }};
}

constexpr double trackLeft=82, trackWidth=144;
double trackY(NSSize size,Action action) {
    return size.height-(action==Action::eccentricity ? 199 : 281);
}

void editorControls(const Display& display, NSSize size) {
    const auto settings = display.preview->elements();
    const double w=size.width, h=size.height, top=h-136;
    text(@"ORBIT PREVIEW",w-33,h-55,11,cyan,1,true,1.3,true);
    text(@"At periapsis",w-33,h-82,17,white,1,false,0,true);
    for (int j=0;j<4;j++) line(w-190+8*j,h-109,w-186+8*j,h-109,dim,.8,1);
    text(@"XY reference circle",w-33,h-109,12,dim,1);
    box(NSMakeRect(28,top-375,252,375),18,0x0d1724,.97,.16);
    for (auto action : {Action::eccentricity,Action::inclination}) {
        const double y=trackY(size,action);
        const bool e=action==Action::eccentricity;
        const double fraction=e ? settings.hundredths/double(Elements::maxE) :
                                  settings.degrees/double(Elements::maxI);
        const Color color=e ? cyan : tint[0];
        text(e ? @"Eccentricity" : @"Inclination",47,y+35,14,white,0,false,0,true);
        NSString *value=e ? [NSString stringWithFormat:@"%.2f",settings.eccentricity()] :
                            [NSString stringWithFormat:@"%d°",settings.degrees];
        text(value,261,y+35,16,color,1,true,0,true);
        const double x=trackLeft+fraction*trackWidth;
        line(trackLeft,y,trackLeft+trackWidth,y,dim,.35,4);
        line(trackLeft,y,x,y,color,.95,4);
        dotAt(x,y,display.hovered==action ? 11 : 9,color,.24);
        dotAt(x,y,6,color,1);
        text(@"0",trackLeft,y-16,9,dim,.5,true);
        text(e ? @"0.80" : @"180°",trackLeft+trackWidth,y-16,9,dim,.5,true);
    }
    for (auto button : editorButtons(size)) {
        const bool apply=button.action==Action::apply;
        const bool hover=button.action==display.hovered;
        const bool small=button.rect.size.width<30;
        box(button.rect,8,apply ? (hover?white:cyan) : (hover?0x2a4359:0x172637),1,.10);
        text(button.name,NSMidX(button.rect),NSMidY(button.rect),small?17:12,apply?sky:white,.5,false,0,true);
    }
    text(@"BODY SEPARATION",47,top-233,10,dim,0,true,1,true);
    text(@"Periapsis",47,top-254,12,white);
    text(@"Apoapsis",47,top-275,12,white);
    // On this editor grid each change in e moves an apsis by 1,000 km.
    auto distance=[](double meters) {
        return [NSString stringWithFormat:@"%.0f,000 km",meters/1e6];
    };
    text(distance(settings.periapsis()),261,top-254,12,cyan,1,true);
    text(distance(settings.apoapsis()),261,top-275,12,cyan,1,true);
    text(@"Starting replaces this timeline.",154,top-303,11,dim,.5);
    text(@"← →  Eccentricity     ↑ ↓  Inclination     /     Drag to rotate",w/2+130,39,12,dim,.5);
}

// The dashed circle stays in the original plane when the orbit tilts.
// Direction markers come from successive integrated positions on the guide.
void referencePlane(const Playback& draft, const View& view) {
    for (int k=0;k<240;k+=2) {
        auto point = [&](int j) {
            double theta=j*std::numbers::pi/120;
            return view.project((.8*Elements::a)*Vec3{std::cos(theta),std::sin(theta),0});
        };
        auto a=point(k),b=point(k+1);
        if (a.depth>1e5 && b.depth>1e5) line(a.x,a.y,b.x,b.y,dim,.65,1);
    }
    const auto& g=draft.guide();
    for (int body : {0,1}) for (int part : {1,5}) {
        const auto k=(g.size()-1)*part/8;
        auto a=view.project(g[k-1][body]), b=view.project(g[k][body]);
        double dx=b.x-a.x,dy=b.y-a.y,len=std::hypot(dx,dy);
        if (a.depth<=1e5 || b.depth<=1e5 || len<.01) continue;
        dx/=len;
        dy/=len;
        for (double side : {-1.,1.})
            line(b.x,b.y,b.x-8*dx+side*4*dy,b.y-8*dy-side*4*dx,tint[body],.98,1.8);
    }
}

void controls(const Display& display, NSSize size) {
    const double w = size.width, h = size.height, x = w/2;
    const auto& clock = display.playback;
    text(@"P E R I H E L I O N",34,h-54,12,cyan,0,false,.6,true);
    text(@"Binary orbit",32,h-88,28,white,0,false,0,true);
    text(@"4 : 1 mass ratio   /   a = 100,000 km",34,h-117,12,dim);
    if (display.preview) {
        editorControls(display,size);
        return;
    }
    const auto elements=clock.elements();
    const auto button=editButton(size);
    box(button,10,display.hovered==Action::edit?0x244054:0x101924,.96,.2);
    symbol(@"slider.horizontal.3",51,NSMidY(button),17,cyan);
    text(@"Edit orbit",68,NSMidY(button),13,white,0,false,0,true);
    text([NSString stringWithFormat:@"e %.2f   i %d°",elements.eccentricity(),elements.degrees],
         242,NSMidY(button),11,cyan,1,true);
    long t = long(clock.seconds());
    const auto status = clock.current()==Playback::limit ? @"LIMIT" : clock.paused() ? @"PAUSED" : clock.reversing() ? @"REWINDING" : @"SIMULATING";
    const auto accent = clock.paused() ? tint[0] : clock.reversing() ? cyan : 0x67e3ba;
    dotAt(w-43-8*status.length,h-55,3,accent,1);
    text(status,w-33,h-55,11,dim,1,true,1.2);
    text([NSString stringWithFormat:@"%02ldd %02ld:%02ld:%02ld",
          t/86400,(t/3600)%24,(t/60)%60,t%60],w-33,h-84,19,white,1,true);
    text([NSString stringWithFormat:@"Step %llu   /   %.3g s per orbit",
          (unsigned long long)clock.simulation().steps(),32/clock.speed()],w-33,h-110,11,dim,1,true);
    for (auto action : {Action::save,Action::open}) {
        auto rect = fileButton(size,action);
        const bool save = action==Action::save;
        box(rect,9,display.hovered==action ? 0x244054 : 0x101924,.95,.18);
        symbol(save ? @"square.and.arrow.down" : @"folder",rect.origin.x+19,NSMidY(rect),15,cyan);
        text(save ? @"Save" : @"Open",rect.origin.x+34,NSMidY(rect),12,white,0,false,0,true);
    }
    if (display.notice) {
        box(NSMakeRect(x-97,h-80,194,36),18,0x101924,.98,.18);
        text(display.notice,x,h-62,13,cyan,.5,false,0,true);
    }

    // The local scale is exact at the current focus plane.
    const auto v = display.projection(size);
    double km = display.camera.distance/v.focal/1000;
    double decade = std::pow(10,std::floor(std::log10(118*km)));
    double length = (5*decade<=118*km ? 5 : 2*decade<=118*km ? 2 : 1)*decade;
    double end = 34+length/km;
    line(34,58,end,58,white,.66);
    line(34,55,34,61,white,.72);
    line(end,55,end,61,white,.72);
    text([NSString stringWithFormat:@"%.0f km",length],34,76,11,white,0,true);
    text(@"Body sizes enlarged",34,35,11,dim);
    box(NSMakeRect(x-226,16,452,93),24,0x101924,.96,.16);
    line(x+37,32,x+37,60,white,.16,1);
    text([NSString stringWithFormat:@"%.3g×",clock.speed()],x+132,46,15,white,.5,true);
    text(@"Start",x-192,85,11,dim,.5);
    text(@"Latest",x+192,85,11,dim,.5);
    const double playhead = x-rail + 2*rail*clock.fraction();
    line(x-rail,85,x+rail,85,dim,.35,3);
    line(x-rail,85,playhead,85,cyan,.92,3);
    for (int i=1;i<8;i++) dotAt(x-rail+2*rail*i/8,85,1.4,sky,.65);
    dotAt(playhead,85,display.hovered==Action::scrub?9:7,cyan,.21);
    dotAt(playhead,85,5,white,1);
    box(NSMakeRect(w-71,82,44,169),22,0x101924,.93,.13);
    box(NSMakeRect(w-71,22,44,44),22,0x101924,.93,.13);

    for (auto b: buttons(size)) {
        bool play = b.action==(clock.reversing() ? Action::rewind : Action::play);
        bool hover = display.hovered==b.action || (b.action==Action::play && display.hovered==Action::forward);
        if (play || hover) box(b.rect,19,play?cyan:white,play?1:.1);
        NSString *name = b.icon;
        if (b.action==Action::play && (clock.paused() || clock.reversing())) name = @"play.fill";
        if (b.action==Action::rewind && clock.reversing()) name = @"pause.fill";
        symbol(name,NSMidX(b.rect),NSMidY(b.rect),play ? 18 : 20,
               play?sky:(b.action==Action::trails && display.trails) ? cyan : white);
    }
    const auto target = display.camera.target;
    NSString* mode = target==0 ? @"Barycenter" : target==1 ? @"Primary" : @"Secondary";
    if (w>=910) text([NSString stringWithFormat:@"Focus  /  %@",mode],w-92,47,11,dim,1);
    if (display.help) {
        const double cx = w/2, cy=h/2;
        [ink(sky,.64) setFill];
        NSRectFillUsingOperation(NSMakeRect(0,0,w,h), NSCompositingOperationSourceOver);
        box(NSMakeRect(cx-225,cy-220,450,440),20,0x0e1723,.99,.2);
        text(@"Flight controls",cx-194,cy+180,21,white,0,false,0,true);
        text(@"?   /   CLOSE",cx+194,cy+180,10,cyan,1,true);
        NSArray* names = @[@"Orbit the camera",@"Pan",@"Zoom",@"Follow a body",
            @"Center on the system",@"Restore view",@"Play forward / pause",@"Rewind / pause",
            @"Step back / forward",@"Slower / faster",@"Seek through history",
            @"Save / open snapshot",@"Paths / labels",@"Hide interface",@"Restart orbit",@"Edit orbit"];
        NSArray* keys = @[@"Drag  /  arrows",@"Shift-drag  /  right drag",@"Scroll  /  pinch  /  + −",
            @"Click  /  1  2",@"0",@"R",@"Space",@"J",@",  /  .",@"S  /  F",@"Drag timeline",
            @"⌘ S  /  ⌘ O",@"T  /  L",@"H",@"Return",@"E"];
        for (NSUInteger i=0;i<names.count;++i) {
            const double y=cy+139-i*22;
            text(names[i],cx-190,y,13,white);
            text(keys[i],cx+190,y,12,dim,1,true);
        }
    }
}
} // namespace

View Display::projection(NSSize size) const {
    if (!preview) return camera.view(size.width,size.height,playback.positions());
    auto v=previewCamera.view(size.width-280,size.height,preview->positions());
    v.cx+=280;
    v.cy=size.height*.5;
    return v;
}

void Display::draw(NSSize size) const {
    const auto& run = visible();
    auto positions = run.positions();
    const auto view = projection(size);
    CGContextSetLineCap(context(),kCGLineCapRound);
    skyDome(view,size);
    if (preview) referencePlane(run,view);
    if (trails || preview) paths(run,view,size);
    auto center = view.project(.8*positions[0]+.2*positions[1]);
    if ((preview || (!hidden && labels)) && center.depth>1e5) {
        line(center.x-5,center.y,center.x+5,center.y,white,.75);
        line(center.x,center.y-5,center.x,center.y+5,white,.75);
    }
    Globe spheres[2] = {globe(view,positions[0],0,size.height),globe(view,positions[1],1,size.height)};
    if (spheres[0].center.depth<spheres[1].center.depth) std::swap(spheres[0],spheres[1]);
    for (auto b : spheres) drawBody(view,b,positions[b.index],size);
    if (preview || (!hidden && labels)) {
        const auto a = spheres[0].center, b = spheres[1].center;
        if (std::hypot(a.x-b.x,a.y-b.y)>spheres[0].size+spheres[1].size+40) {
            for (auto sphere : spheres) {
                auto speed = norm(run.simulation().bodies()[sphere.index].velocity);
                bodyName(sphere,size,center,speed);
            }
        }
    }
    if (!hidden) controls(*this,size);
}

Action Display::pick(NSPoint point, NSSize size) const {
    if (help) return Action::help;
    if (preview) {
        for (auto b:editorButtons(size)) if (NSPointInRect(point,b.rect)) return b.action;
        for (auto slider : {Action::eccentricity,Action::inclination})
            if (point.x>=trackLeft-11 && point.x<=trackLeft+trackWidth+11 &&
                std::abs(point.y-trackY(size,slider))<14) return slider;
        return NSPointInRect(point,NSMakeRect(28,size.height-511,252,375)) ? Action::panel : Action::none;
    }
    if (!hidden) {
        if (NSPointInRect(point,editButton(size))) return Action::edit;
        for (auto a : {Action::save,Action::open})
            if (NSPointInRect(point,fileButton(size,a))) return a;
        for (auto b : buttons(size)) if (NSPointInRect(point,b.rect)) {
            if (b.action==Action::play && playback.reversing()) return Action::forward;
            return b.action;
        }
        if (NSPointInRect(point,NSMakeRect(size.width/2-226,16,452,93))) {
            if (point.y<69) return Action::none;
            double offset = point.x-size.width/2;
            if (offset < -rail-10) return Action::start;
            if (offset > rail+10) return Action::latest;
            return Action::scrub;
        }
    }
    auto positions = playback.positions();
    const auto view = projection(size);
    Action hit = Action::none;
    double depth = INFINITY;
    for (int i=0;i<2;++i) {
        auto b = globe(view,positions[i],i,size.height);
        if (b.size && b.center.depth < depth &&
            std::hypot(point.x-b.center.x,point.y-b.center.y)<std::max(14.,b.size)) {
            hit = i ? Action::secondary : Action::primary;
            depth = b.center.depth;
        }
    }
    return hit;
}

void Display::scrub(double x, NSSize size) {
    playback.seek(.5+(x-size.width/2)/(2*rail));
}

void Display::setPreview(Elements settings) {
    if (preview && preview->elements()==settings) return;
    preview.emplace(settings);
}

void Display::slide(Action slider, double x) {
    if (!preview) return;
    const auto fraction=std::clamp((x-trackLeft)/trackWidth,0.,1.);
    auto settings=preview->elements();
    if (slider==Action::eccentricity) settings.hundredths=std::lround(Elements::maxE*fraction);
    if (slider==Action::inclination) settings.degrees=std::lround(Elements::maxI*fraction);
    setPreview(settings);
}

void Display::perform(Action action) {
    if (preview) {
        auto settings=preview->elements();
        switch (action) {
            case Action::cancel:
            case Action::edit: preview.reset(); return;
            case Action::apply:
                playback=std::move(*preview);
                preview.reset();
                camera=previewCamera;
                return;
            case Action::lessE: --settings.hundredths; break;
            case Action::moreE: ++settings.hundredths; break;
            case Action::lessI: --settings.degrees; break;
            case Action::moreI: ++settings.degrees; break;
            case Action::circle: settings={}; break;
            case Action::example: settings={50,30}; break;
            case Action::fit: previewCamera=Camera{}; previewCamera.distance=3.65e8; return;
            case Action::zoomIn: previewCamera.zoom(-.17); return;
            case Action::zoomOut: previewCamera.zoom(.17); return;
            default: return;
        }
        if (settings.valid()) setPreview(settings);
        return;
    }
    switch (action) {
        case Action::edit:
            hidden=help=false;
            notice=nil;
            previewCamera=camera;
            previewCamera.focus(0);
            previewCamera.distance=3.65e8;
            setPreview(playback.elements());
            break;
        case Action::cancel: case Action::apply: case Action::eccentricity:
        case Action::inclination: case Action::lessE: case Action::moreE:
        case Action::lessI: case Action::moreI: case Action::circle:
        case Action::example: case Action::panel: break;
        case Action::play: playback.toggle(); break;
        case Action::forward: playback.playForward(); break;
        case Action::start: playback.seek(0); break;
        case Action::latest: playback.seek(1); break;
        case Action::rewind: playback.rewind(); break;
        case Action::back: playback.singleStep(-1); break;
        case Action::step: playback.singleStep(); break;
        case Action::slower: playback.changeSpeed(-1); break;
        case Action::faster: playback.changeSpeed(1); break;
        case Action::reset: playback = Playback(playback.elements()); break;
        case Action::labels: labels = !labels; break;
        case Action::trails: trails = !trails; break;
        case Action::help: hidden = false; help = !help; break;
        case Action::center:
            camera.focus(0);
            camera.distance *= 1 + .9*playback.elements().eccentricity();
            break;
        case Action::primary: camera.focus(1); break;
        case Action::secondary: camera.focus(2); break;
        case Action::fit: camera = Camera{}; perform(Action::center); break;
        case Action::zoomIn: camera.zoom(-.17); break;
        case Action::zoomOut: camera.zoom(.17); break;
        case Action::hide: hidden = !hidden; help = false; break;
        case Action::scrub: case Action::save: case Action::open: // Handled by OrbitView.
        case Action::none: break;
    }
}
} // namespace viewer
