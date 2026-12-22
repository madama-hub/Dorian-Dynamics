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
    double phase = std::fmod(clock.displayedStep()/Playback::stepsPerOrbit,1.0);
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
    double X = x+side*(anchor+17), Y = y+(y>size.height-160 ? -1 : 1)*std::max(37.,anchor*.8);
    if (Y<100 || Y>size.height-65) return;
    NSRect caption = NSMakeRect(side<0 ? X-87 : X-4,Y-26,92,38);
    if (NSPointInRect(NSMakePoint(center.x,center.y), NSInsetRect(caption,-8,-8)) ||
        NSMaxX(caption)>size.width-12 || NSMinX(caption)<10 ||
        (NSMaxY(caption)>size.height-145 && (NSMinX(caption)<248 || NSMaxX(caption)>size.width-228)) ||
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

std::array<Button,10> buttons(NSSize size) {
    double x = size.width*.5;
    return {{
        {Action::reset, NSMakeRect(x-152,30,38,38), @"arrow.counterclockwise"},
        {Action::play, NSMakeRect(x-109,30,38,38), @"pause.fill"},
        {Action::step, NSMakeRect(x-66,30,38,38), @"forward.end.fill"},
        {Action::slower, NSMakeRect(x-3,30,38,38), @"minus"},
        {Action::faster, NSMakeRect(x+113,30,38,38), @"plus"},
        {Action::zoomIn, NSMakeRect(size.width-68,168,38,38), @"plus.magnifyingglass"},
        {Action::zoomOut, NSMakeRect(size.width-68,127,38,38), @"minus.magnifyingglass"},
        {Action::fit, NSMakeRect(size.width-68,86,38,38), @"scope"},
        {Action::help, NSMakeRect(size.width-68,25,38,38), @"questionmark"},
        {Action::trails, NSMakeRect(size.width-68,209,38,38), @"circle.dotted"}
    }};
}

void controls(const Display& display, NSSize size) {
    const double w = size.width, h = size.height, x = w/2;
    const auto& clock = display.playback;
    text(@"P E R I H E L I O N",34,h-54,12,cyan,0,false,.6,true);
    text(@"Binary orbit",32,h-88,28,white,0,false,0,true);
    text(@"Idealized system    /    4 : 1 mass ratio",34,h-119,12,dim);
    long t = long(clock.seconds());
    dotAt(w-(clock.paused()?93:123),h-55,3,clock.paused()?tint[0]:0x67e3ba,1);
    text(clock.paused() ? @"PAUSED" : @"SIMULATING",w-33,h-55,11,dim,1,true,1.2);
    text([NSString stringWithFormat:@"%02ldd %02ld:%02ld:%02ld",
          t/86400,(t/3600)%24,(t/60)%60,t%60],w-33,h-84,19,white,1,true);
    text([NSString stringWithFormat:@"%.3g s per orbit",32/clock.speed()],w-33,h-110,12,dim,1);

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
    box(NSMakeRect(x-162,21,324,56),28,0x101924,.94,.13);
    line(x-15,37,x-15,61,white,.16);
    text([NSString stringWithFormat:@"%.3g×",clock.speed()],x+55,49,14,white,.5,true);
    box(NSMakeRect(w-71,82,44,169),22,0x101924,.93,.13);
    box(NSMakeRect(w-71,22,44,44),22,0x101924,.93,.13);

    for (auto b: buttons(size)) {
        bool play = b.action==Action::play;
        bool hover = display.hovered==b.action;
        if (play || hover) box(b.rect,19,play?cyan:white,play?1:.1);
        NSString *name = play && clock.paused() ? @"play.fill" : b.icon;
        symbol(name,NSMidX(b.rect),NSMidY(b.rect),play ? 18 : 20,
               play?sky:(b.action==Action::trails && display.trails) ? cyan : white);
    }
    const auto target = display.camera.target;
    NSString* mode = target==0 ? @"Barycenter" : target==1 ? @"Primary" : @"Secondary";
    text([NSString stringWithFormat:@"Focus  /  %@",mode],w-92,47,11,dim,1);
    if (display.help) {
        const double cx = w/2, cy=h/2;
        [ink(sky,.64) setFill];
        NSRectFillUsingOperation(NSMakeRect(0,0,w,h), NSCompositingOperationSourceOver);
        box(NSMakeRect(cx-219,cy-193,438,386),20,0x0e1723,.99,.2);
        text(@"Flight controls",cx-190,cy+151,21,white,0,false,0,true);
        text(@"?   /   CLOSE",cx+190,cy+151,10,cyan,1,true);
        NSArray* names = @[@"Orbit the camera",@"Pan",@"Zoom",@"Follow a body",
            @"Center on the system",@"Restore view",@"Pause or resume",@"One physics step",
            @"Change speed",@"Paths / labels",@"Hide interface",@"Restart orbit"];
        NSArray* keys = @[@"Drag  /  arrows",@"Shift-drag  /  right drag",@"Scroll  /  pinch  /  + −",
            @"Click  /  1  2",@"0",@"R",@"Space",@".",@"[  ]",@"T  /  L",@"H",@"Return"];
        for (int i=0;i<12;++i) {
            const double y=cy+109-i*24.5;
            text(names[i],cx-190,y,13,white);
            text(keys[i],cx+190,y,12,dim,1,true);
        }
    }
}
} // namespace

View Display::projection(NSSize size) const {
    return camera.view(size.width,size.height,playback.positions());
}

void Display::draw(NSSize size) const {
    auto positions = playback.positions();
    const auto view = camera.view(size.width,size.height,positions);
    CGContextSetLineCap(context(),kCGLineCapRound);
    skyDome(view,size);
    if (trails) paths(playback,view,size);
    auto center = view.project(.8*positions[0]+.2*positions[1]);
    if (!hidden && labels && center.depth>1e5) {
        line(center.x-5,center.y,center.x+5,center.y,white,.75);
        line(center.x,center.y-5,center.x,center.y+5,white,.75);
    }
    Globe spheres[2] = {globe(view,positions[0],0,size.height),globe(view,positions[1],1,size.height)};
    if (spheres[0].center.depth<spheres[1].center.depth) std::swap(spheres[0],spheres[1]);
    for (auto b : spheres) drawBody(view,b,positions[b.index],size);
    if (!hidden && labels) {
        const auto a = spheres[0].center, b = spheres[1].center;
        if (std::hypot(a.x-b.x,a.y-b.y)>spheres[0].size+spheres[1].size+40) {
            for (auto sphere : spheres) {
                auto speed = norm(playback.simulation().bodies()[sphere.index].velocity);
                bodyName(sphere,size,center,speed);
            }
        }
    }
    if (!hidden) controls(*this,size);
}

Action Display::pick(NSPoint point, NSSize size) const {
    if (help) return Action::help;
    if (!hidden) for (auto b : buttons(size)) if (NSPointInRect(point,b.rect)) return b.action;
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

void Display::perform(Action action) {
    switch (action) {
        case Action::play: playback.toggle(); break;
        case Action::step: playback.singleStep(); break;
        case Action::slower: playback.changeSpeed(-1); break;
        case Action::faster: playback.changeSpeed(1); break;
        case Action::reset: playback = Playback{}; break;
        case Action::labels: labels = !labels; break;
        case Action::trails: trails = !trails; break;
        case Action::help: hidden = false; help = !help; break;
        case Action::center: camera.focus(0); break;
        case Action::primary: camera.focus(1); break;
        case Action::secondary: camera.focus(2); break;
        case Action::fit: camera = Camera{}; break;
        case Action::zoomIn: camera.zoom(-.17); break;
        case Action::zoomOut: camera.zoom(.17); break;
        case Action::hide: hidden = !hidden; help = false; break;
        case Action::none: break;
    }
}
} // namespace viewer
