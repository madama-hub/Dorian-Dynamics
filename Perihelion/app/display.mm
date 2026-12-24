#include "display.hpp"
#include "spacecraft.hpp"
#include "maneuver.hpp"
#include "placement.hpp"
#include "lab.hpp"
#include "landscape.hpp"
#include "drawing.hpp"
#include "spheres.hpp"

#include <random>

namespace viewer {
NSString* bodyTitle(int index) {
    if (index==0) return @"Primary";
    if (index==1) return @"Secondary";
    return [NSString stringWithFormat:@"Body %d",index+1];
}

NSString* Display::fieldName(int index) const {
    return @[@"Secondary masses",@"Distance",@"Azimuth",@"Speed",@"Tilt"][index];
}
NSString* Display::fieldValue(int index) const {
    int value=insertion->value[index];
    if (index==Insertion::mass) return [NSString stringWithFormat:@"%.2f×",value/100.];
    if (index==Insertion::radius) return [NSString stringWithFormat:@"%d,000 km",value];
    if (index==Insertion::speed) return [NSString stringWithFormat:@"%d m/s",value];
    return [NSString stringWithFormat:@"%d°",value];
}

namespace drawing {
NSColor* ink(Color c, double a) {
    return [NSColor colorWithSRGBRed:(c>>16)/255. green:((c>>8)&255)/255.
                               blue:(c&255)/255. alpha:a];
}
CGContextRef context() { return NSGraphicsContext.currentContext.CGContext; }

void line(double x, double y, double u, double v, Color c, double a, double width) {
    auto g = context();
    CGContextSetStrokeColorWithColor(g,ink(c,a).CGColor);
    CGContextSetLineWidth(g,width);
    CGContextMoveToPoint(g,x,y);
    CGContextAddLineToPoint(g,u,v);
    CGContextStrokePath(g);
}

void box(NSRect r, double radius, Color c, double opacity, double border) {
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
          double align, bool mono, double spacing, bool bold) {
    auto weight = bold ? NSFontWeightSemibold : NSFontWeightRegular;
    NSFont *font = mono ? [NSFont monospacedSystemFontOfSize:size weight:weight]
                        : [NSFont systemFontOfSize:size weight:weight];
    auto attrs = @{NSFontAttributeName:font, NSForegroundColorAttributeName:ink(color),
                   NSKernAttributeName:@(spacing)};
    NSSize bounds = [s sizeWithAttributes:attrs];
    [s drawAtPoint:NSMakePoint(x-align*bounds.width,y-bounds.height/2) withAttributes:attrs];
}

void symbol(NSString* name, double x, double y, double size, Color c) {
    static NSCache<NSString*,NSImage*>* symbols=[[NSCache alloc] init];
    NSString* key=[NSString stringWithFormat:@"%@-%x",name,c];
    NSImage* image=[symbols objectForKey:key];
    if (!image) {
        auto source=[NSImage imageWithSystemSymbolName:name accessibilityDescription:nil];
        auto config=[NSImageSymbolConfiguration configurationWithPaletteColors:@[ink(c)]];
        image=[source imageWithSymbolConfiguration:config];
        if (!image) return;
        [symbols setObject:image forKey:key];
    }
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
    // The full-window gradient depends only on the viewport shape. Rasterize
    // it once at 1x, even on Retina. The camera-dependent stars stay sharp.
    static NSBitmapImageRep* backdrop=nil;
    const auto w=NSInteger(std::ceil(size.width)), h=NSInteger(std::ceil(size.height));
    if (!backdrop || backdrop.pixelsWide!=w || backdrop.pixelsHigh!=h) {
        backdrop=[[NSBitmapImageRep alloc] initWithBitmapDataPlanes:nil pixelsWide:w pixelsHigh:h
            bitsPerSample:8 samplesPerPixel:4 hasAlpha:YES isPlanar:NO
            colorSpaceName:NSDeviceRGBColorSpace bytesPerRow:0 bitsPerPixel:0];
        [NSGraphicsContext saveGraphicsState];
        NSGraphicsContext.currentContext=[NSGraphicsContext graphicsContextWithBitmapImageRep:backdrop];
        [ink(sky) setFill];
        NSRectFill(NSMakeRect(0,0,w,h));
        glow(w*.53,h*.52,w*.63,0x243450,.26);
        [NSGraphicsContext restoreGraphicsState];
    }
    const auto g=context();
    CGContextSaveGState(g);
    CGContextSetBlendMode(g,kCGBlendModeCopy);
    CGContextDrawImage(g,CGRectMake(0,0,w,h),backdrop.CGImage);
    CGContextRestoreGState(g);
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

} // namespace drawing

using namespace drawing;
namespace {
void paths(const Playback& clock, const View& view, NSSize size) {
    const auto& guide = clock.guide();
    double phase = std::fmod(clock.displayedStep()/clock.stepsPerOrbit(),1.0);
    for (int i=0; i<clock.count(); ++i) {
        auto a = view.project(guide.front()[i]);
        for (std::size_t k=1; k<guide.size(); ++k) {
            const auto b = view.project(guide[k][i]);
            if (a.depth>1e5 && b.depth>1e5 &&
                std::min(a.x,b.x)<size.width && std::max(a.x,b.x)>0 &&
                std::min(a.y,b.y)<size.height && std::max(a.y,b.y)>0) {
                double lag = phase-double(k*clock.guideStride())/clock.stepsPerOrbit();
                if (clock.multi() && lag < 0) {
                    // Future samples end at this window's boundary or at an encounter.
                    if ((k/6)%2==0) line(a.x,a.y,b.x,b.y,tint[i],.69,1.35);
                    a=b;
                    continue;
                }
                double bright = std::exp(-std::fmod(lag+1,1.)*6);
                if (bright>.22) line(a.x,a.y,b.x,b.y,tint[i],.09*bright,5);
                line(a.x,a.y,b.x,b.y,tint[i],.37+.62*bright,1+bright*.85);
            }
            a = b;
        }
    }
}

} // namespace

void drawing::drawBody(const View& view, const Globe& b, Vec3 point, NSSize size) {
    auto [x,y,z] = b.center;
    const double r = b.size;
    if (!r || x < -2*r || x > size.width+2*r || y < -2*r || y > size.height+2*r) return;
    const Color color=b.surface==Surface::moon ? 0xdddbea :
                      b.surface==Surface::earth ? 0x3989ef : tint[b.index];
    glow(x,y,r*3.1,color,.14);
    glow(x,y,r*1.35,color,.31);
    const double half = r*1.43;
    // Match the sampling budget to output pixels for the enlarged lunar view.
    const double samples=b.surface==Surface::sandbox ? 2.25 :
        std::clamp(std::abs(CGContextGetCTM(context()).a)*1.25,1.25,1.8);
    const int side = std::clamp(int(half*2*samples), 32, 512);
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

namespace {
// Project a direction through the current perspective. Arrow lengths are fixed
// for readability. The caption carries the physical 3D magnitude.
void gravityArrow(const View& view, const Globe& b, Vec3 acceleration) {
    if (!b.size) return;
    auto [x,y,z]=b.center;
    const double forward=dot(view.forward,acceleration);
    double dx=view.focal*dot(view.right,acceleration)-(x-view.cx)*forward;
    double dy=view.focal*dot(view.up,acceleration)-(y-view.cy)*forward;
    const auto length=std::hypot(dx,dy);
    if (length<=view.focal*norm(acceleration)*.01) return;
    dx/=length; dy/=length;
    const double radius=b.size+5;
    x+=dx*radius; y+=dy*radius;
    const double X=x+34*dx, Y=y+34*dy;
    line(x,y,X,Y,white,.84,1.6);
    for (double s : {-1.,1.})
        line(X,Y,X-7*dx+4*s*dy,Y-7*dy-4*s*dx,white,.9,1.6);
}

void bodyName(const Globe& b, NSSize size, Pixel center, double speed, double acceleration,
              std::vector<NSRect>& occupied) {
    auto [x,y,z] = b.center;
    if (!b.size || x < 0 || x > size.width || y<0 || y>size.height) return;
    const double anchor=b.size+14;
    const bool gravity=acceleration>=0;
    auto clear=[&](NSRect r) {
        for (auto used : occupied) if (NSIntersectsRect(used,r)) return false;
        return !NSPointInRect(NSMakePoint(center.x,center.y),NSInsetRect(r,-8,-8)) &&
               NSMaxX(r)<=size.width-12 && NSMinX(r)>=10 && NSMinY(r)>=118 &&
               NSMaxY(r)<size.height-35 &&
               !(NSMaxY(r)>size.height-310 && NSMinX(r)<268) &&
               !(NSMaxX(r)>size.width-244 && NSMaxY(r)>size.height-185) &&
               !(NSMaxX(r)>size.width-76 && NSMinY(r)<255);
    };
    double side=0,X=0,Y=0;
    NSRect caption{};
    for (int attempt=0;attempt<4;++attempt) {
        side=(x<center.x?-1.:1.)*(attempt<2?1:-1);
        X=x+side*(anchor+17);
        const double vertical=(y>size.height-230?-1.:1.)*(attempt%2?-1:1);
        Y=y+vertical*std::max(37.,anchor*.8);
        caption=NSMakeRect(side<0?X-101:X-4,Y-(gravity?41:26),106,gravity?54:38);
        if (clear(caption)) break;
        if (attempt==3) return;
    }
    occupied.push_back(caption);
    line(x+.85*side*b.size,y+std::copysign(.79*b.size,Y-y),X-8*side,Y,tint[b.index],.52);
    dotAt(X-8*side,Y,1.6,tint[b.index],1);
    box(caption,5,sky,.76);
    text(bodyTitle(b.index),X,Y+1,13,white,side<0,false,0,true);
    text([NSString stringWithFormat:@"%.0f m/s",speed],X,Y-16,10.5,tint[b.index],side<0,true);
    if (gravity) text([NSString stringWithFormat:@"%.3g mm/s²",acceleration*1000],
                      X,Y-31,10.5,white,side<0,true);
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

NSRect addButton(NSSize size) {
    return NSMakeRect(32,size.height-217,223,36);
}
NSRect vectorButton(NSSize size) {
    return NSMakeRect(32,size.height-257,223,30);
}

NSRect atlasButton(NSSize size) {
    return NSMakeRect(32,size.height-302,223,35);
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

constexpr double fieldLeft=49, fieldWidth=210;
double fieldY(NSSize size,int index) { return size.height-184-index*56; }

void insertionControls(const Display& display, NSSize size) {
    const double w=size.width, h=size.height;
    const Color color=tint[display.playback.count()];
    text(@"INSERTION PREVIEW",w-33,h-55,11,color,1,true,1.3,true);
    text([NSString stringWithFormat:@"From step %llu",(unsigned long long)display.playback.simulation().steps()],
         w-33,h-82,16,white,1,false,0,true);
    text(@"Dashed paths predict motion",w-33,h-106,12,dim,1);
    text(@"Map speeds use the new barycenter",w-33,h-125,11,dim,1);
    box(NSMakeRect(28,h-511,252,375),18,0x0d1724,.97,.16);
    for (int j=0; j<Insertion::count; ++j) {
        const double y=fieldY(size,j);
        const bool active=display.selectedField==j || int(display.hovered)==int(Action::mass)+j;
        const double fraction=double(display.insertion->value[j]-Insertion::minimum[j])/
                              (Insertion::maximum[j]-Insertion::minimum[j]);
        const double x=fieldLeft+fieldWidth*fraction;
        text(display.fieldName(j),47,y+24,13,active?white:0xc2d0e0,0,false,0,true);
        text(display.fieldValue(j),261,y+24,13,color,1,true,0,true);
        line(fieldLeft,y,fieldLeft+fieldWidth,y,dim,.31,4);
        line(fieldLeft,y,x,y,color,.92,4);
        if (active) dotAt(x,y,11,color,.22);
        dotAt(x,y,6,color,1);
    }
    const bool valid=display.validInsertion;
    text(valid ? @"Adding starts a new timeline." : @"Too close. Change the placement.",
         154,h-437,11.5,valid?dim:tint[4],.5);
    for (auto b : editorButtons(size)) {
        const bool apply=b.action==Action::apply;
        if (!apply && b.action!=Action::cancel) continue;
        const bool hover=display.hovered==b.action;
        box(b.rect,8,apply && valid ? (hover?white:color) : (hover?0x2a4359:0x172637),1,.10);
        text(apply?@"Add & run":@"Cancel",NSMidX(b.rect),NSMidY(b.rect),12,
             apply?(valid?sky:dim):white,.5,false,0,true);
    }
    text(@"↑ ↓  Select     /     ← →  Adjust     /     Drag to rotate",w/2+130,39,12,dim,.5);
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

// Show the individual acceleration magnitudes in the same units as their
// vector sum. All readings come from the same completed step.
NSRect pullPanel(const Playback& run, NSSize size) {
    const double height=65+19*(run.count()-1);
    const double left=size.width-238-(size.height-192-height<255 ? 56 : 0);
    return NSMakeRect(left,size.height-192-height,205,height);
}

void pulls(const Playback& run, int target, NSSize size) {
    const auto& bodies=run.simulation().bodies();
    const auto rect=pullPanel(run,size);
    const double x=rect.origin.x+14, right=NSMaxX(rect)-14;
    double y=NSMaxY(rect)-19;
    box(rect,12,0x0d1724,.94,.18);
    text([NSString stringWithFormat:@"Pull on %@",bodyTitle(target)],x,y,12,white,0,false,0,true);
    text(@"mm/s²",right,y,11,dim,1,true);
    y-=23;
    for (int i=0;i<run.count();++i) {
        if (i==target) continue;
        const double r=norm(bodies[i].position-bodies[target].position);
        const double a=bodies[i].mu/r/r;
        dotAt(x+3,y,3,tint[i],1);
        text(bodyTitle(i),x+13,y,11,dim);
        text([NSString stringWithFormat:@"%.3g",a*1000],right,y,11,tint[i],1,true);
        y-=19;
    }
    line(x,y+6,right,y+6,dim,.32);
    text(@"Net acceleration",x,y-9,11,white,0,false,0,true);
    text([NSString stringWithFormat:@"%.3g",1000*norm(run.simulation().acceleration()[target])],
         right,y-9,11,white,1,true,0,true);
}

void controls(const Display& display, NSSize size) {
    const double w = size.width, h = size.height, x = w/2;
    const auto& clock = display.playback;
    text(@"P E R I H E L I O N",34,h-54,12,cyan,0,false,.6,true);
    if (display.insertion) {
        text([NSString stringWithFormat:@"Add body %d",clock.count()+1],32,h-88,28,white,0,false,0,true);
        text(@"Relative to the current barycenter",34,h-117,12,dim);
        insertionControls(display,size);
        return;
    }
    const bool many=clock.multi() && !display.preview;
    const int n=clock.count();
    text(many ? [NSString stringWithFormat:@"%d bodies",n] : @"Binary orbit",32,h-88,28,white,0,false,0,true);
    text(many ? [NSString stringWithFormat:@"%d pairs   /   Solid past · Dashed future",n*(n-1)/2] :
                @"4 : 1 mass ratio   /   a = 100,000 km",34,h-117,12,dim);
    if (display.preview) {
        editorControls(display,size);
        return;
    }
    const auto elements=clock.elements();
    const auto button=editButton(size);
    box(button,10,display.hovered==Action::edit?0x244054:0x101924,.96,.2);
    symbol(@"slider.horizontal.3",51,NSMidY(button),17,cyan);
    text(many ? @"New binary" : @"Edit orbit",68,NSMidY(button),13,white,0,false,0,true);
    text(many ? @"E" : [NSString stringWithFormat:@"e %.2f   i %d°",elements.eccentricity(),elements.degrees],
         242,NSMidY(button),11,cyan,1,true);
    const auto add=addButton(size);
    const bool full=n==maxBodies;
    box(add,10,display.hovered==Action::add?0x26485a:0x102633,.96,.20);
    symbol(@"plus.circle",51,NSMidY(add),18,full?dim:cyan);
    text(full?@"9 body limit":@"Add body",68,NSMidY(add),13,full?dim:white,0,false,0,true);
    if (!full) text(@"B",242,NSMidY(add),11,cyan,1,true);
    const auto vectors=vectorButton(size);
    box(vectors,9,display.hovered==Action::vectors?0x244054:0x101924,.9,.14);
    symbol(@"arrow.up.right",51,NSMidY(vectors),14,display.vectors?cyan:dim);
    text(@"Gravity arrows",68,NSMidY(vectors),12,white,0,false,0,true);
    text(display.vectors?@"On   G":@"Off   G",242,NSMidY(vectors),11,display.vectors?cyan:dim,1,true);
    const auto atlas=atlasButton(size);
    box(atlas,10,display.hovered==Action::atlas?0x374b64:0x192333,.96,.2);
    symbol(@"sun.max",51,NSMidY(atlas),16,tint[0]);
    text(@"Solar System",68,NSMidY(atlas),13,white,0,false,0,true);
    text(@"P",242,NSMidY(atlas),11,cyan,1,true);
    long t = long(clock.seconds());
    const auto status = clock.encounter() ? @"CLOSE ENCOUNTER" : clock.current()==clock.endTime() ? @"LIMIT" : clock.paused() ? @"PAUSED" : clock.reversing() ? @"REWINDING" : @"SIMULATING";
    const auto accent = clock.paused() ? tint[0] : clock.reversing() ? cyan : 0x67e3ba;
    dotAt(w-43-8*status.length,h-55,3,accent,1);
    text(status,w-33,h-55,11,dim,1,true,1.2);
    text([NSString stringWithFormat:@"%02ldd %02ld:%02ld:%02ld",
          t/86400,(t/3600)%24,(t/60)%60,t%60],w-33,h-84,19,white,1,true);
    NSString* stepInfo=many ?
        [NSString stringWithFormat:@"Step %llu   /   Δt %.2f s",(unsigned long long)clock.simulation().steps(),
                                    clock.simulation().step_seconds()] :
        [NSString stringWithFormat:@"Step %llu   /   %.3g s per orbit",(unsigned long long)clock.simulation().steps(),
                                    32/clock.speed()];
    text(stepInfo,w-33,h-110,11,dim,1,true);
    if (clock.encounter()) text(@"Step too large here. Press J to rewind.",w-33,h-177,12,tint[0],1);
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
    if (display.vectors && target) pulls(clock,target-1,size);
    NSString* mode = target==0 ? @"Barycenter" : bodyTitle(target-1);
    if (w>=910) text([NSString stringWithFormat:@"Focus  /  %@",mode],w-92,47,11,dim,1);
    if (display.help) {
        const double cx = w/2, cy=h/2;
        [ink(sky,.64) setFill];
        NSRectFillUsingOperation(NSMakeRect(0,0,w,h), NSCompositingOperationSourceOver);
        box(NSMakeRect(cx-225,cy-220,450,440),20,0x0e1723,.99,.2);
        text(@"Flight controls",cx-194,cy+180,21,white,0,false,0,true);
        text(@"?   /   CLOSE",cx+194,cy+180,10,cyan,1,true);
        NSArray* names = @[@"Orbit the camera",@"Pan",@"Zoom",@"Follow a body",
            @"Center on the system",@"Restore view",@"Pause menu",@"Rewind / pause",
            @"Step back / forward",@"Slower / faster",@"Seek through history",
            @"Save / open snapshot",@"Paths / labels",@"Hide interface",@"Restart run",@"Edit / new binary",@"Add body",@"Gravity direction and magnitude",@"Solar System"];
        NSArray* keys = @[@"Drag  /  arrows",@"Shift-drag  /  right drag",@"Scroll  /  pinch  /  + −",
            @"Click  /  1–9",@"0",@"R",@"Esc",@"J",@",  /  .",@"S  /  F",@"Drag timeline",
            @"⌘ S  /  ⌘ O",@"T  /  L",@"H",@"Return",@"E",@"B",@"G",@"P"];
        for (NSUInteger i=0;i<names.count;++i) {
            const double y=cy+144-i*19;
            text(names[i],cx-190,y,13,white);
            text(keys[i],cx+190,y,12,dim,1,true);
        }
    }
}
} // namespace

View Display::projection(NSSize size) const {
    if (atlas) return atlas->projection(size);
    const auto points=visible().positions();
    const auto origin=visible().center(points);
    if (!preview) return camera.view(size.width,size.height,points,origin);
    auto v=previewCamera.view(size.width-280,size.height,points,origin);
    v.cx+=280;
    v.cy=size.height*.5;
    return v;
}

void Display::draw(NSSize size) const {
    if (atlas) {
        if (atlas->assembling() && (atlas->testingControls || atlas->layout)) landscape::draw(*atlas,size);
        else atlas->draw(size,hovered);
        if (atlas->testingControls) lab::draw(*atlas,size,hovered);
        else if (atlas->assembling()) placement::draw(*atlas,size,hovered);
        if (notice) {
            const double x=size.width*.5,y=atlas->flyingView() && !atlas->flightMap?
                size.height-(atlas->tape.visible?220:130):atlas->surface()?131:244;
            box(NSMakeRect(x-200,y-15,400,30),10,0x0d1724,.98,.18);
            text(notice,x,y,12,cyan,.5,false,0,true);
        }
        return;
    }
    const auto& run = visible();
    auto positions = run.positions();
    const auto view = projection(size);
    CGContextSetLineCap(context(),kCGLineCapRound);
    skyDome(view,size);
    if (preview && !insertion) referencePlane(run,view);
    if (trails || preview) paths(run,view,size);
    auto center = view.project(run.center(positions));
    if ((preview || (!hidden && labels)) && center.depth>1e5) {
        line(center.x-5,center.y,center.x+5,center.y,white,.75);
        line(center.x,center.y-5,center.x,center.y+5,white,.75);
    }
    std::vector<Globe> spheres;
    std::vector<NSRect> occupied;
    if (!preview && vectors && camera.target) occupied.push_back(pullPanel(run,size));
    if (preview) occupied.push_back(NSMakeRect(0,0,290,size.height));
    for (int i=0; i<run.count(); ++i) {
        const auto b=globe(view,positions[i],i,size.height);
        spheres.push_back(b);
        if (b.size) occupied.push_back(NSMakeRect(b.center.x-b.size,b.center.y-b.size,2*b.size,2*b.size));
    }
    std::sort(spheres.begin(),spheres.end(),[](auto a,auto b){ return a.center.depth>b.center.depth; });
    for (auto b : spheres) drawBody(view,b,positions[b.index],size);
    const bool showGravity=vectors && !preview && !hidden;
    if (showGravity) for (auto b : spheres)
        gravityArrow(view,b,run.simulation().acceleration()[b.index]);
    if (preview || (!hidden && labels)) {
        for (auto sphere : spheres) {
            const auto i=sphere.index;
            const auto speed=norm(run.simulation().bodies()[i].velocity);
            const auto acceleration=showGravity ? norm(run.simulation().acceleration()[i]) : -1;
            bodyName(sphere,size,center,speed,acceleration,occupied);
        }
    }
    if (!hidden) controls(*this,size);
}

Action Display::pick(NSPoint point, NSSize size) const {
    if (atlas && atlas->assembling()) {
        if (atlas->testingControls) return lab::pick(*atlas,point,size);
        const auto hit=placement::pick(*atlas,point,size);
        if (atlas->layout || hit!=Action::none) return hit;
    }
    if (atlas) return atlas->pick(point,size);
    if (help) return Action::help;
    if (preview) {
        for (auto b:editorButtons(size)) {
            if (insertion && b.action!=Action::apply && b.action!=Action::cancel) continue;
            if (NSPointInRect(point,b.rect)) return b.action;
        }
        if (insertion) {
            for (int i=0; i<Insertion::count; ++i)
                if (point.x>=fieldLeft-11 && point.x<=fieldLeft+fieldWidth+11 &&
                    std::abs(point.y-fieldY(size,i))<14)
                    return static_cast<Action>(int(Action::mass)+i);
            return NSPointInRect(point,NSMakeRect(28,size.height-511,252,375)) ? Action::panel : Action::none;
        }
        for (auto slider : {Action::eccentricity,Action::inclination})
            if (point.x>=trackLeft-11 && point.x<=trackLeft+trackWidth+11 &&
                std::abs(point.y-trackY(size,slider))<14) return slider;
        return NSPointInRect(point,NSMakeRect(28,size.height-511,252,375)) ? Action::panel : Action::none;
    }
    if (!hidden) {
        if (NSPointInRect(point,addButton(size))) return playback.count()<maxBodies ? Action::add : Action::panel;
        if (NSPointInRect(point,atlasButton(size))) return Action::atlas;
        if (NSPointInRect(point,vectorButton(size))) return Action::vectors;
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
    for (int i=0;i<playback.count();++i) {
        auto b = globe(view,positions[i],i,size.height);
        if (b.size && b.center.depth < depth &&
            std::hypot(point.x-b.center.x,point.y-b.center.y)<std::max(14.,b.size)) {
            hit = follow(i+1);
            depth = b.center.depth;
        }
    }
    return hit;
}

void Display::scrub(double x, NSSize size) {
    if (atlas) return atlas->scrub(x,size);
    playback.seek(.5+(x-size.width/2)/(2*rail));
}

void Display::setPreview(Elements settings) {
    if (preview && preview->elements()==settings) return;
    preview.emplace(settings);
}

void Display::updateInsertion() {
    auto state=insertion->initialState(playback.simulation().bodies());
    validInsertion=!state.empty();
    if (validInsertion) preview.emplace(std::move(state));
    else if (!preview) preview.emplace(); // Keep editing even for an invalid first placement.
}

void Display::slide(Action slider, double x) {
    if (atlas && atlas->plan) return maneuver::slide(*atlas,slider,x);
    if (atlas) return spacecraft::slide(*atlas,slider,x);
    if (!preview) return;
    if (insertion) {
        if (slider<Action::mass || slider>Action::tilt) return;
        selectedField=int(slider)-int(Action::mass);
        const auto fraction=std::clamp((x-fieldLeft)/fieldWidth,0.,1.);
        const auto lo=Insertion::minimum[selectedField], hi=Insertion::maximum[selectedField];
        const int value=lo+std::lround((hi-lo)*fraction);
        if (value==insertion->value[selectedField]) return;
        insertion->value[selectedField]=value;
        updateInsertion();
        if (slider==Action::radius) previewCamera.distance=visible().fitDistance();
        return;
    }
    const auto fraction=std::clamp((x-trackLeft)/trackWidth,0.,1.);
    auto settings=preview->elements();
    if (slider==Action::eccentricity) settings.hundredths=std::lround(Elements::maxE*fraction);
    if (slider==Action::inclination) settings.degrees=std::lround(Elements::maxI*fraction);
    setPreview(settings);
}

void Display::perform(Action action) {
    if (atlas) {
        if (atlas->assembling() && lab::perform(*atlas,action)) return;
        if (atlas->assembling() && placement::perform(*atlas,action)) return;
        if (atlas->editing() && (action==Action::cancel || action==Action::atlas))
            atlas->perform(atlas->surface() ? Action::exitGround : atlas->plan ? Action::cancelBurn : Action::abortCraft);
        else if (action==Action::atlas) atlas.swap(parkedAtlas);
        else if (action==Action::cancel) atlas->perform(Action::spaceCenter);
        else atlas->perform(action);
        return;
    }
    if (preview) {
        if (action==Action::cancel || action==Action::edit || action==Action::add) {
            preview.reset();
            insertion.reset();
            validInsertion=true;
            return;
        }
        if (action==Action::apply) {
            if (!validInsertion) return;
            playback=std::move(*preview);
            preview.reset();
            insertion.reset();
            camera=previewCamera;
            return;
        }
        if (action==Action::fit) {
            previewCamera=Camera{};
            previewCamera.distance=insertion ? visible().fitDistance() : 3.65e8;
            return;
        }
        if (action==Action::zoomIn || action==Action::zoomOut) {
            previewCamera.zoom(action==Action::zoomIn ? -.17 : .17);
            return;
        }
        if (insertion) {
            if (action==Action::previousField || action==Action::nextField) {
                selectedField=(selectedField+(action==Action::nextField?1:-1)+Insertion::count)%Insertion::count;
            } else if (action==Action::decrease || action==Action::increase) {
                auto& v=insertion->value[selectedField];
                v=std::clamp(v+(action==Action::increase?1:-1),Insertion::minimum[selectedField],
                             Insertion::maximum[selectedField]);
                updateInsertion();
                if (selectedField==Insertion::radius) previewCamera.distance=visible().fitDistance();
            }
            return;
        }
        auto settings=preview->elements();
        switch (action) {
            case Action::lessE: --settings.hundredths; break;
            case Action::moreE: ++settings.hundredths; break;
            case Action::lessI: --settings.degrees; break;
            case Action::moreI: ++settings.degrees; break;
            case Action::circle: settings={}; break;
            case Action::example: settings={50,30}; break;
            default: return;
        }
        if (settings.valid()) setPreview(settings);
        return;
    }
    if (action==Action::lunar || action==Action::inner || action==Action::full ||
        action==Action::lookSun || action==Action::edgeOn || action==Action::spacecraft ||
        action==Action::planBurn || action==Action::buildRocket || action==Action::groundSite || action==Action::orbitMission) {
        perform(Action::atlas);
        atlas->perform(action);
        return;
    }
    if (action>=Action::primary && action<=Action::ninth) {
        const int id=int(action)-int(Action::center);
        if (id<=playback.count()) camera.focus(id);
        return;
    }
    switch (action) {
        case Action::atlas:
            help=false;
            if (parkedAtlas) atlas.swap(parkedAtlas);
            else atlas.emplace();
            break;
        case Action::add:
            if (playback.count()>=maxBodies) return;
            hidden=help=false;
            notice=nil;
            selectedField=0;
            insertion.emplace(playback.count());
            updateInsertion();
            previewCamera=camera;
            previewCamera.focus(0);
            previewCamera.distance=visible().fitDistance();
            break;
        case Action::vectors: vectors=!vectors; break;
        case Action::edit:
            hidden=help=false;
            notice=nil;
            previewCamera=camera;
            previewCamera.focus(0);
            previewCamera.distance=3.65e8;
            setPreview(playback.elements());
            break;
        case Action::play: playback.toggle(); break;
        case Action::forward: playback.playForward(); break;
        case Action::start: playback.seek(0); break;
        case Action::latest: playback.seek(1); break;
        case Action::rewind: playback.rewind(); break;
        case Action::back: playback.singleStep(-1); break;
        case Action::step: playback.singleStep(); break;
        case Action::slower: playback.changeSpeed(-1); break;
        case Action::faster: playback.changeSpeed(1); break;
        case Action::reset: playback = playback.restarted(); if (playback.multi()) perform(Action::center); break;
        case Action::labels: labels = !labels; break;
        case Action::trails: trails = !trails; break;
        case Action::help: hidden = false; help = !help; break;
        case Action::center:
            camera.focus(0);
            camera.distance=playback.fitDistance();
            break;
        case Action::fit: camera = Camera{}; perform(Action::center); break;
        case Action::zoomIn: camera.zoom(-.17); break;
        case Action::zoomOut: camera.zoom(.17); break;
        case Action::hide: hidden = !hidden; help = false; break;
        default: break; // Editor, file, and drag actions are handled separately.
    }
}
} // namespace viewer
