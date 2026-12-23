#import <AppKit/AppKit.h>

#import <UniformTypeIdentifiers/UniformTypeIdentifiers.h>
#include "display.hpp"
#include "snapshot_file.hpp"
#include "ground.hpp"
#include "mission.hpp"
#include <numbers>

using namespace viewer;
using Clock = std::chrono::steady_clock;

@interface OrbitView : NSView
- (void)control:(Action)action;
@end

@implementation OrbitView {
    Display display;
    Clock::time_point lastUpdate, noticeUntil;
    BOOL choosingFile;
    NSTimer *timer;
    NSPoint start, previous;
    Action pressed;
    BOOL dragged;
}

- (BOOL)isOpaque { return YES; }
- (BOOL)acceptsFirstResponder { return YES; }
- (BOOL)acceptsFirstMouse:(NSEvent*)e { return YES; }
- (BOOL)mouseDownCanMoveWindow { return NO; }
- (BOOL)isAccessibilityElement { return YES; }
- (NSString*)accessibilityRole { return NSAccessibilityGroupRole; }
- (NSString*)accessibilityLabel {
    if (display.atlas && display.atlas->blueprint) return @"Build rocket. Select stages with 1 to 4, A switches staging, Return rolls out, Escape cancels.";
    if (display.atlas && display.atlas->exploring) return @"Surface explorer. Drag to rotate. Scroll to zoom. Escape returns.";
    if (display.atlas && display.atlas->orbital && !display.atlas->entry) return @"3D orbital coast. M keeps flight on map. B plans a maneuver. D prepares descent. Space pauses. F and S change speed.";
    if (display.atlas && display.atlas->mission()) return @"Mission. W builds a rocket on the pad. J separates a stage. Return starts or accepts the flight. Space pauses. F and S change speed. Escape cancels.";
    if (display.atlas && display.atlas->ground) return @"Launch site. Return launches, A toggles automatic control, arrows control throttle and steering, X cuts power, R resets, Escape returns.";
    if (display.atlas && display.atlas->plan) return @"Maneuver planner. Left and right change delay, up and down change prograde speed. Return executes and Escape cancels.";
    if (display.atlas && display.atlas->draft) return @"Earth orbit preview. Up and down change altitude. Left and right change inclination. Return places the probe, Escape cancels.";
    if (display.atlas && display.atlas->craftView) return @"Earth orbit. Space pauses or plays. J rewinds. Return jumps to placement. B plans a maneuver. N edits the orbit. M shows Earth and Moon. V opens the launch site.";
    if (display.atlas) return @"Solar System. Space pauses, F speeds up, S slows down, J rewinds. Select with 1 through 9, C for spacecraft, W to build a rocket, U for surface, V for launch site, M for Earth and Moon, L to face the Sun, K for edge-on, I for inner, 0 for full, G for vectors. Command S saves and Command O opens a snapshot. P opens the sandbox.";
    if (display.insertion) return @"Add body preview. Up and down select a field. Left and right adjust. Return adds and runs, Escape cancels.";
    return display.preview ? @"Orbit preview. Left and right change eccentricity, up and down change inclination. Return starts a new timeline, Escape cancels." :
                             @"Press B to add a body, E to configure a binary, G for gravity arrows or question mark for controls"; }
- (NSString*)accessibilityValue {
    if (display.atlas) return [display.atlas->description() stringByAppendingFormat:@" %@",display.notice ?: @""];
    auto& c = display.activeCamera();
    const auto elements=display.visible().elements();
    NSString *focus = c.target == 0 ? @"Barycenter" : bodyTitle(c.target-1);
    NSString *details=display.visible().multi() ? @"Mutual gravity" :
        [NSString stringWithFormat:@"eccentricity %.2f, inclination %d degrees",elements.eccentricity(),elements.degrees];
    if (display.insertion) details=[NSString stringWithFormat:@"%@ %@. %@",display.fieldName(display.selectedField),
        display.fieldValue(display.selectedField),display.validInsertion ? @"" : @"Too close"];
    else if (display.playback.encounter()) details=@"Close encounter. Rewind to continue.";
    return [NSString stringWithFormat:@"%@, %@, azimuth %.1f degrees, elevation %.1f degrees, "
            @"distance %.0f km, %.3g times playback, step %llu, latest step %llu, %d bodies, %@, %@",
            focus,display.insertion ? @"adding body" : display.preview ? @"orbit preview" : display.playback.paused() ? @"paused" : display.playback.reversing() ? @"rewinding" : @"running",
            c.azimuth*180/std::numbers::pi,c.elevation*180/std::numbers::pi,c.distance/1000,
            display.playback.speed(),(unsigned long long)display.playback.simulation().steps(),
            (unsigned long long)(display.playback.latest()/display.playback.stepTicks()),
            display.visible().count(),details,display.notice ?: @""];
}

- (void)viewDidMoveToWindow {
    [super viewDidMoveToWindow];
    [timer invalidate];
    if (!self.window) return;
    lastUpdate = Clock::now();
    __weak OrbitView *weakSelf = self;
    timer = [NSTimer timerWithTimeInterval:1.0/60 repeats:YES block:^(NSTimer *) {
        [weakSelf updateClock];
    }];
    [NSRunLoop.mainRunLoop addTimer:timer forMode:NSRunLoopCommonModes];
}

- (void)updateClock {
    const auto now = Clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(now-lastUpdate);
    lastUpdate = now;
    if (choosingFile) return;
    if (display.notice && now>=noticeUntil) {
        display.notice = nil;
        self.needsDisplay = YES;
    }
    if (display.preview || self.window.miniaturized ||
        !(self.window.occlusionState & NSWindowOcclusionStateVisible)) return;
    if (elapsed > std::chrono::seconds(2)) return;
    if (display.atlas) {
        auto& time=display.atlas->time;
        if (display.atlas->blueprint || display.atlas->exploring) return;
        if (display.atlas->mission()) {
            const auto& a=*display.atlas;
            if (a.ascent ? a.ascent->done() || a.ascent->phase==solar::Ascent::Phase::ready || a.ascent->paused :
                           a.entry ? a.entry->done() || a.entry->paused : a.orbital->paused) return;
            missionView::advance(*display.atlas,elapsed);
            self.needsDisplay=YES;
            return;
        }
        if (display.atlas->ground) {
            const auto& f=*display.atlas->ground;
            if (f.paused || f.phase!=solar::Ground::Phase::flying) return;
            groundView::advance(*display.atlas,elapsed);
            self.needsDisplay=YES;
            return;
        }
        if (time.paused() || display.atlas->editing()) return;
        // Bound catch-up work after a stall without changing the Verlet step.
        time.advance(std::min(elapsed,std::chrono::nanoseconds(50'000'000)));
    } else {
        if (display.playback.paused()) return;
        display.playback.advance(elapsed);
    }
    self.needsDisplay = YES;
}

- (void)drawRect:(NSRect)dirty {
    if (self.bounds.size.width>0 && self.bounds.size.height>0) display.draw(self.bounds.size);
}

- (BOOL)transferSnapshot:(NSURL*)url saving:(BOOL)saving {
    try {
        if (saving) saveFile(url,display);
        else openFile(url,display);
        display.notice=saving ? @"Snapshot saved" : @"Snapshot opened  ·  Paused";
        noticeUntil=Clock::now()+std::chrono::seconds(2);
        self.needsDisplay=YES;
        return YES;
    } catch (const std::exception& e) {
        NSAlert *alert = [NSAlert new];
        alert.messageText = saving ? @"Couldn’t save snapshot" : @"Couldn’t open snapshot";
        alert.informativeText = [NSString stringWithUTF8String:e.what()];
        [alert runModal];
        return NO;
    }
}

- (BOOL)openSnapshot:(NSURL*)url {
    if (choosingFile || display.preview || (display.atlas && display.atlas->editing())) return NO;
    choosingFile=YES;
    const BOOL success=[self transferSnapshot:url saving:NO];
    lastUpdate=Clock::now();
    choosingFile=NO;
    return success;
}

- (void)chooseSnapshot:(BOOL)saving {
    choosingFile = YES;
    NSSavePanel *panel = saving ? NSSavePanel.savePanel : NSOpenPanel.openPanel;
    panel.title = saving ? @"Save simulation snapshot" : @"Open simulation snapshot";
    panel.allowedContentTypes = @[[UTType typeWithFilenameExtension:@"perihelion"]];
    if (saving) {
        NSString* name=display.atlas ? @"Solar System" : display.playback.multi() ?
            [NSString stringWithFormat:@"%d bodies",display.playback.count()] : @"Binary orbit";
        const auto step=display.atlas ? display.atlas->time.run().state().steps() :
                                      display.playback.simulation().steps();
        panel.nameFieldStringValue = [NSString stringWithFormat:@"%@ - Step %llu.perihelion",name,
            (unsigned long long)step];
    }
    if ([panel runModal] == NSModalResponseOK)
        [self transferSnapshot:panel.URL saving:saving];
    // Time spent in the panel should never be billed to the solver.
    lastUpdate = Clock::now();
    choosingFile = NO;
    [self.window makeFirstResponder:self];
}

- (void)control:(Action)action {
    if (choosingFile) return;
    [self updateClock];
    if (action == Action::save || action == Action::open) {
        if (display.preview || (display.atlas && display.atlas->editing())) NSBeep();
        else [self chooseSnapshot:action==Action::save];
    }
    else display.perform(action);
    self.needsDisplay = YES;
}

- (NSPoint)point:(NSEvent*)event {
    return [self convertPoint:event.locationInWindow fromView:nil];
}

- (void)mouseMoved:(NSEvent*)event {
    const auto next = display.pick([self point:event],self.bounds.size);
    if (display.hovered != next) {
        display.hovered = next;
        self.needsDisplay = YES;
    }
    [(next==Action::none ? NSCursor.openHandCursor : NSCursor.pointingHandCursor) set];
}

- (void)mouseDown:(NSEvent*)event {
    [self.window makeFirstResponder:self];
    previous = start = [self point:event];
    pressed = display.pick(start,self.bounds.size);
    dragged = NO;
    if (isSlider(pressed)) {
        display.slide(pressed,start.x);
        self.needsDisplay = YES;
    }
    if (pressed==Action::scrub) {
        [self updateClock];
        display.scrub(start.x,self.bounds.size);
        self.needsDisplay = YES;
    }
}
- (void)rightMouseDown:(NSEvent*)event { [self mouseDown:event]; }

- (void)mouseDragged:(NSEvent*)event {
    if (display.help) return;
    const auto p = [self point:event];
    if (isSlider(pressed)) {
        display.slide(pressed,p.x);
        self.needsDisplay = YES;
        return;
    }
    if (display.preview && pressed!=Action::none) return;
    if (pressed==Action::scrub) {
        display.scrub(p.x,self.bounds.size);
        self.needsDisplay = YES;
        return;
    }
    if (!dragged && std::hypot(p.x-start.x,p.y-start.y)<3) return;
    dragged = YES;
    [NSCursor.closedHandCursor set];
    double dx = p.x-previous.x, dy = p.y-previous.y;
    const bool shift=event.buttonNumber==1 || (event.modifierFlags & NSEventModifierFlagShift);
    if (display.atlas && display.atlas->surface()) {
        auto& camera=display.atlas->chase;
        if (pressed!=Action::none) return;
        if (shift) camera.lift=std::clamp(camera.lift-dy*.002,-1.,1.);
        else camera.rotate(dx,dy);
    } else if (shift)
        display.activeCamera().pan(dx,dy,display.projection(self.bounds.size));
    else display.activeCamera().orbit(dx,dy);
    previous = p;
    self.needsDisplay = YES;
}
- (void)rightMouseDragged:(NSEvent*)event { [self mouseDragged:event]; }

- (void)mouseUp:(NSEvent*)event {
    // Include the final movement even if AppKit coalesced the drag events.
    [self mouseDragged:event];
    if (!dragged && event.buttonNumber==0) [self control:pressed];
    [self mouseMoved:event];
}
- (void)rightMouseUp:(NSEvent*)event { [self mouseUp:event]; }

- (void)scrollWheel:(NSEvent*)event {
    if (display.help) return;
    const auto dy = event.scrollingDeltaY*(event.hasPreciseScrollingDeltas ? .006 : .10);
    const double change=std::clamp(-dy,-.38,.38);
    if (display.atlas && display.atlas->surface()) display.atlas->chase.scale(change,display.atlas->exploring);
    else display.activeCamera().zoom(change);
    self.needsDisplay = YES;
}
- (void)magnifyWithEvent:(NSEvent*)event {
    if (display.help) return;
    if (display.atlas && display.atlas->surface()) display.atlas->chase.scale(-event.magnification*1.35,display.atlas->exploring);
    else display.activeCamera().zoom(-event.magnification*1.35);
    self.needsDisplay = YES;
}
- (void)rotateWithEvent:(NSEvent*)event {
    if (display.help) return;
    if (display.atlas && display.atlas->surface()) display.atlas->chase.rotate(-event.rotation*2.5,0);
    else display.activeCamera().roll += event.rotation*.017453292519943;
    self.needsDisplay = YES;
}

- (void)keyDown:(NSEvent*)event {
    NSString* key = event.charactersIgnoringModifiers.lowercaseString;
    if (!key.length) return;
    Action action = Action::none;
    if (display.atlas) {
        if (display.atlas->blueprint) {
            if (event.isARepeat) return;
            const auto code=[key characterAtIndex:0];
            switch (code) {
                case 27: action=Action::buildCancel; break;
                case '\r': action=Action::buildLaunch; break;
                case 'a': action=Action::autoStage; break;
                case 'c': case 'r': action=Action::resetView; break;
                case '1': case '2': case '3': case '4':
                    action=Action(int(Action::stage1)+code-'1'); break;
                default: return;
            }
            [self control:action];
            return;
        }
        if (display.atlas->surface()) {
            const auto code=[key characterAtIndex:0];
            if (event.isARepeat && (code=='\r' || code=='j' || code==' ')) return;
            switch (code) {
                case 'w': action=Action::buildRocket; break;
                case 'c': action=Action::resetView; break;
                case 'q': action=Action::bankLeft; break;
                case 'e': action=Action::bankRight; break;
                case 'j': action=Action::separate; break;
                case 'o': action=Action::orbitMission; break;
                case 27: case 'v': action=Action::exitGround; break;
                case '\r': action=Action::groundLaunch; break;
                case NSUpArrowFunctionKey: action=Action::throttleUp; break;
                case NSDownArrowFunctionKey: action=Action::throttleDown; break;
                case NSLeftArrowFunctionKey: action=Action::steerLeft; break;
                case NSRightArrowFunctionKey: action=Action::steerRight; break;
                case 'a': action=Action::groundAuto; break;
                case 'x': action=display.atlas->ascent?Action::rollRight:Action::groundCut; break;
                case 'z': action=Action::rollLeft; break;
                case 'h': action=Action::hide; break;
                case 'm': action=Action::orbitalMap; break;
                case 'b': action=Action::planBurn; break;
                case 'd': action=Action::returnMission; break;
                case NSDeleteCharacter: action=Action::abortAscent; break;
                case 'r': action=Action::reset; break;
                case ' ': action=Action::play; break;
                case 's': action=Action::slower; break;
                case 'f': action=Action::faster; break;
                default: return;
            }
            [self control:action];
            return;
        }
        if (display.atlas->plan) {
            switch ([key characterAtIndex:0]) {
                case 27: case 'b': action=Action::cancelBurn; break;
                case '\r': action=Action::executeBurn; break;
                case '1': action=Action::burnRaise; break;
                case '2': action=Action::burnLower; break;
                case '3': action=Action::burnPlane; break;
                case 'a': action=Action::roundApogee; break;
                case 'p': action=Action::roundPerigee; break;
                case NSLeftArrowFunctionKey: action=Action::burnEarlier; break;
                case NSRightArrowFunctionKey: action=Action::burnLater; break;
                case NSUpArrowFunctionKey: action=Action::morePrograde; break;
                case NSDownArrowFunctionKey: action=Action::lessPrograde; break;
                case 'r': action=Action::fit; break;
                case '+': case '=': action=Action::zoomIn; break;
                case '-': action=Action::zoomOut; break;
                default: return;
            }
            [self control:action];
            return;
        }
        if (display.atlas->draft) {
            switch ([key characterAtIndex:0]) {
                case '\r': action=Action::launchCraft; break;
                case NSUpArrowFunctionKey: action=Action::raiseOrbit; break;
                case NSDownArrowFunctionKey: action=Action::lowerOrbit; break;
                case NSLeftArrowFunctionKey: action=Action::lowerTilt; break;
                case NSRightArrowFunctionKey: action=Action::raiseTilt; break;
                case '1': action=Action::lowOrbit; break;
                case '2': action=Action::polarOrbit; break;
                case '3': action=Action::highOrbit; break;
                default: break;
            }
            if (action!=Action::none) { [self control:action]; return; }
        }
        switch ([key characterAtIndex:0]) {
            case 27: case 'p': action=Action::cancel; break;
            case 'w': action=Action::buildRocket; break;
            case 'u': action=Action::surfaceView; break;
            case 'z': action=Action::followFlight; break;
            case 'v': action=Action::groundSite; break;
            case 'o': action=Action::orbitMission; break;
            case 'd': action=Action::returnMission; break;
            case 'b': action=display.atlas->craftView ? Action::planBurn : Action::ssb; break;
            case 'c': action=Action::spacecraft; break;
            case 'n': action=Action::planCraft; break;
            case 'i': action=Action::inner; break;
            case 'm': action=Action::lunar; break;
            case 'k': action=Action::edgeOn; break;
            case 'l': action=Action::lookSun; break;
            case 'e': action=Action::earthOrigin; break;
            case '0': action=Action::full; break;
            case ' ': action=Action::play; break;
            case 'j': action=Action::rewind; break;
            case 'f': case ']': action=Action::faster; break;
            case 's': case '[': action=Action::slower; break;
            case '.': action=Action::step; break;
            case ',': action=Action::back; break;
            case NSHomeFunctionKey: action=Action::start; break;
            case NSEndFunctionKey: action=Action::latest; break;
            case '\r': action=Action::reset; break;
            case 't': action=Action::trails; break;
            case 'g': action=Action::vectors; break;
            case 'h': action=Action::sun; break;
            case 'r': action=Action::fit; break;
            case '-': action=Action::zoomOut; break;
            case '+': case '=': action=Action::zoomIn; break;
            case NSLeftArrowFunctionKey: display.activeCamera().orbit(-14,0); break;
            case NSRightArrowFunctionKey: display.activeCamera().orbit(14,0); break;
            case NSUpArrowFunctionKey: display.activeCamera().orbit(0,-14); break;
            case NSDownArrowFunctionKey: display.activeCamera().orbit(0,14); break;
            default:
                if ([key characterAtIndex:0]<'1' || [key characterAtIndex:0]>'9') return;
                action=follow([key characterAtIndex:0]-'0');
        }
        [self control:action];
        return;
    }
    if (display.preview) {
        switch ([key characterAtIndex:0]) {
            case 27: case 'e': case 'b': action=Action::cancel; break;
            case '\r': action=Action::apply; break;
            case NSLeftArrowFunctionKey: action=display.insertion?Action::decrease:Action::lessE; break;
            case NSRightArrowFunctionKey: action=display.insertion?Action::increase:Action::moreE; break;
            case NSDownArrowFunctionKey: action=display.insertion?Action::nextField:Action::lessI; break;
            case NSUpArrowFunctionKey: action=display.insertion?Action::previousField:Action::moreI; break;
            case 'r': action=Action::fit; break;
            case '-': action=Action::zoomOut; break;
            case '=': case '+': action=Action::zoomIn; break;
            default: return;
        }
        [self control:action];
        return;
    }
    switch ([key characterAtIndex:0]) {
        case 'e': action=Action::edit; break;
        case 'b': action=Action::add; break;
        case 'g': action=Action::vectors; break;
        case 'p': action=Action::atlas; break;
        case ' ': action=Action::play; break;
        case '.': action=Action::step; break;
        case ',': action=Action::back; break;
        case 'j': action=Action::rewind; break;
        case NSHomeFunctionKey: action=Action::start; break;
        case NSEndFunctionKey: action=Action::latest; break;
        case '\r': action=Action::reset; break;
        case 'r': action=Action::fit; break;
        case '0': action=Action::center; break;
        case '1': case '2': case '3': case '4': case '5': case '6': case '7': case '8': case '9':
            action=follow([key characterAtIndex:0]-'0'); break;
        case '-': case '_': action=Action::zoomOut; break;
        case '+': case '=': action=Action::zoomIn; break;
        case 's': case '[': action=Action::slower; break;
        case 'f': case ']': action=Action::faster; break;
        case 'l': action=Action::labels; break;
        case 't': action=Action::trails; break;
        case 'h': action=Action::hide; break;
        case '?': case '/': action=Action::help; break;
        case 27:
            if (display.help) action=Action::help;
            else if (display.hidden) action=Action::hide;
            else { [super keyDown:event]; return; }
            break;
        case NSLeftArrowFunctionKey: display.activeCamera().orbit(-14,0); break;
        case NSRightArrowFunctionKey: display.activeCamera().orbit(14,0); break;
        case NSUpArrowFunctionKey: display.activeCamera().orbit(0,-14); break;
        case NSDownArrowFunctionKey: display.activeCamera().orbit(0,14); break;
        default: [super keyDown:event]; return;
    }
    [self control:action];
}
@end

@interface PerihelionDelegate : NSObject<NSApplicationDelegate>
@property(strong) NSWindow *window;
@property(strong) OrbitView *map;
@property(strong) NSURL *launchSnapshot;
@end

@implementation PerihelionDelegate
- (BOOL)application:(NSApplication*)app openFile:(NSString*)path {
    NSURL *url=[NSURL fileURLWithPath:path];
    if (!self.map) { self.launchSnapshot=url; return YES; }
    [self.window makeKeyAndOrderFront:nil];
    return [self.map openSnapshot:url];
}
- (void)menuAction:(NSMenuItem*)item { [self.map control:static_cast<Action>(item.tag)]; }
- (void)applicationDidFinishLaunching:(NSNotification*)notification {
    NSMenu *bar = [NSMenu new];
    NSMenu *appMenu = [[NSMenu alloc] initWithTitle:@"Perihelion"];
    [bar addItemWithTitle:@"Perihelion" action:nil keyEquivalent:@""].submenu = appMenu;
    [appMenu addItemWithTitle:@"About Perihelion" action:@selector(orderFrontStandardAboutPanel:) keyEquivalent:@""];
    [appMenu addItem:NSMenuItem.separatorItem];
    [appMenu addItemWithTitle:@"Hide Perihelion" action:@selector(hide:) keyEquivalent:@"h"];
    [appMenu addItemWithTitle:@"Quit Perihelion" action:@selector(terminate:) keyEquivalent:@"q"];
    NSMenu *file = [[NSMenu alloc] initWithTitle:@"File"];
    [bar addItemWithTitle:@"File" action:nil keyEquivalent:@""].submenu = file;
    for (auto action : {Action::save,Action::open}) {
        BOOL save = action==Action::save;
        NSMenuItem *entry = [file addItemWithTitle:save ? @"Save Snapshot…" : @"Open Snapshot…"
                                     action:@selector(menuAction:) keyEquivalent:save ? @"s" : @"o"];
        entry.tag = NSInteger(action);
        entry.target = self;
    }
    NSMenu *view = [[NSMenu alloc] initWithTitle:@"View"];
    [bar addItemWithTitle:@"View" action:nil keyEquivalent:@""].submenu = view;
    auto item = [&](NSString *name,Action action) {
        NSMenuItem *entry = [view addItemWithTitle:name action:@selector(menuAction:) keyEquivalent:@""];
        entry.tag = NSInteger(action);
        entry.target = self;
    };
    item(@"Switch Solar System / Sandbox",Action::atlas);
    item(@"Earth Orbit Spacecraft",Action::spacecraft);
    item(@"Plan Maneuver",Action::planBurn);
    item(@"Build Rocket…",Action::buildRocket);
    item(@"Landing Range",Action::groundSite);
    item(@"Launch to Orbit",Action::orbitMission);
    item(@"3D Orbital Flight",Action::followFlight);
    item(@"Return Capsule",Action::returnMission);
    item(@"Earth and Moon",Action::lunar);
    item(@"Face the Sun from Earth",Action::lookSun);
    item(@"Earth and Moon Edge-On",Action::edgeOn);
    item(@"Inner Planets",Action::inner);
    item(@"Full Solar System",Action::full);
    item(@"Add Body…",Action::add);
    item(@"Edit Binary Orbit…",Action::edit);
    item(@"Toggle Vectors",Action::vectors);
    item(@"Show or Hide Flight Instruments",Action::hide);
    item(@"Pause or Resume",Action::play);
    item(@"Rewind or Pause",Action::rewind);
    item(@"Step Backward",Action::back);
    item(@"Step Forward",Action::step);
    item(@"Go to Start",Action::start);
    item(@"Go to Latest",Action::latest);
    item(@"Faster",Action::faster);
    item(@"Slower",Action::slower);
    item(@"Restart Run",Action::reset);
    [view addItem:NSMenuItem.separatorItem];
    item(@"Follow Primary",Action::primary);
    item(@"Follow Secondary",Action::secondary);
    item(@"Center on Barycenter",Action::center);
    item(@"Reset Camera",Action::fit);
    item(@"Toggle Orbit Guides",Action::trails);
    item(@"Toggle Labels",Action::labels);
    item(@"Toggle Interface",Action::hide);
    item(@"Show Controls",Action::help);
    [view addItem:NSMenuItem.separatorItem];
    [view addItemWithTitle:@"Close" action:@selector(performClose:) keyEquivalent:@"w"];
    NSApp.mainMenu = bar;

    auto available = NSScreen.mainScreen.visibleFrame.size;
    CGFloat width = std::min(1320.,available.width*.91);
    CGFloat height = std::min(840.,available.height*.9);
    auto style = NSWindowStyleMaskTitled | NSWindowStyleMaskClosable | NSWindowStyleMaskMiniaturizable |
                 NSWindowStyleMaskResizable | NSWindowStyleMaskFullSizeContentView;
    self.window = [[NSWindow alloc] initWithContentRect:NSMakeRect(0,0,width,height)
                             styleMask:style backing:NSBackingStoreBuffered defer:NO];
    self.window.minSize = NSMakeSize(800,540);
    self.window.title = @"Perihelion";
    self.window.titleVisibility = NSWindowTitleHidden;
    self.window.titlebarAppearsTransparent = YES;
    self.window.appearance = [NSAppearance appearanceNamed:NSAppearanceNameDarkAqua];
    self.window.backgroundColor = NSColor.blackColor;
    self.window.acceptsMouseMovedEvents = YES;
    self.window.releasedWhenClosed = NO;
    self.map = [[OrbitView alloc] initWithFrame:NSMakeRect(0,0,width,height)];
    self.map.wantsLayer = YES;
    self.window.contentView = self.map;
    [self.map control:Action::atlas];
    [self.window makeFirstResponder:self.map];
    [self.window center];
    [self.window makeKeyAndOrderFront:nil];
    [NSApp activate];
    if (self.launchSnapshot) {
        [self.map openSnapshot:self.launchSnapshot];
        self.launchSnapshot=nil;
    } else if ([NSProcessInfo.processInfo.arguments containsObject:@"--flight"]) {
        [self.map control:Action::orbitMission];
    } else if ([NSProcessInfo.processInfo.arguments containsObject:@"--builder"]) {
        [self.map control:Action::buildRocket];
    } else if ([NSProcessInfo.processInfo.arguments containsObject:@"--launch-site"]) {
        [self.map control:Action::groundSite];
    }
}
- (BOOL)applicationShouldTerminateAfterLastWindowClosed:(NSApplication*)app { return YES; }
@end

int main() {
    @autoreleasepool {
        NSApplication* app = NSApplication.sharedApplication;
        [app setActivationPolicy:NSApplicationActivationPolicyRegular];
        PerihelionDelegate *delegate = [PerihelionDelegate new];
        app.delegate = delegate;
        [app run];
        (void)delegate.window;
    }
    return 0;
}
