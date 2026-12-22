#import <AppKit/AppKit.h>

#include "display.hpp"
#include <numbers>

using namespace viewer;
using Clock = std::chrono::steady_clock;

@interface OrbitView : NSView
- (void)control:(Action)action;
@end

@implementation OrbitView {
    Display display;
    Clock::time_point lastUpdate;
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
- (NSString*)accessibilityLabel { return @"Binary orbit, press question mark for controls"; }
- (NSString*)accessibilityValue {
    auto& c = display.camera;
    NSString *focus = c.target == 0 ? @"Barycenter" : c.target == 1 ? @"Primary" : @"Secondary";
    return [NSString stringWithFormat:@"%@, %@, azimuth %.1f degrees, elevation %.1f degrees, "
            @"distance %.0f km, %.3g times playback, step %llu",
            focus,display.playback.paused() ? @"paused" : @"running",
            c.azimuth*180/std::numbers::pi,c.elevation*180/std::numbers::pi,c.distance/1000,
            display.playback.speed(),(unsigned long long)display.playback.simulation().steps()];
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
    if (display.playback.paused() || self.window.miniaturized ||
        !(self.window.occlusionState & NSWindowOcclusionStateVisible)) return;
    // Do not simulate hours of laptop sleep on wake.
    if (elapsed <= std::chrono::seconds(2)) display.playback.advance(elapsed);
    self.needsDisplay = YES;
}

- (void)drawRect:(NSRect)dirty {
    if (self.bounds.size.width>0 && self.bounds.size.height>0) display.draw(self.bounds.size);
}

- (void)control:(Action)action {
    [self updateClock];
    display.perform(action);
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
}
- (void)rightMouseDown:(NSEvent*)event { [self mouseDown:event]; }

- (void)mouseDragged:(NSEvent*)event {
    if (display.help) return;
    const auto p = [self point:event];
    if (!dragged && std::hypot(p.x-start.x,p.y-start.y)<3) return;
    dragged = YES;
    [NSCursor.closedHandCursor set];
    double dx = p.x-previous.x, dy = p.y-previous.y;
    if (event.buttonNumber == 1 || (event.modifierFlags & NSEventModifierFlagShift))
        display.camera.pan(dx,dy,display.projection(self.bounds.size));
    else display.camera.orbit(dx,dy);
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
    display.camera.zoom(std::clamp(-dy,-.38,.38));
    self.needsDisplay = YES;
}
- (void)magnifyWithEvent:(NSEvent*)event {
    if (display.help) return;
    display.camera.zoom(-event.magnification*1.35);
    self.needsDisplay = YES;
}
- (void)rotateWithEvent:(NSEvent*)event {
    if (display.help) return;
    display.camera.roll += event.rotation*.017453292519943;
    self.needsDisplay = YES;
}

- (void)keyDown:(NSEvent*)event {
    NSString* key = event.charactersIgnoringModifiers.lowercaseString;
    if (!key.length) return;
    Action action = Action::none;
    switch ([key characterAtIndex:0]) {
        case ' ': action=Action::play; break;
        case '.': action=Action::step; break;
        case '\r': action=Action::reset; break;
        case 'r': action=Action::fit; break;
        case '0': action=Action::center; break;
        case '1': action=Action::primary; break;
        case '2': action=Action::secondary; break;
        case '-': case '_': action=Action::zoomOut; break;
        case '+': case '=': action=Action::zoomIn; break;
        case '[': action=Action::slower; break;
        case ']': action=Action::faster; break;
        case 'l': action=Action::labels; break;
        case 't': action=Action::trails; break;
        case 'h': action=Action::hide; break;
        case '?': case '/': action=Action::help; break;
        case 27:
            if (display.help) action=Action::help;
            else if (display.hidden) action=Action::hide;
            else { [super keyDown:event]; return; }
            break;
        case NSLeftArrowFunctionKey: display.camera.orbit(-14,0); break;
        case NSRightArrowFunctionKey: display.camera.orbit(14,0); break;
        case NSUpArrowFunctionKey: display.camera.orbit(0,-14); break;
        case NSDownArrowFunctionKey: display.camera.orbit(0,14); break;
        default: [super keyDown:event]; return;
    }
    [self control:action];
}
@end

@interface PerihelionDelegate : NSObject<NSApplicationDelegate>
@property(strong) NSWindow *window;
@property(strong) OrbitView *map;
@end

@implementation PerihelionDelegate
- (void)menuAction:(NSMenuItem*)item { [self.map control:static_cast<Action>(item.tag)]; }
- (void)applicationDidFinishLaunching:(NSNotification*)notification {
    NSMenu *bar = [NSMenu new];
    NSMenu *appMenu = [[NSMenu alloc] initWithTitle:@"Perihelion"];
    [bar addItemWithTitle:@"Perihelion" action:nil keyEquivalent:@""].submenu = appMenu;
    [appMenu addItemWithTitle:@"About Perihelion" action:@selector(orderFrontStandardAboutPanel:) keyEquivalent:@""];
    [appMenu addItem:NSMenuItem.separatorItem];
    [appMenu addItemWithTitle:@"Hide Perihelion" action:@selector(hide:) keyEquivalent:@"h"];
    [appMenu addItemWithTitle:@"Quit Perihelion" action:@selector(terminate:) keyEquivalent:@"q"];
    NSMenu *view = [[NSMenu alloc] initWithTitle:@"View"];
    [bar addItemWithTitle:@"View" action:nil keyEquivalent:@""].submenu = view;
    auto item = [&](NSString *name,Action action) {
        NSMenuItem *entry = [view addItemWithTitle:name action:@selector(menuAction:) keyEquivalent:@""];
        entry.tag = NSInteger(action);
        entry.target = self;
    };
    item(@"Pause or Resume",Action::play);
    item(@"Single Step",Action::step);
    item(@"Restart Orbit",Action::reset);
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
    [self.window makeFirstResponder:self.map];
    [self.window center];
    [self.window makeKeyAndOrderFront:nil];
    [NSApp activate];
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
