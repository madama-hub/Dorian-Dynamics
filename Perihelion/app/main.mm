#import <AppKit/AppKit.h>

#import <UniformTypeIdentifiers/UniformTypeIdentifiers.h>
#include "display.hpp"
#include "snapshot_file.hpp"
#include "ground.hpp"
#include "mission.hpp"
#include "orbital_flight.hpp"
#include "station.hpp"
#include "fleet.hpp"
#include "flight_keys.hpp"
#include "placement.hpp"
#include "spaceport.hpp"
#include "lab.hpp"
#include "tracking.hpp"
#include "aviation.hpp"
#include "pause_menu.hpp"
#include <numbers>
#include <cstdio>
#include <stdexcept>

using namespace viewer;
using Clock = std::chrono::steady_clock;

namespace {
// Keep physical keys independent, including aliases and opposite directions.
int pilotCode(unichar key) {
    return key<128 && (flightKeys::axis(key) || flightKeys::translation(key) || key=='b')?key:0;
}
NSString* const recoveryKey=@"PrivateRecoveryID";

NSString* suggestedName(const Display& d) {
    if (d.atlas) {
        const auto& a=*d.atlas;
        if (a.airframe) return [NSString stringWithFormat:@"%s.periplane",solar::airframes[a.airframe->airframe].name];
        if (a.plane) return [NSString stringWithFormat:@"Runway - T+%.1f s.perihelion",a.plane->seconds()];
        if (a.blueprint) return [NSString stringWithFormat:@"Rocket - %zu stage%@.perirocket",
            a.blueprint->stages.size(),a.blueprint->stages.size()==1?@"":@"s"];
        if (!a.fleet.empty() || a.controlOpen) return @"Fleet.perihelion";
        if (a.mission() || a.ground) {
            NSString* name=a.entry?@"Return":a.ascent?@"Launch":a.orbital?@"Orbit":@"Hop";
            const double seconds=a.entry?a.entry->seconds():a.ascent?a.ascent->seconds():
                                 a.orbital?a.orbital->seconds():a.ground->seconds();
            return [NSString stringWithFormat:@"%@ - T+%.1f s.perihelion",name,seconds];
        }
    }
    NSString* name=d.atlas?@"Solar System":d.playback.multi()?
        [NSString stringWithFormat:@"%d bodies",d.playback.count()]:@"Binary orbit";
    const auto step=d.atlas?d.atlas->time.run().state().steps():d.playback.simulation().steps();
    return [NSString stringWithFormat:@"%@ - Step %llu.perihelion",name,(unsigned long long)step];
}

NSString* openedNotice(const Display& d) {
    if (d.atlas) {
        const auto& a=*d.atlas;
        if (a.airframe) return @"Aircraft loaded  ·  Return for runway";
        if (a.flyingView() && a.tape.now<a.tape.end) return @"Review  ·  Click Replay to continue";
        if (a.plane && a.plane->phase==solar::PlaneFlight::Phase::ready) return @"Runway ready  ·  Space for takeoff";
        if (a.plane && a.plane->done()) return @"Aircraft result opened";
        if (a.blueprint) return @"Rocket loaded";
        if (a.entry && a.entry->phase==solar::EntryFlight::Phase::ready)
            return a.entry->valid?@"Return to start deorbit":@"Deorbit unavailable";
        if ((a.ascent && a.ascent->phase==solar::Ascent::Phase::ready) ||
            (!a.mission() && a.ground && a.ground->phase==solar::Ground::Phase::ready))
            return @"On pad  ·  Space to launch";
        if (a.debrisRunning()) return @"Debris paused  ·  Resume to continue";
        if ((a.entry && a.entry->done()) || (a.ascent && a.ascent->done()) ||
            (!a.mission() && a.ground && a.ground->done())) return @"Flight result opened";
    }
    return @"Paused  ·  Click Resume or ▶";
}

} // namespace

@interface OrbitView : NSView
- (void)practiceLanding;
- (void)clearStick;
- (void)releaseHeldKeys;
- (void)advanceFrame:(std::chrono::nanoseconds)elapsed;
- (void)flightNotice:(NSString*)message;
- (void)pauseCommand:(id)sender;
- (void)updateClock;
- (void)quickSave;
- (void)quickLoad;
- (void)screenshot;
- (void)actionGroup:(int)n;
- (void)cycleGroup:(int)direction;
- (void)abortVehicle;
- (BOOL)menuKey:(NSEvent*)event;
- (void)practiceRecovery;
- (void)practiceDocking;
- (void)practiceAssembly;
- (void)practiceOutpost;
- (void)practiceFleet;
- (void)profileAscent;
- (void)practiceStation:(BOOL)close;
- (void)control:(Action)action;
- (BOOL)validateFileItem:(NSMenuItem*)item;
- (BOOL)recoverBeforeQuit;
- (BOOL)openSnapshot:(NSURL*)url;
@end

@implementation OrbitView {
    Display display;
    pauseUI::Menu pauseMenu;
    Clock::time_point lastUpdate, noticeUntil;
    // Opt-in window benchmark. These are completed AppKit draws, not
    // requested timer callbacks or the refresh rate of the panel.
    BOOL profiling;
    Clock::time_point warmupEnd, firstDraw;
    int drawn,moved;
    perihelion::Vec3 priorPosition;
    BOOL choosingFile;
    NSTimer *timer;
    NSPoint start, previous;
    Action pressed,lastClick;
    BOOL dragged,mounting;
    flightKeys::Input pilotInput;
    flightKeys::Stabilization temporarySas;
    int chasePreset;
    Clock::time_point powerPressed;
    int powerDirection;
    double powerTime;
}

- (BOOL)isOpaque { return YES; }
#ifdef PERIHELION_VIEW_TEST
- (Display*)testDisplay { return &display; }
- (pauseUI::Menu*)testMenu { return &pauseMenu; }
#endif
- (void)pauseCommand:(id)sender {
    if (choosingFile) return;
    if (pauseMenu.open) [self dismissPause];
    else [self showPause:pauseUI::Page::home];
}
- (void)showPause:(pauseUI::Page)page {
    if (!pauseMenu.open) {
        [self updateClock];
        [self releaseHeldKeys];
        if (mounting && display.atlas && display.atlas->layout)
            placement::up(*display.atlas,previous,self.bounds.size);
        mounting=NO;
        dragged=YES;
        pressed=lastClick=display.hovered=Action::none;
        [NSCursor.arrowCursor set];
    }
    pauseMenu.show(page);
    self.needsDisplay=YES;
}

- (void)dismissPause {
    pauseMenu.open=false;
    pauseMenu.pressed=pauseUI::none;
    lastUpdate=Clock::now();
    self.needsDisplay=YES;
}

- (void)leaveForCenter {
    if (!display.atlas) return;
    auto& a=*display.atlas;
    // Unwind editors through their normal cancel paths. A parked orbital
    // vehicle remains owned by the fleet, even when returning via Escape.
    if (a.testingControls) display.perform(Action::testControls);
    if (a.layout) display.perform(Action::placeParts);
    if (a.assembling()) display.perform(Action::buildCancel);
    if (a.plan || a.draft || a.exploring) display.perform(Action::cancel);
    if (a.flightMap) display.perform(Action::orbitalMap);
    if (!a.controlOpen && (a.plane || a.ascent || a.ground || a.entry))
        display.perform(Action::exitGround);
    display.perform(Action::spaceCenter);
    if (!a.atCenter() && !a.controlOpen)
        [self flightNotice:@"Finish the current operation before returning"];
}

- (NSURL*)quickFile {
    auto root=[NSFileManager.defaultManager URLsForDirectory:NSApplicationSupportDirectory inDomains:NSUserDomainMask].firstObject;
    return [[root URLByAppendingPathComponent:@"Perihelion" isDirectory:YES] URLByAppendingPathComponent:@"Quicksave.perihelion"];
}

- (void)quickSave {
    if (choosingFile || !fileActionsAllowed(display) || !flightSnapshot(display)) return;
    [self updateClock];
    [self releaseHeldKeys];
    auto file=[self quickFile];
    if (![NSFileManager.defaultManager createDirectoryAtURL:file.URLByDeletingLastPathComponent
          withIntermediateDirectories:YES attributes:nil error:nullptr]) {
        [self flightNotice:@"Couldn’t create quicksave folder"];
        return;
    }
    choosingFile=YES;
    if ([self transferSnapshot:file saving:YES]) [self flightNotice:@"Quicksave complete"];
    choosingFile=NO;
    lastUpdate=Clock::now();
}

- (void)quickLoad {
    if (![[self quickFile] checkResourceIsReachableAndReturnError:nil]) {
        [self flightNotice:@"No quicksave yet  ·  F5 to save"];
        return;
    }
    [self showPause:pauseUI::Page::load];
}

- (void)screenshot {
    auto pictures=[NSFileManager.defaultManager URLsForDirectory:NSPicturesDirectory inDomains:NSUserDomainMask].firstObject;
    auto folder=[pictures URLByAppendingPathComponent:@"Perihelion" isDirectory:YES];
    auto name=[NSString stringWithFormat:@"Flight-%.0f.png",NSDate.date.timeIntervalSince1970*1000];
    auto bitmap=[self bitmapImageRepForCachingDisplayInRect:self.bounds];
    if (bitmap) [self cacheDisplayInRect:self.bounds toBitmapImageRep:bitmap];
    const BOOL ok=[NSFileManager.defaultManager createDirectoryAtURL:folder withIntermediateDirectories:YES attributes:nil error:nullptr] &&
        [[bitmap representationUsingType:NSBitmapImageFileTypePNG properties:@{}]
            writeToURL:[folder URLByAppendingPathComponent:name] options:NSDataWritingWithoutOverwriting error:nullptr];
    [self flightNotice:ok?@"Saved to Pictures / Perihelion":@"Couldn’t save screenshot"];
}

- (void)choosePauseItem:(int)item {
    namespace ui=pauseUI;
    using Page=ui::Page;
    self.needsDisplay=YES;
    if (item>=ui::command && item<int(ui::command)+int(ui::count)) {
        pauseMenu.mask()^=1u<<(item-ui::command);
        NSMutableArray* values=[NSMutableArray array];
        for (const auto& bank:pauseMenu.banks)
            for (auto mask:bank) [values addObject:@(mask)];
        [NSUserDefaults.standardUserDefaults setObject:values forKey:@"VehicleActionGroups"];
        return;
    }
    if (item>=ui::digit && item<ui::digit+10) { pauseMenu.slot=item-ui::digit; return; }
    switch (item) {
        case ui::resume: {
            // Esc closes the overlay without changing the prior clock. An
            // explicit Resume can also start a loaded, paused flight.
            const bool startClock=!pauseUI::running(display) && display.atlas &&
                !display.atlas->controlOpen && !display.atlas->atCenter() &&
                (!display.atlas->editing() || (display.atlas->flyingView() &&
                    display.atlas->tape.now==display.atlas->tape.end));
            [self dismissPause];
            if (startClock) display.perform(Action::play);
            break;
        }
        case ui::back: [self showPause:Page::home]; break;
        case ui::save: [self control:Action::save]; break;
        case ui::open: [self control:Action::open]; break;
        case ui::controls: [self showPause:Page::controls]; break;
        case ui::groups: [self showPause:Page::groups]; break;
        case ui::previous: case ui::next: pauseMenu.cycle(item==ui::next?1:-1); break;
        case ui::leave: [self showPause:Page::leave]; break;
        case ui::quit: [self showPause:Page::quit]; break;
        case ui::accept:
            switch (pauseMenu.page) {
                case Page::quit: [NSApp terminate:self]; break;
                case Page::leave: [self dismissPause]; [self leaveForCenter]; break;
                case Page::load: [self openSnapshot:[self quickFile]]; break;
                default: break;
            }
            break;
    }
}

- (BOOL)menuKey:(NSEvent*)event {
    if (choosingFile) return YES;
    NSString* key=event.charactersIgnoringModifiers;
    const unichar c=key.length?[key characterAtIndex:0]:0;
    if (event.keyCode==53 || c==27) {
        if (!event.isARepeat) {
            if (pauseMenu.open && pauseMenu.page==pauseUI::Page::home) [self dismissPause];
            else [self showPause:pauseUI::Page::home];
        }
        return YES;
    }
    if (!pauseMenu.open) return NO;
    pauseMenu.pressed=pauseUI::none;
    if (c>=NSUpArrowFunctionKey && c<=NSRightArrowFunctionKey) {
        const int direction=c==NSUpArrowFunctionKey || c==NSLeftArrowFunctionKey?-1:1;
        pauseMenu.selected=pauseUI::step(pauseMenu,display,direction);
        self.needsDisplay=YES;
    } else if ((c=='\r' || c==NSEnterCharacter) && !event.isARepeat) [self choosePauseItem:pauseMenu.selected];
    else if (pauseMenu.page==pauseUI::Page::groups && c>='0' && c<='9')
        [self choosePauseItem:pauseUI::digit+(c=='0'?9:c-'1')];
    return YES;
}

- (void)cycleGroup:(int)direction {
    pauseMenu.cycle(direction);
    [self flightNotice:[NSString stringWithFormat:@"Action set %d",pauseMenu.bank+1]];
}

- (void)actionGroup:(int)n {
    if (n<1 || n>10 || !display.atlas) return;
    namespace ui=pauseUI;
    pauseMenu.slot=n-1;
    auto& a=*display.atlas;
    const unsigned mask=pauseMenu.mask();
    if (!mask) { [self showPause:ui::Page::groups]; return; }
    [self updateClock];
    for (int i=0;i<ui::count;++i) if (mask&(1u<<i)) {
        Action action=Action::none;
        switch (i) {
            case ui::gear: if (a.plane) action=Action::toggleGear; else if (a.pilotingBooster()) action=Action::toggleLegs; break;
            case ui::flaps: if (a.plane) action=Action::cycleFlaps; break;
            case ui::lights: a.lights=!a.lights; break;
            case ui::sas: flightKeys::Stabilization::read(a).toggle(a); break;
            case ui::guidance: action=Action::groundAuto; break;
            case ui::rcs: if (!a.pilotingBooster()) action=Action::toggleRcs; break;
            case ui::wheels: if (!a.pilotingBooster()) action=Action::toggleWheels; break;
            case ui::gimbal: if (a.ascent && !a.pilotingBooster()) action=Action::toggleGimbal; break;
            case ui::cut: action=Action::groundCut; break;
            case ui::generator: if (!a.pilotingBooster()) action=Action::generator; break;
        }
        if (action!=Action::none) display.perform(action);
    }
    [self flightNotice:[NSString stringWithFormat:@"Set %d   ·   Group %d",pauseMenu.bank+1,n%10]];
}

- (void)abortVehicle {
    if (!display.atlas) return;
    auto& a=*display.atlas;
    [self updateClock];
    [self clearStick];
    if (a.transferActive()) [self control:Action::cancelTransfer];
    else if (a.orbitalPilot() && a.orbital->pilot.dock.active) [self control:Action::endService];
    else if (a.ascent && !a.pilotingBooster()) [self control:Action::abortAscent];
    else if (a.plane || a.ground || a.pilotingBooster()) {
        [self control:Action::groundCut];
        if (a.plane && (a.plane->phase==solar::PlaneFlight::Phase::roll || a.plane->phase==solar::PlaneFlight::Phase::rollout)) a.plane->setBrakes(true);
        [self flightNotice:@"Power cut"];
    }
}


- (void)practiceLanding {
    if (display.atlas) aviation::practiceLanding(*display.atlas);
    lastUpdate=Clock::now();
    self.needsDisplay=YES;
}
- (void)practiceStation:(BOOL)close {
    if (display.atlas) stationOps::practice(*display.atlas,close);
    lastUpdate=Clock::now();
    self.needsDisplay=YES;
}
- (void)profileAscent {
    if (!display.atlas) return;
    auto& a=*display.atlas;
    a.perform(Action::orbitMission);
    a.ascent->rate=0;
    a.perform(Action::groundLaunch);
    history::advance(a,std::chrono::seconds(6));
    lastUpdate=Clock::now();
    warmupEnd=lastUpdate+std::chrono::seconds(2);
    profiling=YES;
    self.needsDisplay=YES;
    // Ensure an occluded benchmark exits without writing a recovery file.
    dispatch_after(dispatch_time(DISPATCH_TIME_NOW,15*NSEC_PER_SEC),dispatch_get_main_queue(),^{
        if (self->profiling) [NSApp terminate:nil];
    });
}
- (void)practiceOutpost {
    if (display.atlas) stationOps::practiceOutpost(*display.atlas);
    lastUpdate=Clock::now();
    self.needsDisplay=YES;
}
- (void)practiceAssembly {
    if (display.atlas) stationOps::practiceAssembly(*display.atlas);
    lastUpdate=Clock::now();
    self.needsDisplay=YES;
}
- (void)practiceFleet {
    if (display.atlas) fleet::practice(*display.atlas);
    lastUpdate=Clock::now();
    self.needsDisplay=YES;
}
- (void)practiceDocking {
    if (display.atlas) orbitalFlight::practiceDocking(*display.atlas);
    lastUpdate=Clock::now();
    self.needsDisplay=YES;
}
- (void)practiceRecovery {
    if (display.atlas) missionView::practiceRecovery(*display.atlas);
    lastUpdate=Clock::now();
    self.needsDisplay=YES;
}
- (BOOL)acceptsFirstResponder { return YES; }
- (BOOL)acceptsFirstMouse:(NSEvent*)e { return YES; }
- (BOOL)mouseDownCanMoveWindow { return NO; }
- (BOOL)isAccessibilityElement { return YES; }
- (NSString*)accessibilityRole { return NSAccessibilityGroupRole; }
- (NSString*)accessibilityLabel {
    if (pauseMenu.open) return pauseUI::label(pauseMenu,display);
    if (!display.atlas) return @"Orbit lab. Escape opens the pause menu.";
    const auto& a=*display.atlas;
    if (a.controlOpen) return @"Mission Control. Arrows select a vehicle. Return takes control. Escape opens the menu.";
    if (a.atCenter()) return @"Sage Flats Space Center. Drag to orbit, Shift-drag to pan, scroll to zoom, R resets. J Mission Control. W rockets. A aircraft. M tracking. Escape opens the menu.";
    if (a.flightMap) return @"Live trajectory. M returns to flight. Drag to rotate. Scroll to zoom. Escape opens the menu.";
    if (a.testingControls) return @"Flight lab. D switches pitch tests. T returns to the hangar.";
    if (a.layout) return @"Place parts. Choose hardware, click to mount, X cycles symmetry. Drag a handle to move it. Delete removes a group. P finishes.";
    if (a.assembling()) return @"Hangar. P places parts. T opens the flight lab. Return rolls out. Command S saves. Escape opens the menu.";
    if (a.flyingView()) return @"Flight. Escape opens the pause menu and controls. Space launches or stages. W S pitch down and up, Q E roll, A D yaw. G gear, hold B to brake, Option F flaps. T stabilization, R thrusters. M map. Option comma rewinds, Option period returns to latest.";
    if (a.plan || a.draft) return @"Orbit preview. Arrows adjust the plan. Return applies. Escape opens the menu.";
    return @"Tracking. Drag to orbit and scroll to zoom. Double click a body to follow it. Escape opens the menu.";
}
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
    NSArray* groups=[NSUserDefaults.standardUserDefaults arrayForKey:@"VehicleActionGroups"];
    if (groups.count==pauseMenu.banks.size()*10) {
        size_t i=0;
        for (auto& bank:pauseMenu.banks)
            for (auto& mask:bank) mask=[groups[i++] unsignedIntValue];
    }
    [timer invalidate];
    auto center=NSNotificationCenter.defaultCenter;
    [center removeObserver:self name:NSWindowDidResignKeyNotification object:nil];
    if (!self.window) return;
    [center addObserver:self selector:@selector(lostFocus:) name:NSWindowDidResignKeyNotification object:self.window];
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
    if (display.notice && now>=noticeUntil) {
        display.notice = nil;
        self.needsDisplay = YES;
    }
    if (display.preview || self.window.miniaturized ||
        !(self.window.occlusionState & NSWindowOcclusionStateVisible)) return;
    [self advanceFrame:elapsed];
}

// The timer, input flushing and tests all cross this boundary. Do not
// advance the flight, animation or timeline while a modal surface owns time.
- (void)advanceFrame:(std::chrono::nanoseconds)elapsed {
    if (pauseMenu.open || choosingFile || elapsed > std::chrono::seconds(2)) return;
    if (display.atlas) {
        if (display.atlas->controlOpen) return;
        if (powerDirection && display.atlas->flyingView()) {
            powerTime+=std::chrono::duration<double>(elapsed).count();
            while (powerTime>=.1) {
                display.atlas->perform(powerDirection>0?Action::throttleUp:Action::throttleDown);
                powerTime-=.1;
                self.needsDisplay=YES;
            }
        }
        auto& time=display.atlas->time;
        if (display.atlas->atCenter()) {
            // Service traffic runs on display time. Keep the world paused.
            auto& seconds=display.atlas->campusSeconds;
            const auto prior=std::floor(seconds*24.);
            seconds+=std::chrono::duration<double>(elapsed).count();
            if (std::floor(seconds*24.)!=prior) self.needsDisplay=YES;
            return;
        }
        if (display.atlas->assembling() || display.atlas->exploring) return;
        if (display.atlas->flyingView()) {
            // Ended and paused flights can still be rewound or replayed.
            const bool flying=history::advance(*display.atlas,elapsed);
            const bool moving=display.atlas->flightMap && tracking::advance(*display.atlas,elapsed);
            if (flying || moving) self.needsDisplay=YES;
            return;
        }
        if (display.atlas->editing()) return;
        // Bound catch-up work after a stall without changing the Verlet step.
        const bool running=!time.paused();
        if (running) time.advance(std::min(elapsed,std::chrono::nanoseconds(50'000'000)));
        if (tracking::advance(*display.atlas,elapsed) || running) self.needsDisplay=YES;
        return;
    } else {
        if (display.playback.paused()) return;
        display.playback.advance(elapsed);
    }
    self.needsDisplay = YES;
}

- (void)drawRect:(NSRect)dirty {
    if (self.bounds.size.width>0 && self.bounds.size.height>0) display.draw(self.bounds.size);
    if (pauseMenu.open) {
        pauseUI::draw(pauseMenu,display,self.bounds.size);
        return;
    }
    if (!profiling || !display.atlas || !display.atlas->ascent) return;
    const auto now=Clock::now();
    if (now<warmupEnd) return;
    const auto position=display.atlas->ascent->displayPose().state.position;
    if (!drawn) firstDraw=now;
    else if (position!=priorPosition) ++moved;
    priorPosition=position;
    ++drawn;
    const double seconds=std::chrono::duration<double>(now-firstDraw).count();
    if (seconds>=5.) {
        const auto pixels=[self convertRectToBacking:self.bounds];
        std::printf("1x window %.0fx%.0f backing pixels, %d intervals over %.3f s, %.2f draws/s, %.2f changed poses/s\n",
                    pixels.size.width,pixels.size.height,drawn-1,seconds,(drawn-1)/seconds,moved/seconds);
        std::fflush(stdout);
        [timer invalidate];
        dispatch_async(dispatch_get_main_queue(),^{ [NSApp terminate:nil]; });
    }
}

- (BOOL)validateFileItem:(NSMenuItem*)item {
    const auto action=static_cast<Action>(item.tag);
    if (action==Action::save)
        item.title=display.atlas && display.atlas->airframe ? @"Save Aircraft…" :
                   display.atlas && display.atlas->blueprint ? @"Save Rocket…" :
                   flightSnapshot(display) ? @"Save Flight…" : @"Save Snapshot…";
    if (action==Action::resumeLast) {
        NSString* path=[NSUserDefaults.standardUserDefaults stringForKey:lastFlightKey];
        item.toolTip=path.length ? [NSString stringWithFormat:@"Open %@ paused",path.lastPathComponent] :
                                 @"Save a flight or quit during flight to enable recovery.";
        if (!path.length) return NO;
    }
    return !choosingFile && fileActionsAllowed(display);
}

- (BOOL)recoverBeforeQuit {
    if (profiling) return YES;
    if (choosingFile) return NO;
    if (!activeFlight(display)) return YES;
    [self clearStick];
    choosingFile=YES;
    BOOL quit=YES;
    try {
        auto defaults=NSUserDefaults.standardUserDefaults;
        auto root=[NSFileManager.defaultManager URLsForDirectory:NSApplicationSupportDirectory
                                                     inDomains:NSUserDomainMask].firstObject;
        NSURL* url=saveRecovery(root,[defaults stringForKey:recoveryKey],display);
        [defaults setObject:url.URLByDeletingPathExtension.lastPathComponent forKey:recoveryKey];
        [defaults setObject:url.path forKey:lastFlightKey];
    } catch (const std::exception& e) {
        NSAlert* alert=[NSAlert new];
        alert.messageText=@"Couldn’t save this flight for recovery";
        alert.informativeText=[NSString stringWithFormat:@"%s\n\nCancel to keep flying or save a copy with ⌘S. Quitting now loses unsaved progress.",e.what()];
        [alert addButtonWithTitle:@"Cancel"];
        [alert addButtonWithTitle:@"Quit Without Saving"];
        quit=[alert runModal]==NSAlertSecondButtonReturn;
    }
    lastUpdate=Clock::now();
    choosingFile=NO;
    return quit;
}

- (BOOL)transferSnapshot:(NSURL*)url saving:(BOOL)saving {
    try {
        if (saving) saveFile(url,display);
        else { openFile(url,display); [self dismissPause]; }
        auto defaults=NSUserDefaults.standardUserDefaults;
        NSString* token=[defaults stringForKey:recoveryKey];
        const bool recovery=token && [token caseInsensitiveCompare:url.URLByDeletingPathExtension.lastPathComponent]==NSOrderedSame;
        // An explicit save to the private copy promotes it to a named file.
        // Future quit recovery must allocate a fresh destination.
        if (saving && recovery) [defaults removeObjectForKey:recoveryKey];
        if (!recovery || saving)
            [NSDocumentController.sharedDocumentController noteNewRecentDocumentURL:url];
        if (flightSnapshot(display)) [defaults setObject:url.path forKey:lastFlightKey];
        else if ([[defaults stringForKey:lastFlightKey] isEqualToString:url.path])
            [defaults removeObjectForKey:lastFlightKey];
        const bool rocket=display.atlas && display.atlas->blueprint;
        display.notice=saving ? (display.atlas && display.atlas->airframe?@"Aircraft saved":rocket?@"Rocket saved":flightSnapshot(display)?@"Flight saved":@"Snapshot saved") :
                                openedNotice(display);
        noticeUntil=Clock::now()+std::chrono::seconds(3);
        self.needsDisplay=YES;
        return YES;
    } catch (const std::exception& e) {
        NSAlert *alert = [NSAlert new];
        alert.messageText=[NSString stringWithFormat:saving?@"Couldn’t save “%@”":@"Couldn’t open “%@”",url.lastPathComponent];
        NSString* help=saving?@"Choose another location or check available disk space.":
            @"Your current session is unchanged. Use File › Open to choose a flight or vehicle design.";
        alert.informativeText=[NSString stringWithFormat:@"%s\n\n%@",e.what(),help];
        [alert runModal];
        return NO;
    }
}

- (BOOL)openSnapshot:(NSURL*)url {
    if (choosingFile) return NO;
    [self updateClock];
    [self clearStick];
    choosingFile=YES;
    BOOL success=NO;
    if (fileActionsAllowed(display)) success=[self transferSnapshot:url saving:NO];
    else {
        NSAlert* alert=[NSAlert new];
        alert.messageText=@"Finish the current preview first";
        alert.informativeText=@"Close the current preview or return to Space Center before opening a file.";
        [alert runModal];
    }
    lastUpdate=Clock::now();
    choosingFile=NO;
    [self.window makeFirstResponder:self];
    return success;
}

- (void)chooseSnapshot:(BOOL)saving {
    choosingFile = YES;
    const bool rocket=display.atlas && display.atlas->blueprint;
    const bool plane=display.atlas && display.atlas->airframe;
    auto aircraft=[UTType typeWithFilenameExtension:@"periplane"];
    NSSavePanel *panel = saving ? NSSavePanel.savePanel : NSOpenPanel.openPanel;
    auto snapshot=[UTType typeWithFilenameExtension:@"perihelion"];
    auto design=[UTType typeWithFilenameExtension:@"perirocket"];
    if (saving) {
        panel.title=plane?@"Save Aircraft":rocket?@"Save Rocket":flightSnapshot(display)?@"Save Flight":@"Save Snapshot";
        panel.message=(rocket || plane)?@"Save this design to reuse it in another flight.":
            @"Time stops while this dialog is open. Saved simulations reopen paused. Use Resume or ▶ to continue.";
        panel.allowedContentTypes=@[plane?aircraft:rocket?design:snapshot];
        panel.nameFieldStringValue=suggestedName(display);
    } else {
        panel.title=@"Open Flight or Vehicle";
        panel.message=@"Time stops while you choose. Snapshots replace the current session. Designs open in their hangar.";
        panel.allowedContentTypes=@[snapshot,design,aircraft];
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
    if (pauseMenu.open && action!=Action::open && action!=Action::save && action!=Action::resumeLast) return;
    if (action==Action::play && pauseUI::running(display)) {
        [self showPause:pauseUI::Page::home];
        return;
    }
    if (display.atlas && display.atlas->flyingView() && display.atlas->stagingLocked &&
        (action==Action::separate || (action==Action::groundLaunch && flightKeys::ready(*display.atlas)))) {
        [self flightNotice:@"Staging locked  ·  ⌥L"];
        return;
    }
    if (action==Action::landRunway && display.atlas && display.atlas->plane) {
        const auto& f=*display.atlas->plane;
        if (!(f.landingGuide && f.automatic) && !aviation::canCapture(f)) {
            [self flightNotice:f.gearDown?@"Outside Runway 36 approach":@"Lower landing gear   G"];
            return;
        }
    }
    if (action==Action::resetView && display.atlas && display.atlas->atCenter() && !display.atlas->controlOpen) {
        display.atlas->campus={};
        self.needsDisplay=YES;
        return;
    }
    if (action==Action::reset || action==Action::exitGround || action==Action::landRunway || action==Action::groundAuto ||
        action==Action::buildRocket || action==Action::buildPlane || action==Action::cycleSas ||
        action==Action::toggleRcs || action==Action::open ||
        action==Action::keepOrbit || action==Action::planBurn || action==Action::returnMission ||
        action==Action::rewind || action==Action::latest || action==Action::start ||
        action==Action::takeControl || action==Action::scrub || action==Action::insertionTime ||
        action==Action::play || (action==Action::groundLaunch && display.atlas && display.atlas->orbital) ||
        action==Action::missionControl || action==Action::fleetFly || action==Action::fleetHome ||
        action==Action::stationTransfer || action==Action::deployStation || action==Action::cancelTransfer ||
        action==Action::installModule ||
        action==Action::serviceModule || action==Action::flyModule || action==Action::endService ||
        action==Action::resumeLast || action==Action::switchStage) [self clearStick];
    else if (action==Action::orbitalMap || action==Action::save) [self releaseHeldKeys];
    if (action==Action::save || action==Action::open || action==Action::resumeLast) {
        if (!fileActionsAllowed(display)) NSBeep();
        else if (action==Action::resumeLast) {
            NSString* path=[NSUserDefaults.standardUserDefaults stringForKey:lastFlightKey];
            if (path.length) [self openSnapshot:[NSURL fileURLWithPath:path]];
            else NSBeep();
        } else [self chooseSnapshot:action==Action::save];
    }
    else if (!display.atlas || !tracking::control(*display.atlas,action)) display.perform(action);
    self.needsDisplay = YES;
}

- (NSPoint)point:(NSEvent*)event {
    return [self convertPoint:event.locationInWindow fromView:nil];
}

- (void)mouseMoved:(NSEvent*)event {
    if (pauseMenu.open) {
        const auto item=pauseUI::pick(pauseMenu,display,self.bounds.size,[self point:event]);
        if (item!=pauseMenu.selected) { pauseMenu.selected=item; self.needsDisplay=YES; }
        [(item==pauseUI::none?NSCursor.arrowCursor:NSCursor.pointingHandCursor) set];
        return;
    }
    if (display.atlas && display.atlas->cameraFree && display.atlas->flyingView() &&
        !display.atlas->flightMap && !display.atlas->controlOpen) {
        display.atlas->chase.rotate(event.deltaX,-event.deltaY);
        self.needsDisplay=YES;
    }
    if (display.atlas && !display.atlas->testingControls && display.atlas->layout &&
        placement::hover(*display.atlas,[self point:event],self.bounds.size))
        self.needsDisplay=YES;
    const auto next = display.pick([self point:event],self.bounds.size);
    if (display.hovered != next) {
        display.hovered = next;
        self.needsDisplay = YES;
    }
    [(next==Action::none ? NSCursor.openHandCursor : NSCursor.pointingHandCursor) set];
}

- (void)mouseDown:(NSEvent*)event {
    [self.window makeFirstResponder:self];
    if (pauseMenu.open) {
        [self mouseMoved:event];
        pauseMenu.pressed=event.buttonNumber==0?pauseMenu.selected:pauseUI::none;
        return;
    }
    previous = start = [self point:event];
    pressed = display.pick(start,self.bounds.size);
    dragged = NO;
    mounting=event.buttonNumber==0 && display.atlas && !display.atlas->testingControls && display.atlas->layout &&
             placement::down(*display.atlas,pressed,start,self.bounds.size);
    if (display.atlas && display.atlas->testingControls && lab::isSlider(pressed)) {
        lab::slide(*display.atlas,pressed,start.x,self.bounds.size);
        self.needsDisplay=YES;
        return;
    }
    if (mounting) { self.needsDisplay=YES; return; }
    if (event.buttonNumber==1 && display.atlas && display.atlas->layout) pressed=Action::none;
    if (isSlider(pressed)) {
        display.slide(pressed,start.x);
        self.needsDisplay = YES;
    }
    if (pressed==Action::scrub) {
        [self updateClock];
        [self clearStick];
        display.scrub(start.x,self.bounds.size);
        self.needsDisplay = YES;
    }
}
- (void)rightMouseDown:(NSEvent*)event { [self mouseDown:event]; }

- (void)mouseDragged:(NSEvent*)event {
    if (pauseMenu.open) return;
    if (display.help) return;
    const auto p = [self point:event];
    if (mounting) {
        if (display.atlas && display.atlas->layout) placement::drag(*display.atlas,p,self.bounds.size);
        self.needsDisplay=YES;
        return;
    }
    if (display.atlas && display.atlas->testingControls && lab::isSlider(pressed)) {
        lab::slide(*display.atlas,pressed,p.x,self.bounds.size);
        self.needsDisplay=YES;
        return;
    }
    if (isSlider(pressed)) {
        display.slide(pressed,p.x);
        self.needsDisplay = YES;
        return;
    }
    if (display.preview && pressed!=Action::none) return;
    if (pressed==Action::scrub) {
        [self clearStick];
        display.scrub(p.x,self.bounds.size);
        self.needsDisplay = YES;
        return;
    }
    if (!dragged && std::hypot(p.x-start.x,p.y-start.y)<3) return;
    dragged = YES;
    [NSCursor.closedHandCursor set];
    double dx = p.x-previous.x, dy = p.y-previous.y;
    const bool piloting=display.atlas && display.atlas->flyingView();
    const bool map=display.atlas && display.atlas->flightMap;
    const bool shift=event.buttonNumber==1 || (event.modifierFlags & NSEventModifierFlagOption) ||
        (!piloting && (event.modifierFlags & NSEventModifierFlagShift));
    if (display.atlas && !display.atlas->controlOpen && display.atlas->atCenter()) {
        spaceport::drag(display.atlas->campus,self.bounds.size,dx,dy,shift);
        previous=p;
        display.hovered=Action::none;
        self.needsDisplay=YES;
        return;
    }
    if (display.atlas && display.atlas->controlOpen) return;
    if (display.atlas && (map || !display.atlas->editing())) tracking::interrupt(*display.atlas);
    if (display.atlas && (map || !display.atlas->editing()) &&
        tracking::dragSite(*display.atlas,self.bounds.size,dx,dy,shift)) {
        previous=p;
        self.needsDisplay=YES;
        return;
    }
    if (display.atlas && display.atlas->flightMap) {
        auto& camera=display.atlas->flightCamera;
        if (shift) camera.pan(dx,dy,display.atlas->projection(self.bounds.size));
        else camera.orbit(dx,dy);
    } else if (display.atlas && display.atlas->surface()) {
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
    if (pauseMenu.open) {
        int item=pauseMenu.pressed;
        pauseMenu.pressed=pauseUI::none;
        if (event.buttonNumber==0 && item!=pauseUI::none &&
            item==pauseUI::pick(pauseMenu,display,self.bounds.size,[self point:event]))
            [self choosePauseItem:item];
        return;
    }
    if (mounting) {
        if (display.atlas && display.atlas->layout)
            placement::up(*display.atlas,[self point:event],self.bounds.size);
        mounting=NO;
        self.needsDisplay=YES;
        return;
    }
    // Include the final movement even if AppKit coalesced the drag events.
    [self mouseDragged:event];
    if (!dragged && event.buttonNumber==0 && pressed!=Action::scrub) {
        const bool aimed=display.atlas && event.clickCount==2 &&
            (tracking::focus(*display.atlas,pressed) ||
             (pressed==Action::none && tracking::focus(*display.atlas,lastClick)));
        if (!aimed) {
            [self control:pressed];
            if (event.clickCount==2 && pressed>=Action::fleetRow1 && pressed<=Action::fleetRow5)
                [self control:Action::fleetFly];
        }
        else self.needsDisplay=YES;
        lastClick=pressed;
    } else lastClick=Action::none;
    [self mouseMoved:event];
}
- (void)rightMouseUp:(NSEvent*)event { [self mouseUp:event]; }

- (void)smartMagnifyWithEvent:(NSEvent*)event {
    if (pauseMenu.open) return;
    if (display.atlas && display.atlas->atCenter() && !display.atlas->controlOpen) {
        [self control:Action::resetView];
        return;
    }
    if (!display.atlas || display.atlas->controlOpen || display.atlas->atCenter() ||
        (display.atlas->editing() && !display.atlas->flightMap)) return;
    [self updateClock];
    auto action=display.pick([self point:event],self.bounds.size);
    if (tracking::focus(*display.atlas,action)) self.needsDisplay=YES;
}

- (void)zoomMap:(double)change event:(NSEvent*)event {
    tracking::zoomAt(*display.atlas,self.bounds.size,[self point:event],change);
}
- (void)scrollWheel:(NSEvent*)event {
    if (pauseMenu.open) return;
    if (display.help) return;
    const auto dy = event.scrollingDeltaY*(event.hasPreciseScrollingDeltas ? .006 : .10);
    const double change=std::clamp(-dy,-.38,.38);
    if (display.atlas && display.atlas->controlOpen) return;
    if (display.atlas && display.atlas->atCenter())
        spaceport::zoom(display.atlas->campus,self.bounds.size,[self point:event],change);
    else if (display.atlas && (display.atlas->flightMap || !display.atlas->surface())) [self zoomMap:change event:event];
    else if (display.atlas && display.atlas->surface()) display.atlas->chase.scale(change,display.atlas->exploring);
    else {
        if (display.atlas) tracking::interrupt(*display.atlas);
        display.activeCamera().zoom(change);
    }
    self.needsDisplay = YES;
}
- (void)magnifyWithEvent:(NSEvent*)event {
    if (pauseMenu.open) return;
    if (display.help) return;
    if (display.atlas && display.atlas->controlOpen) return;
    if (display.atlas && display.atlas->atCenter())
        spaceport::zoom(display.atlas->campus,self.bounds.size,[self point:event],-event.magnification*1.35);
    else if (display.atlas && (display.atlas->flightMap || !display.atlas->surface())) [self zoomMap:-event.magnification*1.35 event:event];
    else if (display.atlas && display.atlas->surface()) display.atlas->chase.scale(-event.magnification*1.35,display.atlas->exploring);
    else {
        if (display.atlas) tracking::interrupt(*display.atlas);
        display.activeCamera().zoom(-event.magnification*1.35);
    }
    self.needsDisplay = YES;
}
- (void)rotateWithEvent:(NSEvent*)event {
    if (pauseMenu.open) return;
    if (display.help) return;
    if (display.atlas && display.atlas->controlOpen) return;
    if (display.atlas && display.atlas->atCenter())
        spaceport::drag(display.atlas->campus,self.bounds.size,-event.rotation*2.5,0,false);
    else if (display.atlas && (display.atlas->flightMap || !display.atlas->editing()) &&
             tracking::dragSite(*display.atlas,self.bounds.size,-event.rotation*2.5,0,false)) {
        self.needsDisplay=YES;
        return;
    }
    else if (display.atlas && display.atlas->flightMap) {
        tracking::interrupt(*display.atlas);
        display.atlas->flightCamera.roll+=event.rotation*.017453292519943;
    }
    else if (display.atlas && display.atlas->surface()) display.atlas->chase.rotate(-event.rotation*2.5,0);
    else {
        if (display.atlas) tracking::interrupt(*display.atlas);
        display.activeCamera().roll += event.rotation*.017453292519943;
    }
    self.needsDisplay = YES;
}

- (void)applyStick {
    if (display.atlas) pilotInput.apply(*display.atlas);
    self.needsDisplay=YES;
}
- (void)clearStick {
    [self releaseInputKeepingTrim:NO];
}
- (void)releaseHeldKeys {
    [self releaseInputKeepingTrim:YES];
}
- (void)releaseInputKeepingTrim:(BOOL)keep {
    powerDirection=0; powerTime=0;
    const bool brakes=pilotInput.held['b'];
    pilotInput.held['b']=false;
    const bool steering=pilotInput.engaged();
    const auto trim=pilotInput.trim;
    pilotInput={};
    if (keep) pilotInput.trim=trim;
    if (!display.atlas || !display.atlas->flyingView()) { temporarySas={}; return; }
    auto& a=*display.atlas;
    // Recorded controls belong to the sampled instant. Merely moving the
    // playhead or losing window focus must never fork a recorded flight.
    temporarySas.restore(a);
    if ((!brakes && !steering) || a.tape.play || a.tape.now<a.tape.end) return;
    if (brakes && a.plane) a.plane->setBrakes(false);
    if (steering) [self applyStick];
    a.tape.dirty=true;
    self.needsDisplay=YES;
}
- (void)lostFocus:(NSNotification*)note { [self releaseHeldKeys]; }
- (void)manualKey:(int)code down:(BOOL)down {
    [self updateClock];
    if (!down) pilotInput.held[code]=false;
    if (!display.atlas || !flightKeys::steering(*display.atlas)) return;
    auto& a=*display.atlas;
    if (!down && (a.tape.play || a.tape.now<a.tape.end)) return;
    if (code=='b' && !a.plane) return;
    if (down && flightKeys::linearKey(a,code) && !flightKeys::rcs(a)) return;
    history::edit(a);
    pilotInput.held[code]=down;
    if (code=='b') a.plane->setBrakes(down);
    else [self applyStick];
    self.needsDisplay=YES;
}
- (void)keyUp:(NSEvent*)event {
    if (pauseMenu.open) return;
    auto key=event.charactersIgnoringModifiers.lowercaseString;
    const auto c=key.length?[key characterAtIndex:0]:0;
    if (c=='f' && temporarySas.kind!=flightKeys::Stabilization::Kind::none) {
        [self updateClock];
        if (display.atlas) {
            auto& a=*display.atlas;
            temporarySas.restore(a);
            if (pilotInput.engaged() && !a.tape.play && a.tape.now==a.tape.end) [self applyStick];
        }
        temporarySas={};
        self.needsDisplay=YES;
        return;
    }
    const auto code=pilotCode(c);
    if (code && pilotInput.held[code]) {
        [self manualKey:code down:NO];
        return;
    }
    [super keyUp:event];
}
- (void)flagsChanged:(NSEvent*)event {
    if (pauseMenu.open) return;
    [super flagsChanged:event];
    if (!display.atlas || !display.atlas->flyingView() || display.atlas->controlOpen) return;
    auto& a=*display.atlas;
    const auto flags=event.modifierFlags;
    if (event.keyCode==57) { // Caps Lock is a latching modifier on macOS
        a.precisionControl=bool(flags & NSEventModifierFlagCapsLock);
        if (pilotInput.engaged() && !a.tape.play && a.tape.now==a.tape.end) [self applyStick];
        self.needsDisplay=YES;
    }
    const bool available=!(flags & (NSEventModifierFlagCommand|NSEventModifierFlagOption));
    const bool up=available && (flags & NSEventModifierFlagShift);
    const bool down=available && (flags & NSEventModifierFlagControl);
    if (flightKeys::linear(a)) {
        if (pilotInput.held[flightKeys::forwardKey]!=up) [self manualKey:flightKeys::forwardKey down:up];
        if (pilotInput.held[flightKeys::backKey]!=down) [self manualKey:flightKeys::backKey down:down];
        return;
    }
    if (!a.plane && !a.ascent && !a.pilotingBooster() && !a.ground) return;
    const int direction=up-down;
    if (direction==powerDirection) return;
    [self updateClock];
    // Hold ramps via updateClock. A quick tap gives one step on release.
    // Deferring that first step lets a Shift shortcut cancel it.
    if (available && powerDirection && Clock::now()-powerPressed<std::chrono::milliseconds(100))
        [self control:powerDirection>0?Action::throttleUp:Action::throttleDown];
    powerDirection=direction;
    powerTime=0;
    powerPressed=Clock::now();
}

- (void)flightNotice:(NSString*)message {
    display.notice=message;
    noticeUntil=Clock::now()+std::chrono::seconds(2);
    self.needsDisplay=YES;
}

- (void)flightKey:(unichar)c event:(NSEvent*)event {
    auto& a=*display.atlas;
    const bool option=event.modifierFlags & NSEventModifierFlagOption;
    const bool keypad=event.modifierFlags & NSEventModifierFlagNumericPad;
    const bool orbit=a.orbitalPilot();
    auto& camera=a.chase;
    self.needsDisplay=YES;
    // Physical camera keys and trim deliberately allow keyboard repeats.
    if (c>=NSUpArrowFunctionKey && c<=NSRightArrowFunctionKey) {
        const int dx=14*((c==NSRightArrowFunctionKey)-(c==NSLeftArrowFunctionKey));
        const int dy=14*((c==NSDownArrowFunctionKey)-(c==NSUpArrowFunctionKey));
        if (a.flightMap) { tracking::interrupt(a); a.flightCamera.orbit(dx,dy); }
        else camera.rotate(dx,dy);
        return;
    }
    if (c==NSPageUpFunctionKey || c==NSPageDownFunctionKey) {
        camera.lift=std::clamp(camera.lift+(c==NSPageUpFunctionKey?.06:-.06),-1.,1.);
        return;
    }
    if (keypad && (c=='+' || c=='-')) {
        const double change=c=='+'?-.12:.12;
        if (a.flightMap) tracking::zoomAt(a,self.bounds.size,NSMakePoint(NSMidX(self.bounds),NSMidY(self.bounds)),change);
        else camera.scale(change);
        return;
    }
    if (option && (flightKeys::axis(c) || c=='x')) {
        [self updateClock];
        if (flightKeys::steering(a)) {
            history::edit(a);
            pilotInput.trimKey(c);
            [self applyStick];
            const auto trim=pilotInput.trim;
            [self flightNotice:[NSString stringWithFormat:@"Trim   P %+.0f   R %+.0f   Y %+.0f",trim.x*100,trim.y*100,trim.z*100]];
        }
        return;
    }
    if (event.isARepeat) return;
    if ((keypad && (c=='.' || c==',')) || (option && c=='n')) {
        a.showNavball=!a.showNavball;
        return;
    }
    // macOS may report forward Delete as the same character as Backspace.
    // Distinguish the physical key before resolving abort.
    const bool docking=c==NSDeleteFunctionKey || event.keyCode==117 ||
        (option && (c==NSDeleteCharacter || c==NSBackspaceCharacter));
    if (docking || c==NSInsertFunctionKey || c==NSHelpFunctionKey || (option && c=='\r')) {
        if ((!a.ascent && !orbit) || a.pilotingBooster()) return;
        [self clearStick];
        a.dockingKeys=docking;
        a.dockingLinear=true;
        [self flightNotice:a.dockingKeys?@"Docking · translation":@"Staging controls"];
        return;
    }
    Action action=Action::none;
    if (option) {
        switch(c) {
            case 'g': action=Action::groundAuto; break;
            case 'f': if (a.plane) action=Action::cycleFlaps; else if (orbit) action=Action::flyModule; break;
            case 'v': if (a.ascent) action=Action::toggleGimbal; break;
            case 'c': if (a.ascent) action=Action::recovery; break;
            case 't': if (a.ascent) action=Action::cycleSas; break;
            case 'u': action=Action::fuelPanel; break;
            case 'i': action=Action::flightData; break;
            case 'k': if (orbit) action=Action::keepOrbit; break;
            case 'b': if (orbit) action=Action::planBurn; break;
            case 'l':
                a.stagingLocked=!a.stagingLocked;
                [self flightNotice:a.stagingLocked?@"Staging locked":@"Staging enabled"];
                return;
            case '[': case ']': if (orbit) action=c=='['?Action::previousPort:Action::nextPort; break;
            case ',': action=Action::rewind; break;
            case '.': action=Action::latest; break;
            case '\t': if (a.ascent && !a.pilotingBooster()) action=Action::cycleDebris; break;
            case '0': if (a.flightMap) action=Action::full; break;
            case '9': if (a.flightMap) action=Action::lunar; break;
            case '8': if (a.flightMap) action=Action::fit; break;
            default: return;
        }
        if (action!=Action::none) [self control:action];
        return;
    }
    if (c>='0' && c<='9') { [self actionGroup:c=='0'?10:c-'0']; return; }
    if (a.ground && flightKeys::axis(c)) {
        if (c=='w' || c=='s') action=c=='w'?Action::steerLeft:Action::steerRight;
        else action=c=='a' || c=='q'?Action::bankLeft:Action::bankRight;
        [self control:action];
        return;
    }
    if (a.ascent && a.ascent->phase==solar::Ascent::Phase::ready && (c=='q' || c=='e')) {
        [self control:c=='q'?Action::bankLeft:Action::bankRight];
        return;
    }
    if (a.plane && c=='l' && !(event.modifierFlags & (NSEventModifierFlagShift|NSEventModifierFlagControl))) {
        [self control:Action::landRunway];
        return;
    }
    if (const auto code=pilotCode(c)) { [self manualKey:code down:YES]; return; }
    switch(c) {
        case ' ':
            action=flightKeys::space(a);
            if (a.dockingKeys && (a.ascent || orbit) && !a.pilotingBooster() && action!=Action::groundLaunch) {
                [self clearStick];
                a.dockingLinear=!a.dockingLinear;
                [self flightNotice:a.dockingLinear?@"Docking · translation":@"Docking · rotation"];
            } else if (a.stagingLocked) [self flightNotice:@"Staging locked"];
            break;
        case '\r': action=Action::groundLaunch; break;
        case NSBackspaceCharacter: case NSDeleteCharacter: [self abortVehicle]; return;
        case 'g': if (a.pilotingBooster()) action=Action::toggleLegs; else if (a.plane) action=Action::toggleGear; break;
        case 'u': a.lights=!a.lights; [self flightNotice:a.lights?@"Lights on":@"Lights off"]; return;
        case 'f': case 't': {
            [self updateClock];
            temporarySas.restore(a);
            auto state=flightKeys::Stabilization::read(a);
            state.toggle(a);
            if (c=='f') temporarySas=state;
            if (pilotInput.engaged()) [self applyStick];
            return;
        }
        case 'r': if (a.ascent || orbit) action=Action::toggleRcs; break;
        case 'y': action=Action::toggleWheels; break;
        case 'z':
            if (a.ground) {
                [self updateClock];
                history::edit(a);
                a.ground->adjust(1.,0.);
                return;
            }
            if (a.plane || a.ascent || a.pilotingBooster()) action=Action::fullThrottle;
            break;
        case 'x': if (a.plane || a.ascent || a.ground || a.pilotingBooster()) action=Action::groundCut; break;
        case 'p': if (orbit) action=Action::returnMission; break;
        case 'o': if (orbit) action=Action::serviceModule; break;
        case '[': case ']':
            [self updateClock];
            [self clearStick];
            if (!flightKeys::switchPilot(a,c=='['?-1:1) && orbit && a.station)
                action=c=='['?Action::previousPort:Action::nextPort;
            break;
        case '\t':
            if (a.recoveryStage()) action=Action::switchStage;
            else if (a.ascent) action=Action::cycleDebris;
            break;
        case 'm': action=Action::orbitalMap; break;
        case '\\': a.cameraFree=!a.cameraFree; [self flightNotice:a.cameraFree?@"Mouse look":@"Drag to orbit"]; return;
        case '\x60': chasePreset=0; action=Action::resetView; break;
        case 'v': case 'c':
            if (a.flightMap) { action=Action::spacecraft; break; }
            chasePreset=c=='c'?(chasePreset==3?0:3):(chasePreset+1)%3;
            if (chasePreset==0) action=Action::resetView;
            if (chasePreset==1) camera={1.571,.08,1,0};
            if (chasePreset==2) camera={0,1.42,1.25,0};
            if (chasePreset==3) camera={0,.17,.48,0};
            break;
        case '.': case '+': case '=': action=Action::faster; break;
        case ',': case '-': action=Action::slower; break;
        case '/': [self updateClock]; flightKeys::normalSpeed(a); return;
        case NSHomeFunctionKey: action=Action::start; break;
        case NSEndFunctionKey: action=Action::latest; break;
        case NSF2FunctionKey: action=Action::hide; break;
        case NSF3FunctionKey: action=Action::flightData; break;
        case NSF4FunctionKey:
            if (a.flightTracking.target<0) a.tracking.labels=!a.tracking.labels;
            else a.flightTracking.labels=!a.flightTracking.labels;
            return;
        case NSF5FunctionKey: [self quickSave]; return;
        case NSF6FunctionKey: [self cycleGroup:-1]; return;
        case NSF7FunctionKey: [self cycleGroup:1]; return;
        case NSF10FunctionKey: a.tempGauges=!a.tempGauges; return;
        case NSF11FunctionKey: a.thermalOverlay=!a.thermalOverlay; return;
        case NSF12FunctionKey: a.forceOverlay=!a.forceOverlay; return;
        default: return;
    }
    if (action!=Action::none) [self control:action];
}

- (void)keyDown:(NSEvent*)event {
    if ([self menuKey:event]) return;
    if (event.modifierFlags & NSEventModifierFlagCommand) {
        if (display.atlas && display.atlas->layout && [event.charactersIgnoringModifiers.lowercaseString isEqualToString:@"z"]) {
            [self control:(event.modifierFlags & NSEventModifierFlagShift)?Action::partRedo:Action::partUndo];
            return;
        }
        [super keyDown:event];
        return;
    }
    NSString* key = event.charactersIgnoringModifiers.lowercaseString;
    if (!key.length) return;
    Action action = Action::none;
    if (display.atlas) {
        const auto keyCode=[key characterAtIndex:0];
        if (keyCode==NSF1FunctionKey) { if (!event.isARepeat) [self screenshot]; return; }
        if (keyCode==NSF9FunctionKey && fileActionsAllowed(display)) {
            if (!event.isARepeat) [self quickLoad];
            return;
        }
        auto& world=*display.atlas;
        const bool panelKey=keyCode=='j' && (world.atCenter() || world.controlOpen ||
            (event.modifierFlags & NSEventModifierFlagOption) ||
            ((event.modifierFlags & NSEventModifierFlagShift) && !flightKeys::linear(world) && !flightKeys::rcs(world)));
        if (panelKey) {
            if (!event.isARepeat) [self control:Action::missionControl];
            return;
        }
        if (world.controlOpen) {
            if (keyCode=='[' || keyCode==']') [self control:keyCode=='['?Action::previousPort:Action::nextPort];
            else if (keyCode=='\r' && !event.isARepeat) [self control:Action::fleetFly];
            else if (keyCode==NSUpArrowFunctionKey || keyCode==NSDownArrowFunctionKey) {
                const int last=int(fleet::roster(world).size())-1;
                world.removePending=world.inspectedArm=-1;
                world.controlNotice=nil;
                world.controlSelection=std::clamp(world.controlSelection+(keyCode==NSUpArrowFunctionKey?-1:1),
                                                  0,std::max(0,last));
                self.needsDisplay=YES;
            }
            return;
        }
        if (!world.atCenter() && (world.flightMap || !world.editing()) &&
            world.mapTracking().target==tracking::siteId &&
            keyCode>=NSUpArrowFunctionKey && keyCode<=NSRightArrowFunctionKey) {
            const int dx=14*((keyCode==NSRightArrowFunctionKey)-(keyCode==NSLeftArrowFunctionKey));
            const int dy=14*((keyCode==NSDownArrowFunctionKey)-(keyCode==NSUpArrowFunctionKey));
            tracking::dragSite(world,self.bounds.size,dx,dy,false);
            self.needsDisplay=YES;
            return;
        }
        if (world.flyingView()) {
            [self flightKey:keyCode event:event];
            return;
        }
        if (display.atlas->assembling() && keyCode=='t') {
            if (!event.isARepeat) [self control:Action::testControls];
            return;
        }
        if (display.atlas->testingControls) {
            if (keyCode=='\r') action=Action::testControls;
            else if (keyCode=='r') action=Action::testReset;
            else if (keyCode=='v') action=Action::testDetail;
            else if (keyCode=='d') action=Action::testDynamics;
            else if (keyCode=='s') action=Action::partStage;
            if (!event.isARepeat) [self control:action];
            return;
        }
        if (display.atlas->assembling() && (keyCode=='p' || keyCode=='c')) {
            if (!event.isARepeat) [self control:keyCode=='p'?Action::placeParts:Action::partBalance];
            return;
        }
        if (display.atlas->layout) {
            switch (keyCode) {
                case '\r': action=Action::placeParts; break;
                case '1': case '2': case '3': action=Action(int(Action::partA)+keyCode-'1'); break;
                case 'x': action=Action::partSymCycle; break;
                case 'g': action=Action::partSnap; break;
                case 'f': action=Action::partFuel; break;
                case 's': action=Action::partStage; break;
                case 'r': action=Action::fit; break;
                case 'd': action=Action::partDuplicate; break;
                case '\t': action=Action::partNext; break;
                case NSDeleteCharacter: case NSDeleteFunctionKey: case NSBackspaceCharacter: action=Action::partDelete; break;
                case NSUpArrowFunctionKey: action=Action::partForward; break;
                case NSDownArrowFunctionKey: action=Action::partBack; break;
                case NSLeftArrowFunctionKey: action=Action::partLeft; break;
                case NSRightArrowFunctionKey: action=Action::partRight; break;
                case '[': action=Action::partIn; break;
                case ']': action=Action::partOut; break;
                default: return;
            }
            if (!event.isARepeat || (action>=Action::partForward && action<=Action::partOut)) [self control:action];
            return;
        }
        if (event.isARepeat && (keyCode=='m' || keyCode=='k')) return;
        if (display.atlas->atCenter()) {
            switch(keyCode) {
                case 'r': action=Action::resetView; break;
                case 'w': action=Action::buildRocket; break;
                case 'a': action=Action::buildPlane; break;
                case 'm': action=Action::orbitalMap; break;
                case 'o': action=Action::orbitMission; break;
                case 'v': action=Action::groundSite; break;
                default: return;
            }
            if (!event.isARepeat) [self control:action];
            return;
        }
        if (display.atlas->airframe) {
            if (event.isARepeat) return;
            switch(keyCode) {
                case '\r': action=Action::buildLaunch; break;
                case 'r': action=Action::resetView; break;
                default: return;
            }
            [self control:action];
            return;
        }
        if (display.atlas->blueprint) {
            if (event.isARepeat) return;
            const auto code=[key characterAtIndex:0];
            switch (code) {
                case '\r': action=Action::buildLaunch; break;
                case 's': action=Action::stationPreset; break;
                case 'a': action=Action::autoStage; break;
                case 'r': action=Action::resetView; break;
                case '1': case '2': case '3': case '4':
                    action=Action(int(Action::stage1)+code-'1'); break;
                default: return;
            }
            [self control:action];
            return;
        }
        if (world.exploring) {
            switch(keyCode) {
                case 'w': action=Action::buildRocket; break;
                case 'a': action=Action::buildPlane; break;
                case 'c': action=Action::resetView; break;
                case 'o': action=Action::orbitMission; break;
                case 'v': action=Action::exitGround; break;
                case 'h': action=Action::hide; break;
                case 'm': action=Action::orbitalMap; break;
                default: return;
            }
            if (!event.isARepeat) [self control:action];
            return;
        }
        if (display.atlas->plan) {
            switch ([key characterAtIndex:0]) {
                case 'b': action=Action::cancelBurn; break;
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
            case 'a': action=Action::buildPlane; break;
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
            case 'm': action=Action::orbitalMap; break;
            case 'k': action=Action::edgeOn; break;
            case 'l': action=Action::lookSun; break;
            case 'e': action=Action::earthOrigin; break;
            case '0': action=Action::full; break;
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
    [super keyDown:event];
}
@end

@interface PerihelionDelegate : NSObject<NSApplicationDelegate,NSWindowDelegate,NSMenuItemValidation>
@property(strong) NSWindow *window;
@property(strong) OrbitView *map;
@property(strong) NSURL *launchSnapshot;
@property BOOL recoveredOnClose;
@end

@implementation PerihelionDelegate
- (BOOL)application:(NSApplication*)app openFile:(NSString*)path {
    NSURL *url=[NSURL fileURLWithPath:path];
    if (!self.map) { self.launchSnapshot=url; return YES; }
    [self.window makeKeyAndOrderFront:nil];
    return [self.map openSnapshot:url];
}
- (void)menuAction:(NSMenuItem*)item { [self.map control:static_cast<Action>(item.tag)]; }
- (BOOL)validateMenuItem:(NSMenuItem*)item {
    const auto action=static_cast<Action>(item.tag);
    if (action==Action::save || action==Action::open || action==Action::resumeLast)
        return [self.map validateFileItem:item];
    return YES;
}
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
    auto fileItem=[&](NSString* title,Action action,NSString* key) {
        auto entry=[file addItemWithTitle:title action:@selector(menuAction:) keyEquivalent:key];
        entry.tag = NSInteger(action);
        entry.target = self;
    };
    fileItem(@"Open Flight or Vehicle…",Action::open,@"o");
    fileItem(@"Resume Last Flight",Action::resumeLast,@"");
    [file addItem:NSMenuItem.separatorItem];
    fileItem(@"Save Snapshot…",Action::save,@"s");
    NSMenu *view = [[NSMenu alloc] initWithTitle:@"View"];
    [bar addItemWithTitle:@"View" action:nil keyEquivalent:@""].submenu = view;
    auto item = [&](NSString *name,Action action) {
        NSMenuItem *entry = [view addItemWithTitle:name action:@selector(menuAction:) keyEquivalent:@""];
        entry.tag = NSInteger(action);
        entry.target = self;
    };
    item(@"Space Center",Action::spaceCenter);
    item(@"Mission Control",Action::missionControl);
    item(@"Rocket Hangar",Action::buildRocket);
    item(@"Aircraft Hangar",Action::buildPlane);
    item(@"Place Parts",Action::placeParts);
    item(@"Toggle Orbit Map",Action::orbitalMap);
    item(@"Earth Orbit Spacecraft",Action::spacecraft);
    item(@"Plan Maneuver",Action::planBurn);
    item(@"Landing Range",Action::groundSite);
    item(@"Launch to Orbit",Action::orbitMission);
    item(@"3D Orbital Flight",Action::followFlight);
    item(@"Return Capsule",Action::returnMission);
    item(@"Earth and Moon",Action::lunar);
    item(@"Face the Sun from Earth",Action::lookSun);
    item(@"Earth and Moon Edge-On",Action::edgeOn);
    item(@"Inner Planets",Action::inner);
    item(@"Full Solar System",Action::full);
    item(@"Toggle Vectors",Action::vectors);
    item(@"Show or Hide Flight Instruments",Action::hide);
    item(@"Flight History",Action::flightHistory);
    auto pauseItem=[view addItemWithTitle:@"Pause Menu" action:@selector(pauseCommand:) keyEquivalent:@""];
    item(@"Rewind",Action::rewind);
    item(@"Step Backward",Action::back);
    item(@"Step Forward",Action::step);
    item(@"Go to Start",Action::start);
    item(@"Go to Latest",Action::latest);
    item(@"Faster",Action::faster);
    item(@"Slower",Action::slower);
    item(@"Restart Run",Action::reset);
    [view addItem:NSMenuItem.separatorItem];
    item(@"Reset Camera",Action::fit);
    item(@"Toggle Orbit Guides",Action::trails);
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
    self.window.delegate=self;
    self.window.title = @"Perihelion";
    self.window.titleVisibility = NSWindowTitleHidden;
    self.window.titlebarAppearsTransparent = YES;
    self.window.appearance = [NSAppearance appearanceNamed:NSAppearanceNameDarkAqua];
    self.window.backgroundColor = NSColor.blackColor;
    self.window.acceptsMouseMovedEvents = YES;
    self.window.releasedWhenClosed = NO;
    self.map = [[OrbitView alloc] initWithFrame:NSMakeRect(0,0,width,height)];
    pauseItem.target=self.map;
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
    } else if ([NSProcessInfo.processInfo.arguments containsObject:@"--landing"]) {
        [self.map practiceLanding];
    } else if ([NSProcessInfo.processInfo.arguments containsObject:@"--sage-flats"]) {
        [self.map control:Action::spaceCenter];
        [self.map control:Action::orbitalMap];
        [self.map control:Action::mapBase];
    } else if ([NSProcessInfo.processInfo.arguments containsObject:@"--profile-1x"]) {
        [self.map profileAscent];
    } else if ([NSProcessInfo.processInfo.arguments containsObject:@"--outpost"]) {
        [self.map practiceOutpost];
    } else if ([NSProcessInfo.processInfo.arguments containsObject:@"--assembly"]) {
        [self.map practiceAssembly];
    } else if ([NSProcessInfo.processInfo.arguments containsObject:@"--fleet"]) {
        [self.map practiceFleet];
    } else if ([NSProcessInfo.processInfo.arguments containsObject:@"--station"]) {
        [self.map control:Action::buildRocket];
        [self.map control:Action::stationPreset];
    } else if ([NSProcessInfo.processInfo.arguments containsObject:@"--rendezvous"] ||
               [NSProcessInfo.processInfo.arguments containsObject:@"--approach"]) {
        [self.map practiceStation:[NSProcessInfo.processInfo.arguments containsObject:@"--approach"]];
    } else if ([NSProcessInfo.processInfo.arguments containsObject:@"--docking"]) {
        [self.map practiceDocking];
    } else if ([NSProcessInfo.processInfo.arguments containsObject:@"--recovery"]) {
        [self.map practiceRecovery];
    } else if ([NSProcessInfo.processInfo.arguments containsObject:@"--flight"]) {
        [self.map control:Action::orbitMission];
    } else if ([NSProcessInfo.processInfo.arguments containsObject:@"--flight-lab"] ||
               [NSProcessInfo.processInfo.arguments containsObject:@"--dynamics"]) {
        [self.map control:Action::spaceCenter];
        [self.map control:Action::buildPlane];
        [self.map control:Action::testControls];
        if ([NSProcessInfo.processInfo.arguments containsObject:@"--dynamics"])
            [self.map control:Action::testDynamics];
    } else if ([NSProcessInfo.processInfo.arguments containsObject:@"--builder"]) {
        [self.map control:Action::buildRocket];
    } else if ([NSProcessInfo.processInfo.arguments containsObject:@"--launch-site"]) {
        [self.map control:Action::groundSite];
    } else if ([NSProcessInfo.processInfo.arguments containsObject:@"--aircraft"]) {
        [self.map control:Action::buildPlane];
    } else if ([NSProcessInfo.processInfo.arguments containsObject:@"--map"]) {
        [self.map control:Action::spaceCenter];
        [self.map control:Action::orbitalMap];
    } else {
        [self.map control:Action::spaceCenter];
    }
}
- (BOOL)windowShouldClose:(NSWindow*)sender {
    // Ask before the only window disappears so a failed save can be retried.
    self.recoveredOnClose=[self.map recoverBeforeQuit];
    return self.recoveredOnClose;
}
- (NSApplicationTerminateReply)applicationShouldTerminate:(NSApplication*)app {
    return self.recoveredOnClose || !self.map || [self.map recoverBeforeQuit] ?
        NSTerminateNow : NSTerminateCancel;
}
- (BOOL)applicationShouldTerminateAfterLastWindowClosed:(NSApplication*)app { return YES; }
@end

#ifndef PERIHELION_VIEW_TEST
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
#endif
