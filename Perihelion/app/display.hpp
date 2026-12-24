#pragma once

#import <AppKit/AppKit.h>
#include "scene.hpp"
#include "solar_snapshot.hpp"
#include "../simulation/ground.hpp"
#include "ascent.hpp"
#include "orbit_control.hpp"
#include "entry.hpp"
#include "aircraft.hpp"
#include "controls.hpp"
#include "history.hpp"
#include <optional>

namespace viewer {
enum class Action {
    none, play, forward, rewind, back, step, scrub, start, latest, save, open, slower, faster, reset, labels, trails, help,
    center, primary, secondary, third, fourth, fifth, sixth, seventh, eighth, ninth, fit, zoomIn, zoomOut, hide,
    edit, cancel, apply, eccentricity, inclination, lessE, moreE, lessI, moreI, circle, example, panel,
    add, vectors, mass, radius, angle, speed, tilt, previousField, nextField, decrease, increase,
    atlas, inner, full, ssb, sun, lunar, moon, earthOrigin, lookSun, edgeOn,
    spacecraft, planCraft, launchCraft, abortCraft, removeCraft, insertionTime,
    altitude, orbitTilt, lowerOrbit, raiseOrbit, lowerTilt, raiseTilt, lowOrbit, polarOrbit, highOrbit,
    planBurn, executeBurn, cancelBurn, burnDelay, burnPrograde, burnRadial, burnNormal,
    burnEarlier, burnLater, lessPrograde, morePrograde, lessRadial, moreRadial, lessNormal, moreNormal,
    burnRaise, burnLower, burnPlane,
    groundSite, exitGround, groundLaunch, throttleUp, throttleDown, steerLeft, steerRight, groundAuto, groundCut,
    orbitMission, returnMission, roundApogee, roundPerigee,
    buildRocket, buildLaunch, buildCancel, addStage, removeStage, moveStageUp, moveStageDown,
    stage1,stage2,stage3,stage4,
    engine1,engine2,engine3,engine4,engine5,engine6,engine7,engine8,
    tank1,tank2,tank3,tank4,tank5,tank6,tank7,tank8,
    moreEngines,lessEngines,moreTanks,lessTanks,morePayload,lessPayload,autoStage,defaultRocket,
    separate, surfaceView, bankLeft, bankRight, resetView, rollLeft, rollRight,
    followFlight, orbitalMap, abortAscent, resumeLast, spaceCenter, buildPlane, defaultPlane, pitchUp, pitchDown, keepOrbit,
    aircraftPart1, aircraftPart2, aircraftPart3, aircraftPart4, aircraftPart5, aircraftPart6,
    aircraftPart7, aircraftPart8, aircraftPart9, aircraftPart10, aircraftPart11, aircraftPart12,
    aircraftPart13, aircraftPart14, aircraftPart15, aircraftPart16, aircraftPart17, aircraftPart18,
    crewModule, surveyModule, cargoModule,
    placeParts, partA, partB, partC, partSelect, partUndo, partRedo, partDelete, partDuplicate, partSnap,
    partSym1,partSym2,partSym3,partSym4,partSym6,partSym8,partSymCycle,
    partPrev,partNext,partForward,partBack,partLeft,partRight,partIn,partOut,partReset,partBalance,
    partHandle, partCanvas, partCancel, partSideView, partTopView, partFuel, partConflict, partStage,
    testControls, testReset, testDetail, testSpeed, testAlpha, testFill, testElevator, testAileron,
    testRudder, testFlap, testGimbalY, testGimbalZ, testGraph,
    rudderLeft, rudderRight, rudderCenter, cycleFlaps, toggleGimbal,
    testDynamics, cycleSas, cycleDebris, flightData, centerStick, toggleWheels, toggleRcs, fullThrottle, flightSettings,
    serviceModule, flyModule, endService, serviceLink, openFeed, crossfeed, generator,
    fuelPanel, tankPrevious, tankNext, tankLess, tankMore, transferLeft, transferRight,
    flightHistory, takeControl, toggleGear, mapCraft, mapBooster, recovery, switchStage, toggleLegs,
    stationPreset, mapStation, deployStation, stationTransfer, cancelTransfer,
    previousPort, nextPort, installModule, armFore, armAft, armZenith, armNadir,
    removeModule, confirmRemoval, balanceServices, refuelShip,
    missionControl, fleetHome, fleetFly, fleetPrevious, fleetNext,
    fleetRow1, fleetRow2, fleetRow3, fleetRow4, fleetRow5, mapBase, mapEarth, practiceLanding, landRunway
};

constexpr Action follow(int number) {
    return static_cast<Action>(int(Action::center)+number);
}
constexpr bool isSlider(Action action) {
    return action==Action::altitude || action==Action::orbitTilt || action==Action::eccentricity || action==Action::inclination ||
           (action>=Action::mass && action<=Action::tilt) || (action>=Action::burnDelay && action<=Action::burnNormal);
}
NSString* bodyTitle(int index);

struct Atlas : SolarSnapshot {
    history::Tape tape,kept;
    // Camera offsets are in local east/up/south metres.
    struct CampusCamera {
        double yaw=-.62,elevation=.552,distance=365.;
        double east=0,south=0;
    } campus;
    // Transient tracking animation. The ordinary snapshot camera still stores
    // the final pose relative to its Sun or Earth–Moon reference point.
    struct Tracking {
        int target=-1,from=-1;
        Vec3 anchor{},pan{};
        Camera start{},finish{};
        double elapsed=0,duration=0,blend=0,peak=0;
        bool labels=true;
        bool approachBase=false;
        CampusCamera ground;
    } tracking,flightTracking;
    double campusSeconds=0;
    struct ChaseCamera {
        double yaw=.55, elevation=.123, zoom=1, lift=0;
        void rotate(double dx,double dy) {
            yaw=std::remainder(yaw-dx*.007,6.28318530718);
            elevation=std::clamp(elevation-dy*.006,-1.46,1.52);
        }
        void scale(double delta,bool explore=false) { zoom=std::clamp(zoom*std::exp(delta),.17,explore?50000.:45.); }
    } chase;
    std::optional<ChaseCamera> parkedChase;
    std::optional<solar::Rocket> blueprint;
    struct LayoutEdit {
        struct Revision {
            std::vector<solar::Attachment> parts;
            std::array<double,5> stations{};
            int selected=-1,stock=0;
        };
        std::vector<Revision> undo,redo;
        std::optional<Revision> beforeDrag;
        std::optional<solar::Attachment> ghost;
        int selected=-1,stock=0,tool=-1,copies=2,copy=0,side=1;
        bool snap=false,emptyPreview=false,moving=false,fromTray=false;
        int previewStage=0;
        NSPoint start{},grab{};
    };
    std::optional<LayoutEdit> layout;
    bool showCenters=false;
    // Transient bench settings. Leave the parked flight and draft unchanged.
    bool testingControls=false,testDetail=false,testDynamics=false,flightData=false,flightSettings=false;
    double testTime=1;
    // Camera, overlays and input preferences do not change the recorded forces.
    bool showNavball=true, lights=false, precisionControl=false, stagingLocked=false, dockingKeys=false, dockingLinear=true;
    bool forceOverlay=false, thermalOverlay=false, tempGauges=false, cameraFree=false;
    bool showFuel=false;
    int fuelTank=0;
    int debrisFocus=-1;
    bool boosterFocus=false;
    bool mapPanel=false;
    const solar::Booster* recoveryStage() const {
        if (assembling() || entry) return nullptr;
        const auto* b=ascent?&ascent->booster:orbitalPilot()?&orbital->pilot.booster:nullptr;
        return b && b->launched()?b:nullptr;
    }
    bool pilotingBooster() const { return boosterFocus && recoveryStage(); }
    solar::Booster& boosterControls() { return ascent?ascent->booster:orbital->pilot.booster; }
    double ascentElapsed() const {
        if (!ascent) return 0;
        const auto& b=ascent->booster;
        return std::max(ascent->seconds()+ascent->debris.elapsed,b.launched()?b.separatedAt+b.seconds():0.);
    }
    bool debrisRunning() const {
        return ascent && ascent->done() && !ascent->success() && (ascent->debris.moving() || ascent->booster.active());
    }
    const solar::Fragment* followedPiece() const {
        if (!ascent) return nullptr;
        const auto& d=ascent->debris;
        const int index=debrisFocus<0?d.coreIndex():debrisFocus;
        return index>=0 && index<int(d.pieces.size())?&d.pieces[index]:nullptr;
    }
    void resetInstruments() { boosterFocus=false; debrisFocus=-1; fuelTank=0; showFuel=flightData=flightSettings=false; }
    ChaseCamera pretestChase{};
    solar::Deflection testDeflection{};
    double testSpeed=75,testAlpha=0,testFill=1;
    int testStage=0;
    solar::Rocket design;
    solar::Aircraft planeDesign;
    std::optional<solar::Aircraft> airframe;
    std::optional<solar::PlaneFlight> plane;
    bool centerOpen=false, flightMap=false;
    // Both map views share the renderer and world. Only a look direction,
    // followed object and pan are independent of the parked station camera.
    Camera flightCamera{1.13,.37,0,4.9*solar::earthRadius};
    int flightSelection=3;
    bool flightGuides=true;
    const Camera& mapCamera() const { return flightMap?flightCamera:camera; }
    Camera& mapCamera() { return flightMap?flightCamera:camera; }
    const Tracking& mapTracking() const { return flightMap?flightTracking:tracking; }
    Tracking& mapTracking() { return flightMap?flightTracking:tracking; }
    const Bodies& mapBodies() const;
    void drawMap(const View&,NSSize) const;
    bool atCenter() const { return centerOpen && !editing(); }
    bool assembling() const { return airframe || blueprint; }
    bool flyingView() const { return !assembling() && (mission() || plane || ground); }
    int selectedStage=0;
    int launchInclination=0;
    bool exploring=false, cinematic=false;
    std::optional<solar::Orbit> draft;
    std::optional<solar::Maneuver> plan;
    solar::Prediction prediction;
    bool apsisUnavailable=false;
    std::optional<solar::Ground> ground;
    std::optional<solar::Ascent> ascent;
    std::optional<solar::EntryFlight> entry;
    // A provisional launch keeps the old solar history intact until the
    // player accepts the orbit or completes the recovery.
    struct OrbitalView {
        solar::Timeline time;
        solar::OrbitControl pilot;
        std::optional<solar::Rocket> vehicle;
        int active=0, rateIndex=2;
        double startTime=0;
        bool paused=false, provisional=false;
        solar::Timeline::Ticks fraction=0;
        static constexpr std::array rates{1,2,4,8,16,32,64,128,256,512,1024};
        int rate() const { return rates[rateIndex]; }
        double seconds() const { return time.flightSeconds()-startTime; }
        explicit OrbitalView(solar::Timeline source) : time(std::move(source)) {}
    };
    struct Ship {
        int id;
        solar::Timeline::Ticks since;
        mutable OrbitalView flight; // hardware at handoff, coast sampled at world time
    };
    std::vector<Ship> fleet;
    int nextShip=1,shipId=0;
    bool controlOpen=false;
    int controlSelection=0;
    int inspectedArm=-1,removePending=-1;
    NSString* controlNotice=nil;

    std::optional<OrbitalView> orbital;
    std::optional<solar::Rocket> mapVehicle;
    std::optional<solar::OrbitControl> mapPilot;
    bool orbitalPilot() const { return orbital && orbital->vehicle && !entry && !assembling(); }
    struct Station {
        mutable solar::Timeline time;
        solar::OrbitControl::StationOrigin origin;
        solar::Assembly assembly;
        int selected=0; // the next free port, or -1 when fully built
        mutable std::optional<solar::OrbitControl::StationOrigin> cached;
        mutable std::optional<solar::CoastArc> arc;
        mutable solar::Timeline::Ticks arcEpoch=0;
    };
    std::optional<Station> station;
    solar::Assembly stationLayout(int exceptId=0) const;
    solar::Quaternion stationOrientation() const;
    solar::RocketBody stationBody() const;
    int freePorts() const;
    std::optional<perihelion::Tracer> stationState() const;
    const solar::CoastArc& stationArc() const;
    bool carryingStation() const { return orbitalPilot() && orbital->vehicle->module==solar::stationModule; }
    NSString* stationNotice=nil;
    bool stationJoined() const;
    bool transferActive() const;
    void retainStation() {
        const auto* p=orbital?&orbital->pilot:mapPilot?&*mapPilot:nullptr;
        if (station && p && p->released) station->origin=*p->released;
    }
    int mapStage=0;
    bool mission() const { return ascent || entry || orbital; }
    bool surface() const { return mission() || ground || assembling() || plane || exploring; }
    bool editing() const { return draft || plan || surface(); }
    Camera previousCamera;
    bool local() const { return draft.has_value() || craftView; }
    solar::Orbit settings() const { return draft ? *draft : time.run().flight()->orbit; }
    const perihelion::Bodies& bodies() const { return time.run().state().bodies(); }
    Atlas();
    explicit Atlas(SolarSnapshot saved) : SolarSnapshot(std::move(saved)) {}
    void dispatch(Action action);
    void drawScene(NSSize size,Action hovered) const;
    void fit();
    void perform(Action action);
    void scrub(double x, NSSize size);
    View projection(NSSize size) const;
    Action pick(NSPoint point, NSSize size) const;
    void draw(NSSize size, Action hovered) const;
    NSString* description() const;
};

struct Display {
    std::optional<Atlas> atlas, parkedAtlas;
    Playback playback;
    Camera camera;
    std::optional<Playback> preview;
    std::optional<Insertion> insertion;
    int selectedField = 0;
    bool validInsertion = true, vectors = false;
    Camera previewCamera;
    void updateInsertion();
    NSString* fieldName(int index) const;
    NSString* fieldValue(int index) const;
    Camera& activeCamera() { return atlas ? atlas->camera : preview ? previewCamera : camera; }
    const Playback& visible() const { return preview && validInsertion ? *preview : playback; }
    void setPreview(Elements settings);
    void slide(Action slider, double x);
    bool labels = true, trails = true, help = false, hidden = false;
    NSString *notice = nil;
    Action hovered = Action::none;

    void scrub(double x, NSSize size);
    View projection(NSSize size) const;
    void perform(Action action);
    Action pick(NSPoint location, NSSize size) const;
    void draw(NSSize size) const;
};
} // namespace viewer
