#pragma once

#import <AppKit/AppKit.h>
#include "scene.hpp"
#include "solar_snapshot.hpp"
#include "../simulation/ground.hpp"
#include "ascent.hpp"
#include "entry.hpp"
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
    orbitMission, returnMission, roundApogee, roundPerigee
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
    std::optional<solar::Orbit> draft;
    std::optional<solar::Maneuver> plan;
    solar::Prediction prediction;
    bool apsisUnavailable=false;
    std::optional<solar::Ground> ground;
    std::optional<solar::Ascent> ascent;
    std::optional<solar::EntryFlight> entry;
    bool mission() const { return ascent || entry; }
    bool surface() const { return mission() || ground; }
    bool editing() const { return draft || plan || surface(); }
    Camera previousCamera;
    bool local() const { return draft.has_value() || craftView; }
    solar::Orbit settings() const { return draft ? *draft : time.run().flight()->orbit; }
    const perihelion::Bodies& bodies() const { return time.run().state().bodies(); }
    Atlas();
    explicit Atlas(SolarSnapshot saved) : SolarSnapshot(std::move(saved)) {}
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
