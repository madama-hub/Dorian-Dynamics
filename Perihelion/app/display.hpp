#pragma once

#import <AppKit/AppKit.h>
#include "scene.hpp"
#include <optional>

namespace viewer {
enum class Action {
    none, play, forward, rewind, back, step, scrub, start, latest, save, open, slower, faster, reset, labels, trails, help,
    center, primary, secondary, fit, zoomIn, zoomOut, hide,
    edit, cancel, apply, eccentricity, inclination, lessE, moreE, lessI, moreI, circle, example, panel
};

struct Display {
    Playback playback;
    Camera camera;
    std::optional<Playback> preview;
    Camera previewCamera;
    Camera& activeCamera() { return preview ? previewCamera : camera; }
    const Playback& visible() const { return preview ? *preview : playback; }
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
