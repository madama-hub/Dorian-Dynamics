#pragma once

#import <AppKit/AppKit.h>
#include "scene.hpp"

namespace viewer {
enum class Action {
    none, play, step, slower, faster, reset, labels, trails, help,
    center, primary, secondary, fit, zoomIn, zoomOut, hide
};

struct Display {
    Playback playback;
    Camera camera;
    bool labels = true, trails = true, help = false, hidden = false;
    Action hovered = Action::none;

    View projection(NSSize size) const;
    void perform(Action action);
    Action pick(NSPoint location, NSSize size) const;
    void draw(NSSize size) const;
};
} // namespace viewer
