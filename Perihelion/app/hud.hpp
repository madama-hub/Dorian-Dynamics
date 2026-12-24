#pragma once

#include "drawing.hpp"
#include <algorithm>

namespace viewer::hud {
using drawing::Color;
inline constexpr Color panel=0x101822, muted=0xb6c4d1, mint=0x89f2ca, gold=0xffd183, danger=0xff947f;

// Common chrome in Cocoa points. The shadow is a second silhouette so a large
// inspector never needs to blur the rendered world on every flight frame.
inline void surface(NSRect bounds,double radius=19.) {
    drawing::box(NSOffsetRect(bounds,0,-1.5),radius,0x03080e,.17);
    drawing::box(bounds,radius,panel,.875,.155);
}

struct Style {
    bool hot=false, selected=false, primary=false, enabled=true, raised=false;
    Color accent=mint;
    double radius=0;
};

// Return the foreground color so symbols, labels and custom steppers share the
// same hover, disabled and selection states. Unselected toolbar items are flat.
inline Color control(NSRect bounds,Style s) {
    const double radius=s.radius>0?s.radius:std::min(NSHeight(bounds),NSWidth(bounds))*.5;
    if (!s.enabled) {
        if (s.raised || s.primary) drawing::box(bounds,radius,drawing::white,.038);
        return 0x798795;
    }
    if (s.primary) {
        drawing::box(bounds,radius,s.hot && s.accent==mint?0xadffdf:s.accent,1.);
        return panel;
    }
    if (s.selected) {
        drawing::box(bounds,radius,s.accent,s.hot?.25:.16);
        return s.accent;
    }
    if (s.hot || s.raised) drawing::box(bounds,radius,drawing::white,s.hot?.14:.062);
    return drawing::white;
}
}
