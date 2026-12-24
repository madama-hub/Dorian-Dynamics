#pragma once

#include "raster.hpp"
#include <memory>
#include <CoreGraphics/CoreGraphics.h>

namespace viewer::three {
// The scene can be supersampled independently of the final drawable.
// A returned image retains its own output buffer until AppKit releases it.
class GPU {
public:
    GPU();
    ~GPU();
    GPU(const GPU&)=delete;
    GPU& operator=(const GPU&)=delete;
    bool start(int w,int h,Lens camera,Sky atmosphere);
    void weather(const Weather&);
    void draw(const Mesh&,const Transform& pose={},Paint mode=Paint::solid);
    CGImageRef copyFrame(int width,int height) CF_RETURNS_RETAINED;
    double milliseconds() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl;
};
} // namespace viewer::three
