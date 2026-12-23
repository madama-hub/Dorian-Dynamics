#pragma once

#include "raster.hpp"
#include <memory>

namespace viewer::three {
// Offscreen Metal renderer. A completed frame has the same tightly packed,
// top-down BGRA8 layout as Raster and remains valid until the next start().
class GPU {
public:
    GPU();
    ~GPU();
    GPU(const GPU&)=delete;
    GPU& operator=(const GPU&)=delete;
    bool start(int w,int h,Lens camera,Sky atmosphere);
    void weather(const Weather&);
    void draw(const Mesh&,const Transform& pose={},Paint mode=Paint::solid);
    bool finish();
    const unsigned* data() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl;
};
} // namespace viewer::three
