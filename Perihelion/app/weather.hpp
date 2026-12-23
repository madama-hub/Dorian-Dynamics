#pragma once
#include "world.hpp"
#include "raster.hpp"

namespace viewer::three {
// A view of a spherical atmosphere in premultiplied BGRA, independent of
// the terrain tessellation. Rays are evaluated in the planet's own frame.
struct Weather {
    static constexpr double deckHeight=5700.;
    static constexpr int tileSide=512;
    static const std::vector<unsigned>& surfaceTile();
    int width=0,height=0;
    std::vector<unsigned> pixels;
    void update(int w,int h,const world::Location&,const Lens&,const Sky&);
    void over(unsigned* image,int w,int h) const;
};
} // namespace viewer::three
