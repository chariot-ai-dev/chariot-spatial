// spr_grid.hh — a frame's cells and base_link metres, both ways (HAND-OWNED, header-only).
//
// SPR.md: the grid is in base_link of the frame's stamp (x forward, y left). Cell (0, 0)'s CENTRE is at
// (grid.origin_x_m, grid.origin_y_m); ix counts along x, iy along y, each by grid.resolution_m. Planes are
// row-major by y: i = iy * width + ix.
#pragma once
#include "system/spr/spr.pb.h"
#include <cmath>
#include <cstdint>

namespace ara::spr::grid {

// The centre of cell (ix, iy) in base_link [m]. False outside the grid.
inline bool cell_center(const system_spr_SprGridSpec& g, uint32_t ix, uint32_t iy, float& x, float& y) {
    if (ix >= g.width || iy >= g.height || !(g.resolution_m > 0)) return false;
    x = g.origin_x_m + static_cast<float>(ix) * g.resolution_m;
    y = g.origin_y_m + static_cast<float>(iy) * g.resolution_m;
    return true;
}

// The cell holding base_link point (x, y). False when the point is outside the grid.
inline bool cell_of(const system_spr_SprGridSpec& g, float x, float y, uint32_t& ix, uint32_t& iy) {
    if (!(g.resolution_m > 0) || !std::isfinite(x) || !std::isfinite(y)) return false;
    const double fx = std::floor((static_cast<double>(x) - g.origin_x_m) / g.resolution_m + 0.5);
    const double fy = std::floor((static_cast<double>(y) - g.origin_y_m) / g.resolution_m + 0.5);
    if (fx < 0 || fy < 0 || fx >= g.width || fy >= g.height) return false;
    ix = static_cast<uint32_t>(fx);
    iy = static_cast<uint32_t>(fy);
    return true;
}

inline uint32_t index(const system_spr_SprGridSpec& g, uint32_t ix, uint32_t iy) { return iy * g.width + ix; }

}  // namespace ara::spr::grid
