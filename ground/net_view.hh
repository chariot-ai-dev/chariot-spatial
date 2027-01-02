// net_view.hh: one view of the perception network, as the lift and the tracks read it. The owner of this type is
// chariot-perception, meteor/net_out.hh. chariot-spatial may not depend on it (CH-ARC-002), so when that header is not on
// the include path the same text stands here. The layout is held below: a program may not mix two versions.
#pragma once
#if __has_include("meteor/net_out.hh")
#include "meteor/net_out.hh"
#else
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace meteor {

constexpr int kCellsW = 48, kCellsH = 36;
constexpr float kNearM = 0.3f;        // the network knows no smaller distance
constexpr float kFarM = 8.0f;         // dist_m == kFarM: 8 m OR FARTHER, not a place. Put nothing on the map there

struct NetView {
    uint64_t t_ns = 0;                // capture, CLOCK_MONOTONIC of the chair's computer; 0: not known, the view is invalid
    uint8_t camera = 0;               // 0 fl, 1 fr, 2 rl, 3 rr
    float cam_x = 0, cam_y = 0, cam_z = 0;      // the lens in base_link, m; z above the ground
    // The view's axis (not the lens's: a side view is turned inside the lens). rad; yaw + left, pitch + UP (the cameras
    // look down: negative), roll + right side down.
    float yaw = 0, pitch = 0, roll = 0;
    float fx = 0, fy = 0, cx = 0, cy = 0;       // pinhole in CELLS; the centre of cell (ix, iy) is at (ix + .5, iy + .5)
    uint16_t w = 0, h = 0;            // 48 x 36
    // Row by row from the top left, i = iy * w + ix.
    const uint8_t* cls = nullptr;     // SprClass (chair::Cls). 0 unknown: also where the lens sees nothing
    const uint8_t* cls_conf = nullptr;    // 255 * the network's probability; 0 where cls is 0 for want of a picture
    const uint8_t* use = nullptr;     // SprGroundUse (chair::Use). Says something only where cls is floor
    const uint8_t* use_conf = nullptr;
    const float* dist_m = nullptr;    // along the ray to the cell's centre (NOT along the axis), m; 0 unknown; kFarM far
    const uint8_t* dist_conf = nullptr;
    bool sim_truth = false;           // drawn or a simulator's truth, not seen
    uint32_t view = 0;                // its number in the view table (ViewAge.view of system.drive)
    uint32_t seq = 0;                 // the picture's number; the same one again is not a new look

    bool ok() const {
        return t_ns && camera < 4 && w && h && fx > 0 && fy > 0 && std::isfinite(fx) && std::isfinite(fy) && std::isfinite(cx) && std::isfinite(cy) &&
               std::isfinite(cam_x) && std::isfinite(cam_y) && cam_z > 0 && std::isfinite(cam_z) && std::isfinite(yaw) && std::isfinite(pitch) &&
               std::isfinite(roll) && cls && cls_conf && use && use_conf && dist_m && dist_conf;
    }
};

struct Ray { float x, y, z; };        // unit vector in base_link: x forward, y left, z up

// Cell coordinates -> ray; (ix + .5, iy + .5) is a cell's centre. A point at distance d is cam + d * ray. Meant for
// building a table once per view geometry, not for every cell of every picture.
inline Ray ray(const NetView& n, double u, double v) {
    const double a = (u - n.cx) / n.fx, b = (v - n.cy) / n.fy;       // right and down for 1 forward
    const double cy = std::cos(n.yaw), sy = std::sin(n.yaw), cp = std::cos(n.pitch), sp = std::sin(n.pitch), cr = std::cos(n.roll), sr = std::sin(n.roll);
    const double f[3] = {cp * cy, cp * sy, sp}, r0[3] = {sy, -cy, 0}, d0[3] = {sp * cy, sp * sy, -cp};
    double q[3], l = 0;
    for (int i = 0; i < 3; ++i) { q[i] = f[i] + a * (cr * r0[i] + sr * d0[i]) + b * (cr * d0[i] - sr * r0[i]); l += q[i] * q[i]; }
    l = std::sqrt(l);
    return {float(q[0] / l), float(q[1] / l), float(q[2] / l)};
}

}  // namespace meteor
#endif

namespace ground {
using meteor::NetView;
static_assert(sizeof(NetView) == 120 && offsetof(NetView, cam_x) == 12 && offsetof(NetView, w) == 52 && offsetof(NetView, cls) == 56 &&
              offsetof(NetView, sim_truth) == 104 && offsetof(NetView, view) == 108 && offsetof(NetView, seq) == 112,
              "NetView changed: take over the text of meteor/net_out.hh");
}  // namespace ground
