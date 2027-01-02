// drawn_views.hh: a drawn world (flat ground with a road, a kerb line, upright boxes) as the network would see it, through
// a view's own geometry. For tests: every cell gets the class most of its rays hit, and the distance along the ray.
#pragma once
#include <algorithm>
#include <cmath>
#include <vector>

#include "chair/chair.hh"
#include "ground/net_view.hh"

namespace drawn {

struct Box { double x0, y0, x1, y1, z0, z1; chair::Cls cls; };   // odometry frame
struct Patch { double x0, y0, x1, y1; chair::Cls cls; chair::Use use; };      // a piece of ground that reads otherwise
struct World {
    std::vector<Box> boxes;
    double road_x = 1e9, kerb = 0;                               // from x = road_x on it is road; a kerb `kerb` m wide lies before it
    chair::Use ground = chair::Use::sidewalk;
    std::vector<Patch> patches;                                  // the last one counts
};
struct Hit { chair::Cls cls = chair::Cls::unknown; chair::Use use = chair::Use::unknown; double dist = 1e9; };

inline Hit shoot(const World& w, double ox, double oy, double oz, double dx, double dy, double dz) {
    Hit h;
    if (dz < -1e-6) {
        h.dist = oz / -dz;
        const double x = ox + h.dist * dx;
        h.cls = chair::Cls::floor; h.use = x >= w.road_x ? chair::Use::road : w.ground;
        if (w.kerb > 0 && x >= w.road_x - w.kerb && x < w.road_x) h.cls = chair::Cls::stairs_or_drop;
        const double y = oy + h.dist * dy;
        for (const Patch& p : w.patches) if (x >= p.x0 && x < p.x1 && y >= p.y0 && y < p.y1) { h.cls = p.cls; h.use = p.use; }
        if (h.dist > 60) h = Hit{};
    }
    for (const Box& b : w.boxes) {
        double t0 = 1e-3, t1 = h.dist; bool in = true;
        const double o[3] = {ox, oy, oz}, d[3] = {dx, dy, dz}, lo[3] = {b.x0, b.y0, b.z0}, hi[3] = {b.x1, b.y1, b.z1};
        for (int i = 0; i < 3 && in; ++i) {
            if (std::fabs(d[i]) < 1e-9) { in = o[i] >= lo[i] && o[i] <= hi[i]; continue; }
            double a = (lo[i] - o[i]) / d[i], c = (hi[i] - o[i]) / d[i]; if (a > c) std::swap(a, c);
            t0 = std::max(t0, a); t1 = std::min(t1, c); in = t0 <= t1;
        }
        if (in && t0 < h.dist) h = {b.cls, chair::Use::unknown, t0};
    }
    return h;
}

enum class Range { exact, binned };                              // binned: 0.10 m to 2 m, 0.25 to 4, 0.57 to 8, as the network's
inline float range(double d, Range r) {
    if (d >= meteor::kFarM) return meteor::kFarM;
    if (r == Range::exact) return float(std::max(0.3, d));
    const double a = d < 2 ? 0.3 : d < 4 ? 2 : 4, s = d < 2 ? 0.1 : d < 4 ? 0.25 : 4.0 / 7;
    return float(a + (std::floor((d - a) / s) + 0.5) * s);
}

struct Picture {
    meteor::NetView v;
    std::vector<uint8_t> cls, cc, use, uc, dc; std::vector<float> dist;
    const meteor::NetView& view() {
        v.cls = cls.data(); v.cls_conf = cc.data(); v.use = use.data(); v.use_conf = uc.data(); v.dist_m = dist.data(); v.dist_conf = dc.data();
        return v;
    }
};

// The chair's four views: mounts of chariot-device geometry/chair-geometry.yaml, 100 degrees across, 48 x 36 cells.
inline meteor::NetView mount(int cam) {
    static const float m[4][4] = {{0.425f, 0.290f, 0.659f, 25}, {0.425f, -0.290f, 0.659f, -25}, {-0.005f, 0.210f, 0.859f, 140}, {-0.005f, -0.210f, 0.859f, -140}};
    constexpr float deg = float(chair::kPi / 180);
    meteor::NetView v; v.camera = uint8_t(cam); v.view = uint32_t(cam);
    v.cam_x = m[cam][0]; v.cam_y = m[cam][1]; v.cam_z = m[cam][2]; v.yaw = m[cam][3] * deg; v.pitch = -15 * deg;
    v.w = meteor::kCellsW; v.h = meteor::kCellsH; v.fx = v.fy = 24 / std::tan(50 * deg); v.cx = 24; v.cy = 18; v.sim_truth = true;
    return v;
}

inline Picture draw(const World& w, const chair::Pose2& at, const meteor::NetView& geometry, uint64_t t_ns, Range r = Range::exact) {
    Picture p; p.v = geometry; p.v.t_ns = t_ns;
    const size_t n = size_t(p.v.w) * p.v.h;
    p.cls.assign(n, 0); p.use.assign(n, 0); p.cc.assign(n, 230); p.uc.assign(n, 230); p.dc.assign(n, 230); p.dist.assign(n, 0);
    const double c = std::cos(at.heading), s = std::sin(at.heading);
    const double ox = at.x + c * p.v.cam_x - s * p.v.cam_y, oy = at.y + s * p.v.cam_x + c * p.v.cam_y;
    constexpr int kSub = 4;
    for (int j = 0; j < p.v.h; ++j)
        for (int i = 0; i < p.v.w; ++i) {
            Hit h[kSub * kSub]; int count[14] = {};
            for (int a = 0; a < kSub * kSub; ++a) {
                const meteor::Ray q = meteor::ray(p.v, i + (a % kSub + 0.5) / kSub, j + (a / kSub + 0.5) / kSub);
                h[a] = shoot(w, ox, oy, p.v.cam_z, c * q.x - s * q.y, s * q.x + c * q.y, q.z); ++count[int(h[a].cls)];
            }
            int best = int(std::max_element(count, count + 14) - count);
            if (best == int(chair::Cls::floor) && count[int(chair::Cls::stairs_or_drop)] >= 3) best = int(chair::Cls::stairs_or_drop);   // a line counts although it is thin
            int uses[16] = {}, all = 0; double sum = 0;
            for (const Hit& x : h) if (int(x.cls) == best) { ++all; ++uses[int(x.use)]; sum += std::min(x.dist, 50.0); }
            const size_t k = size_t(j) * p.v.w + size_t(i);
            p.cls[k] = uint8_t(best);
            if (best == int(chair::Cls::floor)) p.use[k] = uint8_t(2 * uses[int(chair::Use::road)] > all ? int(chair::Use::road) : w.patches.empty() ? int(w.ground) : int(std::max_element(uses, uses + 16) - uses));
            if (best) p.dist[k] = range(sum / all, r);
        }
    return p;
}

}  // namespace drawn
