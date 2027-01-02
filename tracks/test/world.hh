// world.hh: a drawn world for the tests: persons and posts as upright round bodies, the chair's four cameras, and what the
// network would say about them: cells by majority, distances in steps, noise, missed cells.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>
#include <vector>

#include "chair/chair.hh"
#include "ground/net_view.hh"
#include "tracks/tracker.hh"

namespace world {

constexpr double kRad = chair::kPi / 180;
#define CHECK(c) do { if (!(c)) { std::printf("FAILED %s:%d: %s\n", __FILE__, __LINE__, #c); ++world::failed(); } } while (0)
inline int& failed() { static int n = 0; return n; }
inline int result(const char* name) { std::printf("%s: %s\n", name, failed() ? "FAILED" : "ok"); return failed() ? 1 : 0; }

struct Body { double x, y, vx = 0, vy = 0, r = 0.22, h = 1.75; uint8_t cls = 9; double leg = 0.15; double bias = 0; double flat = 1, face = 0; };      // flat: depth to width; face: where the breast points
struct Cam { double x, y, z, yaw, pitch; };
constexpr Cam kCams[4] = {{0.425, 0.29, 0.659, 25, -15}, {0.425, -0.29, 0.659, -25, -15}, {-0.005, 0.21, 0.859, 140, -15}, {-0.005, -0.21, 0.859, -140, -15}};

struct Noise {
    double dist = 0.06;                // of each cell's distance, relative
    bool person = true;                // of all cells of one person alike: see person_error
    double miss = 0.10;                // cells of a person that say something else
    double blind = 0.03;               // a person that is missed in a whole view
    double cover = 0.4;                // part of a cell a person must fill
};

// The error of a whole person's distance, as a part of it. INVENTED, round: no network was measured for it. With the
// environment's PERSON_ERROR=FILE (tracks/person_error.hh) the drawn world and the tracker take that file instead, and with
// TRACKER_WIDE=1 only the drawn world does: what the tracker's wide values cost.
struct Wrong { double to, mid, half; };
struct Errors { std::vector<Wrong> w{{1.5, 0.10, 0.15}, {99, 0.0, 0.10}}; double likeness = 0.7; };
inline const Errors& errors() {
    static const Errors e = [] {
        Errors r; const char* path = std::getenv("PERSON_ERROR"); if (!path) return r;
        std::string why; r.likeness = tracks::read_person_error(path, why).likeness; r.w.clear();
        if (std::FILE* f = why.empty() ? std::fopen(path, "r") : nullptr) {
            char s[256]; Wrong q; while (std::fgets(s, sizeof s, f)) if (std::sscanf(s, "drawn %lf %lf %lf", &q.to, &q.mid, &q.half) == 3) r.w.push_back(q);
            std::fclose(f);
        }
        if (r.w.empty()) { std::printf("PERSON_ERROR: %s\n", why.empty() ? "no line for the drawn world" : why.c_str()); std::exit(2); }
        return r;
    }();
    return e;
}
inline tracks::TrackerParams params() {
    static const tracks::PersonError e = [] {      // once, and never the wide values unasked
        std::string why; const char* path = std::getenv("PERSON_ERROR");
        if (!path || std::getenv("TRACKER_WIDE")) return tracks::PersonError{};
        const tracks::PersonError r = tracks::read_person_error(path, why);
        if (!why.empty()) { std::printf("PERSON_ERROR: %s\n", why.c_str()); std::exit(2); }
        return r;
    }();
    tracks::TrackerParams p; p.group.error = e;
    return p;
}
// z: a slowly changing number of spread one (Body::bias, drift() once a picture)
inline double person_error(double d, double z) {
    const Errors& e = errors(); size_t i = 0; while (i + 1 < e.w.size() && d >= e.w[i].to) ++i;
    return e.w[i].mid + 1.48 * e.w[i].half * std::clamp(z, -2.0, 2.0);
}
template <class G> void drift(std::vector<Body>& b, G& g) { std::normal_distribution<double> N; for (Body& x : b) x.bias = errors().likeness * x.bias + std::sqrt(1 - errors().likeness * errors().likeness) * N(g); }

inline float in_steps(double d) {                     // a distance in steps that grow with it; invented as well
    if (d >= 8) return meteor::kFarM;
    const double w = d < 2 ? 0.1 : d < 5 ? 0.3 : 0.5;
    return float(std::max(0.3, (std::floor(d / w) + 0.5) * w));
}

// along the ray o + t (dx, dy, dz) (unit) -> t; < 0: none
inline double hit(const Body& b, double ox, double oy, double oz, double dx, double dy, double dz) {
    double best = -1;
    if (b.flat < 1) {                                 // an ellipse is a circle in another measure
        const double c = std::cos(b.face), s = std::sin(b.face), px = ox - b.x, py = oy - b.y;
        Body q = b; q.x = q.y = 0; q.flat = 1;
        return hit(q, (c * px + s * py) / b.flat, -s * px + c * py, oz, (c * dx + s * dy) / b.flat, -s * dx + c * dy, dz);
    }
    for (int k = 0; k < 2; ++k) {
        const double r = k ? b.r : b.leg, z0 = k ? 0.45 * b.h : 0, z1 = k ? b.h : 0.45 * b.h;
        const double a = dx * dx + dy * dy, px = ox - b.x, py = oy - b.y, h = px * dx + py * dy, c = px * px + py * py - r * r, q = h * h - a * c;
        if (q < 0 || a < 1e-12) continue;
        const double t = (-h - std::sqrt(q)) / a, z = oz + t * dz;
        if (t > 0 && z >= z0 && z <= z1 && (best < 0 || t < best)) best = t;
    }
    return best;
}

struct View {
    static constexpr int S = 4;                       // S x S lines of sight in a cell
    meteor::NetView n; std::vector<meteor::Ray> lines;     // of each cell: its middle, then the S x S
    std::vector<uint8_t> cls, conf, use; std::vector<float> dist;
    View(int cam, double yaw_off = 0) : cls(48 * 36), conf(48 * 36), use(48 * 36), dist(48 * 36) {
        const Cam& c = kCams[cam];
        n.camera = uint8_t(cam); n.view = uint32_t(cam); n.cam_x = float(c.x); n.cam_y = float(c.y); n.cam_z = float(c.z);
        n.yaw = float(c.yaw * kRad + yaw_off); n.pitch = float(c.pitch * kRad); n.w = 48; n.h = 36; n.fx = n.fy = float(24 / std::tan(50 * kRad)); n.cx = 24; n.cy = 18;
        n.cls = cls.data(); n.cls_conf = n.dist_conf = conf.data(); n.use = n.use_conf = use.data(); n.dist_m = dist.data(); n.sim_truth = true;
        for (int y = 0; y < n.h; ++y) for (int x = 0; x < n.w; ++x) {
            lines.push_back(meteor::ray(n, x + 0.5, y + 0.5));
            for (int k = 0; k < S * S; ++k) lines.push_back(meteor::ray(n, x + (k % S + 0.5) / S, y + (k / S + 0.5) / S));
        }
    }
    View(View&&) = default;
    View(const View&) = delete;
    // as seen from the chair at p, the picture taken at t
    void draw(uint64_t t, const chair::Pose2& p, const std::vector<Body>& all, const Noise& q, std::mt19937& g) {
        std::normal_distribution<double> N; std::uniform_real_distribution<double> U;
        n.t_ns = t; ++n.seq;
        const chair::Pose2 o = chair::compose(p, {n.cam_x, n.cam_y, 0});
        const double c = std::cos(p.heading), s = std::sin(p.heading);
        std::vector<const Body*> in;
        for (const Body& b : all) {
            const double a = chair::wrap(std::atan2(b.y - o.y, b.x - o.x) - p.heading - n.yaw);
            if (std::fabs(a) < 80 * kRad && U(g) >= q.blind) in.push_back(&b);
        }
        std::vector<std::pair<double, double>> window;      // azimuth in base_link and half width, with two cells to spare
        for (const Body* b : in) { const double d = std::hypot(b->x - o.x, b->y - o.y); window.push_back({chair::wrap(std::atan2(b->y - o.y, b->x - o.x) - p.heading), (d > b->r ? std::asin(b->r / d) : 2) + 0.12}); }
        for (int y = 0, i = 0; y < n.h; ++y)
            for (int x = 0; x < n.w; ++x, ++i) {
                int count[16] = {}; double sum[16] = {}; const Body* who[16] = {}; int at_all = 0;
                double mid = 0;
                const meteor::Ray* const l0 = &lines[size_t(i) * (S * S + 1)]; const meteor::Ray m = l0[0]; const double az = std::atan2(m.y, m.x);
                size_t near[15]; int nn = 0;
                for (size_t j = 0; j < window.size() && j < 15; ++j) if (std::fabs(chair::wrap(az - window[j].first)) < window[j].second) near[nn++] = j;
                if (!nn) { const double d = m.z < -1e-6 ? -n.cam_z / m.z : 50; cls[i] = m.z < 0 ? 1 : 5; conf[i] = 230; dist[i] = in_steps(d * (1 + q.dist * N(g))); continue; }
                for (int k = 0; k < S * S; ++k) {
                    const meteor::Ray r = l0[1 + k];
                    const double dx = c * r.x - s * r.y, dy = s * r.x + c * r.y;
                    double d = r.z < -1e-6 ? -n.cam_z / r.z : 50; int w = 0;      // 0: the ground or the far wall
                    for (int l = 0; l < nn; ++l) { const size_t j = near[l]; const double e = hit(*in[j], o.x, o.y, n.cam_z, dx, dy, r.z); if (e > 0 && e < d) { d = e; w = int(j) + 1; } }
                    ++count[w]; sum[w] += d; if (w) { who[w] = in[size_t(w) - 1]; ++at_all; } else mid = r.z;
                }
                int best = 0;
                if (at_all >= q.cover * S * S) for (int w = 1; w < 16; ++w) if (count[w] > (best ? count[best] : 0)) best = w;
                if (!best && !count[0]) best = 1;
                double d = count[best] ? sum[best] / count[best] : 50;
                cls[i] = best ? who[best]->cls : mid < 0 ? 1 : 5; conf[i] = 230;
                if (best) { if (q.person) d *= 1 + person_error(d, who[best]->bias); if (U(g) < q.miss) cls[i] = 13; }
                dist[i] = in_steps(d * (1 + q.dist * N(g)));
            }
    }
};

inline double quantile(std::vector<double> v, double q) {
    if (v.empty()) return NAN;
    const size_t k = std::min(v.size() - 1, size_t(q * double(v.size())));
    std::nth_element(v.begin(), v.begin() + long(k), v.end());
    return v[k];
}

}  // namespace world
