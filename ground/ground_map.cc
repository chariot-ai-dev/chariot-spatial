#include "ground/ground_map.hh"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "chair/numbers.hh"

namespace ground {

namespace {
using chair::Cls;
using chair::Use;

constexpr int kW = 64, kH = 48, kLenses = 12;                    // the largest view taken, and how many different ones
constexpr int kRing = 256, kHalf = kRing / 2;                    // the memory: 25.6 m, on the odometry frame's axes, so that the turned
                                                                 // 16 m square and everything a lens sees from its edge fit into it
constexpr int kBins = 720;                                       // directions round a lens, half a degree each
constexpr float kInf = 1e9f;
constexpr double kPi = chair::kPi;
constexpr uint8_t kRunsOff = 1;                                  // NetView.dist_conf: this person runs off the lower rim, dist_m is no measurement

// What one network cell is to the map.
enum class Kind : uint8_t { nothing, ground, hazard, person };   // nothing: not known, or too unsure. It covers, it shows nothing
Kind kind(uint8_t c) {
    switch (Cls(c)) {
        case Cls::floor: case Cls::ramp: return Kind::ground;
        case Cls::person: return Kind::person;
        case Cls::kerb: case Cls::stairs_or_drop: case Cls::wall: case Cls::door: case Cls::glass: case Cls::furniture:
        case Cls::vehicle: case Cls::mobility: case Cls::vegetation: case Cls::other_obstacle: return Kind::hazard;
        default: return Kind::nothing;
    }
}
bool on_ground(uint8_t c) { return Cls(c) == Cls::kerb || Cls(c) == Cls::stairs_or_drop; }

struct Cell {
    uint32_t ground_ms, thing_ms;                                // capture, since t0; 0: never
    uint8_t cls, use, thing, by;                                 // what the ground is, what stands on it, and who says so
    uint8_t marks, asked;                                        // looks that marked the thing; those that passed() has asked about
    uint8_t away : 2; bool stays : 1;                            // ... and what it found: see there
    uint8_t open : 1, begun : 1, drove : 1;                      // sidewalk that counts; a first straight look said so; the chair stood on it
    uint8_t way; uint16_t walk_ms;                               // where (0.05 m, low bits) and when (low bits) that first look was
    uint8_t brief : 1;                                           // the thing contradicts itself and was not seen again: holds for brief_ms
    uint8_t hangs;                                               // how high over the floor the thing begins, 2 cm steps; 0: it stands on it
    uint16_t first_ms;                                           // ... since when (low bits)
    uint8_t looks, other; uint16_t other_ms;                     // how many looks called it `use`; the last that did not, and when (low bits)
};
enum By : uint8_t { kSeen = 0, kStood = 1, kWord = 2, kDoubt = 3 };     // kDoubt: a kerb or drop was seen hereabouts, no ground
inline int wrap(int g) { return g & (kRing - 1); }
inline int cell_of(double x) { return int(std::lround(x / kRes)); }
}  // namespace

// What does not change while a view looks the same way: one table per view.
struct GroundMap::Lens {
    bool used = false;
    uint32_t view = 0; uint8_t camera = 0;
    float g[10] = {};                                            // the geometry it was made for
    uint16_t w = 0, h = 0;
    uint64_t t_ns = 0;
    float f[3], r[3], d[3];                                      // the view's axes in base_link: ahead, right, down
    float reach = 0;                                             // m: no usable ground cell reaches farther
    struct Ray { float x, y, z, flat; int16_t b0, b1; float near, deep; };
    // x, y: unit vector in the plane; flat: its share of the ray; b0..b1: directions it covers (may wrap);
    // near, deep: the ground it covers, along the ray; deep kInf: reaches the horizon
    Ray ray[kW * kH];
    float edge[(kW + 1) * kH][2];                                // the same unit vector at the cells' left edges
};

struct GroundMap::Work {
    Cell ring[kRing * kRing];
    int cx = 0, cy = 0;                                          // the ring's middle, in cells of the odometry frame
    Lens lens[kLenses];
    Kind kind[kW * kH];
    float at[kW * kH];                                           // range in the plane where a thing stands; 0: not known
    float foot[kW * kH];                                         // a thing or a person: no farther than this, by where the lowest cell under it meets the floor
    uint8_t cls[kW * kH];                                        // the classes, with a person's misread parts put right
    bool rim[kW * kH], odd[kW * kH];                             // what it belongs to runs off the lower rim; it contradicts itself
    uint16_t patch[kW * kH], stack[kW * kH], part[kW * kH + 1];  // stack: after patches() the lowest cell under each. part: of which person, his cell + 1
    uint8_t low[kW * kH + 1];                                    // the lowest row of a patch
    float limit[kW * kH];                                        // ground cell: nothing is free from here on
    float nearest[kBins];
    mutable uint8_t out[kCellBytes];
    mutable bool drawn = false;
    enum : uint8_t { kWalk = 1, kDrove = 2, kCore = 4, kJoined = 8 };
    mutable uint8_t flag[kN * kN], far[kN * kN];                 // for join(): what each cell is; how far the nearest that is no way
    mutable uint16_t queue[kN * kN];

    Cell* cell(int gx, int gy) {
        if (gx < cx - kHalf || gx >= cx + kHalf || gy < cy - kHalf || gy >= cy + kHalf) return nullptr;
        return &ring[wrap(gy) * kRing + wrap(gx)];
    }
};

GroundMap::GroundMap(const MapSettings& s) : s_(s), w_(new Work) { clear(); }
GroundMap::~GroundMap() = default;

void GroundMap::clear() {
    std::memset(w_->ring, 0, sizeof w_->ring);
    for (Lens& l : w_->lens) l.t_ns = 0;
    w_->drawn = false; way_ = 0; t_ns_ = t0_ns_ = stood_ns_ = 0; epoch_ = 0; pose_ = {}; sim_truth_ = looked_ = false;
}

GroundMap::Lens& GroundMap::lens(const NetView& v) {
    Lens* l = nullptr;
    for (Lens& a : w_->lens) if (a.used && a.view == v.view && a.camera == v.camera) l = &a;
    const float g[10] = {v.cam_x, v.cam_y, v.cam_z, v.yaw, v.pitch, v.roll, v.fx, v.fy, v.cx, v.cy};
    if (l && l->w == v.w && l->h == v.h && !std::memcmp(l->g, g, sizeof g)) return *l;
    if (!l) { l = &w_->lens[0]; for (Lens& a : w_->lens) { if (!a.used) { l = &a; break; } if (a.t_ns < l->t_ns) l = &a; } l->t_ns = 0; }
    l->used = true; l->view = v.view; l->camera = v.camera; l->w = v.w; l->h = v.h; std::memcpy(l->g, g, sizeof g); l->reach = 0;
    // the axes: the middle ray, and what one cell to the right and one down add to it
    const double cy = std::cos(v.yaw), sy = std::sin(v.yaw), cp = std::cos(v.pitch), sp = std::sin(v.pitch), cr = std::cos(v.roll), sr = std::sin(v.roll);
    const double f[3] = {cp * cy, cp * sy, sp}, r0[3] = {sy, -cy, 0}, d0[3] = {sp * cy, sp * sy, -cp};
    for (int i = 0; i < 3; ++i) { l->f[i] = float(f[i]); l->r[i] = float(cr * r0[i] + sr * d0[i]); l->d[i] = float(cr * d0[i] - sr * r0[i]); }
    for (int j = 0; j < v.h; ++j)
        for (int i = 0; i <= v.w; ++i) {
            const meteor::Ray a = meteor::ray(v, i, j + 0.5);
            const float n = std::max(1e-6f, std::hypot(a.x, a.y));
            float* e = l->edge[j * (v.w + 1) + i]; e[0] = a.x / n; e[1] = a.y / n;
        }
    auto ground = [&](double i, double j) {                      // m along the plane; kInf: at or over the horizon
        const meteor::Ray a = meteor::ray(v, i, j);
        return a.z < -1e-3f ? v.cam_z / -a.z * std::hypot(a.x, a.y) : kInf;
    };
    for (int j = 0; j < v.h; ++j)
        for (int i = 0; i < v.w; ++i) {
            Lens::Ray& q = l->ray[j * v.w + i];
            const meteor::Ray a = meteor::ray(v, i + 0.5, j + 0.5);
            q.flat = std::max(1e-6f, std::hypot(a.x, a.y)); q.x = a.x / q.flat; q.y = a.y / q.flat; q.z = a.z;
            const float *e0 = l->edge[j * (v.w + 1) + i], *e1 = e0 + 2;
            const double a1 = std::atan2(e0[1], e0[0]), a0 = a1 - std::fabs(chair::wrap(a1 - std::atan2(e1[1], e1[0])));    // left, right
            q.b0 = int16_t(std::ceil((a0 + 2 * kPi) / (2 * kPi) * kBins - 0.5)); q.b1 = int16_t(std::floor((a1 + 2 * kPi) / (2 * kPi) * kBins - 0.5));
            const float u = ground(i + 0.5, j), n = ground(i + 0.5, j + 1);
            q.near = std::min(u, n); q.deep = std::max(u, n) >= kInf ? kInf : std::fabs(u - n);
            if (q.deep <= s_.ground_deep) l->reach = std::max(l->reach, std::min(q.near + q.deep, meteor::kFarM));
        }
    return *l;
}

void GroundMap::scroll(double x, double y) {
    Work& w = *w_;
    const int cx = cell_of(x), cy = cell_of(y), dx = cx - w.cx, dy = cy - w.cy;
    if (!dx && !dy) return;
    if (std::abs(dx) >= kRing || std::abs(dy) >= kRing) std::memset(w.ring, 0, sizeof w.ring);
    else {                                                       // what comes in was never seen
        for (int k = 0; k < std::abs(dy); ++k)
            std::memset(&w.ring[wrap(dy > 0 ? w.cy + kHalf + k : w.cy - kHalf - 1 - k) * kRing], 0, kRing * sizeof(Cell));
        for (int k = 0; k < std::abs(dx); ++k) {
            const int c = wrap(dx > 0 ? w.cx + kHalf + k : w.cx - kHalf - 1 - k);
            for (int j = 0; j < kRing; ++j) w.ring[j * kRing + c] = Cell{};
        }
    }
    w.cx = cx; w.cy = cy;
}

// The chair stands on it: that is ground, whatever it was taken for. A thing seen there just now stays, as with ground that is seen.
void GroundMap::stand(const chair::PoseAt& p) {
    if (p.t_ns < t0_ns_) return;
    const uint32_t now = uint32_t((p.t_ns - t0_ns_) / 1000000) + 1;
    const double c = std::cos(p.p.heading), s = std::sin(p.p.heading), far = std::hypot(chair::num::hull_front, chair::num::hull_side);
    for (int gy = cell_of(p.p.y - far); gy <= cell_of(p.p.y + far); ++gy)
        for (int gx = cell_of(p.p.x - far); gx <= cell_of(p.p.x + far); ++gx) {
            const double dx = gx * double(kRes) - p.p.x, dy = gy * double(kRes) - p.p.y, bx = c * dx + s * dy, by = -s * dx + c * dy;
            if (bx < -chair::num::hull_rear || bx > chair::num::hull_front || std::fabs(by) > chair::num::hull_side) continue;
            Cell* m = w_->cell(gx, gy);
            if (!m || m->ground_ms > now) continue;
            if (!m->ground_ms || m->by != kSeen) { m->cls = uint8_t(Cls::floor); if (!m->ground_ms || m->by == kDoubt) m->use = uint8_t(Use::sidewalk); m->by = kStood; }
            m->ground_ms = now; m->drove = m->open = 1;
            if (m->thing && now > m->thing_ms + s_.hold_ms) { m->thing = 0; m->thing_ms = 0; }
        }
}

// What a cell is at `now`, for the readers and for a person's word alike.
template <class C> GroundMap::What GroundMap::what(const C& m, uint32_t now) const {
    auto old = [&](uint32_t ms) { return now > ms && now - ms > 50u * (kNever - 1); };
    const bool over = m.brief && now > m.thing_ms + s_.brief_ms;         // the ground is what it was: one look that could not be right says nothing
    if (m.thing && !over && !(m.thing == uint8_t(Cls::person) && now > m.thing_ms + s_.person_ms))
        return old(m.thing_ms) ? What::unseen : m.thing == uint8_t(Cls::person) ? What::person : What::thing;
    if (m.thing && !over && m.ground_ms <= m.thing_ms) return What::unseen;       // somebody stood here, and nobody has looked at the ground since
    if (!m.ground_ms || old(m.ground_ms)) return What::unseen;
    return m.by == kDoubt ? What::thing : What::ground;
}

int GroundMap::vouch(const chair::PoseAt& p, uint64_t t, const chair::Tracks* people, Left* left) {
    Left none; Left& l = left ? *left : none; l = {};
    const uint64_t apart = t > p.t_ns ? t - p.t_ns : p.t_ns - t;
    if (!t_ns_ || !looked_ || !t || !p.t_ns || p.epoch != epoch_ || t < t0_ns_ || double(apart) > chair::num::pose_age_max * 1e9 ||
        double(t > t_ns_ ? t - t_ns_ : t_ns_ - t) > 1e9 || !(std::fabs(p.p.x) < 1e6 && std::fabs(p.p.y) < 1e6 && std::isfinite(p.p.heading))) return -1;
    Work& w = *w_;
    const uint32_t now = uint32_t((t - t0_ns_) / 1000000) + 1;
    const double c = std::cos(p.p.heading), s = std::sin(p.p.heading), far = std::hypot(chair::num::hull_front, chair::num::hull_side) + s_.blind;
    auto tracked = [&](double x, double y) {
        if (!people || !people->t_ns || people->epoch != epoch_) return false;
        for (uint32_t i = 0; i < people->n && i < people->t.size(); ++i) { const auto& a = people->t[i]; if (std::hypot(a.x - x, a.y - y) < double(a.radius) + 0.5 * kRes) return true; }
        return false;
    };
    int given = 0;
    for (int gy = cell_of(p.p.y - far); gy <= cell_of(p.p.y + far); ++gy)
        for (int gx = cell_of(p.p.x - far); gx <= cell_of(p.p.x + far); ++gx) {
            const double x = gx * double(kRes), y = gy * double(kRes), dx = x - p.p.x, dy = y - p.p.y, bx = c * dx + s * dy, by = -s * dx + c * dy;
            if (std::hypot(std::max({-chair::num::hull_rear - bx, 0., bx - chair::num::hull_front}), std::max(0., std::fabs(by) - chair::num::hull_side)) > s_.blind) continue;
            Cell* m = w.cell(gx, gy);
            if (!m) continue;
            const What is = what(*m, now);
            const bool thing = m->thing && m->thing != uint8_t(Cls::person);
            if (is == What::ground) {
                if (!visible(float(bx), float(by)) && m->ground_ms < now) { m->ground_ms = now; m->by = kWord; m->thing = 0; m->thing_ms = 0; m->open = 1; ++l.renewed; }
            } else if (m->by == kDoubt || (thing && on_ground(m->thing))) ++l.drop;      // also one that has grown too old for view()
            else if (thing) ++l.thing;
            else if (is == What::person || tracked(x, y)) ++l.person;
            else if (visible(float(bx), float(by))) ++l.lens;
            else { const bool drove = m->drove; *m = Cell{}; m->ground_ms = now; m->cls = uint8_t(Cls::floor); m->use = uint8_t(Use::sidewalk); m->by = kWord; m->open = 1; m->drove = drove; ++given; }
        }
    w.drawn = false;
    return given;
}

int GroundMap::passed(const chair::Tracks& tr) {
    if (!looked_ || !tr.t_ns || tr.epoch != epoch_ || tr.t_ns < t0_ns_) return 0;
    constexpr int kNear = 20;                                    // cells: as far as the blind ring and a step more
    constexpr uint32_t kBack = 1500;                             // ms: so far back a walker's way is known by his speed
    constexpr double kWalks = 0.4;                               // m/s: slower is standing
    Work& w = *w_;
    const uint32_t now = uint32_t((tr.t_ns - t0_ns_) / 1000000) + 1;
    const uint32_t n = std::min<uint32_t>(tr.n, uint32_t(tr.t.size()));
    const int cx = cell_of(pose_.x), cy = cell_of(pose_.y);
    auto his = [](const Cell& m) { return m.thing == uint8_t(Cls::person) || m.thing == uint8_t(Cls::other_obstacle); };
    // who stood on a cell when it was marked last; how he moved
    for (int gy = cy - kNear; gy <= cy + kNear; ++gy)
        for (int gx = cx - kNear; gx <= cx + kNear; ++gx) {
            Cell* m = w.cell(gx, gy);
            if (!m || !his(*m) || m->marks == m->asked) continue;
            const double x = gx * double(kRes), y = gy * double(kRes), dt = (double(now) - double(m->thing_ms)) * 1e-3;
            bool covered = false, walks = false, away = false;
            for (uint32_t i = 0; i < n; ++i) {
                const chair::Track& a = tr.t[i];
                if (a.kind != chair::TrackKind::person) continue;
                const double px = a.x - a.vx * dt - x, py = a.y - a.vy * dt - y, err = std::min(0.15, std::sqrt(double(std::max({0.f, a.p_xx, a.p_yy}))));
                if (std::hypot(px, py) > double(a.radius) + 0.1 + err) continue;
                const bool on = std::hypot(a.vx, a.vy) >= kWalks;
                away = (covered ? away : true) && px * a.vx + py * a.vy > 0; walks |= on; covered = true;
                if (!on) { walks = false; break; }
            }
            const bool man = m->thing == uint8_t(Cls::person);     // its own class is witness enough that it was somebody; only a stop counts
            if ((man ? covered && !walks : !covered || !walks) || (!man && uint8_t(m->marks - m->asked) > 1) || dt > 0.5) m->stays = true;      // also a look nobody asked about
            if (away && m->away < 3) ++m->away;
            m->asked = m->marks;
        }
    int given = 0;
    for (int gy = cy - kNear; gy <= cy + kNear; ++gy)
        for (int gx = cx - kNear; gx <= cx + kNear; ++gx) {
            Cell* m = w.cell(gx, gy);
            if (!m || !his(*m) || m->stays || m->brief || !m->ground_ms || m->by == kDoubt || now > m->thing_ms + kBack) continue;
            const bool man = m->thing == uint8_t(Cls::person);
            if (now <= m->thing_ms + (man ? s_.person_ms : s_.hold_ms) || (!man && m->away > 1)) continue;
            const double x = gx * double(kRes), y = gy * double(kRes), dt = (now - m->thing_ms) * 1e-3;
            bool left = false, here = false;
            for (uint32_t i = 0; i < n; ++i) {
                const chair::Track& a = tr.t[i];
                const double far = std::hypot(a.x - x, a.y - y), then = std::hypot(a.x - a.vx * dt - x, a.y - a.vy * dt - y);
                here |= far < double(a.radius) + 0.5 * kRes;
                left |= a.kind == chair::TrackKind::person && a.seen_ns > t0_ns_ && uint32_t((a.seen_ns - t0_ns_) / 1000000) > m->thing_ms + 50 && then < double(a.radius) + 0.3 && far > double(a.radius) + 0.2;
            }
            for (int b = -1; b <= 1; ++b)
                for (int a = -1; a <= 1; ++a) { const Cell* q = w.cell(gx + a, gy + b); here |= q && q->thing && q->thing != uint8_t(Cls::person) && (q->stays || q->away > 1 || !his(*q)); }
            if (left && !here) { m->thing = 0; m->thing_ms = 0; ++given; }
        }
    if (given) w.drawn = false;
    return given;
}

bool GroundMap::refer(const chair::PoseAt& p, const PoseHistory& h) {
    if (std::fabs(p.p.x) > 1e6 || std::fabs(p.p.y) > 1e6) return false;
    if (t_ns_) way_ += std::hypot(p.p.x - pose_.x, p.p.y - pose_.y);
    t_ns_ = p.t_ns; pose_ = p.p; scroll(p.p.x, p.p.y); w_->drawn = false;
    // where the chair was since the last time: only as far as poses were measured, a place that is only expected was not stood on
    chair::PoseAt last;
    const uint64_t to = h.newest(last) ? std::min(p.t_ns, last.t_ns) : 0;
    if (looked_ && to >= t0_ns_ && to > stood_ns_) {
        const uint64_t from = stood_ns_ && to - stood_ns_ < 1000000000ull ? stood_ns_ : to;
        chair::PoseAt q;
        for (uint64_t n = (to - from) / 20000000ull + 1, i = from == to ? n : 1; i <= n; ++i)
            if (h.at(from + (to - from) * i / n, q) && q.epoch == p.epoch) stand(q);
        stood_ns_ = to;
    }
    return true;
}

bool GroundMap::settle(uint64_t t, const PoseHistory& h) {
    chair::PoseAt p;
    if (t < t_ns_ || !h.at(t, p)) return false;
    if (!t_ns_) { epoch_ = p.epoch; t0_ns_ = t > 5000000000ull ? t - 5000000000ull : 1; }
    else if (p.epoch != epoch_) { clear(); return false; }            // what is held lies in a frame that is no more
    return refer(p, h);
}

// Is this place on the floor in some lens's picture?
bool GroundMap::visible(float bx, float by) const {
    for (const Lens& q : w_->lens) {
        if (!q.used) continue;
        const float d[3] = {bx - q.g[0], by - q.g[1], -q.g[2]};
        auto dot = [&](const float* a) { return a[0] * d[0] + a[1] * d[1] + a[2] * d[2]; };
        const float z = dot(q.f);
        if (z < 0.05f) continue;
        const float u = q.g[6] * dot(q.r) / z + q.g[8], v = q.g[7] * dot(q.d) / z + q.g[9];
        if (u >= 0 && v >= 0 && u < q.w && v < q.h) return true;
    }
    return false;
}

// What belongs together in the picture. A patch of other_obstacle that touches a person and reaches no lower than his feet is a part of him; then the foot of
// everything: the lowest cell of its class under it.
void GroundMap::patches(const NetView& v, const Lens& l) {
    Work& w = *w_;
    const int W = v.w, H = v.h, n = W * H;
    std::memcpy(w.cls, v.cls, size_t(n));
    std::memset(w.patch, 0, sizeof w.patch);
    // a patch: all cells of one class that touch, also at a corner. g: each of them, and each neighbour that is none
    auto fill = [&](int from, uint16_t name, auto&& g) {
        int top = 0; w.stack[top++] = uint16_t(from); w.patch[from] = name;
        while (top) {
            const int k = w.stack[--top], x = k % W, y = k / W; g(k, true);
            for (int b = -1; b <= 1; ++b)
                for (int a = -1; a <= 1; ++a) {
                    if (x + a < 0 || x + a >= W || y + b < 0 || y + b >= H) continue;
                    const int o = k + b * W + a;
                    if (v.cls[o] != v.cls[from]) g(o, false); else if (!w.patch[o]) { w.patch[o] = name; w.stack[top++] = uint16_t(o); }
                }
        }
    };
    constexpr uint8_t kMan = uint8_t(Cls::person), kThing = uint8_t(Cls::other_obstacle);
    uint16_t name = 0;
    for (int k = 0; k < n; ++k) if (v.cls[k] == kMan && !w.patch[k]) { int low = 0; ++name; fill(k, name, [&](int o, bool in) { if (in) low = std::max(low, o / W); }); w.low[name] = uint8_t(low); }
    for (int k = 0; k < n; ++k) {
        if (v.cls[k] != kThing || w.patch[k]) continue;
        int low = 0, feet = -1, who = 0; ++name;
        fill(k, name, [&](int o, bool in) { if (in) low = std::max(low, o / W); else if (v.cls[o] == kMan && int(w.low[w.patch[o]]) > feet) { feet = w.low[w.patch[o]]; who = o; } });
        w.low[name] = uint8_t(low); w.part[name] = uint16_t(feet >= low ? who + 1 : 0);
    }
    for (int k = 0; k < n; ++k) if (v.cls[k] == kThing && w.part[w.patch[k]]) w.cls[k] = kMan;
    for (int j = H - 1; j >= 0; --j)
        for (int i = 0; i < W; ++i) {
            const int k = j * W + i, below = k + W;
            if (j + 1 < H && w.cls[below] == w.cls[k]) { w.foot[k] = w.foot[below]; w.rim[k] = w.rim[below]; w.stack[k] = w.stack[below]; continue; }
            w.rim[k] = j + 1 == H || (!v.cls[below] && !v.cls_conf[below]);      // below it the lens shows nothing
            w.foot[k] = w.rim[k] ? l.ray[k].near : l.ray[k].near + l.ray[k].deep; w.stack[k] = uint16_t(k);
        }
}

GroundMap::Added GroundMap::add(const NetView& v, const PoseHistory& h) {
    if (!v.ok() || v.w > kW || v.h > kH || v.cam_z > 5 || std::fabs(v.cam_x) > 5 || std::fabs(v.cam_y) > 5) return Added::bad_view;
    chair::PoseAt p;
    if (!h.at(v.t_ns, p)) return Added::no_pose;
    if (t_ns_ && p.epoch != epoch_) clear();
    Work& w = *w_;
    Lens& l = lens(v);
    if (v.t_ns <= l.t_ns) return Added::not_newer;
    if (t_ns_ && v.t_ns < t0_ns_) return Added::no_pose;
    if (!t_ns_ || v.t_ns - t0_ns_ > 1000000000ull * 86400 * 20) {      // the cells' 32-bit milliseconds: start anew before they wrap
        clear(); epoch_ = p.epoch; t0_ns_ = v.t_ns > 5000000000ull ? v.t_ns - 5000000000ull : 1;
    }
    looked_ = true;
    if (v.t_ns >= t_ns_ && !refer(p, h)) return Added::no_pose;
    l.t_ns = v.t_ns; sim_truth_ |= v.sim_truth; w.drawn = false;
    const uint32_t now = uint32_t((v.t_ns - t0_ns_) / 1000000) + 1;
    const int W = v.w, H = v.h; const bool straight = v.view < s_.straight;

    patches(v, l);
    // ---- what each network cell is, and where the things stand
    for (int j = H - 1; j >= 0; --j)
        for (int i = 0; i < W; ++i) {
            const int k = j * W + i;
            const Lens::Ray& q = l.ray[k];
            Kind a = kind(w.cls[k]);
            w.at[k] = 0; w.odd[k] = false; w.limit[k] = kInf;
            // a person's misread part stands where he stands, not at a distance of its own
            const int from = w.cls[k] != v.cls[k] && w.part[w.patch[k]] ? w.part[w.patch[k]] - 1 : k;
            const float dist = v.dist_m[from] >= meteor::kFarM || from == k ? v.dist_m[from] : v.dist_m[from] * l.ray[from].flat / q.flat;
            const bool has = v.dist_conf[from] >= s_.dist_conf && std::isfinite(dist) && dist > 0;
            if (a == Kind::ground) {
                // where it lies says the ray alone: the network's distance is no witness for ground, neither for its place nor against it
                if (v.cls_conf[k] < s_.ground_conf || q.deep > s_.ground_deep) a = Kind::nothing;
            } else if (a != Kind::nothing) {
                float r = 0, z = 0;
                if (has) {
                    if (dist < meteor::kFarM) {
                        z = v.cam_z + dist * q.z; r = dist * q.flat;
                        if (z < 0) r = std::min(r, v.cam_z / -q.z * q.flat);     // under the ground: it ends where the ray meets it
                    }
                } else {                                         // no distance: where it meets the ground, under it in the picture
                    const int below = k + W;
                    if (j + 1 < H && w.kind[below] == a && w.cls[below] == w.cls[k] && w.at[below] > 0) r = w.at[below];
                    else if (q.near < meteor::kFarM) r = q.near;
                }
                if (!on_ground(w.cls[k])) {
                    // Whatever stands on the floor or hangs over it is no farther than where its lowest cell meets the floor. The nearer of both counts.
                    // Runs off the lower rim: the foot is nearer than the floor at the rim, and how far a person is there, the network does not know
                    const float foot = w.foot[k];
                    if (w.rim[k] && a == Kind::person && v.dist_conf[from] <= kRunsOff) r = foot;
                    else if (foot < meteor::kFarM && (r <= 0 || foot < r)) r = foot;
                    else if (r > 0 && !w.rim[k] && a == Kind::hazard && r < l.ray[w.stack[k]].near - kRes) w.odd[k] = !visible(v.cam_x + r * q.x, v.cam_y + r * q.y);
                    if (r > 0) z = v.cam_z + r / q.flat * q.z;
                }
                if (z > s_.top) a = Kind::nothing;               // the chair passes under it
                else w.at[k] = r;
                if (v.cls_conf[k] < s_.thing_conf && a != Kind::nothing) { w.limit[k] = w.at[k]; w.at[k] = 0; a = Kind::nothing; }
            }
            w.kind[k] = a;
        }

    // ---- from the top down: ground under a table's edge or beside a wall's foot is free only up to the thing itself
    std::fill(w.nearest, w.nearest + kBins, kInf);
    auto bins = [&](const Lens::Ray& q, auto&& f) { for (int b = q.b0; b <= q.b1; ++b) f(w.nearest[b % kBins]); };
    for (int j = 0; j < H; ++j)
        for (int i = 0; i < W; ++i) {
            const int k = j * W + i;
            const Lens::Ray& q = l.ray[k];
            if (w.kind[k] == Kind::ground) bins(q, [&](float& n) { w.limit[k] = std::min(w.limit[k], n); });
            else {
                const float r = w.kind[k] == Kind::nothing ? w.limit[k] : w.at[k];
                if (r > 0 && r < kInf) bins(q, [&](float& n) { n = std::min(n, r); });
            }
        }

    const double c = std::cos(p.p.heading), s = std::sin(p.p.heading);
    const double ox = p.p.x + c * v.cam_x - s * v.cam_y, oy = p.p.y + s * v.cam_x + c * v.cam_y;      // the lens in odom

    // ---- ground: every map cell looks itself up in the picture, so there are no gaps and nothing hidden is written
    {
        const float fx = float(c * l.f[0] - s * l.f[1]), fy = float(s * l.f[0] + c * l.f[1]);
        const float rx = float(c * l.r[0] - s * l.r[1]), ry = float(s * l.r[0] + c * l.r[1]);
        const float dx = float(c * l.d[0] - s * l.d[1]), dy = float(s * l.d[0] + c * l.d[1]);
        const float fz = -v.cam_z * l.f[2], rz = -v.cam_z * l.r[2], dz = -v.cam_z * l.d[2];
        const int gy0 = cell_of(oy - l.reach), gy1 = cell_of(oy + l.reach);
        const float reach2 = l.reach * l.reach;
        for (int gy = std::max(gy0, w.cy - kHalf); gy <= std::min(gy1, w.cy + kHalf - 1); ++gy) {
            Cell* row = &w.ring[wrap(gy) * kRing];
            const float py = float(gy * double(kRes) - oy);
            // the part of the row that lies before the lens and within its reach
            float a = -std::sqrt(std::max(0.f, reach2 - py * py)), b = -a;
            const float z0 = fy * py + fz - 0.05f;
            if (fx > 1e-6f) a = std::max(a, -z0 / fx); else if (fx < -1e-6f) b = std::min(b, -z0 / fx); else if (z0 < 0) continue;
            const int ga = std::max(int(std::ceil((a + ox) / kRes)), w.cx - kHalf), gb = std::min(int(std::floor((b + ox) / kRes)), w.cx + kHalf - 1);
            for (int gx = ga; gx <= gb; ++gx) {
                const float px = float(gx * double(kRes) - ox);
                const float zi = 1.0f / (fx * px + fy * py + fz);
                const float uu = v.fx * (rx * px + ry * py + rz) * zi + v.cx, vv = v.fy * (dx * px + dy * py + dz) * zi + v.cy;
                if (!(uu >= 0 && vv >= 0 && uu < W && vv < H)) continue;
                const int i = int(uu), j = int(vv), k = j * W + i;
                Cell& m = row[wrap(gx)];
                if (w.kind[k] == Kind::hazard && on_ground(v.cls[k]) && (m.ground_ms < now || m.by == kWord)) {
                    // a kerb or a drop is somewhere in this piece of ground: what is not marked below is not known
                    const float q2 = px * px + py * py, e = l.ray[k].deep;
                    if (e < s_.ground_deep && w.at[k] > 0 && q2 > (w.at[k] - e) * std::fabs(w.at[k] - e) && q2 < (w.at[k] + e) * (w.at[k] + e)) {
                        // close by the piece is no larger than a cell and carries what was seen; farther away only the line below does
                        const bool small = e <= s_.border_deep;
                        m.ground_ms = small ? now : 0; if (small) { m.cls = v.cls[k]; m.use = 0; }
                        m.by = kDoubt; m.looks = 0; m.open = m.begun = 0;
                    }
                    continue;
                }
                // now somebody looks: what is seen counts, and no longer the word. A lens that is unsure has seen nothing
                bool said = false;                               // a person called it sidewalk; the first look that says the same need not wait for a second
                if (m.by == kWord && w.kind[k] != Kind::nothing) { m.ground_ms = 0; m.by = kSeen; m.looks = 0; said = m.open; m.open = m.begun = 0; }
                if (w.kind[k] != Kind::ground || now < m.ground_ms) continue;
                const float lim = w.limit[k];
                if (lim < kInf && std::sqrt(px * px + py * py) > lim - 0.5f * kRes) continue;
                uint8_t use = v.use_conf[k] >= s_.use_conf ? v.use[k] : 0;
                if (l.ray[k].deep > s_.border_deep) {            // coarse: between two rows it is only what both say
                    const int o = vv - float(j) < 0.5f ? j - 1 : j + 1;
                    if (o >= 0 && o < H) {
                        const int n = o * W + i;
                        if (w.kind[n] == Kind::nothing) continue;
                        if (w.kind[n] == Kind::ground && v.use[n] != v.use[k]) use = 0;
                    }
                }
                if (use > uint8_t(Use::bike_lane_green)) use = uint8_t(Use::other_ground);
                if (!m.ground_ms || now - m.ground_ms > 50u * (kNever - 1)) { m.looks = 0; m.open = m.begun = 0; m.other = 0; m.use = 0; }       // forgotten
                m.open |= said;
                // a view to the side closes, it never opens: what it calls sidewalk stays what it was, also a place of which one straight look has said so and the
                // second is still to come: that it agrees is no reason to begin anew
                if (!straight && use == uint8_t(Use::sidewalk) && !m.open) use = m.looks ? m.use : 0;
                if (use == m.use) { if (m.looks < 2) ++m.looks; }
                else if (m.by == kSeen && m.looks >= 2 && now - m.ground_ms <= s_.use_ms && !(m.other == use + 1 && uint16_t(now - m.other_ms) <= s_.use_ms)) {
                    m.other = uint8_t(use + 1); m.other_ms = uint16_t(now);      // one look against several: remembered, not yet believed
                } else { m.looks = m.other == use + 1 ? 2 : 1; m.use = use; m.other = 0; }
                if (m.use != uint8_t(Use::sidewalk)) m.open = m.begun = 0;
                else if (!m.open && straight && use == m.use) {
                    const uint8_t at = uint8_t(int64_t(way_ * 20));
                    if (!m.begun) { m.begun = 1; m.way = at; m.walk_ms = uint16_t(now); }
                    m.open = uint16_t(now - m.walk_ms) >= s_.open_ms || float(uint8_t(at - m.way)) * 0.05f >= std::max(s_.open_m, 1e-6f);
                }
                m.ground_ms = now; m.cls = v.cls[k]; m.by = kSeen;
                if (m.thing && m.hangs) {                        // the floor under a branch is no witness against it, once it is over the picture
                    const float up = 0.02f * m.hangs - v.cam_z, zz = fx * px + fy * py + up * l.f[2];
                    if (zz < 0.05f || v.fy * (dx * px + dy * py + up * l.d[2]) / zz + v.cy < 0.5f) continue;
                }
                if (m.thing && now > m.thing_ms + s_.hold_ms) { m.thing = 0; m.thing_ms = 0; }
            }
        }
    }

    // ---- things: from a cell's left edge to its right edge at its distance, joined with its neighbour's when they belong together
    uint8_t high = 0;                                            // of the cell that is marked just now: see Cell::hangs
    auto hang = [&](Cell* m) { m->hangs = m->thing_ms == now && m->thing ? std::min(m->hangs, high) : high; };
    auto mark = [&](double x, double y, uint8_t cls, bool odd) {
        Cell* m = w.cell(cell_of(x), cell_of(y));
        if (!m || now < m->thing_ms || (m->ground_ms > now + s_.hold_ms && m->by != kWord)) return;       // something later is known already
        if (cls == uint8_t(Cls::person) && m->thing && m->thing != cls) return;          // who steps on a thing does not take it away
        const uint32_t since = now - std::min(now, m->thing_ms);
        if (odd) {
            const bool real = m->thing && !m->brief && since <= 50u * (kNever - 1);
            if (real) { hang(m); if (m->thing_ms != now) ++m->marks; m->thing_ms = now; return; }         // known already, or somebody is there: it stays what it was
            // the first look at it here or close by, if that was no longer than a second ago
            uint16_t first = uint16_t(now);
            const int n = int(s_.again_m / kRes + 0.5f);
            for (int b = -n; b <= n; ++b)
                for (int a = -n; a <= n; ++a) {
                    const Cell* o = w.cell(cell_of(x) + a, cell_of(y) + b);
                    if (o && o->thing && o->brief && now - std::min(now, o->thing_ms) <= 1000 && uint16_t(now - o->first_ms) > uint16_t(now - first)) first = o->first_ms;
                }
            if (m->thing != cls) { m->marks = m->asked = 0; m->away = 0; m->stays = false; m->thing_ms = 0; }
            hang(m); if (m->thing_ms != now) ++m->marks;
            m->thing = cls; m->thing_ms = now; m->first_ms = first; m->brief = uint16_t(now - first) < s_.again_ms;
            return;
        }
        m->brief = 0;
        if (m->thing != cls) { m->marks = m->asked = 0; m->away = 0; m->stays = false; m->thing_ms = 0; }
        hang(m); if (m->thing_ms != now) ++m->marks;
        m->thing = cls; m->thing_ms = now;
    };
    struct Pt { float x, y; };
    auto line = [&](Pt a, Pt b, uint8_t cls, bool odd) {
        const float len = std::hypot(b.x - a.x, b.y - a.y);
        const int n = std::max(1, int(std::ceil(len / (0.5f * kRes))));
        for (int q = 0; q < n; ++q) {
            const float t = (float(q) + 0.5f) / float(n), x = a.x + t * (b.x - a.x), y = a.y + t * (b.y - a.y);
            mark(ox + c * x - s * y, oy + s * x + c * y, cls, odd);
        }
    };
    for (int j = 0; j < H; ++j)
        for (int i = 0; i < W; ++i) {
            const int k = j * W + i;
            if (w.kind[k] != Kind::hazard && w.kind[k] != Kind::person) continue;
            const float r = w.at[k];
            if (!(r > 0) || r >= meteor::kFarM) continue;
            auto same = [&](int o) { return w.kind[o] == w.kind[k] && w.cls[o] == w.cls[k] && w.odd[o] == w.odd[k] && w.at[o] > 0 && std::fabs(w.at[o] - r) <= s_.join; };
            const bool left = i > 0 && same(k - 1), right = i + 1 < W && same(k + 1);
            // the row above said the very same: nothing new
            if (j > 0) { const int o = k - W; if (same(o) && std::fabs(w.at[o] - r) < 0.02f && (i == 0 || w.at[o - 1] == w.at[k - 1]) && (i + 1 == W || w.at[o + 1] == w.at[k + 1])) continue; }
            const Lens::Ray& q = l.ray[k];
            const float *e0 = l.edge[j * (W + 1) + i], *e1 = e0 + 2;
            const bool man = w.kind[k] == Kind::person;
            const Lens::Ray& under = l.ray[w.stack[k]];
            const float h = man || on_ground(w.cls[k]) || w.rim[k] ? 0 : v.cam_z + r / under.flat * under.z;
            high = h > 0.15f ? uint8_t(std::min(255.f, h * 50)) : 0;
            for (int deep = 0; deep < (man ? 4 : 1); ++deep) {   // a person is not a sheet: 0.3 m deep
                const float rr = r + 0.1f * float(deep);
                const Pt mid{rr * q.x, rr * q.y};
                if (left) { const float ro = w.at[k - 1] + 0.1f * float(deep); const Lens::Ray& o = l.ray[k - 1]; line({ro * o.x, ro * o.y}, mid, w.cls[k], w.odd[k]); }
                else line({rr * e0[0], rr * e0[1]}, mid, w.cls[k], w.odd[k]);
                if (!right) line(mid, {rr * e1[0], rr * e1[1]}, w.cls[k], w.odd[k]);
            }
        }
    return Added::taken;
}

// Closes the gaps of marked drops, and takes the name `sidewalk` from what is not joined to the chair's own ground: the network sees
// sidewalks on roads, sure of itself and in large patches. Joined: a way of sidewalk cells from ground the chair stands or stood on,
// nowhere narrower than the driving box.
void GroundMap::join() const {
    Work& w = *w_;
    constexpr int N = int(kN), n = N * N;
    uint8_t *cls = w.out, *use = cls + n, *age = use + n, *f = w.flag, *far = w.far;
    auto drop = [&](int i) { return age[i] != kNever && on_ground(cls[i]); };
    {   // from each cell of a drop to the others up to `gap` away: what lies between is drop too. Marked apart, so that it does not grow
        int found = 0; uint16_t* q = w.queue;
        for (int i = 0; i < n; ++i) if (drop(i)) q[found++] = uint16_t(i);
        for (int k = 0; k < found; ++k) {
            const int i = q[k], x = i % N, y = i / N;
            for (int b = 0; b <= s_.gap; ++b)
                for (int a = b ? -s_.gap : 1; a <= s_.gap; ++a) {
                    const int m = std::max(std::abs(a), b);
                    if (m < 2 || a * a + b * b > s_.gap * s_.gap || x + a < 0 || x + a >= N || y + b >= N || !drop(i + b * N + a) || (f[i + b * N + a] & Work::kCore)) continue;
                    for (int t = 1; t < m; ++t) {
                        const int o = (y + int(std::lround(double(b) * t / m))) * N + x + int(std::lround(double(a) * t / m));
                        if (drop(o) || (f[o] & Work::kDrove) || kind(cls[o]) == Kind::hazard || kind(cls[o]) == Kind::person) continue;
                        cls[o] = cls[i]; age[o] = age[i]; f[o] = Work::kCore;       // kCore for now: filled
                    }
                }
        }
        for (int i = 0; i < n; ++i) if (f[i] & Work::kCore) f[i] = 0;
    }
    if (!s_.joined) return;
    // a single cell that is not known among ways is a way for this purpose; a kerb, a road or a thing is not
    for (int y = 1; y < N - 1; ++y)
        for (int x = 1; x < N - 1; ++x) {
            const int i = y * N + x;
            if ((f[i] & Work::kWalk) || !(age[i] == kNever || (kind(cls[i]) == Kind::ground && !use[i]))) continue;
            int k = 0; for (int o : {-N - 1, -N, -N + 1, -1, 1, N - 1, N, N + 1}) k += (f[i + o] & Work::kWalk) != 0;
            if (k >= 7) f[i] |= Work::kCore;                     // marked apart again
        }
    for (int i = 0; i < n; ++i) if (f[i] & Work::kCore) f[i] = uint8_t((f[i] & ~Work::kCore) | Work::kWalk);
    // how far from what is no way, in thirds of a cell, 3 along and 4 across. Over the map's rim nothing is known to be in the way
    const int most = 3 * (s_.neck + 2);
    for (int i = 0; i < n; ++i) far[i] = (f[i] & (Work::kWalk | Work::kDrove)) ? uint8_t(most) : 0;
    auto take = [&](int i, int o, int d) { if (far[o] + d < far[i]) far[i] = uint8_t(far[o] + d); };
    for (int y = 0; y < N; ++y) for (int x = 0; x < N; ++x) { const int i = y * N + x; if (!far[i]) continue; if (x) take(i, i - 1, 3); if (y) { take(i, i - N, 3); if (x) take(i, i - N - 1, 4); if (x + 1 < N) take(i, i - N + 1, 4); } }
    for (int y = N - 1; y >= 0; --y) for (int x = N - 1; x >= 0; --x) { const int i = y * N + x; if (!far[i]) continue; if (x + 1 < N) take(i, i + 1, 3); if (y + 1 < N) { take(i, i + N, 3); if (x + 1 < N) take(i, i + N + 1, 4); if (x) take(i, i + N - 1, 4); } }
    // the flood: through the middle of ways, from the chair's own ground
    int head = 0, tail = 0; uint16_t* q = w.queue;
    for (int i = 0; i < n; ++i) if (f[i] & Work::kDrove) { f[i] |= Work::kJoined; q[tail++] = uint16_t(i); }
    auto round = [&](int i, auto&& g) { const int x = i % N, y = i / N; for (int b = -1; b <= 1; ++b) for (int a = -1; a <= 1; ++a) if ((a || b) && x + a >= 0 && x + a < N && y + b >= 0 && y + b < N) g(i + b * N + a); };
    while (head < tail) round(q[head++], [&](int o) { if (!(f[o] & Work::kJoined) && (f[o] & Work::kWalk) && far[o] >= 3 * s_.neck) { f[o] |= Work::kJoined; q[tail++] = uint16_t(o); } });
    // and from there to the edges of the way
    for (int step = 0, from = 0; step < s_.neck; ++step) { const int to = tail; for (; from < to; ++from) round(q[from], [&](int o) { if (!(f[o] & Work::kJoined) && (f[o] & Work::kWalk)) { f[o] |= Work::kJoined; q[tail++] = uint16_t(o); } }); }
    for (int i = 0; i < n; ++i) if (use[i] == uint8_t(Use::sidewalk) && !(f[i] & Work::kJoined)) use[i] = 0;
}

const uint8_t* GroundMap::cells() const {
    Work& w = *w_;
    if (w.drawn) return w.out;
    constexpr size_t n = size_t(kN) * kN;
    uint8_t *cls = w.out, *use = cls + n, *age = use + n;
    const uint32_t now = t_ns_ ? uint32_t((t_ns_ - t0_ns_) / 1000000) + 1 : 0;
    auto steps = [&](uint32_t ms) { const uint32_t a = (now - std::min(now, ms) + 49) / 50; return uint8_t(std::min<uint32_t>(a, kNever)); };
    auto put = [&](const Cell& m, size_t i) {
        cls[i] = use[i] = 0; age[i] = kNever; w.flag[i] = 0;
        if (!now) return;
        const What is = what(m, now);
        // a way, also where somebody stands or just stood: he goes, the sidewalk stays
        if (m.open && m.ground_ms && m.by != kDoubt && now - std::min(now, m.ground_ms) <= 50u * (kNever - 1) && is != What::thing && m.use == uint8_t(Use::sidewalk) &&
            (!m.thing || m.brief || m.thing == uint8_t(Cls::person))) w.flag[i] = Work::kWalk;
        if (m.drove) w.flag[i] |= Work::kDrove;
        if (is == What::unseen) return;
        const bool thing = is != What::ground && m.thing;        // without one it is the doubt beside a kerb, and cls says so
        age[i] = std::min(steps(thing ? m.thing_ms : m.ground_ms), uint8_t(kNever - 1)); cls[i] = thing ? m.thing : m.cls; use[i] = m.ground_ms && (m.open || m.use != uint8_t(Use::sidewalk)) ? m.use : 0;
    };
    const double c = std::cos(pose_.heading), s = std::sin(pose_.heading);
    for (uint32_t iy = 0; iy < kN; ++iy) {
        const double by = kFirst + iy * double(kRes);
        double x = (pose_.x + c * kFirst - s * by) / kRes + 0.5 + kRing * 65536.0, y = (pose_.y + s * kFirst + c * by) / kRes + 0.5 + kRing * 65536.0;
        for (uint32_t ix = 0; ix < kN; ++ix, x += c, y += s)
            put(w.ring[(int64_t(y) & (kRing - 1)) * kRing + (int64_t(x) & (kRing - 1))], iy * kN + ix);
    }
    // turning the grid can step over a single cell. Over ground that is nothing, over a post it is not: things once more, forwards
    const int reach = int(std::ceil(-kFirst / kRes * 1.4143)) + 1;
    const double px = pose_.x, py = pose_.y;
    for (int gy = w.cy - reach; gy <= w.cy + reach; ++gy)
        for (int gx = w.cx - reach; gx <= w.cx + reach; ++gx) {
            const Cell& m = w.ring[wrap(gy) * kRing + wrap(gx)];
            if (!m.thing && m.by != kDoubt) continue;
            const double dx = gx * double(kRes) - px, dy = gy * double(kRes) - py;
            const double fx = std::floor((c * dx + s * dy - kFirst) / kRes + 0.5), fy = std::floor((-s * dx + c * dy - kFirst) / kRes + 0.5);
            if (!(fx >= 0 && fy >= 0 && fx < kN && fy < kN)) continue;
            const size_t i = size_t(fy) * kN + size_t(fx);
            const Kind is = kind(cls[i]);
            if (is == Kind::hazard) continue;                    // one is there already
            const uint8_t was[4] = {cls[i], use[i], age[i], w.flag[i]};
            put(m, i);
            if (kind(cls[i]) != Kind::hazard && kind(cls[i]) != Kind::person) { cls[i] = was[0]; use[i] = was[1]; age[i] = was[2]; w.flag[i] = was[3]; }
        }
    if (looked_) join();
    w.drawn = true;
    return w.out;
}

chair::MapView GroundMap::view() const {
    chair::MapView v;
    if (!t_ns_) return v;
    constexpr size_t n = size_t(kN) * kN;
    const uint8_t* p = cells();
    v.t_ns = t_ns_; v.epoch = epoch_; v.pose = pose_; v.res = kRes; v.x0 = v.y0 = kFirst; v.nx = v.ny = kN;
    v.cls = p; v.use = p + n; v.age = p + 2 * n;
    return v;
}

}  // namespace ground
