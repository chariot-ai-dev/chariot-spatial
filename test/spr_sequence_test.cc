// spr_sequence_test — random drives through the integration (terrain/spr_map.hh), against an oracle that shares nothing
// with the memory (HAND-OWNED).
//
// The oracle keeps the frames that were taken: the reported pose, the time and what each input cell said. It asks the
// rule of an area as geometry. The published cell is a polygon in the odometry frame. It is cut along the edges of the
// input cells of every frame, newest first, until each piece has seen ground five times: older things no longer matter.
// Each piece then has a history of its own: hazards, unresolved views and ground, in order. From it follow
//   - whether the cell may be shown clear: only if every piece ends in ground that still counts;
//   - which warning is owed, with which height bands, and the least age it may claim;
//   - which pieces an object's box must hold.
// The other way round: where the last five frames saw nothing but ground, near and wide, the cell must be clear.
//
// The polygons bound what may be shown. A second oracle says it exactly, on fewer cells: it plays the same frames for each
// 2.5 cm part that the published cell reaches, as terrain/README.md writes the rule down, and expects the very class,
// confidence, bands, OBSERVED and AGE: after one, three and five frames of ground, before and after an expiry, and in
// slices of 2.5 and 3 cm. It skips a cell when a part may have left the window, or when an edge falls within 1e-7 cells
// of another one (spr_terrain_rule_test asks those).
//
// The world: hazards of every class, still and moving, as points. The producer shows each input cell by the TRUE pose;
// the map and the oracle get a pose with an error of a centimetre and half a degree. Views are partial, detections are
// missed and invented, some cells are unresolved; bands are arbitrary. Frames are lost, corrupted, come from another
// source or a wrong pose, singly and in runs, and up to three arrive at once. The memory is 4 m wide, so its rim lies in
// the middle of what is seen, or 16 m with everything at the rim, where the input grid ends too. In some runs the chair
// goes a centimetre to and fro over a boundary of the window. In every fifth run the ground has plateaus of 8 to 50 cm.
// Some frames come without the layer POINTS. Periods of 0.05 to 0.5 s.
//
//   spr_sequence_test [sequences [first seed]]     default 24 from 1
#include "test/map_fixture.hh"

#include <algorithm>
#include <array>
#include <cstdlib>
#include <deque>
#include <limits>
#include <map>
#include <random>
#include <set>

using namespace map_fixture;

namespace {

constexpr double PI = 3.14159265358979323846;
int bad_runs = 0;

// ---- the oracle -------------------------------------------------------------

struct P2 { double x, y; };
using Poly = std::vector<P2>;

double area(const Poly& p) {
    double a = 0;
    for (size_t i = 0; i < p.size(); ++i) { const P2 &u = p[i], &v = p[(i + 1) % p.size()]; a += u.x * v.y - v.x * u.y; }
    return std::fabs(a) / 2;
}
// the part of a convex polygon where a x + b y <= c
Poly clip(const Poly& p, double a, double b, double c) {
    Poly o;
    for (size_t i = 0; i < p.size(); ++i) {
        const P2 &u = p[i], &v = p[(i + 1) % p.size()];
        const double du = a * u.x + b * u.y - c, dv = a * v.x + b * v.y - c;
        if (du <= 0) o.push_back(u);
        if ((du < 0 && dv > 0) || (du > 0 && dv < 0)) o.push_back({u.x + (v.x - u.x) * du / (du - dv), u.y + (v.y - u.y) * du / (du - dv)});
    }
    return o;
}
constexpr double SLIVER = 1e-9;             // m2: 10 cm x 10 nm. The memory's own tolerance is 1 nm

// What an input cell says, read from the contract (SPR.md) and terrain/README.md.
enum Said : uint8_t { NIL, GROUND, OPEN, KERB, DROP, STILL, MOVER };
int rank(int s) { return s == KERB ? 2 : s == DROP ? 3 : s >= STILL ? 4 : 0; }
int rank_of_class(int c) { return c == 2 ? 2 : c == 3 ? 3 : c > 4 ? 4 : 0; }
struct Look { uint8_t said = NIL, bands = 0, cls = 0; int16_t conf = 0; bool height = false; };     // conf -1: from a step
Look told(int cls, int conf, int band, int points) {        // points < 0: the frame has no such layer
    if (cls == 2) return {KERB, uint8_t(band & 14)};
    if (cls == 3) return {DROP, uint8_t(band & 14)};
    if (cls > 4 || (band & 6)) return {uint8_t(cls >= 9 && cls <= 11 ? MOVER : STILL), uint8_t(band & 14 ? band & 14 : 2)};
    if (cls == 0 || conf == 0) return {OPEN, 0};
    if (points <= 0) return {};                             // not proven to be ground
    if (!(band & 1)) return {OPEN, 0};                      // its points lie overhead only
    return {GROUND, uint8_t(band & 8)};
}
Look read(const Scene& s, size_t i, bool direct) {
    Look l = told(s.cls[i], s.conf[i], s.band[i], direct ? s.pts[i] : -1);
    l.cls = rank(l.said) == 4 && s.cls[i] <= 4 ? 13 : uint8_t(std::min<int>(s.cls[i], 13)); l.conf = s.conf[i];
    l.height = s.elev[i] != NOEL && !(direct && s.pts[i] == 0);
    return l;
}

struct Taken { t::Pose pose; double time, odo; std::vector<Look> cells; };
#define SAME_LOOK(a, b) ((a).said == (b).said && (a).bands == (b).bands)
struct Event { size_t frame; Look look; };
struct Piece { Poly poly; std::vector<Event> past; int ground = 0; };       // past: newest first
struct Verdict {
    bool clear = true, over = false;
    int rank = 0;
    uint8_t bands = 0;
    size_t oldest = SIZE_MAX;               // of the pieces' last ground frames
};

struct Oracle {
    std::deque<Taken> frames;
    double half = 0;                        // the memory holds at least this far from the chair on each axis

    static bool counts(const Taken& f, double now, double odo, int said) {
        return now - f.time <= (said == MOVER ? 2.0 : 20.0) && odo - f.odo <= 10.0;
    }
    // the piece in the axes of a frame's input grid, one unit a cell, cell i over [i, i + 1)
    static P2 into(const Taken& f, const P2& p) {
        const double dx = p.x - f.pose.x, dy = p.y - f.pose.y, c = std::cos(f.pose.yaw), s = std::sin(f.pose.yaw);
        return {(c * dx + s * dy) / RES + N / 2, (-s * dx + c * dy) / RES + N / 2};
    }
    static Look at(const Taken& f, long x, long y) { return x < 0 || y < 0 || x >= N || y >= N ? Look{} : f.cells[size_t(y) * N + size_t(x)]; }

    void cut(const Piece& p, size_t k, std::vector<Piece>& out) const {
        const Taken& f = frames[k];
        double x0 = 1e9, x1 = -1e9, y0 = 1e9, y1 = -1e9;
        for (auto& v : p.poly) { const P2 q = into(f, v); x0 = std::min(x0, q.x); x1 = std::max(x1, q.x); y0 = std::min(y0, q.y); y1 = std::max(y1, q.y); }
        const long ax = long(std::floor(x0 + 1e-9)), bx = std::max(ax, long(std::ceil(x1 - 1e-9)) - 1);
        const long ay = long(std::floor(y0 + 1e-9)), by = std::max(ay, long(std::ceil(y1 - 1e-9)) - 1);
        auto add = [&](Piece q, Look l) {
            if (l.said != NIL) { q.past.push_back({k, l}); q.ground += l.said == GROUND; }
            out.push_back(std::move(q));
        };
        const Look first = at(f, ax, ay);
        bool same = true;
        for (long y = ay; y <= by; ++y) for (long x = ax; x <= bx; ++x) { const Look l = at(f, x, y); same &= SAME_LOOK(l, first); }
        if (same) { add(p, first); return; }
        const double c = std::cos(f.pose.yaw), s = std::sin(f.pose.yaw), ux = c * f.pose.x + s * f.pose.y, uy = -s * f.pose.x + c * f.pose.y;
        for (long y = ay; y <= by; ++y)
            for (long x = ax; x <= bx; ++x) {
                Piece q = p;
                const double lx = double(x - N / 2) * RES + ux, ly = double(y - N / 2) * RES + uy;
                q.poly = clip(clip(clip(clip(q.poly, -c, -s, -lx), c, s, lx + RES), s, -c, -ly), -s, c, ly + RES);
                if (q.poly.size() > 2 && area(q.poly) > SLIVER) add(std::move(q), at(f, x, y));
            }
    }

    std::vector<Piece> pieces(const Poly& cell) const {
        std::vector<Piece> open{{cell, {}, 0}}, done, next;
        for (size_t k = frames.size(); k-- > 0 && !open.empty();) {
            next.clear();
            for (auto& p : open) cut(p, k, next);
            open.clear();
            for (auto& p : next) (p.ground >= 5 ? done : open).push_back(std::move(p));
        }
        for (auto& p : open) done.push_back(std::move(p));
        return done;
    }

    // What the rule owes one piece, from its oldest event on. gone: the last frame at which the memory may have lost sight of the place.
    void judge(const Piece& p, double now, long gone, const std::vector<t::Object>& boxes, Verdict& v, int& unboxed) const {
        const double odo = frames.back().odo;
        int score = 0;
        std::array<long, 7> seen; seen.fill(-1);                // the last frame of each kind that still warns
        std::array<std::array<long, 3>, 2> band; for (auto& b : band) b.fill(-1);
        long ground = -1; bool above = false;
        auto drop = [&] { score = 0; seen.fill(-1); for (auto& b : band) b.fill(-1); };
        auto age = [&](double t, double d) {
            bool any = false;
            for (int k = KERB; k <= MOVER; ++k) {
                if (seen[size_t(k)] >= 0 && !counts(frames[size_t(seen[size_t(k)])], t, d, k)) seen[size_t(k)] = -1;
                any |= seen[size_t(k)] >= 0;
            }
            for (int m = 0; m < 2; ++m) for (auto& b : band[size_t(m)]) if (b >= 0 && !counts(frames[size_t(b)], t, d, m ? MOVER : STILL)) b = -1;
            if (score > 0 && !any) drop();                      // and no ground: that was before
        };
        for (size_t i = p.past.size(); i-- > 0;) {
            const Event& e = p.past[i];
            age(frames[e.frame].time, frames[e.frame].odo);
            const long k = long(e.frame);
            if (e.look.said == OPEN) ground = -1;
            else if (e.look.said == GROUND) {
                if (score > 0 && --score == 0) drop();
                if (score == 0) { ground = k; above = e.look.bands & 8; }
            } else {
                score = score > 0 ? 5 : 3; ground = -1;
                seen[e.look.said] = k;
                for (int b = 0; b < 3; ++b) if (e.look.bands & (2 << b)) band[e.look.said == MOVER][size_t(b)] = k;
                if (k <= gone) drop();                          // the memory may have lost it: it owes "unknown", until ground
            }
        }
        age(now, odo);
        if (score > 0) {
            v.clear = false;
            for (int k = KERB; k <= MOVER; ++k) if (seen[size_t(k)] >= 0) v.rank = std::max(v.rank, rank(k));
            for (auto& m : band) for (int b = 0; b < 3; ++b) if (m[size_t(b)] >= 0) v.bands = uint8_t(v.bands | 2 << b);
            if (seen[STILL] >= 0 && (band[0][0] >= 0 || band[0][1] >= 0))
                for (auto& q : p.poly) {
                    bool in = false;
                    for (auto& o : boxes) in |= std::fabs(q.x - o.cx) <= o.half_x + 1e-4 && std::fabs(q.y - o.cy) <= o.half_y + 1e-4;
                    unboxed += !in;
                }
        } else if (ground < 0 || !counts(frames[size_t(ground)], now, odo, GROUND)) v.clear = false;
        else { v.oldest = std::min(v.oldest, size_t(ground)); v.over |= above; }
    }

    // The last frame at which this place may have been outside the memory's window; -1: never.
    long gone(const P2& middle) const {
        for (size_t k = frames.size(); k-- > 0;)
            if (std::fabs(middle.x - frames[k].pose.x) > half - 0.1 || std::fabs(middle.y - frames[k].pose.y) > half - 0.1) return long(k);
        return -1;
    }
};

// The exact oracle: one part of 2.5 cm, played from the first frame on.
struct Part {
    static constexpr double SIDE = 0.025;
    enum { NOTHING, CLEAR, LOOKED };
    int state = NOTHING; long at = -1;                      // its last look that was no hazard
    int score = 0;
    std::array<long, 7> kind;                               // the last frame of each hazard, -1: none
    std::array<std::array<long, 3>, 2> band;
    bool sure = true;
};
struct Exact {
    const Oracle& o;
    std::map<std::pair<long, long>, Part> known;            // of the frames taken so far

    static bool near_edge(double v) { return std::fabs(v - std::round(v)) < 1e-7; }
    void expire(Part& p, double now, double odo) const {
        if (!p.score) return;
        bool any = false;
        for (int k = KERB; k <= MOVER; ++k) {
            long& f = p.kind[size_t(k)];
            if (f >= 0 && !Oracle::counts(o.frames[size_t(f)], now, odo, k)) f = -1;
            any |= f >= 0;
        }
        for (int m = 0; m < 2; ++m) for (long& f : p.band[size_t(m)]) if (f >= 0 && !Oracle::counts(o.frames[size_t(f)], now, odo, m ? MOVER : STILL)) f = -1;
        if (!any) p.score = 0;
    }
    const Part& part(long ix, long iy) {
        const auto [it, fresh] = known.try_emplace({ix, iy});
        Part& p = it->second;
        if (!fresh) return p;
        p.kind.fill(-1); for (auto& b : p.band) b.fill(-1);
        const double X = (double(ix) + 0.5) * SIDE(), Y = (double(iy) + 0.5) * SIDE();
        for (size_t k = 0; k < o.frames.size(); ++k) {
            const Taken& f = o.frames[k];
            expire(p, f.time, f.odo);
            const P2 q = Oracle::into(f, {X, Y});
            const double c = std::cos(f.pose.yaw), s = std::sin(f.pose.yaw), turn = std::fabs(c) + std::fabs(s), hp = 0.5 * SIDE() / RES, h = hp * turn;
            if (q.x + h < 0 || q.y + h < 0 || q.x - h > N || q.y - h > N) continue;
            if (near_edge(q.x - h) || near_edge(q.x + h) || near_edge(q.y - h) || near_edge(q.y + h)) p.sure = false;
            bool ground = true, open = false, hazard = false;
            for (long y = long(std::floor(q.y - h)); y <= long(std::floor(q.y + h)); ++y)
                for (long x = long(std::floor(q.x - h)); x <= long(std::floor(q.x + h)); ++x) {
                    const Look l = Oracle::at(f, x, y);
                    ground &= l.said == GROUND;             // ground must fill the box around the turned part
                    if (l.said == NIL || l.said == GROUND) continue;
                    // do the two squares overlap? along the part's own axes; along the cell's they do
                    const double dx = double(x) + 0.5 - q.x, dy = double(y) + 0.5 - q.y, reach = hp + 0.5 * turn;
                    const double u = std::fabs(c * dx - s * dy), v = std::fabs(s * dx + c * dy);
                    if (std::fabs(u - reach) < 1e-7 || std::fabs(v - reach) < 1e-7) p.sure = false;
                    if (u >= reach || v >= reach) continue;
                    if (l.said == OPEN) { open = true; continue; }
                    hazard = true;
                    p.kind[l.said] = long(k);
                    for (int b = 0; b < 3; ++b) if (l.bands & (2 << b)) p.band[l.said == MOVER][size_t(b)] = long(k);
                }
            if (hazard) { p.score = p.score ? 5 : 3; p.state = Part::NOTHING; }
            if (open) { p.state = Part::LOOKED; p.at = long(k); }
            if (hazard || open || !ground) continue;
            if (p.score && --p.score) continue;
            p.kind.fill(-1); for (auto& b : p.band) b.fill(-1);
            p.state = Part::CLEAR; p.at = long(k);
        }
        return p;
    }
    static double SIDE() { return Part::SIDE; }

    struct Says {
        bool sure = true, clear = true;
        int rank = 0; uint8_t bands = 0;
        long hazard = -1, looked = -1, oldest = -1;         // the newest sight of that rank; the newest look; the oldest ground under it
    };
    void add(const Part& known_part, double now, Says& r) const {
        Part p = known_part;
        const double odo = o.frames.back().odo;
        expire(p, now, odo);
        r.sure &= p.sure;
        const bool live = p.state != Part::NOTHING && Oracle::counts(o.frames[size_t(p.at)], now, odo, GROUND);
        r.clear &= live && p.state == Part::CLEAR;
        if (live) r.looked = std::max(r.looked, p.at);
        if (!p.score) return;
        r.clear = false;
        for (int k = KERB; k <= MOVER; ++k) {
            const long f = p.kind[size_t(k)];
            if (f < 0) continue;
            if (rank(k) > r.rank) { r.rank = rank(k); r.hazard = f; } else if (rank(k) == r.rank) r.hazard = std::max(r.hazard, f);
            if (k < STILL) r.bands |= 1;
        }
        for (auto& m : p.band) for (int b = 0; b < 3; ++b) if (m[size_t(b)] >= 0) r.bands = uint8_t(r.bands | 2 << b);
    }
    // An output cell of side 2 h around (X, Y), turned by yaw.
    Says cell(double X, double Y, double yaw, double h, double now) {
        const double c = std::cos(yaw), s = std::sin(yaw), turn = std::fabs(c) + std::fabs(s), hp = 0.5 * SIDE();
        Says r;
        const long x0 = long(std::floor((X - h * turn) / SIDE())), x1 = long(std::floor((X + h * turn) / SIDE()));
        const long y0 = long(std::floor((Y - h * turn) / SIDE())), y1 = long(std::floor((Y + h * turn) / SIDE()));
        for (double v : {X - h * turn, X + h * turn, Y - h * turn, Y + h * turn}) if (near_edge(v / SIDE())) r.sure = false;
        std::set<std::pair<long, long>> cells;
        for (long y = y0; y <= y1; ++y)
            for (long x = x0; x <= x1; ++x) {
                const double dx = (double(x) + 0.5) * SIDE() - X, dy = (double(y) + 0.5) * SIDE() - Y;
                const double u = std::fabs(c * dx + s * dy), v = std::fabs(-s * dx + c * dy), reach = h + hp * turn;
                if (std::fabs(u - reach) < 1e-7 || std::fabs(v - reach) < 1e-7) r.sure = false;
                if (u >= reach || v >= reach) continue;
                add(part(x, y), now, r);
                cells.insert({x >= 0 ? x / 4 : -((-x + 3) / 4), y >= 0 ? y / 4 : -((-y + 3) / 4)});
            }
        if (r.rank == 4 && !(r.bands & 14)) r.bands |= 2;
        if (r.rank == 2 || r.rank == 3) r.bands |= 1;
        if (r.clear)                                        // its age is that of the oldest ground in the memory's cells there
            for (auto& [cx, cy] : cells)
                for (long k = 0; k < 16; ++k) {
                    const Part& p = part(cx * 4 + k % 4, cy * 4 + k / 4);
                    r.sure &= p.sure;
                    if (p.state == Part::CLEAR && Oracle::counts(o.frames[size_t(p.at)], now, o.frames.back().odo, GROUND)) r.oldest = r.oldest < 0 ? p.at : std::min(r.oldest, p.at);
                }
        return r;
    }
};

// ---- the drives -------------------------------------------------------------

struct Thing { std::vector<P2> points; double vx, vy; int cls, band, from, to; };
struct Totals {
    uint64_t sent = 0, taken = 0, bad = 0, lost = 0, cells = 0, clear = 0, warned = 0, owed_unknown = 0, must = 0, exact = 0, exact_clear = 0, exact_unknown = 0, live = 0, blind = 0, epochs = 0, moved = 0;
    int worst = 0;
};

class Sequence {
public:
    Sequence(uint32_t seed, Totals& n) : g_(seed), seed_(seed), n_(n), rim_(seed % 4 == 0), tiny_(seed % 3 == 0), hilly_(seed % 5 == 2),
        period_(std::array<double, 4>{0.1, 0.1, 0.05, 0.5}[seed / 2 % 4]), chain_(kRig, [&] {
            t::Params p; p.size = rim_ ? N : 40; p.cadence.period_s = period_; return p; }()) {
        size_ = rim_ ? N : 40;
        oracle_.half = 0.5 * size_ * RES + 0.4;         // the border of five cells, less the one the window rolls by
        const int classes[] = {2, 3, 5, 6, 7, 8, 9, 10, 11, 12, 13};
        for (int k = 2 + pick(8); k > 0; --k) {
            Thing h{{}, 0, 0, classes[pick(11)], 1, pick(20), 0};
            h.to = h.from + 1 + pick(30);
            h.band = h.cls < 4 ? 1 : pick(16);
            const double x = rim_ ? real(7.3, 8.1) : real(-2.2, 2.2), y = rim_ ? real(-0.4, 0.4) : real(-2.2, 2.2), size = real(0, 0.3);
            for (int j = 1 + pick(10); j > 0; --j) h.points.push_back({x + real(-size, size), y + real(-size, size)});
            if (h.cls >= 9 && h.cls <= 11) { h.vx = real(-1, 1); h.vy = real(-1, 1); }
            things_.push_back(h);
        }
        if (hilly_)
            for (int k = 1 + pick(3); k > 0; --k) {
                const double x = rim_ ? real(7.2, 8) : real(-2, 1.5), y = real(-2, 1.5);
                hills_.push_back({x, x + real(0.2, 1.5), y, y + real(0.2, 1.5), std::array<int, 6>{8, 12, 15, 40, -20, -50}[size_t(pick(6))]});
            }
    }

    void run() {
        const int frames = 45;
        int k = 0;
        while (k < frames) { const int many = chance(0.15) ? 1 + pick(3) : 1; for (int j = 0; j < many; ++j) send(k++); pump(); }
        things_.clear(); calm_ = true;                  // everything gone, floor in full view: the floor comes back
        for (int j = 0; j < 14; ++j) { send(k++); pump(); }
        const auto o = map().publish(used_);
        int left = 0;
        for (size_t i = 0; i < o.cls.size(); ++i) {
            const double bx = o.origin + double(i % size_t(size_)) * RES, by = o.origin + double(i / size_t(size_)) * RES;
            if (rim_ ? bx > 7.3 && bx < 7.8 && std::fabs(by) < 0.3 : std::hypot(bx, by) < 1.8) left += o.observed[i] > 0 || o.cls[i] != 1;
        }
        fail(left == 0, "the floor does not come back: cells", left, 0);
    }

private:
    struct Sent { ff::Frame f; t::Pose pose; std::vector<Look> cells; uint64_t stamp; int source; bool bad, wild; };

    int pick(int n) { return int(g_() % uint32_t(n)); }
    bool chance(double p) { return real(0, 1) < p; }
    double real(double a, double b) { return a + (b - a) * double(g_()) / 4294967296.0; }
    void fail(bool ok, const char* what, double a, double b) {
        if (ok) return;
        if (++bad_runs <= 20) std::printf("FAIL seed %u frame %d: %s %g %g\n", seed_, k_, what, a, b);
    }
    const t::Memory& map() const { return chain_.memory(); }

    // One frame of the producer: lost, broken, or on its way.
    void send(int k) {
        k_ = k;
        ++n_.sent;
        const bool gap = !calm_ && chance(0.02);
        time_ += uint64_t(std::llround((gap ? real(6, 25) : 1) * period_ * 1e9));
        chain_.now += uint64_t(std::llround(period_ * 1e9));
        for (auto& h : things_) for (auto& p : h.points) { p.x += h.vx * 0.1; p.y += h.vy * 0.1; }
        if (tiny_) true_ = {0.3 + (pick(2) ? 0.01 : -0.01), 0.1 + (pick(2) ? 0.01 : -0.01), 0};
        else if (!calm_ || !rim_) {                     // at the rim a move takes the strip that is seen away from the place
            if (chance(0.3)) { vx_ = real(-0.08, 0.08); vy_ = real(-0.03, 0.03); w_ = rim_ ? real(-0.01, 0.01) : real(-0.1, 0.1); }     // a frame
            true_.x = std::min(std::max(true_.x + vx_, -0.5), 0.5); true_.y = std::min(std::max(true_.y + vy_, -0.5), 0.5); true_.yaw += w_;
            if (rim_) true_.yaw = std::min(std::max(true_.yaw, -0.05), 0.05);
        }
        Sent s;
        s.source = 0; s.bad = s.wild = false;
        s.pose = true_;
        if (chance(0.7)) { s.pose.x += real(-0.01, 0.01); s.pose.y += real(-0.01, 0.01); s.pose.yaw += real(-0.009, 0.009); }
        direct_ = calm_ || !chance(0.1);                // else the frame comes without POINTS
        const Scene scene = look(s.cells);
        s.stamp = time_;
        uint64_t pub = chain_.now;
        if (run_ == 0 && !calm_ && chance(0.03)) {                                   // a run of one wrong kind
            run_ = 1 + pick(4); kind_ = pick(3);
            if (kind_ == 2) run_ = 6;               // or two jumps, another source without a pose for its third, a jump
        }
        s.bad = !calm_ && (run_ > 0 || chance(0.15));
        int what = s.bad ? run_ > 0 ? kind_ : 2 + pick(8) : -1;
        const int step = 6 - run_;                      // of that mixed run
        const bool mixed = s.bad && run_ > 0 && kind_ == 2;
        if (mixed) what = -1;
        if (run_ > 0) --run_;
        if (calm_) run_ = 0;
        const double nan = std::numeric_limits<double>::quiet_NaN();
        if (what == 0) { s.source = 1; if (chance(0.3)) s.pose.x = nan; }
        if (what == 1) { if (chance(0.2)) s.pose.x = nan; else { s.pose.y += 30; s.wild = true; } }
        if (mixed && (step < 2 || step == 5)) { s.pose.y += 30; s.wild = true; }
        else if (mixed) { s.source = 1; if (step == 4) s.pose.x = nan; }
        if (what == 2) s.stamp = pick(2) ? ~0ull : 0;
        if (what == 3) s.stamp = time_ + uint64_t(real(0.1, 4) * period_ * 1e9);       // not to be told from a sound one
        if (what == 4) s.stamp = uint64_t(g_()) << 32 | g_();
        if (what == 5) pub = ~0ull;
        if (what == 6) s.pose.yaw = nan;
        if (what == 7) { s.pose.x -= 30; s.wild = true; }
        s.f = packet(scene, uint64_t(k) + 1, s.stamp, pub, s.source, direct_);
        if (what == 8) s.f.h->layers[pick(direct_ ? 12 : 9)].size_bytes += 64;
        if (what == 9) s.f.size = 100;
        const bool lost = !calm_ && chance(0.08);
        const int half = pick(3);                       // of a lost frame nothing, the header or the chunk arrives
        n_.bad += s.bad; n_.lost += lost;
        if (s.bad) allowed_ = std::max(allowed_, 5);
        if (gap || lost || (s.bad && !oracle_.frames.size())) allowed_ = 8;
        if (gap || lost || s.bad) since_ = 0;
        if (what == 3) allowed_ = std::max(allowed_, 6);
        sound_ += !s.bad && !lost;
        held_.push_back(std::move(s));
        if (held_.size() > 64) held_.pop_front();       // a lone chunk may wait in the pairer for 1 s
        if (!lost || half == 1) chain_.map.on_header(*held_.back().f.h);
        if (!lost || half == 2) chain_.map.on_chunk(0, held_.back().f.ref());
    }

    // Hand over what arrived. Which frames were taken follows from the counts, frame by frame.
    void pump() {
        const Sent* now = nullptr;
        uint64_t took = chain_.map.count(t::Update::ACCEPTED), moved = chain_.map.relocations();
        t::Out before = map().publish(used_);
        const bool had = !oracle_.frames.empty();
        int accepted = 0; bool sound = false;
        auto settle = [&] {
            if (!now) return;
            const uint64_t a = chain_.map.count(t::Update::ACCEPTED), r = chain_.map.relocations();
            wild_ = now->wild && a == took ? wild_ + 1 : now->wild ? wild_ : 0;
            if (a != took) { accept(*now, r != moved); ++accepted; sound = now == &held_.back() && !now->bad; }
            took = a; moved = r;
            now = nullptr;
        };
        chain_.map.pump(chain_.now + 1000000, [&](const ::ara::spr::frame::Header& h, t::Pose& p) {
            settle();
            for (const auto& s : held_) if (s.f.h->seq == h.seq) now = &s;
            p = now->pose;
            return true;
        });
        settle();
        since_ = accepted ? 0 : since_ + sound_;
        n_.worst = std::max(n_.worst, since_);
        fail(since_ <= allowed_ || !had, "sound frames refused in a row", since_, allowed_);
        if (sound) allowed_ = 0;                        // the last one sent was good, and the map has it
        sound_ = 0;
        if (!accepted && had) {                         // a refused frame changes nothing
            const auto o = map().publish(used_);
            fail(o.cls == before.cls && o.observed == before.observed && o.age == before.age && o.height_band == before.height_band && o.class_conf == before.class_conf &&
                 o.elevation == before.elevation && o.elevation_conf == before.elevation_conf && o.sigma == before.sigma && o.step == before.step, "a refused frame changed the map", 0, 0);
        }
        if (accepted) check();
    }

    void accept(const Sent& s, bool moved) {
        const double time = 1e-9 * double(s.stamp);
        const bool fresh = oracle_.frames.empty() || s.source != source_ || time <= oracle_.frames.back().time;
        if (moved) { fail(wild_ >= 2 || !s.wild, "moved to a wrong pose after", wild_, 0); ++n_.moved; }
        if (fresh || moved) { oracle_.frames.clear(); n_.epochs += fresh; }
        source_ = s.source;
        double odo = 0;
        if (!oracle_.frames.empty()) { const auto& f = oracle_.frames.back(); odo = f.odo + std::hypot(s.pose.x - f.pose.x, s.pose.y - f.pose.y); }
        oracle_.frames.push_back({s.pose, time, odo, s.cells});
        used_ = s.pose;
        ++n_.taken;
    }

    // What the cameras show at the true pose.
    Scene look(std::vector<Look>& cells) {
        Scene s;
        std::vector<const Thing*> holds(ff::CELLS, nullptr);
        for (const auto& h : things_)
            if (k_ >= h.from && k_ < h.to)
                for (const auto& p : h.points) {
                    const double dx = p.x - true_.x, dy = p.y - true_.y, c = std::cos(true_.yaw), q = std::sin(true_.yaw);
                    const long x = long(std::floor((c * dx + q * dy) / RES)) + N / 2, y = long(std::floor((-q * dx + c * dy) / RES)) + N / 2;
                    if (x >= 0 && y >= 0 && x < N && y < N) holds[size_t(y) * N + size_t(x)] = &h;
                }
        const int view = calm_ ? 0 : pick(4);           // all, a sector, half with holes, a few cells
        const double a0 = real(-PI, PI), wide = real(0.5, 2.5), holes = calm_ ? 0 : view == 2 ? 0.3 : view == 3 ? 0.9 : 0.02;
        for (int iy = 0; iy < N; ++iy)
            for (int ix = 0; ix < N; ++ix) {
                const double x = O + ix * RES, y = O + iy * RES;
                if (rim_ ? x < 7.0 || std::fabs(y) > 0.6 : std::hypot(x, y) > 2.6) continue;
                if (view && view < 3 && !rim_ && std::fabs(std::remainder(std::atan2(y, x) - a0, 2 * PI)) > wide) continue;
                if (chance(holes)) continue;
                const size_t i = size_t(iy) * N + size_t(ix);
                Obs o; o.conf = 100 + pick(156); o.cam = y > 0 ? 1 : 2;
                if (holds[i] && !chance(0.1)) { const int b = holds[i]->band; o = hazard(holds[i]->cls, o.conf); o.band = b ? b : 1; }     // one in ten is missed
                else if (!calm_) {
                    const double r = real(0, 1);
                    if (r < 0.01) o = unresolved();
                    else if (r < 0.013) { o = hazard(pick(2) ? 2 + pick(2) : 5 + pick(12)); if (o.cls > 4) o.band = 1 + pick(15); }     // and some are invented
                    else if (r < 0.015) o.band = 3;     // "floor", occupied
                    else if (r < 0.02) o.band = 9;      // under an overhang
                    else if (r < 0.05) o.points = 0;    // the footprint of a pixel, no point
                    else if (r < 0.052) { o = hazard(2 + pick(2)); o.points = 0; }      // a step between such footprints
                    else if (r < 0.0525) { o.points = 0; o.band = 3; }
                    else if (r < 0.054) o.band = 8;     // points overhead only
                    else if (r < 0.0545) { o = pick(4) ? hazard(5 + pick(12)) : unresolved(); o.points = 0; }     // no splat shows that
                    else if (r < 0.058) o.conf = 0;
                }
                if (hilly_ && o.elev != NOEL) {
                    const double wx = true_.x + std::cos(true_.yaw) * x - std::sin(true_.yaw) * y, wy = true_.y + std::sin(true_.yaw) * x + std::cos(true_.yaw) * y;
                    o.sigma = 1 + pick(3);
                    if (!calm_) for (const auto& h : hills_) if (wx > h.x0 && wx < h.x1 && wy > h.y0 && wy < h.y1) o.elev = h.z;
                }
                s.set(i, o);
            }
        cells.assign(ff::CELLS, Look{});
        for (size_t i = 0; i < ff::CELLS; ++i) if (!s.obs[i]) cells[i] = read(s, i, direct_);
        if (hilly_) steps(s, cells);
        return s;
    }

    // A step of 10 cm and three sigma between two neighbouring ground cells is a KERB on both, one above 35 cm a DROP.
    void steps(const Scene& s, std::vector<Look>& cells) const {
        std::vector<int> worst(cells.size(), 0);
        auto ground = [&](size_t i) { return !s.obs[i] && s.cls[i] >= 1 && s.cls[i] <= 4 && s.elev[i] != NOEL && !(direct_ && s.pts[i] == 0); };
        auto pair = [&](size_t i, size_t j) {
            if (!ground(i) || !ground(j)) return;
            const int d = std::abs(int(s.elev[i]) - int(s.elev[j]));
            if (d < 10 || double(d) < 3 * (direct_ ? std::hypot(double(s.sz[i]), double(s.sz[j])) : std::hypot(5.0, 5.0))) return;      // 5 cm when no layer says
            worst[i] = std::max(worst[i], d); worst[j] = std::max(worst[j], d);
        };
        for (size_t y = 0; y < size_t(N); ++y)
            for (size_t x = 0; x < size_t(N); ++x) {
                if (x + 1 < size_t(N)) pair(y * N + x, y * N + x + 1);
                if (y + 1 < size_t(N)) pair(y * N + x, y * N + x + N);
            }
        for (size_t i = 0; i < cells.size(); ++i) {
            const uint8_t said = worst[i] > 35 ? DROP : worst[i] ? KERB : NIL;
            if (said != NIL && rank(said) > rank(cells[i].said)) { cells[i].said = said; cells[i].cls = said == DROP ? 3 : 2; cells[i].conf = -1; cells[i].bands = uint8_t(s.band[i] & 14); }
        }
    }

    void check() {
        const Taken& last = oracle_.frames.back();
        const double odo = last.odo;
        Exact exact{oracle_, {}};
        for (int j = 0; j < 3; ++j) {
            res_ = j == 2 ? pick(2) ? 0.025 : 0.03 : RES;       // narrow slices at an offset
            shown_ = j == 2 ? 80 : size_;
            t::Pose p = used_;
            double now = last.time;
            if (j) {
                p.x += real(-0.1, 0.1); p.y += real(-0.1, 0.1); p.yaw += real(-0.25, 0.25);
                now += pick(4) ? real(0, 2.5) : real(15, 21);
            }
            const auto o = j == 2 ? map().publish(p, res_, shown_, now) : map().publish(p, 0, 0, now);
            if (j < 2) whole(o, p, now);
            const auto boxes = map().objects(1, now);
            // cells near something that was not ground in the last frames, and a few others
            std::vector<size_t> all, some;
            const double c = std::cos(p.yaw), s = std::sin(p.yaw);
            for (size_t k = oracle_.frames.size(); k-- > 0 && k + 25 > oracle_.frames.size();) {
                const Taken& f = oracle_.frames[k];
                const double fc = std::cos(f.pose.yaw), fs = std::sin(f.pose.yaw);
                for (size_t i = 0; i < f.cells.size(); ++i) {
                    if (f.cells[i].said <= GROUND || !chance(0.25)) continue;
                    const double bx = O + double(i % N) * RES + real(-0.15, 0.15), by = O + double(i / N) * RES + real(-0.15, 0.15);
                    const double dx = f.pose.x + fc * bx - fs * by - p.x, dy = f.pose.y + fs * bx + fc * by - p.y;
                    add(all, c * dx + s * dy, -s * dx + c * dy);
                }
            }
            for (int k = 0; k < 40 && !all.empty(); ++k) some.push_back(all[size_t(pick(int(all.size())))]);
            for (int k = 0; k < 10; ++k) add(some, rim_ ? real(7.1, 8) : real(-2, 2), rim_ ? real(-0.5, 0.5) : real(-2, 2));
            if (j < 2) for (size_t i : some) cell(o, boxes, i, p, now, odo);
            for (int k = 0; k < 12 && !some.empty(); ++k) exactly(o, exact, some[size_t(pick(int(some.size())))], p, now);
        }
    }
    void add(std::vector<size_t>& v, double x, double y) const {
        const long ix = long(std::floor(x / res_)) + shown_ / 2, iy = long(std::floor(y / res_)) + shown_ / 2;
        if (ix >= 0 && iy >= 0 && ix < shown_ && iy < shown_) v.push_back(size_t(iy) * size_t(shown_) + size_t(ix));
    }

    // What the integration publishes: the evidence, and without a frame for more than 0.5 s the same without clear cells.
    void whole(const t::Out& o, const t::Pose& p, double now) {
        const auto g = chain_.map.publish(p, now);
        const double gap = now - oracle_.frames.back().time;
        if (std::fabs(gap - 0.5) < 1e-5) return;
        fail(g.valid() == (gap < 0.5), "valid, and since the last frame", g.valid(), gap);
        int wrong = 0;
        for (size_t i = 0; i < o.cls.size(); ++i) {
            const bool gone = !g.valid() && (o.cls[i] == 1 || o.cls[i] == 4);
            wrong += g.out.cls[i] != (gone ? 0 : o.cls[i]) || g.out.class_conf[i] != (gone ? 0 : o.class_conf[i]) || g.out.observed[i] != o.observed[i] ||
                     g.out.age[i] != o.age[i] || g.out.elevation[i] != (gone ? NOEL : o.elevation[i]) || g.out.step[i] != (gone ? -128 : o.step[i]);
        }
        fail(wrong == 0, "cells of the integration's grid", wrong, gap);
        ++(g.valid() ? n_.live : n_.blind);
    }

    // Everything a published cell says of the direct evidence, against the exact oracle.
    void exactly(const t::Out& o, Exact& exact, size_t i, const t::Pose& p, double now) {
        const double bx = o.origin + double(i % size_t(shown_)) * res_, by = o.origin + double(i / size_t(shown_)) * res_, c = std::cos(p.yaw), s = std::sin(p.yaw);
        const P2 at{p.x + c * bx - s * by, p.y + s * bx + c * by};
        if (oracle_.gone(at) >= 0) return;
        const auto want = exact.cell(at.x, at.y, p.yaw, 0.5 * res_, now);
        if (!want.sure) return;
        ++n_.exact;
        const long last = long(oracle_.frames.size()) - 1;
        const bool heights = hilly_ && want.rank < 2 && (o.cls[i] == 2 || o.cls[i] == 3);       // a kerb of the smoothed heights
        const long f = want.rank ? want.hazard : want.clear ? want.oldest : want.looked;
        const double age = f < 0 ? 0 : (now - oracle_.frames[size_t(f)].time) * 10;
        const bool dated = f >= 0 && o.observed[i] == std::min(253l, last - f) && std::fabs(double(o.age[i]) - std::min(254.0, age)) <= 0.5 + 1e-6;
        if (want.rank) {
            fail(rank_of_class(o.cls[i]) == want.rank || (want.rank == 2 && o.cls[i] == 3 && std::abs(int(o.step[i])) > 35), "exactly: class, rank", o.cls[i], want.rank);
            fail(dated, "exactly: a warning's frames, and since its last sight", o.observed[i], double(last - f));
            fail(o.height_band[i] == want.bands, "exactly: a warning's bands", o.height_band[i], want.bands);
            const Taken& t = oracle_.frames[size_t(f)];     // class and confidence are those of a sight in that frame
            const P2 q = Oracle::into(t, at);
            bool same = false, height = false;
            for (long y = long(std::floor(q.y)) - 2; y <= long(std::floor(q.y)) + 2; ++y)
                for (long x = long(std::floor(q.x)) - 2; x <= long(std::floor(q.x)) + 2; ++x) {
                    const Look l = Oracle::at(t, x, y);
                    same |= rank(l.said) == want.rank && (l.cls == o.cls[i] || o.cls[i] == 3) && (l.conf < 0 ? o.class_conf[i] > 0 : l.conf == o.class_conf[i]);
                }
            fail(same, "exactly: class and confidence of no such sight", o.cls[i], o.class_conf[i]);
            for (size_t k = size_t(f); k < oracle_.frames.size() && !height; ++k) {     // a height is not older than the warning
                const P2 r = Oracle::into(oracle_.frames[k], at);
                for (long y = long(std::floor(r.y)) - 3; y <= long(std::floor(r.y)) + 3; ++y)
                    for (long x = long(std::floor(r.x)) - 3; x <= long(std::floor(r.x)) + 3; ++x) height |= Oracle::at(oracle_.frames[k], x, y).height;
            }
            fail(height || o.elevation_conf[i] == 0, "exactly: a height from before the warning", o.elevation[i], o.elevation_conf[i]);
        } else if (heights) {
        } else if (want.clear) {
            ++n_.exact_clear;
            fail(o.cls[i] == 1 || o.cls[i] == 4, "exactly: clear, and shown as", o.cls[i], 0);
            fail(o.class_conf[i] > 0, "exactly: clear without a confidence", o.class_conf[i], 0);
            fail(dated, "exactly: a clear cell's frames, and since its oldest ground", o.observed[i], double(last - f));
        } else {
            ++n_.exact_unknown;
            fail(o.cls[i] == 0 || (f < 0 && rank_of_class(o.cls[i]) && o.observed[i] == 254), "exactly: unknown, and shown as", o.cls[i], o.observed[i]);
            fail(f >= 0 ? dated : o.observed[i] >= 254 && o.age[i] == 255, "exactly: an unknown cell's frames, and since the last look", o.observed[i], f < 0 ? -1 : double(last - f));
            fail(o.cls[i] || (o.class_conf[i] == 0 && o.elevation[i] == NOEL && o.elevation_conf[i] == 0 && o.step[i] == -128 && o.sigma[i] == 255), "exactly: an unknown cell says more", o.elevation[i], o.step[i]);
        }
    }

    void cell(const t::Out& o, const std::vector<t::Object>& boxes, size_t i, const t::Pose& p, double now, double odo) {
        const double bx = o.origin + double(i % size_t(size_)) * RES, by = o.origin + double(i / size_t(size_)) * RES, c = std::cos(p.yaw), s = std::sin(p.yaw);
        auto out = [&](double x, double y) { return P2{p.x + c * (bx + x) - s * (by + y), p.y + s * (bx + x) + c * (by + y)}; };
        const double h = RES / 2;
        const auto pieces = oracle_.pieces({out(-h, -h), out(h, -h), out(h, h), out(-h, h)});
        const long gone = oracle_.gone(out(0, 0));
        Verdict v; int unboxed = 0;
        for (const auto& q : pieces) oracle_.judge(q, now, gone, boxes, v, unboxed);
        const bool clear = o.cls[i] == 1 || o.cls[i] == 4;
        ++n_.cells;
        fail(!clear || v.clear, "shown clear, and it may not be: warning owed, observed", v.rank, o.observed[i]);
        fail(rank_of_class(o.cls[i]) >= v.rank, "class shown and warning owed", o.cls[i], v.rank);
        fail((o.height_band[i] & v.bands) == v.bands, "bands shown and owed", o.height_band[i], v.bands);
        fail(unboxed == 0, "corners of an obstacle outside every object", unboxed, 0);
        n_.owed_unknown += !v.clear && !v.rank; n_.warned += v.rank > 0;
        if (clear && v.clear && v.oldest != SIZE_MAX) {
            ++n_.clear;
            const double age = now - oracle_.frames[v.oldest].time;
            fail(o.age[i] >= std::min(254.0, age * 10 - 0.51), "age shown and of the oldest ground", o.age[i], age * 10);
            fail(o.observed[i] >= std::min<size_t>(253, oracle_.frames.size() - 1 - v.oldest), "frames shown and since the oldest ground", o.observed[i], double(oracle_.frames.size() - 1 - v.oldest));
            fail(!v.over || (o.height_band[i] & 8), "an overhang not shown", o.height_band[i], 8);
        }
        if (rank_of_class(o.cls[i]) && o.observed[i] < 254 && !(hilly_ && o.cls[i] < 4)) {   // its age is that of a sight of its kind, here
            const double least = sight(out(0, 0), rank_of_class(o.cls[i]), now);
            fail(o.age[i] >= std::min(254.0, least * 10 - 0.51), "age shown and of the last such sight", o.age[i], least * 10);
        }
        // the other way: five frames of nothing but ground, and the place was in the window
        if (hilly_ && (o.cls[i] == 2 || o.cls[i] == 3)) return;     // a kerb of the smoothed heights
        if (oracle_.frames.size() < 5 || gone >= long(oracle_.frames.size()) - 5) return;
        for (size_t k = oracle_.frames.size() - 5; k < oracle_.frames.size(); ++k) {
            const Taken& f = oracle_.frames[k];
            const P2 q = Oracle::into(f, out(0, 0));
            for (long y = long(std::floor(q.y)) - 2; y <= long(std::floor(q.y)) + 2; ++y)
                for (long x = long(std::floor(q.x)) - 2; x <= long(std::floor(q.x)) + 2; ++x) if (Oracle::at(f, x, y).said != GROUND) return;
        }
        if (!Oracle::counts(oracle_.frames.back(), now, odo, GROUND)) return;
        ++n_.must;
        fail(clear && o.observed[i] == 0, "five frames of ground, and it is not clear: class, observed", o.cls[i], o.observed[i]);
    }

    // How long ago an input cell within a part's width of this output cell showed a hazard of this rank.
    double sight(const P2& middle, int r, double now) const {
        for (size_t k = oracle_.frames.size(); k-- > 0;) {
            const Taken& f = oracle_.frames[k];
            const P2 q = Oracle::into(f, middle);
            for (long y = long(std::floor(q.y)) - 2; y <= long(std::floor(q.y)) + 2; ++y)
                for (long x = long(std::floor(q.x)) - 2; x <= long(std::floor(q.x)) + 2; ++x) if (rank(Oracle::at(f, x, y).said) == r) return now - f.time;
        }
        return 1e9;
    }

    std::mt19937 g_;
    uint32_t seed_;
    Totals& n_;
    bool rim_, tiny_, hilly_;
    struct Hill { double x0, x1, y0, y1; int z; };
    std::vector<Hill> hills_;
    double res_ = RES;
    int shown_ = 0;
    double period_;
    Chain chain_;
    int size_ = 0;
    Oracle oracle_;
    std::deque<Sent> held_;
    std::vector<Thing> things_;
    t::Pose true_, used_;                               // the chair's, and the reported one of the last frame taken
    double vx_ = 0, vy_ = 0, w_ = 0;
    uint64_t time_ = 1000 * MS;
    int k_ = 0, since_ = 0, allowed_ = 8, sound_ = 0, run_ = 0, kind_ = 0, wild_ = 0, source_ = 0;
    bool calm_ = false, direct_ = true;
};

}  // namespace

int main(int argc, char** argv) {
    const int count = argc > 1 ? std::atoi(argv[1]) : 24;
    const uint32_t first = argc > 2 ? uint32_t(std::atoi(argv[2])) : 1;
    Totals n;
    for (int k = 0; k < count; ++k) Sequence(first + uint32_t(k), n).run();
    auto u = [](uint64_t x) { return (unsigned long long)x; };
    std::printf("%d sequences from seed %u: %llu frames, %llu taken, %llu bad, %llu lost, %llu epochs, %llu relocations; %llu cells: %llu clear, "
                "%llu owed a warning, %llu owed unknown, %llu had to be clear; %llu exactly: %llu clear, %llu unknown; at most %d sound frames refused in a row\n", count, first,
                u(n.sent), u(n.taken), u(n.bad), u(n.lost), u(n.epochs), u(n.moved), u(n.cells), u(n.clear), u(n.warned), u(n.owed_unknown), u(n.must), u(n.exact), u(n.exact_clear), u(n.exact_unknown), n.worst);
    if (count >= 24 && (n.clear < 5000 || n.warned < 3000 || n.owed_unknown < 3000 || n.must < 1000 || n.exact_clear < 5000 || n.exact_unknown < 4000 || n.live < 100 || n.blind < 100 || n.exact - n.exact_clear - n.exact_unknown < 5000)) { ++bad_runs; std::printf("FAIL the sequences show too little: %llu grids live, %llu blind\n", (unsigned long long)n.live, (unsigned long long)n.blind); }
    std::printf("%s (%d failures)\n", bad_runs ? "FAILED" : "PASSED", bad_runs);
    return bad_runs ? 1 : 0;
}
