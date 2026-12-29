// spr_terrain_rule_test — THE RULE of terrain/README.md on fixed traces (HAND-OWNED): a published cell is floor only if
// every part of its area has direct ground newer than every hazard, unresolved view or expiry that touched it. Each
// trace once showed floor where a warning or "unknown" was owed. All run on the memory and on the documented
// integration, packets through terrain::Map.
#include "test/map_fixture.hh"

#include <algorithm>
#include <functional>
#include <limits>
#include <stdexcept>

using namespace map_fixture;

namespace {

const double AX = 1.05, AY = 0.25, PI = 3.14159265358979323846;
const size_t A = idx(AX, AY);
const Scene none;

struct Sys {
    virtual ~Sys() = default;
    virtual void put(const Scene& s, const t::Pose& p, double time, bool points = true) = 0;    // must be taken
    virtual t::Out at(const t::Pose& p, double now) const = 0;
    virtual size_t objects(double now) const = 0;
    virtual const char* name() const = 0;
};
struct Direct : Sys {
    t::Memory m{kRig};
    double last = -1;
    void put(const Scene& s, const t::Pose& p, double time, bool points) override {
        if (last >= 0 && time - last > 2) m.resume();
        last = time;
        t::Frame f = s.frame();
        if (!points) f.points = f.sigma_z = f.cams = nullptr;
        const auto u = m.update(f, p, time);
        CHECKF(u == t::Update::ACCEPTED, "at %.2f: %s", time, t::to_string(u));
    }
    t::Out at(const t::Pose& p, double now) const override { return m.publish(p, 0, 0, now + 1e-9); }
    size_t objects(double now) const override { return m.objects(1, now).size(); }
    const char* name() const override { return "memory"; }
};
struct Whole : Sys {
    Chain c;
    double last = -1;
    void put(const Scene& s, const t::Pose& p, double time, bool points) override {
        if (last < 0) for (int k = 2; k > 0; --k) c.send(none, p, time - 0.01 * k);     // nothing in view yet
        else if (time - last > 0.45) for (int k = 2; k > 0; --k) c.send(none, p, time - 0.01 * k);  // a gap is confirmed
        last = time;
        CHECKF(c.send(s, p, time, 0, points), "at %.2f", time);
    }
    t::Out at(const t::Pose& p, double now) const override { return c.memory().publish(p, 0, 0, Chain::on_map_clock(now)); }
    size_t objects(double now) const override { return c.memory().objects(1, Chain::on_map_clock(now)).size(); }
    const char* name() const override { return "integration"; }
};

void both(const char* what, const std::function<void(Sys&)>& f) {
    Direct a; Whole b;
    for (Sys* s : {static_cast<Sys*>(&a), static_cast<Sys*>(&b)}) {
        const int before = fails;
        f(*s);
        if (fails != before) std::fprintf(stderr, "  in: %s (%s)\n", what, s->name());
    }
}

Obs ground() { Obs o; o.conf = 255; return o; }
Scene one(double x, double y, const Obs& o) { return Scene().put(x, y, o); }
Scene strip() { Scene s; for (int i = 0; i < 13; ++i) s.put(AX + 0.1 * i, AY, ground()); return s; }
void history(Sys& s) { for (int k = 0; k < 8; ++k) s.put(strip(), {}, 0.1 * k); }
bool unknown(const t::Out& o, size_t i) { return o.cls[i] == 0 && o.class_conf[i] == 0; }
#define SHOWS(o, i, want) CHECKF((o).cls[i] == (want), "class %d for %d, observed %d", (o).cls[i], int(want), (o).observed[i])
const t::Pose P6{0.06, 0, 0};

// 0. Only ground proven to be direct clears: POINTS says so, and the ground band is occupied. What is not proven may warn.
void provenance() {
    both("frames without POINTS", [](Sys& s) {
        const Scene floor = one(AX, AY, ground());
        for (int k = 0; k < 4; ++k) s.put(floor, {}, 0.1 * k, false);
        SHOWS(s.at({}, 0.3), A, 0); CHECK(s.at({}, 0.3).observed[A] >= 254);
        s.put(one(AX, AY, hazard(5)), {}, 0.4);
        for (int k = 5; k < 12; ++k) s.put(floor, {}, 0.1 * k, false);
        SHOWS(s.at({}, 1.1), A, 5); CHECK(s.at({}, 1.1).age[A] == 7);
        for (int k = 12; k < 15; ++k) s.put(floor, {}, 0.1 * k);
        SHOWS(s.at({}, 1.4), A, 1);
        s.put(floor, {}, 1.8, false);               // it keeps the floor, and does not make it younger
        SHOWS(s.at({}, 1.8), A, 1); CHECK(s.at({}, 1.8).age[A] == 4);
        s.put(one(AX, AY, unresolved()), {}, 1.9, false); SHOWS(s.at({}, 1.9), A, 0);
        s.put(floor, {}, 2.0); SHOWS(s.at({}, 2.0), A, 1);
        s.put(one(AX, AY, hazard(9)), {}, 2.1, false); SHOWS(s.at({}, 2.1), A, 9);
    });
    both("a kerb or a drop between splats, POINTS 0", [](Sys& s) {
        for (int cls : {2, 3}) {
            const double base = cls;
            for (int k = 0; k < 6; ++k) s.put(strip(), {}, base + 0.1 * k);
            SHOWS(s.at({}, base + 0.5), A, 1);
            Obs o = hazard(cls), splat = ground(); o.points = splat.points = 0;
            s.put(one(AX, AY, o), {}, base + 0.6); SHOWS(s.at({}, base + 0.6), A, cls);
            for (int k = 0; k < 3; ++k) s.put(one(AX, AY, splat), {}, base + 0.63 + 0.01 * k);   // a splat clears nothing
            SHOWS(s.at({}, base + 0.65), A, cls);
            for (int k = 0; k < 3; ++k) s.put(strip(), {}, base + 0.7 + 0.1 * k);
            SHOWS(s.at({}, base + 0.9), A, 1);
        }
    });
    for (int cls : {5, 9, 14}) both("an obstacle with POINTS 0 over direct floor", [cls](Sys& s) {
        const int shown = cls == 14 ? 13 : cls;     // a class of a later schema
        history(s);
        Obs o = hazard(cls), splat = ground(); o.points = splat.points = 0;
        s.put(strip().set(A, o), {}, 0.8); SHOWS(s.at({}, 0.8), A, shown); SHOWS(s.at({}, 0.8), A + 2, 1);   // the rest of the frame counts
        for (int k = 9; k < 15; ++k) s.put(one(AX, AY, splat), {}, 0.1 * k);
        SHOWS(s.at({}, 1.4), A, shown);
        for (int k = 15; k < 18; ++k) s.put(strip(), {}, 0.1 * k);
        SHOWS(s.at({}, 1.7), A, 1);
        Obs open = unresolved(); open.points = 0;
        s.put(strip().set(A, open), {}, 1.8); SHOWS(s.at({}, 1.8), A, 0);
    });
    {   // the breach is counted, once a frame that was taken; a splat of ground is none
        Chain c;
        Obs o = hazard(5), splat = ground(), step = hazard(2); o.points = splat.points = step.points = 0;
        CHECK(c.send(strip(), {}, 0) && c.send(one(AX, AY, splat).put(1.15, AY, step), {}, 0.1) && c.map.unsupported() == 0);
        CHECK(c.send(one(AX, AY, o).put(1.15, AY, o), {}, 0.2) && c.map.unsupported() == 1);
        CHECK(!c.send(one(AX, AY, o), {30, 0, 0}, 0.3) && c.map.unsupported() == 1);
    }
    both("the height of a splat makes no step", [](Sys& s) {
        Obs o = ground(); o.points = 0; o.band = 3; o.elev = 50;    // it warns, and its height is nobody's measurement
        s.put(one(AX, AY, ground()).put(1.15, AY, o), {}, 0);
        const auto p = s.at({}, 0);
        CHECKF(p.cls[A] == 1 && (p.step[A] == -128 || p.step[A] == 0), "class %d step %d", p.cls[A], p.step[A]);
    });
    both("floor with the overhead band alone", [](Sys& s) {
        Obs above = ground(); above.band = 8; above.elev = NOEL;
        s.put(one(AX, AY, above), {}, 0); SHOWS(s.at({}, 0), A, 0);
        s.put(one(AX, AY, hazard(5)), {}, 0.1);
        for (int k = 2; k < 8; ++k) s.put(one(AX, AY, above), {}, 0.1 * k);
        SHOWS(s.at({}, 0.7), A, 5);
        above.band = 9;                             // with ground under it, it is floor under an overhang
        for (int k = 8; k < 11; ++k) s.put(one(AX, AY, above), {}, 0.1 * k);
        const auto o = s.at({}, 1.0);
        SHOWS(o, A, 1); CHECK(o.height_band[A] == 9);
        above.band = 8; s.put(one(AX, AY, above), {}, 1.1); SHOWS(s.at({}, 1.1), A, 0);
    });
    {   // the integration counts the frames that could clear nothing
        Chain c;
        for (int k = 0; k < 4; ++k) c.send(strip(), {}, 0.1 * k, 0, k > 1);
        CHECK(c.map.unproven() == 2);
    }
}

// 1. What expired leaves nothing known, until ground covers it.
void expiry() {
    both("a person expires, a cell half over it", [](Sys& s) {
        history(s); s.put(one(AX, AY, hazard(9)), {}, 0.8);
        SHOWS(s.at(P6, 2.79), A, 9); SHOWS(s.at(P6, 2.81), A, 0);
        SHOWS(s.at({}, 2.81), A, 0);
        CHECK(s.at({}, 2.81).cls[A + 2] == 1);              // the floor beside it stays
    });
    both("the same, with frames that see nothing", [](Sys& s) {
        history(s); s.put(one(AX, AY, hazard(9)), {}, 0.8);
        s.put(none, P6, 2.79); SHOWS(s.at(P6, 2.79), A, 9);
        s.put(none, P6, 2.81); SHOWS(s.at(P6, 2.81), A, 0);
        s.put(one(1.15, AY, ground()), {}, 2.9); SHOWS(s.at({}, 2.9), A, 0);    // ground beside it says nothing
        s.put(one(AX, AY, ground()), {}, 3.0); SHOWS(s.at({}, 3.0), A, 1);      // ground on it does
    });
    both("a person expires, the chair turned", [](Sys& s) {
        Scene patch;
        for (int i = 0; i < 5; ++i) for (int j = 0; j < 5; ++j) patch.put(0.85 + 0.1 * i, 0.05 + 0.1 * j, ground());
        s.put(patch, {}, 0); s.put(one(AX, AY, hazard(9)), {}, 0.1);
        s.put(none, {}, 2.2);
        const t::Pose turned{0, 0, 35 * PI / 180};
        s.put(none, {0, 0, 0.3}, 2.3); s.put(none, turned, 2.4);
        const size_t i = idx(std::cos(turned.yaw) * AX + std::sin(turned.yaw) * AY, -std::sin(turned.yaw) * AX + std::cos(turned.yaw) * AY);
        SHOWS(s.at(turned, 2.4), i, 0);
    });
    both("a wall expires, ground beside it was seen later", [](Sys& s) {
        history(s); s.put(one(AX, AY, hazard(5)), {}, 0.8); s.put(one(1.15, AY, ground()), {}, 0.9);
        SHOWS(s.at(P6, 20.7), A, 5); SHOWS(s.at(P6, 20.81), A, 0);
    });
    both("a wall expires by distance", [](Sys& s) {
        s.put(one(AX, AY, ground()), {}, 0); s.put(one(AX, AY, hazard(5)), {}, 0.01);
        for (int k = 1; k <= 10; ++k) s.put(none, {k % 2 ? -1.0 : 0.0, 0, 0}, 0.4 * k);
        s.put(one(1.15, AY, ground()), {}, 4.1);
        s.put(none, P6, 4.2);
        SHOWS(s.at(P6, 4.2), A, 0);
    });
    both("a person far away expires, ground beside it", [](Sys& s) {
        const size_t F = idx(5.05, AY);
        s.put(one(5.05, AY, hazard(9)), {}, 0); s.put(one(4.95, AY, ground()), {}, 2.01);
        CHECK(!plain_floor(s.at({}, 2.01), F));
    });
    both("a stopped stream: an inferred person goes, and so do the objects", [](Sys& s) {
        s.put(one(5.05, AY, hazard(9)), {}, 0);
        CHECK(s.at({}, 0).cls[idx(4.95, AY)] == 9);
        CHECK(s.at({}, 19.9).cls[idx(4.95, AY)] != 9);
    });
    both("a stopped stream: walls and their object", [](Sys& s) {
        Scene w; for (int i = 0; i < 4; ++i) w.put(AX, AY + 0.1 * i, hazard(5));
        s.put(w, {}, 0);
        SHOWS(s.at({}, 19.9), A, 5); CHECK(s.objects(19.9) == 1);
        CHECK(unknown(s.at({}, 20.1), A)); CHECK(s.objects(20.1) == 0);
    });
}

// 2. An unresolved view reaches as far as a hazard does, and ground must cover it whole. Once is enough.
void unresolved_views() {
    both("8 cm on, floor beside it", [](Sys& s) {
        history(s); s.put(one(AX, AY, unresolved()), {}, 0.8);
        const t::Pose p{0.08, 0, 0};
        s.put(Scene().put(0.85, AY, ground()).put(0.95, AY, ground()), p, 0.9);
        auto o = s.at(p, 0.9);
        SHOWS(o, idx(1.05, AY), 0);               // world [1.08, 1.18)
        SHOWS(s.at({}, 0.9), A, 0);
        s.put(none, {}, 1.0); SHOWS(s.at({}, 1.0), A, 0);
        s.put(one(AX, AY, ground()), {}, 1.1); SHOWS(s.at({}, 1.1), A, 1);
    });
    both("seen unresolved 8 cm on, then back", [](Sys& s) {
        history(s); s.put(one(AX, AY, unresolved()), {0.08, 0, 0}, 0.8);    // world [1.08, 1.18)
        s.put(none, {}, 0.9);
        const auto o = s.at({}, 0.9);
        SHOWS(o, A, 0); SHOWS(o, A + 1, 0); CHECK(o.cls[A + 2] == 1);
    });
}

// 4. A hazard at the rim of the window outlives a step of the window.
void window_edge() {
    for (int cls : {5, 3, 9})
        both("a hazard at the rim, the window rolls", [cls](Sys& s) {
            const size_t E = idx(7.95, AY);
            s.put(one(7.95, AY, hazard(cls)), {0.09, 0, 0}, 0);
            s.put(one(7.95, AY, ground()), {0.10, 0, 0}, 0.1);
            SHOWS(s.at({0.10, 0, 0}, 0.1), E, cls);
        });
    both("1 cm to and fro over a boundary of the window", [](Sys& s) {
        for (double side : {7.95, -7.95}) {
            const double base = side > 0 ? 0 : 5;           // in time
            s.put(one(side, AY, hazard(5)), {}, base);
            for (int k = 1; k <= 8; ++k) s.put(none, {(side > 0 ? -0.01 : 0.01) * (k % 2) + (k % 3 == 2 ? 0.1 * (side > 0 ? -1 : 1) : 0), 0, 0}, base + 0.1 * k);
            s.put(one(side, AY, ground()), {}, base + 0.9);
            SHOWS(s.at({}, base + 0.9), idx(side, AY), 5);
        }
    });
    both("what left the memory comes back as unknown", [](Sys& s) {
        const size_t E = idx(7.95, AY);
        s.put(one(7.95, AY, ground()), {}, 0); SHOWS(s.at({}, 0), E, 1);
        for (int k = 1; k <= 4; ++k) s.put(none, {-0.3 * k, 0, 0}, 0.1 * k);
        for (int k = 3; k >= 0; --k) s.put(none, {-0.3 * k, 0, 0}, 0.8 - 0.1 * k);
        CHECK(s.at({}, 0.8).observed[E] == 255);
    });
}

// 5. Bands and age are those of the parts an output cell touches.
void bands_and_age() {
    both("walls of two bands, 9 cm apart", [](Sys& s) {
        Scene rows, low, high;
        for (int j = 0; j < 4; ++j) {
            for (int i = 0; i < 13; ++i) rows.put(AX + 0.1 * i, AY + 0.1 * j, ground());
            Obs a = hazard(5), b = hazard(5); b.band = 8;
            low.put(AX, AY + 0.1 * j, a); high.put(AX, AY + 0.1 * j, b);
        }
        for (int k = 0; k < 8; ++k) s.put(rows, {}, 0.1 * k);
        s.put(low, {}, 0.8);
        const t::Pose p{0.09, 0, 0};
        s.put(high, p, 0.9);
        const auto o = s.at(p, 0.9);
        const size_t i = idx(0.95, AY), j = idx(1.05, AY);  // world [0.99, 1.09), [1.09, 1.19)
        CHECKF(o.cls[i] == 5 && o.height_band[i] == 14, "class %d bands %d", o.cls[i], o.height_band[i]);
        CHECK(o.cls[j] == 5 && (o.height_band[j] & 8) && o.age[j] == 0);
        CHECK(s.objects(0.9) == 1);
        CHECK(s.at({}, 0.9).height_band[idx(1.15, AY)] == 8);
    });
    both("a person, and another beside him later", [](Sys& s) {
        history(s); s.put(one(AX, AY, hazard(9)), {}, 0.8);
        for (int k = 1; k <= 4; ++k) s.put(none, {}, 0.8 + 0.4 * k);
        s.put(one(AX, AY, hazard(9)), {0.09, 0, 0}, 2.7);   // world [1.09, 1.19)
        const t::Pose p{-0.04, 0, 0};                       // its cell over world [0.96, 1.06)
        SHOWS(s.at(p, 2.75), A, 9);
        SHOWS(s.at(p, 4.5), A, 0);                          // the first is long gone
        const auto o = s.at({0.09, 0, 0}, 4.5);
        CHECKF(o.cls[A] == 9 && o.age[A] == 18, "class %d age %d", o.cls[A], o.age[A]);
    });
}

// What an unknown cell says: nothing of heights and steps, and its freshness is that of the parts it reaches.
bool no_heights(const t::Out& o, size_t i) { return o.elevation[i] == NOEL && o.elevation_conf[i] == 0 && o.step[i] == -128 && o.sigma[i] == 255; }
void unknown_cells() {
    both("ground on the other end of the cell", [](Sys& s) {
        s.put(one(AX, AY, unresolved()), {}, 0);
        s.put(one(0.95, AY, ground()), {0.04, 0, 0}, 1);    // to 1.04 m
        const auto o = s.at(P6, 1);                         // A over [1.06, 1.16)
        CHECKF(unknown(o, A) && o.observed[A] >= 1 && o.observed[A] < 254 && o.age[A] == 10, "class %d observed %d age %d", o.cls[A], o.observed[A], o.age[A]);
        CHECK(o.observed[A] == 1 || o.observed[A] == 3);    // the integration confirms the gap with two frames
        CHECK(s.at({}, 1).age[A] == 0);                     // the whole cell holds what was just seen
    });
    both("a fresh look at most of the cell", [](Sys& s) {
        history(s); s.put(one(AX, AY, unresolved()), {}, 0.8);
        s.put(Scene().put(0.85, AY, ground()).put(0.95, AY, ground()), {0.08, 0, 0}, 0.9);
        const auto o = s.at({}, 0.9);
        CHECK(unknown(o, A) && no_heights(o, A));
        CHECK(!no_heights(o, A + 2));
    });
    {   // the slices of a cell, 2.5 cm each
        t::Memory m(kRig);
        CHECK(m.update(one(AX, AY, unresolved()).frame(), {}, 0) == t::Update::ACCEPTED);
        CHECK(m.update(one(0.95, AY, ground()).frame(), {0.04, 0, 0}, 1) == t::Update::ACCEPTED);
        const auto o = m.publish({}, 0.025, 160);
        auto at = [&](double x, double y) { return size_t(std::lround((y - o.origin) / o.res)) * 160 + size_t(std::lround((x - o.origin) / o.res)); };
        for (int k = 0; k < 4; ++k) {
            const size_t i = at(1.0125 + 0.025 * k, 0.2625);
            CHECKF(o.cls[i] == (k == 0) && o.observed[i] == (k > 0) && o.age[i] == (k > 0 ? 10 : 0), "slice %d: class %d observed %d age %d", k, o.cls[i], o.observed[i], o.age[i]);
        }
    }
    {   // a cell of which one end is floor just seen, and the other was never seen: the published cell over the seam
        t::Memory m(kRig);
        CHECK(m.update(one(AX, AY, ground()).frame(), {}, 0) == t::Update::ACCEPTED);
        const auto o = m.publish({0.05, 0, 0});
        CHECK(unknown(o, A) && o.observed[A] == 0 && no_heights(o, A));
    }
    {   // and the memory's own cells, for a reader of fused(): a smoothed height alone is no class
        t::Memory m(kRig);
        CHECK(m.update(one(AX, AY, ground()).frame(), {}, 0) == t::Update::ACCEPTED);
        const auto F = m.fused(0);
        int blank = 0, heights = 0;
        for (size_t i = 0; i < F.cls.size(); ++i) if (!F.cls[i]) { ++blank; heights += std::isfinite(F.elev[i]) || std::isfinite(F.step[i]) || F.elev_conf[i] != 0; }
        CHECKF(blank > 0 && heights == 0, "%d of %d unknown cells with a height", heights, blank);
    }
    both("a floor of two ages beside what was never seen", [](Sys& s) {
        s.put(Scene().put(AX, AY, ground()).put(1.15, AY, ground()), {}, 0);
        s.put(one(1.15, AY, ground()), {}, 1);              // [1.1, 1.2) is new, [1.0, 1.1) is not
        s.put(one(0.95, AY, ground()), {0.07, 0, 0}, 1.1);  // and [0.97, 1.07) is newer still
        const auto o = s.at({0.03, 0.05, 0}, 1.1);          // A over [1.03, 1.13) x [0.25, 0.35): half of it never seen
        CHECKF(unknown(o, A) && o.age[A] == 0, "age %d", o.age[A]);
        const auto q = s.at({0.08, 0.05, 0}, 1.1);          // over [1.08, 1.18): it misses the newest
        CHECKF(unknown(q, A) && q.age[A] == 1, "age %d", q.age[A]);
    });
    {   // the floor beside an expired hazard, in one memory cell: its class has a confidence
        t::Memory m(kRig);
        for (int k = 0; k < 3; ++k) CHECK(m.update(strip().frame(), {}, 0.1 * k) == t::Update::ACCEPTED);
        CHECK(m.update(one(AX, AY, hazard(9)).frame(), {0.05, 0, 0}, 0.3) == t::Update::ACCEPTED);  // [1.05, 1.15)
        const auto o = m.publish({}, 0.05, 160, 2.4);
        const size_t i = size_t(std::lround((0.275 - o.origin) / o.res)) * 160 + size_t(std::lround((1.025 - o.origin) / o.res));
        CHECKF(o.cls[i] == 1 && o.class_conf[i] > 0 && o.cls[i + 1] == 0, "classes %d and %d, confidence %d", o.cls[i], o.cls[i + 1], o.class_conf[i]);
    }
    // what a neighbour guessed from a direct sight expires with it
    both("an inferred person goes with the direct one", [](Sys& s) {
        const size_t Q = idx(4.95, AY);
        s.put(one(5.05, AY, hazard(9)), {}, 0);
        CHECK(s.at({}, 1.99).cls[Q] == 9);
        for (double t : {2.01, 5.0}) CHECKF(s.at({}, t).cls[Q] == 0, "%.2f s: %d", t, s.at({}, t).cls[Q]);
        s.put(none, {}, 1.9); CHECK(s.at({}, 1.9).cls[Q] == 9);
        s.put(none, {}, 2.1); s.put(none, {}, 3.0);
        CHECK(s.at({}, 3.0).cls[Q] == 0);
        s.put(one(5.05, AY, hazard(9)), {}, 3.1); CHECK(s.at({}, 3.1).cls[Q] == 9);
    });
    both("an inferred wall too", [](Sys& s) {
        const size_t Q = idx(4.95, AY);
        for (int k = 0; k < 8; ++k) s.put(one(5.05, AY, hazard(5)), {}, 0.1 * k);
        s.put(one(4.85, AY, ground()), {}, 10);             // its kernel keeps the neighbour's cell alive
        CHECK(s.at({}, 20.69).cls[Q] == 5);
        CHECK(s.at({}, 20.71).cls[Q] == 0);
        s.put(none, {}, 20.8); CHECK(s.at({}, 20.8).cls[Q] == 0);
    });
    {   // an invalid resolution or size shows nothing; only 0 stands for the default
        t::Memory m(kRig);
        CHECK(m.update(strip().frame(), {}, 0) == t::Update::ACCEPTED);
        const double nan = std::numeric_limits<double>::quiet_NaN(), inf = std::numeric_limits<double>::infinity();
        auto empty = [](const t::Out& o) { return o.cls.size() == size_t(o.size) * size_t(o.size) && std::all_of(o.observed.begin(), o.observed.end(), [](uint8_t v) { return v == 255; }); };
        for (double res : {-1.0, -0.1, nan, inf, -inf}) CHECKF(empty(m.publish({}, res)), "resolution %g", res);
        CHECK(empty(m.publish({}, 0, -1)) && empty(m.publish({}, 0, 2000)));
        CHECK(m.publish({}, 0).cls[A] == 1 && m.publish({}, 0.1, 160).cls[A] == 1);
    }
}

// Touching and covering at the edge itself. An overlap counts, and so does a gap; sharing an edge is neither. d: how far
// something is moved over the edge, in m. On both axes, in the axes of the memory and turned by 90 and 45 degrees.
void the_edge() {
    const double moves[] = {0, 2e-8, -2e-8, 0.5e-6, -0.5e-6, 2e-6, -2e-6};
    const auto patch = [](double x0, double y0) {
        Scene f;
        for (int j = -3; j <= 3; ++j) for (int i = -3; i <= 3; ++i) f.put(x0 + 0.1 * i, y0 + 0.1 * j, ground());
        return f;
    };
    // the pose at which the middle of the input cell i lies at (X, Y)
    const auto over = [](size_t i, double X, double Y, double yaw) {
        const double x = O + double(i % N) * RES, y = O + double(i / N) * RES, c = std::cos(yaw), s = std::sin(yaw);
        return t::Pose{X - c * x + s * y, Y - s * x - c * y, yaw};
    };
    const auto cell_at = [](double X, double Y, double yaw) { return idx(std::cos(yaw) * X + std::sin(yaw) * Y, -std::sin(yaw) * X + std::cos(yaw) * Y); };
    for (double d : moves)
        for (int ax = 0; ax < 2; ++ax)
            for (double yaw : {0.0, PI / 2}) {
                char what[96];
                std::snprintf(what, sizeof what, "%+.2f um along %c, %g deg", d * 1e6, "xy"[ax], yaw * 180 / PI);
                const double ux = ax ? 0 : 1, uy = ax ? 1 : 0, X = 1.05, Y = 0.25;      // the cell under test, in the odometry frame
                const size_t i = cell_at(X, Y, yaw), wall = cell_at(X + 0.1 * ux, Y + 0.1 * uy, yaw);
                const t::Pose at = over(i, X, Y, yaw), moved = over(i, X + d * ux, Y + d * uy, yaw), back = over(i, X - d * ux, Y - d * uy, yaw);
                both(what, [&](Sys& s) {            // a wall beside it reaches over the edge
                    s.put(Scene().set(i, ground()), at, 0); s.put(Scene().set(wall, hazard(5)), back, 0.1);
                    SHOWS(s.at(at, 0.1), i, d > 0 ? 5 : 1);
                });
                both(what, [&](Sys& s) {            // the published cell reaches over the edge of the wall's
                    s.put(patch(O + double(i % N) * RES, O + double(i / N) * RES).set(wall, hazard(5)), at, 0);
                    SHOWS(s.at(moved, 0), i, d > 0 ? 5 : 1);
                });
                both(what, [&](Sys& s) {            // the only ground leaves a strip of it open
                    s.put(Scene().set(i, ground()), moved, 0);
                    SHOWS(s.at(at, 0), i, d == 0);
                });
            }
    const double half = 0.05 * std::sqrt(2.0);
    for (double d : moves) {
        char what[96];
        std::snprintf(what, sizeof what, "a corner %+.2f um over the edge", d * 1e6);
        both(what, [&](Sys& s) {                    // of the published cell, over that of a wall in [1.1, 1.2)
            s.put(patch(1.05, 0.25).put(1.15, 0.25, hazard(5)), {}, 0);
            const size_t i = cell_at(1.1 - half, 0.25, PI / 4);
            SHOWS(s.at(over(i, 1.1 - half + d, 0.25, PI / 4), 0.1), i, d > 0 ? 5 : 1);
        });
        both(what, [&](Sys& s) {                    // of a wall's input cell, over that of the published [1.0, 1.1)
            s.put(patch(1.05, 0.25), {}, 0);
            const size_t i = cell_at(1.1 + half, 0.25, PI / 4);
            s.put(Scene().set(i, hazard(5)), over(i, 1.1 + half - d, 0.25, PI / 4), 0.15);
            SHOWS(s.at({}, 0.3), A, d > 0 ? 5 : 1);
        });
    }
    // rounding does not count: whole cells of floor around one wall, on aligned poses near and far, stay as they are
    for (double far : {0.0, 300.0, -70000.0})
        both("aligned poses", [&](Sys& s) {
            s.put(patch(1.05, 0.25).put(1.15, 0.25, hazard(5)), {far, far, 0}, 0);
            for (int k = 0; k < 30; ++k) {
                const int dx = k % 7 - 3, dy = k % 5 - 2;
                const t::Pose p{far + 0.1 * dx, far + 0.1 * dy, 0};
                const Scene f = patch(1.05 - 0.1 * dx, 0.25 - 0.1 * dy).put(1.15 - 0.1 * dx, 0.25 - 0.1 * dy, hazard(5));
                s.put(f, p, 0.1 * (k + 1));
                const auto o = s.at({far, far, 0}, 0.1 * (k + 1) + 0.05);
                int wrong = 0;
                for (int j = -3; j <= 3; ++j) for (int i = -3; i <= 3; ++i) wrong += o.cls[idx(1.05 + 0.1 * i, 0.25 + 0.1 * j)] != (i == 1 && j == 0 ? 5 : 1);
                CHECKF(wrong == 0, "%g m, frame %d: %d cells", far, k, wrong);
            }
        });
}

// The smaller points: a hazard seen again before it was cleared, and the step that names the class.
void scores_and_steps() {
    both("wall, floor, floor, wall: five more", [](Sys& s) {
        double time = 0;
        for (int w : {1, 0, 0, 1, 0, 0, 0, 0}) s.put(one(AX, AY, w ? hazard(5) : ground()), {}, time += 0.1);
        SHOWS(s.at({}, time), A, 5);
        s.put(one(AX, AY, ground()), {}, time += 0.1); SHOWS(s.at({}, time), A, 1);
    });
    both("up 15 cm, then down 50: the greater names it", [](Sys& s) {
        Scene k; const int e[] = {0, 15, -35};
        for (int i = 0; i < 3; ++i) { Obs o = ground(); o.sigma = 1; o.elev = e[i]; k.put(0.95 + 0.1 * i, AY, o); }
        s.put(k, {}, 0);
        const auto o = s.at({}, 0);
        CHECKF(o.cls[A] == 3 && o.step[A] == -50, "class %d step %d", o.cls[A], o.step[A]);
        CHECKF(o.cls[A + 1] == 3 && o.step[A + 1] == 50, "class %d step %d", o.cls[A + 1], o.step[A + 1]);
    });
}

// 3. A frame the map does not take changes nothing, whatever it claims to start.
void transactions() {
    const t::Pose bad{std::numeric_limits<double>::quiet_NaN(), 0, 0};
    const Scene wall = one(AX, AY, hazard(5)), floor = one(AX, AY, ground());
    {
        Chain c;
        for (int k = 0; k < 3; ++k) c.send(wall, {}, 0.1 * k);
        SHOWS(c.memory().publish({}), A, 5);
        c.send(floor, {}, 0.3, 1); c.send(floor, {}, 0.4, 1);
        CHECK(!c.send(floor, bad, 0.5, 1));                 // the epoch's first frame has no pose
        SHOWS(c.memory().publish({}), A, 5);
        CHECK(c.send(floor, {}, 0.6));                      // the old stream goes on
        SHOWS(c.memory().publish({}), A, 5);
        for (int k = 0; k < 3; ++k) c.send(floor, {}, 0.7 + 0.1 * k, 1);
        SHOWS(c.memory().publish({}), A, 1);            // and a sound one is taken
        CHECK(c.memory().publish({}).sigma[A] == 3);    // whose heights are the truth's, without the cameras' bias
        CHECK(c.map.count(t::Update::BAD_POSE) == 1);
    }
    {   // a relocation: the last frame of it starts the new map; a refusal between two of them breaks the run
        Chain c;
        const t::Pose there{30, 0, 0};
        for (int k = 0; k < 3; ++k) c.send(wall, {}, 0.1 * k);
        double time = 0.3;
        for (const t::Pose& p : {there, bad, there, bad, there}) CHECK(!c.send(floor, p, time += 0.05));
        SHOWS(c.memory().publish({}), A, 5);
        CHECK(c.map.relocations() == 0);
        CHECK(!c.send(floor, there, time += 0.05) && c.send(floor, there, time += 0.05));
        CHECK(c.map.relocations() == 1);
        SHOWS(c.memory().publish(there), A, 1);
    }
    {   // the same when the refused frame would have started another map: another source, and no pose for its third frame
        Chain c;
        const t::Pose there{30, 0, 0};
        CHECK(c.send(wall, {}, 0));
        CHECK(!c.send(floor, there, 0.05) && !c.send(floor, there, 0.10));
        CHECK(!c.send(floor, {}, 0.15, 1) && !c.send(floor, {}, 0.20, 1) && !c.send(floor, bad, 0.25, 1));
        CHECK(c.map.count(t::Update::BAD_POSE) == 1);
        const auto before = c.memory().publish({});
        SHOWS(before, A, 5);
        for (double at : {0.30, 0.35}) {            // not the third in a row, nor the fourth: a run starts over
            CHECK(!c.send(floor, there, at));
            CHECK(c.map.relocations() == 0);
            const auto o = c.memory().publish({});
            CHECK(o.cls == before.cls && o.age == before.age && o.elevation == before.elevation);
        }
        CHECK(c.send(floor, there, 0.40));
        CHECK(c.map.relocations() == 1);
        SHOWS(c.memory().publish(there), A, 1);
    }
    {   // a gap that is confirmed, by a frame that is then refused: the next may not pass as the confirmed one
        Chain c;
        for (int k = 0; k < 3; ++k) c.send(wall, {}, 0.1 * k);
        c.send(floor, {}, 5.0); c.send(floor, {}, 5.1);
        CHECK(!c.send(floor, bad, 5.2));
        SHOWS(c.memory().publish({}), A, 5);
        int k = 0;
        while (k < 5 && !c.send(none, {}, 5.3 + 0.1 * k)) ++k;
        CHECKF(k <= 3, "%d", k);
        SHOWS(c.memory().publish({}), A, 5);
    }
}

// A wrong first stamp, then a sound stream from 1.1 s on, 10 Hz: however far ahead it was, at most six are refused.
void recovery() {
    int most = 0;
    for (double wrong : {1.15, 1.2, 1.35, 1.5, 1.55, 1.599, 1.6, 1.601, 1.65, 1.7, 1.75, 1.8, 1.801, 1.85, 1.9, 2.0, 2.5, 4.0, 100.0, 1e6}) {
        Chain c;
        CHECK(c.send(one(AX, AY, hazard(5)), {}, wrong));
        int refused = 0, again = 0; bool took = false;
        for (int k = 0; k < 16; ++k) {
            const bool ok = c.send(one(AX, AY, ground()), {}, 1.1 + 0.1 * k);
            if (ok) took = true; else ++(took ? again : refused);
        }
        CHECKF(refused <= 6 && again == 0, "%g s: %d refused, %d later", wrong, refused, again);
        CHECK(c.memory().last_stamp() < 4);
        most = std::max(most, refused);
    }
    CHECK(most == 6);
    {   // an old frame or two that arrive late start nothing while the stream lives, nor do near ones alone
        Chain c;
        for (int k = 0; k <= 10; ++k) CHECK(c.send(none, {}, 0.1 * k));
        CHECK(!c.send(none, {}, 0.3) && !c.send(none, {}, 0.6));    // the first is far back, the second near and after it
        CHECK(c.send(none, {}, 1.1));
        CHECK(!c.send(none, {}, 0.7) && !c.send(none, {}, 0.8) && !c.send(none, {}, 0.9) && !c.send(none, {}, 1.0));
        CHECK(c.send(none, {}, 1.2));
        CHECK(c.map.stats().epochs == 1);
        CHECK(!c.send(none, {}, 0.3) && !c.send(none, {}, 0.8) && !c.send(none, {}, 0.8));       // a repeated stamp does not follow
        CHECK(c.map.stats().epochs == 1);
    }
}

// Without a frame for more than 0.5 s, for whatever reason, the published grid shows no clear cell and keeps its warnings.
void blind() {
    const size_t P = idx(3.05, AY), W = idx(4.05, AY);
    const Scene view = strip().put(3.05, AY, hazard(9)).put(4.05, AY, hazard(5));
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const auto clear_cells = [](const t::Grid& g) { return std::count_if(g.out.cls.begin(), g.out.cls.end(), [](uint8_t v) { return v == 1 || v == 4; }); };
    enum { NOTHING, REFUSED, LATE };
    for (int how : {NOTHING, REFUSED, LATE}) {
        Chain c;
        CHECK(c.map.publish({}, 1).sight == t::Sight::NEVER && !c.map.publish({}, 1).valid());
        for (int k = 0; k < 8; ++k) CHECK(c.send(view, {}, 0.1 * k));
        const double last = Chain::on_map_clock(0.7);
        const auto at = [&](double time) { return c.map.publish({}, Chain::on_map_clock(time)); };
        CHECK(at(0.7).valid() && at(0.7).out.cls[A] == 1 && at(0.7).epoch == c.map.epoch());
        for (int n = 1; n <= 30; ++n) {
            const double time = 0.7 + 0.1 * n;
            if (how == REFUSED) CHECK(!c.send(view, {nan, 0, 0}, time));
            const double taken = how == LATE ? time - 0.6 : 0.7;    // the first late frame is a repetition
            if (how == LATE && n > 6) CHECKF(c.send(view, {}, taken), "late, %d", n);
            const auto g = at(time);
            const bool live = n <= 5;
            CHECKF(g.valid() == live, "%d: frame %d", how, n);
            CHECK(g.sight == (live ? t::Sight::LIVE : how == REFUSED ? t::Sight::REFUSED : t::Sight::STALE));
            CHECK(how == LATE || std::fabs(g.last_taken - last) < 1e-6);
            CHECK(g.refused == (how == REFUSED ? uint64_t(n) : 0));
            CHECKF((clear_cells(g) > 0) == live, "%d clear cells after %d", int(clear_cells(g)), n);
            SHOWS(g.out, W, 5);
            SHOWS(g.out, P, how == LATE || n <= 20 ? 9 : 0);        // a person not seen for 2 s is unknown, not floor
            if (!live) CHECK(unknown(g.out, A) && g.out.elevation[A] == NOEL && g.out.step[A] == -128 && g.out.elevation_conf[A] == 0 && g.out.sigma[A] == 255 && !(g.out.height_band[A] & 1));
        }
        CHECK(c.map.objects(1, Chain::on_map_clock(3.7)).size() >= 1);
        // the floor comes back with the next frame taken: the first after refused ones, the third after a gap
        const int need = how == REFUSED ? 1 : 3;
        for (int k = 1; k <= need; ++k) { const bool ok = c.send(view, {}, 3.7 + 0.1 * k); CHECKF(ok == (k == need), "%d: recovery %d", how, k); CHECK(at(3.7 + 0.1 * k).valid() == ok); }
        const auto g = at(3.7 + 0.1 * need);
        SHOWS(g.out, A, 1); SHOWS(g.out, P, 9); CHECK(g.refused == 0);
    }
    Chain c;                                            // without a sound time there is no grid
    for (int k = 0; k < 8; ++k) CHECK(c.send(view, {}, 0.1 * k));
    for (double now : {nan, 0.0, Chain::on_map_clock(0.6), std::numeric_limits<double>::infinity()}) {
        const auto g = c.map.publish({}, now);
        CHECK(g.sight == t::Sight::NO_TIME && !g.valid() && std::all_of(g.out.observed.begin(), g.out.observed.end(), [](uint8_t v) { return v == 255; }));
    }
    c.map.clear(); CHECK(c.map.publish({}, Chain::on_map_clock(0.7)).sight == t::Sight::NEVER);
    t::Params p; p.blind_s = 0.2;                       // another limit
    Chain d(kRig, p);
    CHECK(d.send(view, {}, 0) && d.map.publish({}, Chain::on_map_clock(0.2)).valid() && !d.map.publish({}, Chain::on_map_clock(0.21)).valid());
    for (double bad : {0.0, -1.0, 2.1, nan}) {
        p.blind_s = bad; bool thrown = false;
        try { Chain e(kRig, p); } catch (const std::invalid_argument&) { thrown = true; }
        CHECKF(thrown, "blind_s %g", bad);
    }
}

// The evidence while every frame is refused: it stays, older by the time that passed, and goes when its time is over.
void refusals() {
    Chain c;
    const auto at = [&](double time) { return c.memory().publish({}, 0, 0, Chain::on_map_clock(time)); };     // the evidence below the grid
    for (int k = 0; k < 8; ++k) CHECK(c.send(strip().put(3.05, AY, hazard(9)).put(4.05, AY, hazard(5)), {}, 0.1 * k));
    const size_t P = idx(3.05, AY), W = idx(4.05, AY);
    const double last = Chain::on_map_clock(0.7);
    CHECK(c.map.refused() == 0 && std::fabs(c.map.last_taken() - last) < 1e-6);
    const double nan = std::numeric_limits<double>::quiet_NaN();
    for (int n = 1; n <= 210; ++n) {
        const double time = 0.7 + 0.1 * n;
        if (n % 2) CHECK(!c.send(strip(), {nan, 0, 0}, time));      // no pose
        else {                                                      // a packet that check_frame refuses
            ff::Frame f = packet(strip(), ++c.seq, Chain::ns(time), c.now += 10 * MS);
            f.plane(7)[A + 40 * 160] = 1;                           // points on an unseen cell
            c.map.on_header(*f.h); c.map.on_chunk(0, f.ref());
            c.map.pump(c.now, [](const ::ara::spr::frame::Header&, t::Pose&) { return true; });
        }
        CHECKF(c.map.refused() == uint64_t(n), "%d refused, counted %llu", n, (unsigned long long)c.map.refused());
        CHECK(std::fabs(c.map.last_taken() - last) < 1e-6);
        if (n == 1 || n == 19 || n == 199) {
            const auto o = at(time);
            SHOWS(o, A, 1); SHOWS(o, W, 5); CHECKF(o.age[A] == n && o.age[W] == n, "age %d after %d", o.age[A], n);
            SHOWS(o, P, n < 20 ? 9 : 0);
        }
        if (n == 21) SHOWS(at(time), P, 0);                         // 2 s
        if (n == 201 || n == 210) {                                 // 20 s: nothing is left
            const auto o = at(time);
            CHECK(std::all_of(o.cls.begin(), o.cls.end(), [](uint8_t v) { return v == 0; }));
        }
    }
    CHECK(c.map.refused() == 210);
    c.map.clear(); CHECK(c.map.refused() == 0 && std::isnan(c.map.last_taken()));
    CHECK(c.send(strip(), {}, 22) && c.map.refused() == 0);
}

// What the map tolerates of the localisation, and what it does not (terrain/README.md, Limits). The chair stands still at
// zero; the reported pose has moved by e since the wall was seen. The wall fills the cell at A.
void registration() {
    const auto shown = [](Sys& s, double e, bool floor_seen, int frames, double step) {
        Scene around;
        for (int j = -3; j <= 3; ++j) for (int i = -3; i <= 3; ++i) if (i || j) around.put(AX + 0.1 * i, AY + 0.1 * j, ground());
        for (int k = 0; k < 8; ++k) s.put(Scene(around).set(A, ground()), {}, 0.1 * k);
        s.put(Scene(around).set(A, hazard(5)), {}, 0.8);
        for (int k = 1; k <= frames; ++k) s.put(floor_seen ? around : none, {std::min(e, step * k), 0, 0}, 0.8 + 0.1 * k);
        return int(s.at({e, 0, 0}, 0.8 + 0.1 * frames).cls[A]);      // at the wall's true place
    };
    for (bool floor_seen : {false, true})
        both("an error of up to 2.5 cm", [&](Sys& s) { CHECK(shown(s, 0.025, floor_seen, 8, 0.025) == 5); });
    // hazard and ground each wrong by e, in opposite directions: at the bound of 2.5 cm the wall stays, at 5 cm it is gone
    both("hazard and ground each wrong by e", [&](Sys& s) {
        for (double e : {0.025, 0.05}) {
            const double base = e < 0.03 ? 0 : 3;
            Scene around;
            for (int j = -3; j <= 3; ++j) for (int i = -3; i <= 3; ++i) if (i || j) around.put(AX + 0.1 * i, AY + 0.1 * j, ground());
            for (int k = 0; k < 8; ++k) s.put(Scene(around).set(A, ground()), {}, base + 0.1 * k);
            s.put(Scene(around).set(A, hazard(5)), {-e, 0, 0}, base + 0.8);
            for (int k = 0; k < 8; ++k) s.put(around, {k % 2 ? e : -e, 0, 0}, base + 0.9 + 0.1 * k);
            SHOWS(s.at({}, base + 1.6), A, e < 0.03 ? 5 : 1);
        }
    });
    // A LIMIT, not a wish: neither the speed limit nor the agreement of increments sees 2 cm a frame
    both("a drift of 2 cm a frame", [&](Sys& s) { CHECK(shown(s, 0.2, false, 10, 0.02) == 1); });
}

// A reset declared by the caller, and the token that says in which frame of coordinates the map is.
void declared_reset() {
    Chain c;
    const t::Pose bad{std::numeric_limits<double>::quiet_NaN(), 0, 0}, there{30, 0, 0};
    const uint64_t none_yet = c.map.epoch();
    CHECK(c.send(one(AX, AY, ground()), {}, 0));
    const uint64_t first = c.map.epoch();
    CHECK(first != none_yet);
    SHOWS(c.memory().publish({}), A, 1);
    c.map.clear();
    const uint64_t cleared = c.map.epoch();
    CHECK(cleared != first && !c.memory().started());
    auto dark = [&] { const auto o = c.memory().publish({}); return std::all_of(o.observed.begin(), o.observed.end(), [](uint8_t v) { return v == 255; }) && c.memory().objects(1).empty(); };
    CHECK(dark());
    CHECK(!c.send(one(AX, AY, ground()), bad, 0.1));        // the first frame of the new run has no pose
    CHECK(dark() && c.map.epoch() == cleared);              // the old floor is not shown at the same numbers
    CHECK(c.send(one(AX, AY, hazard(5)), {}, 0.2));
    CHECK(c.map.epoch() != cleared && c.map.epoch() != first);
    SHOWS(c.memory().publish({}), A, 5);
    const uint64_t second = c.map.epoch();
    CHECK(c.send(none, {}, 0.3) && c.map.epoch() == second);
    c.send(none, there, 0.35); c.send(none, there, 0.4); CHECK(c.map.epoch() == second);
    CHECK(c.send(none, there, 0.45) && c.map.epoch() != second);        // a relocation
    const uint64_t third = c.map.epoch();
    c.send(none, {}, 0.5, 1); c.send(none, {}, 0.55, 1); CHECK(c.map.epoch() == third);
    CHECK(c.send(none, {}, 0.6, 1) && c.map.epoch() != third);          // another source
}

// One setting for the pairer and the memory: a slow producer's frames are all taken, and so is the next after a loss.
void cadence() {
    for (double period : {0.02, 0.1, 0.6, 1.0}) {
        t::Params p; p.cadence.period_s = period;
        Chain c(kRig, p);
        int taken = 0;
        for (int k = 0; k < 20; ++k) taken += c.send(one(AX, AY, ground()), {}, period * k);
        CHECKF(taken == 20, "period %.2f s: %d", period, taken);
        CHECK(c.send(none, {}, period * 23.9));             // four lost
        CHECK(!c.send(none, {}, period * 30));
    }
}

}  // namespace

int main() {
    provenance();
    expiry();
    unresolved_views();
    window_edge();
    bands_and_age();
    unknown_cells();
    the_edge();
    scores_and_steps();
    transactions();
    blind();
    refusals();
    registration();
    recovery();
    declared_reset();
    cadence();
    return finish("spr_terrain_rule_test");
}
