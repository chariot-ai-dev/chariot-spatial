// spr_terrain_rule_test — THE RULE of terrain/README.md on fixed traces (HAND-OWNED): a published cell is floor only if
// every part of its area has direct ground newer than every hazard, unresolved view or expiry that touched it. Each
// trace once showed floor where a warning or "unknown" was owed. All run on the memory and on the documented
// integration, packets through terrain::Map.
#include "test/map_fixture.hh"

#include <algorithm>
#include <functional>
#include <limits>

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
    t::Out at(const t::Pose& p, double now) const override { return c.map.memory().publish(p, 0, 0, Chain::on_map_clock(now)); }
    size_t objects(double now) const override { return c.map.memory().objects(1, Chain::on_map_clock(now)).size(); }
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
    {   // the checker refuses an obstacle without a direct point; the memory alone still believes the warning
        Direct a, b; Sys &s = a, &u = b; history(s); history(u);
        for (int cls : {5, 9}) {
            Obs o = hazard(cls); o.points = 0;
            s.put(one(AX, AY, o), {}, 0.8 + 0.1 * (cls == 9)); SHOWS(s.at({}, 0.9), A, cls);
        }
        Obs o = unresolved(); o.points = 0;
        u.put(one(AX, AY, o), {}, 0.8); SHOWS(u.at({}, 0.8), A, 0);
    }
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
        SHOWS(c.map.memory().publish({}), A, 5);
        c.send(floor, {}, 0.3, 1); c.send(floor, {}, 0.4, 1);
        CHECK(!c.send(floor, bad, 0.5, 1));                 // the epoch's first frame has no pose
        SHOWS(c.map.memory().publish({}), A, 5);
        CHECK(c.send(floor, {}, 0.6));                      // the old stream goes on
        SHOWS(c.map.memory().publish({}), A, 5);
        for (int k = 0; k < 3; ++k) c.send(floor, {}, 0.7 + 0.1 * k, 1);
        SHOWS(c.map.memory().publish({}), A, 1);            // and a sound one is taken
        CHECK(c.map.memory().publish({}).sigma[A] == 3);    // whose heights are the truth's, without the cameras' bias
        CHECK(c.map.count(t::Update::BAD_POSE) == 1);
    }
    {   // a relocation: the last frame of it starts the new map; a refusal between two of them breaks the run
        Chain c;
        const t::Pose there{30, 0, 0};
        for (int k = 0; k < 3; ++k) c.send(wall, {}, 0.1 * k);
        double time = 0.3;
        for (const t::Pose& p : {there, bad, there, bad, there}) CHECK(!c.send(floor, p, time += 0.05));
        SHOWS(c.map.memory().publish({}), A, 5);
        CHECK(c.map.relocations() == 0);
        CHECK(!c.send(floor, there, time += 0.05) && c.send(floor, there, time += 0.05));
        CHECK(c.map.relocations() == 1);
        SHOWS(c.map.memory().publish(there), A, 1);
    }
    {   // the same when the refused frame would have started another map: another source, and no pose for its third frame
        Chain c;
        const t::Pose there{30, 0, 0};
        CHECK(c.send(wall, {}, 0));
        CHECK(!c.send(floor, there, 0.05) && !c.send(floor, there, 0.10));
        CHECK(!c.send(floor, {}, 0.15, 1) && !c.send(floor, {}, 0.20, 1) && !c.send(floor, bad, 0.25, 1));
        CHECK(c.map.count(t::Update::BAD_POSE) == 1);
        const auto before = c.map.memory().publish({});
        SHOWS(before, A, 5);
        for (double at : {0.30, 0.35}) {            // not the third in a row, nor the fourth: a run starts over
            CHECK(!c.send(floor, there, at));
            CHECK(c.map.relocations() == 0);
            const auto o = c.map.memory().publish({});
            CHECK(o.cls == before.cls && o.age == before.age && o.elevation == before.elevation);
        }
        CHECK(c.send(floor, there, 0.40));
        CHECK(c.map.relocations() == 1);
        SHOWS(c.map.memory().publish(there), A, 1);
    }
    {   // a gap that is confirmed, by a frame that is then refused: the next may not pass as the confirmed one
        Chain c;
        for (int k = 0; k < 3; ++k) c.send(wall, {}, 0.1 * k);
        c.send(floor, {}, 5.0); c.send(floor, {}, 5.1);
        CHECK(!c.send(floor, bad, 5.2));
        SHOWS(c.map.memory().publish({}), A, 5);
        int k = 0;
        while (k < 5 && !c.send(none, {}, 5.3 + 0.1 * k)) ++k;
        CHECKF(k <= 3, "%d", k);
        SHOWS(c.map.memory().publish({}), A, 5);
    }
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
    scores_and_steps();
    transactions();
    cadence();
    return finish("spr_terrain_rule_test");
}
