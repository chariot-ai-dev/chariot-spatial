// spr_terrain_geometry_test — a turn or a shift loses no hazard, nothing is compared across the window's border, and an
// object's box holds its cells (HAND-OWNED): rules D6 and D10 of terrain/README.md. The map is compared with points of the true shapes, not with the map's own cells.
#include "test/terrain_fixture.hh"

#include <algorithm>
#include <random>

using namespace terrain_fixture;

namespace {

const double PI = std::acos(-1.0);

// the published cell that holds an odometry point, seen from `p`; false outside the grid
bool cell_of(const t::Pose& p, double X, double Y, size_t& i) {
    const double dx = X - p.x, dy = Y - p.y, bx = std::cos(p.yaw) * dx + std::sin(p.yaw) * dy, by = -std::sin(p.yaw) * dx + std::cos(p.yaw) * dy;
    const double fx = std::floor((bx - O) / RES + 0.5), fy = std::floor((by - O) / RES + 0.5);
    if (fx < 0 || fy < 0 || fx >= N || fy >= N) return false;
    i = size_t(fy) * N + size_t(fx);
    return true;
}

// how many points of the 10 cm square centred at (X, Y) the published grid for which `want` is false
template <class Pred> int missed(const t::Pose& p, double X, double Y, Pred want) {
    int n = 0;
    for (int a = -4; a <= 4; ++a)
        for (int b = -4; b <= 4; ++b) {
            size_t i;
            if (cell_of(p, X + a * 0.012, Y + b * 0.012, i)) n += !want(i);
        }
    return n;
}

void a_turn_loses_nothing() {
    const Scene none;
    for (int cls : {5, 9, 2, 3, 0}) {               // one cell of each, among floor
        Scene s;
        s.fill([](double x, double y, Obs&) { return x > 0.6 && x < 2 && std::fabs(y) < 1; });
        s.put(1.05, 0.25, cls ? hazard(cls) : unresolved());
        t::Memory m(kRig);
        m.update(s.frame(), {}, 0);
        int lost = 0, floor = 0, refused = 0;
        for (int k = 1; k <= 120; ++k) {            // 3 degrees every 15 ms: within a mover's life
            const t::Pose p{0, 0, 3 * k * PI / 180};
            refused += m.update(none.frame(), p, 0.015 * k) != t::Update::ACCEPTED;
            const auto o = m.publish(p);
            lost += missed(p, 1.05, 0.25, [&](size_t i) { return o.observed[i] != 255 && o.cls[i] == cls; });
            floor += missed(p, 1.05, 0.25, [&](size_t i) { return !plain_floor(o, i); });
        }
        CHECKF(lost == 0 && floor == 0 && refused == 0, "class %d: %d points lost, %d as floor", cls, lost, floor);
    }
}

void a_shift_loses_nothing() {
    std::mt19937 g(7);
    std::uniform_real_distribution<double> u(-0.25, 0.25), w(-0.3, 0.3);
    int lost = 0;
    for (int k = 0; k < 200; ++k) {
        t::Memory m(kRig);
        m.update(Scene().put(1.05, 0.25, hazard(5)).frame(), {}, 0);
        const t::Pose p{u(g), u(g) / 2, w(g)};
        const auto o = m.publish(p);
        lost += missed(p, 1.05, 0.25, [&](size_t i) { return occupied(o, i); });
        // finer and coarser grids too
        for (auto [res, size] : {std::pair{0.05, 320}, std::pair{0.4, 40}}) {
            const auto q = m.publish(p, res, size);
            CHECK(std::count(q.cls.begin(), q.cls.end(), 5) > 0);
        }
    }
    CHECKF(lost == 0, "%d", lost);
    // an aligned pose adds nothing: one cell stays one cell
    t::Memory m(kRig);
    m.update(Scene().put(1.05, 0.25, hazard(5)).frame(), {}, 0);
    auto o = m.publish({});
    CHECK(std::count(o.cls.begin(), o.cls.end(), 5) == 1);
    o = m.publish({0.2, -0.1, 0});
    CHECK(std::count(o.cls.begin(), o.cls.end(), 5) == 1);
}

// A thing that does not move, seen once; then the chair moves by less than a cell or turns a little, and sees floor
// everywhere but in the input cells that hold the thing, which it does not see at all. The thing stays.
void floor_beside_it_clears_nothing() {
    std::mt19937 g(3);
    std::uniform_real_distribution<double> u(0, 1);
    int floor = 0, runs = 0, stuck = 0;
    for (int k = 0; k < 60; ++k) {
        const double X = 1.0 + 0.1 * u(g), Y = 0.2 + 0.1 * u(g);    // one point of it
        t::Pose p{0, 0, 0};
        if (k % 3 != 1) { p.x = 0.16 * u(g) - 0.08; p.y = 0.16 * u(g) - 0.08; }
        if (k % 3 != 0) p.yaw = 0.25 * (u(g) - 0.5);
        if (k == 0) p = {0.08, 0, 0};
        const double px = k ? X : 1.09, py = k ? Y : 0.25;
        t::Memory m(kRig);
        const auto near = [](double x, double y, Obs&) { return std::fabs(x - 1) < 0.8 && std::fabs(y) < 0.8; };
        Scene all = Scene().fill(near), seen = all, beside = all;
        size_t i;
        CHECK(cell_of({}, px, py, i)); seen.set(i, hazard(k % 2 ? 5 : 3));
        CHECK(cell_of(p, px, py, i)); beside.obs[i] = 255; beside.pts[i] = 0;
        double time = 0;
        for (int j = 0; j < 3; ++j) m.update(all.frame(), {}, 0.5 + 0.1 * j);
        m.update(seen.frame(), {}, time = 0.8);
        for (int j = 0; j < 6; ++j) {
            CHECK(m.update(beside.frame(), p, time += 0.1) == t::Update::ACCEPTED);
            for (const t::Pose& q : {p, t::Pose{}, t::Pose{p.x / 2, -p.y, 0.3}}) {
                CHECK(cell_of(q, px, py, i));
                floor += plain_floor(m.publish(q), i); ++runs;
            }
        }
        // floor in that cell too: gone after as many frames as in any other place
        for (int j = 0; j < 8; ++j) m.update(all.frame(), p, time += 0.1);
        CHECK(cell_of(p, px, py, i)); stuck += !plain_floor(m.publish(p), i);
    }
    {   // a smaller grid that does not reach it clears nothing either, not even with its rim half over a part of it
        for (double rim : {1.5, 1.10, 1.0125}) {
            t::Memory m(kRig);
            m.update(Scene().put(1.05, 0.25, hazard(5)).frame(), {}, 0);
            const Scene all = Scene().fill([](double, double, Obs&) { return true; });
            t::Frame f = all.frame(); f.width = f.height = 20; f.ox = rim + 0.05; f.oy = -0.75;
            for (int j = 1; j <= 6; ++j) CHECK(m.update(f, {}, 0.1 * j) == t::Update::ACCEPTED);
            CHECKF(occupied(m.publish({}), idx(1.05, 0.25)), "a grid from %.4f m", rim);
        }
    }
    CHECKF(floor == 0 && stuck == 0, "%d of %d times floor, %d never gone", floor, runs, stuck);
}

// A hazard that reaches 3 cm into a memory cell, whose middle shows ground: on a grid of 5 cm the half with the hazard
// shows it and the other half the ground, as old as that ground is.
void ground_beside_it() {
    const size_t B = idx(1.05, 0.25);               // memory cell [1.0, 1.1); its halves on the fine grid:
    auto fine = [](double x) { return size_t(std::lround((0.225 + 8 - 0.025) / 0.05)) * 320 + size_t(std::lround((x + 8 - 0.025) / 0.05)); };
    const size_t with = fine(1.025), without = fine(1.075);
    auto shifted = [](const Scene& s) { t::Frame f = s.frame(); f.ox += 0.03; return f; };   // input cells [0.93, 1.03), [1.03, 1.13)
    Obs under; under.band = 1 | 8;
    const Scene both = Scene().set(B - 1, hazard(5)).set(B, under), only = Scene().set(B - 1, hazard(5));
    t::Memory m(kRig);
    m.update(shifted(both), {}, 0);
    auto o = m.publish({}, 0.05, 320);
    CHECK(o.cls[with] == 5 && o.observed[with] == 0);
    CHECKF(o.cls[without] == 1 && o.observed[without] == 0 && o.age[without] == 0 && o.height_band[without] == 9 && o.class_conf[without] > 0,
           "class %d observed %d bands %d", o.cls[without], o.observed[without], o.height_band[without]);
    for (int k = 1; k <= 3; ++k) m.update(Scene().frame(), {}, 0.1 * k);
    o = m.publish({}, 0.05, 320);
    CHECKF(o.cls[without] == 1 && o.observed[without] == 3 && o.age[without] == 3, "observed %d age %d", o.observed[without], o.age[without]);
    t::Memory u = m;
    u.update(shifted(Scene().set(B, unresolved())), {}, 0.4);       // seen since, and not resolved
    CHECK(!plain_floor(u.publish({}, 0.05, 320), without));
    t::Memory w = m;
    w.update(shifted(Scene().set(B - 1, hazard(5))), {}, 0.35);
    for (int k = 0; k < 6; ++k) w.update(shifted(Scene().set(B - 1).set(B, under)), {}, 0.36 + 0.01 * k);
    CHECK(plain_floor(w.publish({}, 0.05, 320), with));
    w.update(shifted(Scene().set(B - 1, unresolved())), {}, 0.5);   // an unresolved view of one half leaves the other
    o = w.publish({}, 0.05, 320);
    CHECK(o.cls[with] == 0 && o.observed[with] == 0 && o.cls[without] == 1);
    m.update(shifted(only), {}, 0.4);                               // the hazard again, beside the ground
    o = m.publish({}, 0.05, 320);
    CHECK(o.cls[with] == 5 && o.cls[without] == 1 && o.observed[without] == 4);
    CHECK(m.publish({}).cls[B] == 5);                               // a cell of 10 cm holds both: the hazard
    // where the smoothed heights make a kerb, all of the cell is one
    t::Memory k(kRig);
    Scene side[2];
    for (int i = -4; i < 6; ++i) { Obs q; q.sigma = 1; q.elev = i > 0 ? 15 : 0; side[i > 0].set(size_t(long(B) + i), q); }
    for (int j = 0; j < 8; ++j) k.update(side[j % 2].frame(), {}, 0.1 * j);
    CHECK(k.publish({}).cls[B] == 2);
    Obs low; low.sigma = 1;
    k.update(shifted(Scene().set(B - 1, hazard(2)).set(B, low)), {}, 0.8);
    CHECK(k.publish({}, 0.05, 320).cls[without] == 2);
}

// Bands, age and the overhang are those of the parts an output cell reaches, on a grid as fine as the parts.
void parts_keep_their_own() {
    const size_t B = idx(1.05, 0.25);
    auto fine = [](double x) { return size_t(std::lround((0.2375 + 4 - 0.0125) / 0.025)) * 320 + size_t(std::lround((x + 4 - 0.0125) / 0.025)); };
    const size_t first = fine(1.0125), second = fine(1.0375), third = fine(1.0625);
    auto shifted = [](const Scene& s) { t::Frame f = s.frame(); f.ox += 0.03; return f; };   // input cells [0.93, 1.03), [1.03, 1.13)
    Obs low = hazard(5), high = hazard(5); low.band = 2; high.band = 8;
    t::Memory m(kRig);
    m.update(shifted(Scene().set(B - 1, low)), {}, 0);
    m.update(shifted(Scene().set(B, high)), {}, 0.5);
    auto o = m.publish({}, 0.025, 320);
    CHECKF(o.height_band[first] == 2 && o.height_band[second] == 10 && o.height_band[third] == 8, "bands %d %d %d",
           o.height_band[first], o.height_band[second], o.height_band[third]);
    CHECKF(o.age[first] == 5 && o.observed[first] == 1 && o.age[second] == 0 && o.age[third] == 0, "ages %d %d %d", o.age[first], o.age[second], o.age[third]);
    // two walls over one part, in either order: the surer names it
    for (bool turned : {false, true}) {
        Obs a = hazard(5, 90), b = hazard(7, 200);
        if (turned) std::swap(a, b);
        t::Memory q(kRig);
        q.update(shifted(Scene().set(B - 1, a).set(B, b)), {}, 0);
        o = q.publish({}, 0.025, 320);
        CHECKF(o.cls[second] == 7 && o.class_conf[second] == 200, "class %d confidence %d", o.cls[second], o.class_conf[second]);
    }
    // ground, then something above half of a part: the ground is as old as it was, and the part lies under it
    t::Memory g(kRig);
    Obs under; under.band = 1 | 8;
    g.update(Scene().set(B - 1).set(B).set(B + 1).frame(), {}, 0);
    g.update(shifted(Scene().set(B - 1, under)), {}, 0.5);
    o = g.publish({}, 0.025, 320);
    CHECKF(o.cls[second] == 1 && o.height_band[second] == 9 && o.height_band[third] == 1, "class %d bands %d %d", o.cls[second], o.height_band[second], o.height_band[third]);
}

// The storage for hazards is given back when they are cleared, expire or leave the window.
void storage_stays_small() {
    t::Params p; p.size = 40;
    t::Memory m(kRig, p);
    const Scene wall = Scene().fill([](double x, double y, Obs& o) { o = hazard(5); return x > 1 && x < 1.5 && std::fabs(y) < 0.5; });
    size_t early = 0;
    for (int k = 0; k < 600; ++k) {
        CHECK(m.update(wall.frame(), {0.35 * k, 0, 0}, 0.1 * k) == t::Update::ACCEPTED);
        if (k == 60) early = m.hazard_slots();
    }
    CHECKF(m.hazard_slots() == early && early <= 50 * 50, "%zu slots, %zu before", m.hazard_slots(), early);
}

// A wall first seen on a turned chair, over floor seen before: no hole in it, from any later heading.
void a_wall_seen_while_turned() {
    for (double deg : {17.0, 45.0, 63.0}) {
        t::Memory m(kRig);
        const Scene floor = Scene().fill([](double x, double y, Obs&) { return std::hypot(x, y) < 3; });
        const t::Pose p{0, 0, deg * PI / 180};
        for (int k = 0; k < 8; ++k) m.update(floor.frame(), p, 0.1 * k);
        m.update(Scene().fill([](double x, double y, Obs& o) { o = hazard(5); return x > 1.5 && x < 1.6 && std::fabs(y) < 1; }).frame(), p, 0.8);
        // then turn back to the memory's own axes, where an output cell shows one memory cell and hides nothing
        double time = 0.8;
        for (double at = deg; at >= 0; at -= 1) {
            const t::Pose q{0, 0, at * PI / 180};
            if (at < deg) CHECK(m.update(Scene().frame(), q, time += 0.02) == t::Update::ACCEPTED);
            const auto o = m.publish(q);
            int holes = 0;
            for (int a = 0; a < 190; ++a) {         // points of the wall's middle line
                const double bx = 1.55, by = -0.95 + 0.01 * a;
                size_t i;
                CHECK(cell_of(q, std::cos(p.yaw) * bx - std::sin(p.yaw) * by, std::sin(p.yaw) * bx + std::cos(p.yaw) * by, i));
                holes += plain_floor(o, i);
            }
            CHECKF(holes == 0, "seen at %.0f degrees, shown at %.0f: %d holes", deg, at, holes);
        }
    }
}

// Floors at the window's two edges, 0 cm and 30 cm, are 16 m apart: no kerb and no step between them.
void the_border_is_the_end() {
    for (int guard : {0, 5}) for (bool along_y : {false, true}) {
        Scene s;
        auto P = [&](int i) { return along_y ? size_t(i) * N + 80 : size_t(80) * N + size_t(i); };
        for (int i : {0, 1, 2, 3, 4, 155, 156, 157, 158, 159}) { Obs o; o.sigma = 1; o.elev = i > 100 ? 30 : 0; s.set(P(i), o); }
        t::Params p; p.guard = guard;
        t::Memory m(kRig, p);
        for (int k = 0; k < 8; ++k) m.update(s.frame(), {}, 0.1 * k);
        const auto o = m.publish({});
        for (int i : {0, 159}) CHECKF(o.cls[P(i)] == 1 && o.step[P(i)] == 0, "edge %d: class %d step %d", i, o.cls[P(i)], o.step[P(i)]);
    }
}

void boxes() {
    auto box_holds = [](const t::Object& b, double x, double y) {
        return x - 0.05 >= b.cx - b.half_x - 1e-9 && x + 0.05 <= b.cx + b.half_x + 1e-9 &&
               y - 0.05 >= b.cy - b.half_y - 1e-9 && y + 0.05 <= b.cy + b.half_y + 1e-9;
    };
    const double c[4][2] = {{1.05, 0.25}, {1.05, 0.35}, {1.05, 0.45}, {1.15, 0.25}};
    Scene s;
    for (auto& p : c) s.put(p[0], p[1], hazard(5));
    t::Memory m(kRig);
    m.update(s.frame(), {}, 0);
    const auto v = m.objects();                     // in its first frame
    CHECK(v.size() == 1);
    if (v.size() != 1) return;
    CHECKF(std::fabs(v[0].cx - 1.10) < 1e-9 && std::fabs(v[0].cy - 0.35) < 1e-9 && std::fabs(v[0].half_x - 0.10) < 1e-9 &&
               std::fabs(v[0].half_y - 0.15) < 1e-9 && v[0].cells == 4, "(%.3f, %.3f) +- (%.3f, %.3f)", v[0].cx, v[0].cy, v[0].half_x, v[0].half_y);
    for (auto& p : c) CHECK(box_holds(v[0], p[0], p[1]));
    CHECK(m.objects(5).empty() && m.objects(1).size() == 1);
    // seen 3 cm further: the box holds the parts reached, [1.025, 1.25) for [1.03, 1.23), not five whole cells
    t::Memory q(kRig);
    t::Frame f = s.frame(); f.ox += 0.03;
    q.update(f, {}, 0);
    const auto w = q.objects();
    CHECK(w.size() == 1);
    if (w.size() == 1) CHECKF(std::fabs(w[0].cx - w[0].half_x - 1.025) < 1e-9 && std::fabs(w[0].cx + w[0].half_x - 1.25) < 1e-9, "%.4f +- %.4f", w[0].cx, w[0].half_x);
}

}  // namespace

int main() {
    a_turn_loses_nothing();
    a_shift_loses_nothing();
    floor_beside_it_clears_nothing();
    ground_beside_it();
    parts_keep_their_own();
    storage_stays_small();
    a_wall_seen_while_turned();
    the_border_is_the_end();
    boxes();
    return finish("spr_terrain_geometry_test");
}
