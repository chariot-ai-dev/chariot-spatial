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
    for (bool along_y : {false, true}) {
        Scene s;
        auto P = [&](int i) { return along_y ? size_t(i) * N + 80 : size_t(80) * N + size_t(i); };
        for (int i : {0, 1, 2, 3, 4, 155, 156, 157, 158, 159}) { Obs o; o.sigma = 1; o.elev = i > 100 ? 30 : 0; s.set(P(i), o); }
        t::Memory m(kRig);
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
}

}  // namespace

int main() {
    a_turn_loses_nothing();
    a_shift_loses_nothing();
    a_wall_seen_while_turned();
    the_border_is_the_end();
    boxes();
    return finish("spr_terrain_geometry_test");
}
