// The lift and the map against a drawn world (step S5 of the plan): obstacle cells within one cell at 3 m, standing, driving
// and turning, with pictures 200 ms old. And: not seen is not free, people do not last, what moved away goes.
#include <chrono>
#include <cstdio>
#include <functional>
#include <limits>
#include <memory>

#include "chair/numbers.hh"
#include "drawn_views.hh"
#include "ground/ground_map.hh"

using namespace drawn;
using chair::Cls;
using chair::Use;
using ground::GroundMap;
using ground::PoseHistory;
using A = GroundMap::Added;
namespace N = chair::num;
static int bad = 0;
#define CHECK(c) do { if (!(c)) { ++bad; std::printf("%d: %s\n", __LINE__, #c); } } while (0)
constexpr uint64_t ms = 1000000, T0 = 50000 * ms;

struct Motion { double v, w; chair::Pose2 start;
    chair::PoseAt at(double t) const {
        const double a = w * t; chair::PoseAt p; p.t_ns = T0 + uint64_t(std::llround(t * 1e9)); p.epoch = 1; p.v = float(v); p.w = float(w);
        p.p = chair::compose(start, std::fabs(w) < 1e-9 ? chair::Pose2{v * t, 0, 0} : chair::Pose2{v / w * std::sin(a), v / w * (1 - std::cos(a)), a}); return p; } };

struct Cellv { Cls cls; Use use; int age; };
Cellv look(const chair::MapView& m, double wx, double wy) {
    const chair::Pose2 b = chair::compose(chair::inverse(m.pose), {wx, wy, 0}); uint32_t i;
    if (!m.valid() || !m.cell(b.x, b.y, i)) return {Cls::unknown, Use::unknown, -1};
    return {Cls(m.cls[i]), Use(m.use[i]), m.age[i]};
}
bool free_(const Cellv& c) { return c.age >= 0 && c.age < 255 && (c.cls == Cls::floor || c.cls == Cls::ramp); }
double outside(const Box& b, double x, double y) { return std::hypot(std::max({b.x0 - x, 0., x - b.x1}), std::max({b.y0 - y, 0., y - b.y1})); }

// One set of four pictures taken at t, into the map
void set(GroundMap& m, const PoseHistory& h, const World& w, const Motion& mo, double t, Range r = Range::exact, int cams = 15) {
    for (int c = 0; c < 4; ++c) if (cams >> c & 1) { Picture p = draw(w, mo.at(t).p, mount(c), mo.at(t).t_ns, r); CHECK(m.add(p.view(), h) == A::taken); }
}

// Within `n` cells: the cell itself or one so near to it is touched by a box.
bool near(const World& w, const chair::MapView& k, uint32_t i, double reach) {
    const double bx = k.x0 + k.res * (i % k.nx), by = k.y0 + k.res * (i / k.nx);
    for (double a = -reach; a <= reach + 1e-9; a += reach / 10)
        for (double b = -reach; b <= reach + 1e-9; b += reach / 10) { const chair::Pose2 o = chair::compose(k.pose, {bx + a, by + b, 0}); for (const Box& q : w.boxes) if (outside(q, o.x, o.y) <= 0) return true; }
    return false;
}

void s5(const char* name, double v, double w, Range r, double limit) {
    // the boxes' near side is about 3 m from the front lenses when the last picture is taken
    Motion mo{v, w, {2, -1, 0.3}};
    const double seen = 1.0, now = seen + 0.2;
    const chair::Pose2 at = mo.at(seen).p;
    World world;
    for (double b : {-50., -15., 20., 55.}) {
        const chair::Pose2 q = chair::compose(at, {0.425 + 3.25 * std::cos(b * chair::kPi / 180), 3.25 * std::sin(b * chair::kPi / 180), 0});
        world.boxes.push_back({q.x - .25, q.y - .25, q.x + .25, q.y + .25, 0, 1.2, Cls::furniture});
    }
    auto m = std::make_unique<GroundMap>(); PoseHistory h;
    int sample = 0;
    for (double t = seen - 0.4; t < seen + 1e-9; t += 1 / 15.0) {       // each picture set comes 200 ms after it was taken
        for (; sample * 0.04 <= t + 0.2 - 0.03; ++sample) h.add(mo.at(sample * 0.04));
        set(*m, h, world, mo, std::min(t, seen), r);
    }
    CHECK(m->settle(mo.at(now).t_ns, h));
    const chair::MapView k = m->view();
    CHECK(std::hypot(k.pose.x - mo.at(now).p.x, k.pose.y - mo.at(now).p.y) < 0.02);
    int cells = 0, off = 0, freein = 0; double worst = 0;
    for (uint32_t i = 0; i < k.nx * k.ny; ++i) {
        const chair::Pose2 o = chair::compose(k.pose, {k.x0 + k.res * (i % k.nx), k.y0 + k.res * (i / k.nx), 0});
        double d = 1e9, deep = -1;
        for (const Box& b : world.boxes) { d = std::min(d, outside(b, o.x, o.y)); deep = std::max(deep, std::min({o.x - b.x0, b.x1 - o.x, o.y - b.y0, b.y1 - o.y})); }
        if (k.age[i] == 255) { CHECK(k.cls[i] == 0); continue; }
        if (Cls(k.cls[i]) == Cls::furniture) { ++cells; worst = std::max(worst, d); off += !near(world, k, i, limit); }
        else if (deep > 0.05) ++freein;
    }
    // and the sides that were seen are there: every point of them has an obstacle within a cell and a half
    int faces = 0, missing = 0;
    for (const Box& b : world.boxes)
        for (int s = 0; s < 4; ++s)
            for (double f = 0.05; f < 1; f += 0.1) {
                const double x = s < 2 ? (s ? b.x1 : b.x0) : b.x0 + f * 0.5, y = s < 2 ? b.y0 + f * 0.5 : (s == 2 ? b.y0 : b.y1);
                const double nx = s == 0 ? -1 : s == 1 ? 1 : 0, ny = s == 2 ? -1 : s == 3 ? 1 : 0;
                bool seen_ = false;
                for (int c = 0; c < 2; ++c) {
                    const chair::Pose2 l = chair::compose(at, {mount(c).cam_x, mount(c).cam_y, 0});
                    const double dx = l.x - x, dy = l.y - y, n = std::hypot(dx, dy), bearing = chair::wrap(std::atan2(-dy, -dx) - at.heading - mount(c).yaw);
                    seen_ |= (dx * nx + dy * ny) / n > 0.5 && std::fabs(bearing) < 0.8;
                }
                if (!seen_) continue;
                ++faces; bool there = false;
                for (double a = -0.1; a < 0.11; a += 0.05) for (double c = -0.1; c < 0.11; c += 0.05) there |= look(k, x + a, y + c).cls == Cls::furniture;
                missing += !there;
            }
    std::printf("S5 %-22s %s: %d obstacle cells, worst %.3f m off, %d beyond the limit; %d of %d seen points missing; %d inside read free\n", name,
                r == Range::exact ? "exact " : "binned", cells, worst, off, missing, faces, freein);
    CHECK(cells > 20); CHECK(off == 0); CHECK(faces > 20); CHECK(missing == 0); CHECK(freein == 0);
}

int main() {
    for (Range r : {Range::exact, Range::binned}) {
        // one cell; with the network's 0.25 m bins at this distance half a bin more
        const double lim = r == Range::exact ? 0.15 : 0.15 + 0.125;          // from the cell's centre: its own half, and one cell
        s5("standing", 0, 0, r, lim); s5("1.5 m/s", 1.5, 0, r, lim); s5("1 rad/s", 0, 1, r, lim); s5("1.5 m/s and 1 rad/s", 1.5, 1, r, lim); s5("back, -1 rad/s", -0.5, -1, r, lim);
    }
    const Motion still{0, 0, {0, 0, 0}};
    auto history = [&](const Motion& mo, double to) { PoseHistory h; for (double t = 0; t <= to + 1e-9; t += 0.04) h.add(mo.at(t)); return h; };
    ground::MapSettings first; first.open_ms = 0; first.open_m = 0; first.joined = false;      // what one look says; the rules for opening a sidewalk have their own tests
    {   // not seen is not free: nothing at all, behind a wall, beside the chair, and a lost camera
        GroundMap m(first); CHECK(!m.view().valid());
        for (size_t i = 0; i < ground::kCellBytes / 3; ++i) CHECK(m.cells()[2 * ground::kCellBytes / 3 + i] == 255);
        World w; w.boxes.push_back({3, -2, 3.2, 2, 0, 2, Cls::wall});
        const PoseHistory h = history(still, 0.2);
        set(m, h, w, still, 0.1, Range::exact, 3);
        const chair::MapView k = m.view(); CHECK(k.valid()); CHECK(k.t_ns == T0 + 100 * ms); CHECK(m.sim_truth());
        CHECK(free_(look(k, 2, 0))); CHECK(look(k, 3.0, 0.03).cls == Cls::wall); CHECK(look(k, 2, 0).use == Use::sidewalk);
        int holes = 0, behind = 0;
        for (double y = -1.9; y < 1.9; y += 0.05) { holes += !(look(k, 2.95, y).cls == Cls::wall || look(k, 3.05, y).cls == Cls::wall); for (double x = 3.05; x < 4.5; x += 0.05) behind += free_(look(k, x, y)); }
        CHECK(holes == 0); CHECK(behind == 0);
        CHECK(free_(look(k, 0, 0))); CHECK(look(k, 0.3, 0.6).age == 255); CHECK(look(k, -2, 0).age == 255);
        // ground ahead has no holes either
        int gaps = 0; for (double x = 1.3; x < 2.8; x += 0.05) for (double y = -0.5; y < 0.5; y += 0.05) gaps += !free_(look(k, x, y));
        CHECK(gaps == 0);
    }
    {   // a wall along the way, seen ever flatter: no free cell in it, no free cell behind it
        GroundMap m(first); World w; w.boxes.push_back({-2, 0.9, 9, 1.1, 0, 2, Cls::wall});
        const PoseHistory h = history(still, 0.2); set(m, h, w, still, 0.1, Range::binned);
        int in = 0; for (double x = -1.5; x < 7; x += 0.05) for (double y = 1.0; y < 2; y += 0.05) in += free_(look(m.view(), x, y));
        std::printf("wall along the way: %d free cells in or behind it\n", in); CHECK(in == 0);
        CHECK(free_(look(m.view(), 2, 0.5)));
    }
    {   // a table: its top hides nothing of the floor below, but under it is no room
        GroundMap m(first); World w; w.boxes.push_back({2, -0.6, 3, 0.6, 0.65, 0.75, Cls::furniture});
        const PoseHistory h = history(still, 0.2); set(m, h, w, still, 0.1);
        int under = 0; for (double x = 2.1; x < 2.9; x += 0.05) for (double y = -0.4; y < 0.4; y += 0.05) under += free_(look(m.view(), x, y));
        CHECK(under == 0); CHECK(free_(look(m.view(), 1.6, 0)));
        // a sign over the head is none
        GroundMap n(first); World s; s.boxes.push_back({2, -0.6, 2.2, 0.6, 1.9, 2.3, Cls::other_obstacle}); set(n, h, s, still, 0.1);
        CHECK(free_(look(n.view(), 2.1, 0))); CHECK(free_(look(n.view(), 2.5, 0)));
    }
    {   // a kerb and the road behind it
        GroundMap m(first); World w; w.road_x = 2.5; w.kerb = 0.15;
        const PoseHistory h = history(still, 0.2); set(m, h, w, still, 0.1);
        int line = 0, wrong = 0;
        for (double y = -1; y < 1; y += 0.05) {
            bool on = false; for (double x = 2.2; x < 2.7; x += 0.05) on |= look(m.view(), x, y).cls == Cls::stairs_or_drop; line += !on;
            for (double x = 2.5; x < 4; x += 0.05) { const Cellv c = look(m.view(), x, y); wrong += free_(c) && c.use == Use::sidewalk; }
        }
        CHECK(line == 0); CHECK(wrong == 0); CHECK(look(m.view(), 3.3, 0).use == Use::road); CHECK(look(m.view(), 1.8, 0).use == Use::sidewalk);
        // without a kerb: no road cell says sidewalk, near or far
        for (double road : {1.5, 2.2, 3.1, 4.0}) {
            GroundMap n(first); World r; r.road_x = road; set(n, h, r, still, 0.1); int side = 0, known = 0;
            for (double y = -1; y < 1; y += 0.05) for (double x = road + 0.1; x < 5; x += 0.05) { const Cellv c = look(n.view(), x, y); side += free_(c) && c.use == Use::sidewalk; known += free_(c) && c.use == Use::road; }
            std::printf("road from %.1f m: %d of its cells read sidewalk, %d road\n", road, side, known); CHECK(side == 0); CHECK(known > 100 || road > 3.5);
        }
    }
    {   // what ground is for: one picture does not overturn several, two do; and things count at the first look
        const PoseHistory h = history(still, 3); const double step = 1 / 15.0;
        for (Use said : {Use::road, Use::unknown, Use::other_ground}) {
            GroundMap m(first); World w, o; o.ground = said; double t = 0.1; auto use = [&] { const Cellv c = look(m.view(), 2, 0.3); CHECK(free_(c)); return c.use; };
            auto show = [&](const World& x, int cams = 1) { t += step; set(m, h, x, still, t, Range::exact, cams); return use(); };
            for (int i = 0; i < 3; ++i) CHECK(show(w) == Use::sidewalk);
            CHECK(show(o) == Use::sidewalk); CHECK(look(m.view(), 2, 0.3).age == 0);          // one look: the ground is fresh, its use stays
            for (int i = 0; i < 4; ++i) CHECK(show(w) == Use::sidewalk);
            CHECK(show(o) == Use::sidewalk); for (int i = 0; i < 4; ++i) show(w); CHECK(show(o) == Use::sidewalk);       // now and then one: never
            for (int i = 0; i < 4; ++i) show(w);
            CHECK(show(o) == Use::sidewalk); CHECK(show(o) == said);                          // a real change: at the second look
            CHECK(show(w) == said); CHECK(show(w) == Use::sidewalk);                          // and back the same way
            t += 0.3; CHECK(show(o) == said);                                                 // not looked at lately: at once
            GroundMap one(first); set(one, h, w, still, 0.1, Range::exact, 1); set(one, h, o, still, 0.17, Range::exact, 1); CHECK(look(one.view(), 2, 0.3).use == said);       // one against one: the newer
            GroundMap two(first); for (double q : {0.1, 0.17, 0.24}) set(two, h, w, still, q, Range::exact, 3); set(two, h, o, still, 0.31, Range::exact, 3); CHECK(look(two.view(), 2, 0).use == said);      // both front cameras say so: two looks
        }
        GroundMap m(first); World w, b, k; b.boxes = {{1.9, 0, 2.3, .6, 0, 1, Cls::furniture}}; k.road_x = 2.1; k.kerb = 0.15;
        for (double t : {0.1, 0.17, 0.24}) set(m, h, w, still, t);
        set(m, h, b, still, 0.31); CHECK(look(m.view(), 1.9, 0.3).cls == Cls::furniture);
        GroundMap n; for (double t : {0.1, 0.17, 0.24}) set(n, h, w, still, t);
        set(n, h, k, still, 0.31); bool on = false; for (double x = 1.9; x < 2.2; x += 0.05) on |= look(n.view(), x, 0.3).cls == Cls::stairs_or_drop; CHECK(on);
    }
    {   // people: not free while they stand there, no trail, nothing that lasts
        GroundMap m; World w; const PoseHistory h = history(still, 3); int trail = 0;
        for (double t = 0.1; t < 1.5; t += 1 / 15.0) {
            const double x = 3 - t; w.boxes = {{x - .2, -.2, x + .2, .2, 0, 1.7, Cls::person}}; set(m, h, w, still, t);
            CHECK(!free_(look(m.view(), x, 0))); CHECK(!free_(look(m.view(), x - 0.15, 0)));
            if (t > 0.6) trail += look(m.view(), x + 0.8, 0).cls == Cls::person;
        }
        CHECK(trail == 0);
        const Cellv c = look(m.view(), 3 - 1.43, 0); CHECK(c.cls == Cls::person);
        CHECK(m.settle(T0 + 1900 * ms, h)); CHECK(!free_(look(m.view(), 3 - 1.43, 0))); CHECK(look(m.view(), 3 - 1.43, 0).cls != Cls::person);
        w.boxes.clear(); set(m, h, w, still, 2.0); CHECK(free_(look(m.view(), 3 - 1.43, 0)));
    }
    {   // a thing taken away: still there after one picture, gone after the hold; and never taken away by not looking
        GroundMap m; World w; w.boxes = {{2, -.3, 2.4, .3, 0, 1, Cls::furniture}}; const PoseHistory h = history(still, 3);
        set(m, h, w, still, 0.10); CHECK(look(m.view(), 2, 0).cls == Cls::furniture);
        World e; set(m, h, e, still, 0.17); CHECK(look(m.view(), 2, 0).cls == Cls::furniture);
        CHECK(m.settle(T0 + 2000 * ms, h)); CHECK(look(m.view(), 2, 0).cls == Cls::furniture); CHECK(look(m.view(), 2, 0).age == 38);
        set(m, h, e, still, 2.1); int left = 0; for (double x = 1.9; x < 2.5; x += 0.05) for (double y = -.4; y < .4; y += 0.05) left += !free_(look(m.view(), x, y));
        CHECK(left == 0);
        // the same picture with an older one: what is newer stays
        Picture old = draw(w, {}, mount(0), T0 + 1000 * ms); CHECK(m.add(old.view(), h) == A::not_newer);
        old.v.view = 9; old.v.camera = 0; CHECK(m.add(old.view(), h) == A::taken); CHECK(free_(look(m.view(), 2, 0)));
    }
    {   // the map goes with the chair: what was seen stays where it is, what leaves and comes back is not seen
        GroundMap m; World w; w.boxes = {{4, .8, 4.3, 1.2, 0, 1, Cls::furniture}}; const Motion go{1.5, 0, {0, 0, 0}}; PoseHistory h;
        int n = 0;
        for (double t = 0; t < 3; t += 1 / 15.0) { for (; n * 0.04 <= t + 0.04; ++n) h.add(go.at(n * 0.04)); set(m, h, w, go, t); }
        const chair::MapView k = m.view(); CHECK(look(k, 4, 1).age >= 0); CHECK(free_(look(k, 2.5, 0))); CHECK(std::fabs(k.pose.x - go.at(2.9333).p.x) < 0.01);
        const Motion back{-4, 0, {0, 0, 0}};
        GroundMap b; PoseHistory hb; n = 0; for (double t = 0; t < 8; t += 0.1) { for (; n * 0.04 <= t + 0.04; ++n) hb.add((n < 100 ? back : Motion{4, 0, {-32, 0, 0}}).at(n * 0.04)); if (t < 0.15) set(b, hb, w, back, t); else b.settle(back.at(t).t_ns, hb); if (t > 7.85) CHECK(std::fabs(b.view().pose.x) < 1); }
        CHECK(look(b.view(), 2, 0).age == 255);
    }
    {   // bad input writes nothing
        GroundMap m; World w; PoseHistory h = history(still, 0.4); Picture p = draw(w, {}, mount(0), T0 + 100 * ms);
        auto refused = [&](A a, std::function<void(meteor::NetView&)> f) { meteor::NetView v = p.view(); f(v); CHECK(m.add(v, h) == a); CHECK(!m.view().valid()); };
        const float nan = std::numeric_limits<float>::quiet_NaN();
        refused(A::bad_view, [](auto& v) { v.t_ns = 0; }); refused(A::bad_view, [&](auto& v) { v.yaw = nan; }); refused(A::bad_view, [](auto& v) { v.cam_z = 0; });
        refused(A::bad_view, [](auto& v) { v.w = 200; }); refused(A::bad_view, [](auto& v) { v.dist_m = nullptr; });
        refused(A::no_pose, [](auto& v) { v.t_ns = T0 - 1; }); refused(A::no_pose, [](auto& v) { v.t_ns = T0 + 900 * ms; });
        for (float& d : p.dist) d = nan;                         // distances that are none: the ground still counts, by its place alone
        CHECK(m.add(p.view(), h) == A::taken); CHECK(free_(look(m.view(), 2, 0.3)));
        for (auto& c : p.cls) c = 200;                           // a class nobody knows is not free
        GroundMap u; CHECK(u.add(p.view(), h) == A::taken); int f = 0; for (int i = 0; i < 25600; ++i) f += u.cells()[51200 + i] != 255 && !(std::fabs(-7.95 + 0.1 * (i / 160)) < 0.4 && i % 160 > 76 && i % 160 < 90); CHECK(f == 0);      // but for what it stands on
        Picture z = draw(w, {}, mount(0), T0 + 100 * ms); for (auto& c : z.cc) c = 60; GroundMap y; CHECK(y.add(z.view(), h) == A::taken); CHECK(look(y.view(), 2, 0.3).age == 255);
        Picture a = draw(w, {}, mount(0), T0 + 100 * ms); for (float& d : a.dist) d = meteor::kFarM; GroundMap x; CHECK(x.add(a.view(), h) == A::taken); CHECK(free_(look(x.view(), 2, 0.3)));
        // ground is placed by its ray alone: distances too long, too short or senseless change not one cell
        GroundMap e; Picture ex = draw(w, {}, mount(0), T0 + 100 * ms); CHECK(e.add(ex.view(), h) == A::taken); const std::vector<uint8_t> want(e.cells(), e.cells() + ground::kCellBytes);
        for (float by : {1.43f, 1.16f, 0.5f, 0.f, -3.f}) { GroundMap o; Picture q = ex; for (float& d : q.dist) d *= by; CHECK(o.add(q.view(), h) == A::taken); CHECK(std::equal(want.begin(), want.end(), o.cells())); }
        // things without a distance stand where they meet the ground
        World t; t.boxes = {{2, -1, 2.3, 1, 0, 1.2, Cls::furniture}}; Picture b = draw(t, {}, mount(0), T0 + 100 * ms); for (float& d : b.dist) d = 0;
        GroundMap g; CHECK(g.add(b.view(), h) == A::taken); bool there = false; for (double q = 1.7; q < 2.2; q += 0.05) there |= look(g.view(), q, 0.3).cls == Cls::furniture; CHECK(there); CHECK(!free_(look(g.view(), 2.15, 0.3)));
    }
    // --- the ground under the chair, and a person's word for the ring round it
    // points of the outline grown by `more` that are not free, at pose p
    auto holes = [](const chair::MapView& k, const chair::Pose2& p, double more) { int n = 0;
        for (double x = -N::hull_rear - more; x <= N::hull_front + more; x += 0.04) for (double y = -N::hull_side - more; y <= N::hull_side + more; y += 0.04) { const chair::Pose2 o = chair::compose(p, {x, y, 0}); n += !free_(look(k, o.x, o.y)); }
        return n; };
    auto feed = [](PoseHistory& h, int& n, const Motion& mo, double t) { for (; n * 0.04 <= t + 1e-9; ++n) h.add(mo.at(n * 0.04)); };
    {   // the ground under the chair is known, the ring round it only on a person's word, and not where a lens looks
        GroundMap m; World w; const PoseHistory h = history(still, 0.4); CHECK(m.vouch(still.at(0.2), still.at(0.2).t_ns) == -1);
        set(m, h, w, still, 0.2); CHECK(m.settle(still.at(0.36).t_ns, h));
        int under = 0; for (double x = -0.1; x < 0.8; x += 0.05) for (double y = -0.25; y < 0.26; y += 0.05) under += !free_(look(m.view(), x, y));
        CHECK(under == 0); CHECK(look(m.view(), 0.3, 0.6).age == 255); const int before = holes(m.view(), {}, 0.05);
        const chair::PoseAt now = still.at(0.36); chair::PoseAt other = now; other.epoch = 2;
        CHECK(m.vouch(other, now.t_ns) == -1); CHECK(m.vouch(now, now.t_ns + 500 * ms) == -1); CHECK(m.vouch(now, 0) == -1); CHECK(look(m.view(), 0.3, 0.6).age == 255);
        const int given = m.vouch(now, now.t_ns); CHECK(given > 0); CHECK(m.vouch(now, now.t_ns) == 0);
        const Cellv c = look(m.view(), 0.3, 0.6); CHECK(free_(c) && c.use == Use::sidewalk && c.age == 0);
        int beyond = 0; for (double a = 0; a < 6.3; a += 0.02) { const double x = 0.34 + 1.75 * std::cos(a), y = 1.75 * std::sin(a); beyond += std::fabs(y) > 0.32 + 0.65 + 0.1 && look(m.view(), x, y).age == 0; }
        CHECK(beyond == 0);
        std::printf("standing: %d points of the outline + 5 cm not known before the word, %d after, %d cells given\n", before, holes(m.view(), {}, 0.05), given);
        CHECK(holes(m.view(), {}, 0.05) == 0); CHECK(holes(m.view(), {}, 0.5) == 0);
        PoseHistory l; for (int i = 0; i < 400; ++i) l.add(still.at(i * 0.04));       // the word ages as a look does: 13 s on it is none; what is under the chair stays
        GroundMap o; set(o, l, w, still, 12); CHECK(o.vouch(still.at(12), still.at(12).t_ns) > 0); CHECK(free_(look(o.view(), 0.3, 0.6)));
        for (int i = 400; i < 650; ++i) { l.add(still.at(i * 0.04)); o.settle(still.at(i * 0.04).t_ns, l); }
        CHECK(look(o.view(), 0.3, 0.6).age == 255); CHECK(look(o.view(), 0.3, 0).age == 0);
    }
    {   // a camera that is silent: what it could see is not given
        GroundMap m; World w; const PoseHistory h = history(still, 20); set(m, h, w, still, 15.5); const chair::PoseAt now = still.at(16);
        GroundMap q; q.add(draw(w, {}, mount(0), still.at(15.5).t_ns).view(), h); Picture p = draw(w, {}, mount(1), still.at(15.5).t_ns); for (auto& c : p.cls) c = 0; q.add(p.view(), h);
        CHECK(q.vouch(now, now.t_ns) > 0); CHECK(free_(look(m.view(), 1.35, -0.3))); CHECK(look(q.view(), 1.35, -0.3).age == 255 || free_(look(q.view(), 1.35, -0.3)));
        // in the right camera's picture alone, near the chair
        int wrong = 0; GroundMap r; r.add(p.view(), h); r.vouch(now, now.t_ns);
        for (double x = 1.1; x < 1.4; x += 0.05) for (double y = -0.9; y < -0.3; y += 0.05) { const meteor::NetView g = mount(1); const double dx = x - g.cam_x, dy = y - g.cam_y, c = std::cos(g.yaw), s = std::sin(g.yaw);
            const double f = c * dx + s * dy, l = -s * dx + c * dy, cp = std::cos(-g.pitch), sp = std::sin(-g.pitch), z = cp * f + sp * g.cam_z, d = -sp * f + cp * g.cam_z;
            if (z > 0.1 && std::fabs(l / z) < 1.1 && std::fabs(d / z) < 0.80) { ++wrong; if (!free_(look(r.view(), x, y))) --wrong; } }
        CHECK(wrong == 0);
    }
    {   // a kerb, a thing and a person that were seen and are now in the blind ring: the word does not reach them
        for (Cls what : {Cls::stairs_or_drop, Cls::furniture, Cls::person}) {
            GroundMap m; World w; const Motion go{1, 0, {-1.5, 0, 0}}; PoseHistory h; int n = 0;
            // 0.45 to 0.6 m left of the chair's middle line, seen ahead and then beside the chair
            w.boxes = {{0.2, 0.45, 0.5, 0.65, 0, what == Cls::stairs_or_drop ? 0.02 : 1.2, what}};
            for (double t = 0; t < 1.5; t += 1 / 15.0) { feed(h, n, go, t + 0.04); set(m, h, w, go, t); }
            const chair::PoseAt at = go.at(1.48); feed(h, n, go, 1.5); CHECK(m.settle(at.t_ns, h));
            auto marked = [&] { int k = 0; for (double x = 0.1; x < 0.6; x += 0.05) for (double y = 0.4; y < 0.7; y += 0.05) k += look(m.view(), x, y).cls == what; return k; };
            const int was = marked(); m.vouch(at, at.t_ns); const int is = marked();
            std::printf("class %d in the blind ring: %d points before the word, %d after\n", int(what), was, is);
            if (what != Cls::person) { CHECK(was > 0); CHECK(is == was); }
            else {   // fresh: by hand, beside the chair, as the last look had it
                GroundMap q; PoseHistory g = history(still, 1); Picture p = draw(World{{{0.9, 0.5, 1.2, 0.8, 0, 1.7, Cls::person}}}, {}, mount(0), still.at(0.5).t_ns); q.add(p.view(), g);
                int a = 0, b = 0, d = 0; auto count = [&] { int k = 0; for (double x = 0.8; x < 1.3; x += 0.05) for (double y = 0.4; y < 0.9; y += 0.05) k += look(q.view(), x, y).cls == Cls::person; return k; };
                a = count(); q.vouch(still.at(0.6), still.at(0.6).t_ns); b = count(); CHECK(a > 0 && a == b); (void)d;
            }
            // forgotten as age, but not given either
            if (what == Cls::stairs_or_drop) {
                const Motion rest{0, 0, go.at(1.48).p}; PoseHistory k; for (int i = 0; i < 400; ++i) k.add(rest.at(1.48 + i * 0.04));
                for (int i = 0; i < 400; ++i) m.settle(rest.at(1.48 + i * 0.04).t_ns, k);
                const chair::PoseAt late = rest.at(1.48 + 399 * 0.04); m.vouch(late, late.t_ns); int given = 0; for (double x = 0.25; x < 0.5; x += 0.05) for (double y = 0.5; y < 0.65; y += 0.05) given += free_(look(m.view(), x, y));
                CHECK(given == 0);
            }
        }
    }
    // somebody walked past within the blind ring: no longer on the map there, and nobody has looked at the ground since. The two stands
    // of the hall in which the word gave nothing, as the ground round them was known a moment before
    // (to 0.5 m: the ring ends at 0.65 m, and a point's cell in the reader's grid and that one's in the map's lie up to 0.14 m off)
    auto unseen = [](const GroundMap& q, const chair::Pose2& p) {
        const chair::MapView k = q.view(); int n = 0;
        for (double x = -N::hull_rear - .5; x <= N::hull_front + .5; x += .05)
            for (double y = -N::hull_side - .5; y <= N::hull_side + .5; y += .05) {
                if (std::hypot(std::max({-N::hull_rear - x, 0., x - N::hull_front}), std::max(0., std::fabs(y) - N::hull_side)) > .5) continue;
                const chair::Pose2 o = chair::compose(p, {x, y, 0}); n += look(k, o.x, o.y).age == 255;
            }
        return n; };
    struct Stand { chair::Pose2 at; double side; };
    for (const Stand& st : {Stand{{7.1636, 0.7257, 0.5330}, 0.62}, Stand{{11.6607, 0.6009, -0.0052}, -0.62}}) {
        const Motion stay{0, 0, st.at}; GroundMap m; World w; PoseHistory h; int n = 0; feed(h, n, stay, 0.5); set(m, h, w, stay, 0.4);
        CHECK(m.vouch(stay.at(0.5), stay.at(0.5).t_ns) > 0); CHECK(unseen(m, st.at) == 0);
        int seen = 0;
        for (double t = 0.6; t < 4; t += 1 / 15.0) {             // he comes from behind, goes past and away
            const chair::Pose2 q = chair::compose(st.at, {-2.5 + 1.3 * (t - 0.6), st.side, 0}); w.boxes = {{q.x - .2, q.y - .2, q.x + .2, q.y + .2, 0, 1.7, Cls::person}};
            feed(h, n, stay, t + 0.04); set(m, h, w, stay, t); 
        }
        // the lens does not see him right beside the chair (the marks there come from his sides and his depth): put what the run had
        w.boxes.clear(); feed(h, n, stay, 5); m.settle(stay.at(5).t_ns, h); seen = unseen(m, st.at);
        GroundMap::Left left; chair::Tracks tr; tr.t_ns = stay.at(5).t_ns; tr.epoch = 1; tr.n = 1; const chair::Pose2 b = chair::compose(st.at, {0.2, st.side, 0}); tr.t[0].x = float(b.x); tr.t[0].y = float(b.y); tr.t[0].radius = 0.25f;
        std::printf("stand %.2f: %d points of the ring unseen after somebody passed", st.at.x, seen); CHECK(seen > 10);
        const int part = m.vouch(stay.at(5), stay.at(5).t_ns, &tr, &left); CHECK(left.thing == 0 && left.drop == 0); const int still_ = unseen(m, st.at);
        std::printf("; the word gives %d cells, a track keeps %d, a lens %d, %d renewed", part, left.person, left.lens, left.renewed);
        const int rest_ = m.vouch(stay.at(5), stay.at(5).t_ns, nullptr, &left); CHECK(part + rest_ > 0); CHECK(left.person == 0); CHECK((left.lens == 0) == (unseen(m, st.at) == 0)); CHECK(unseen(m, st.at) <= still_);
        std::printf("; without the track %d more, %d points left\n", rest_, unseen(m, st.at)); CHECK(unseen(m, st.at) == 0);
        // and the whole ring ages as one: known to the last moment, forgotten together
        for (; n < int(17.5 / 0.04); ++n) h.add(stay.at(n * 0.04));
        set(m, h, w, stay, 17.3); m.settle(stay.at(17.4).t_ns, h); CHECK(unseen(m, st.at) == 0);      // what a lens sees it keeps fresh
    }
    // somebody walks past in the blind ring and is followed: behind him the ground is what it was, without a word. Also where the network
    // took a part of him for an obstacle; but not a thing that stands there, not for somebody who was not seen since, nor for no tracks
    for (Cls as : {Cls::person, Cls::other_obstacle, Cls::furniture}) for (int how = 0; how < 4; ++how) {      // 0 followed, 1 not seen since, 2 no tracks, 3 another one stands there
        const Motion stay{0, 0, {0, 0, 0}}; GroundMap m; World w; PoseHistory h; int n = 0; feed(h, n, stay, 0.5); set(m, h, w, stay, 0.4); m.vouch(stay.at(0.5), stay.at(0.5).t_ns); CHECK(unseen(m, {}) == 0);
        auto shut = [&] { const chair::MapView k = m.view(); int q = 0; for (double x = -.1; x < .9; x += .05) for (double y = .45; y < .8; y += .05) q += !free_(look(k, x, y)); return q; };
        uint64_t last = 0; int look_ = 0;                        // the network errs in one picture of five
        for (double t = 0.6; t < 3.6; t += 1 / 15.0) {
            const double x = -2.2 + 1.3 * (t - 0.6); w.boxes = {{x - .2, .42, x + .2, .82, 0, 1.7, as == Cls::other_obstacle && ++look_ % 5 && how != 1 ? Cls::person : as}}; feed(h, n, stay, t + 0.04); set(m, h, w, stay, t); m.settle(stay.at(t).t_ns, h);
            chair::Tracks tr; tr.t_ns = stay.at(t).t_ns; tr.epoch = 1; tr.n = 1; tr.t[0].x = float(x); tr.t[0].y = .62f; tr.t[0].vx = 1.3f; tr.t[0].kind = chair::TrackKind::person; tr.t[0].radius = .25f; tr.t[0].p_xx = tr.t[0].p_yy = .0025f; if (!last) last = tr.t_ns; tr.t[0].seen_ns = how == 1 ? last : tr.t_ns;
            if (how == 3) { tr.n = 2; tr.t[1].x = .4f; tr.t[1].y = .62f; tr.t[1].radius = .5f; tr.t[1].seen_ns = tr.t_ns; }
            if (how == 2) tr.t_ns = 0;
            m.passed(tr);
        }
        const int is = shut(); std::printf("%d walked past, case %d: %d points beside the chair not free\n", int(as), how, is);
        if (how == 0 && as != Cls::furniture) CHECK(is == 0); else CHECK(is > 5);
    }
    // A bag: somebody comes, stops, puts it down and goes. In the ring where a lens sees it, just outside the ring, and where no lens sees it.
    // how 0 as said; 1 the track gets another number when he goes; 2 a second one crosses him; 3 the bag was there before him; 4 he drops it walking
    struct Bag { const char* name; double x, y; bool lens; };
    for (const Bag& b : {Bag{"in the ring, seen", 1.2, .55, true}, Bag{"just outside it", 1.3, 1.1, true}, Bag{"in the ring, never seen", .25, .62, false}}) for (int how = 0; how < 5; ++how) for (double beside : {0., .3, .5}) {      // how far from the line he walks he puts it down
        if (beside != .3 && how % 4) continue;                   // the place beside the line with a stop, and dropped walking
        const Motion stay{0, 0, {0, 0, 0}}; GroundMap m; World w; PoseHistory h; int n = 0; feed(h, n, stay, 0.5); set(m, h, w, stay, 0.4); m.vouch(stay.at(0.5), stay.at(0.5).t_ns);
        const double come = b.x + 2.6, stop = how == 4 ? 0 : 1.0, t1 = 0.6 + 2.6 / 1.3, t2 = t1 + stop;
        const Box bag{b.x - .15, b.y - .15, b.x + .15, b.y + .15, 0, .4, Cls::other_obstacle};
        int least = 999;
        for (double t = 0.6; t < t2 + 2.5; t += 1 / 15.0) {
            const double x = t < t1 ? come - 1.3 * (t - 0.6) : t < t2 ? b.x : b.x + 1.3 * (t - t2), v = t < t1 ? -1.3 : t < t2 ? 0 : 1.3, y = b.y + beside, x2 = b.x - 2 + 1.3 * (t - t2 + 1);
            w.boxes = {{x - .2, y - .2, x + .2, y + .2, 0, 1.7, Cls::person}}; if (how == 2) w.boxes.push_back({x2 - .2, y - .3, x2 + .2, y + .1, 0, 1.7, Cls::person});
            if (t >= t1 || how == 3) w.boxes.push_back(bag);
            feed(h, n, stay, t + 0.04); set(m, h, w, stay, t); m.settle(stay.at(t).t_ns, h);
            chair::Tracks tr; tr.t_ns = stay.at(t).t_ns; tr.epoch = 1; tr.n = how == 2 ? 2 : 1;
            for (uint32_t i = 0; i < tr.n; ++i) { auto& q = tr.t[i]; q.id = how == 1 && t > t2 ? 7 : 1 + i; q.kind = chair::TrackKind::person; q.x = float(i ? x2 : x); q.y = float(i ? y - .1 : y); q.vx = float(i ? 1.3 : v); q.radius = .25f; q.p_xx = q.p_yy = .0025f; q.seen_ns = tr.t_ns; }
            m.passed(tr);
            if (t > t2 + 0.8) { const chair::MapView k = m.view(); int shut = 0; for (double a = b.x - .1; a < b.x + .11; a += .05) for (double c = b.y - .15; c < b.y + .16; c += .05) shut += !free_(look(k, a, c)); least = std::min(least, shut); }
        }
        if (beside == .3 || (b.lens && !least)) std::printf("bag %-24s case %d, %.1f m beside his line: at least %d points of it not free\n", b.name, how, beside, least);
        if (b.lens) CHECK(least > 0);
    }
    // THINGS. Where the nearest cell that is not free lies ahead, at the chair's middle line +- 0.3 m; 99: none
    auto ahead = [&](const GroundMap& m, double from = 0.9) { const chair::MapView k = m.view(); for (double x = from; x < 7; x += 0.05) for (double y = -.3; y < .31; y += .1) { const Cellv c = look(k, x, y); if (c.age < 255 && !free_(c)) return x; } return 99.; };
    auto ringed = [&](const GroundMap& m, double x0, double y0, double x1, double y1) { const chair::MapView k = m.view(); int q = 0; for (double x = x0; x <= x1; x += .05) for (double y = y0; y <= y1; y += .05) { const Cellv c = look(k, x, y); q += c.age < 255 && !free_(c) && c.cls != Cls::person; } return q; };
    auto paint = [](Picture& p, int i0, int j0, int i1, int j1, Cls c, float d) { for (int j = j0; j <= j1; ++j) for (int i = i0; i <= i1; ++i) { const size_t k = size_t(j) * p.v.w + size_t(i); p.cls[k] = uint8_t(c); p.dist[k] = d; p.cc[k] = p.dc[k] = 230; p.use[k] = 0; } };
    const PoseHistory calm = history(still, 4);
    for (float wrong : {0.9f, 1.f, 1.3f, 3.f}) for (double at : {1.5, 2.5, 4.}) {       // a distance that is too long: where the foot stands says it better
        struct Kind_ { const char* name; Box b; bool stands; };
        for (const Kind_& o : {Kind_{"low box", {at, -.3, at + .4, .3, 0, .25, Cls::other_obstacle}, true}, Kind_{"person", {at, -.25, at + .3, .25, 0, 1.7, Cls::person}, true}, Kind_{"pole", {at, -.06, at + .1, .06, 0, 1.6, Cls::other_obstacle}, true},
                               Kind_{"table edge", {at, -.5, at + .8, .5, .68, .74, Cls::furniture}, false}, Kind_{"rail", {at, -.6, at + .05, .6, .85, .95, Cls::other_obstacle}, false}}) {
            if (!o.stands && (wrong > 1 || (at > 3 && o.b.z1 - o.b.z0 > .09))) continue; // (and a rail fills no cell at 4 m)
                                               // what hangs has no foot: there the distance is all there is
            World w; w.boxes = {o.b}; GroundMap m; for (int c = 0; c < 2; ++c) { Picture p = draw(w, {}, mount(c), still.at(.1).t_ns); for (size_t k = 0; k < p.cls.size(); ++k) if (p.cls[k] == uint8_t(o.b.cls) && p.dist[k] < meteor::kFarM) p.dist[k] = std::min(meteor::kFarM, p.dist[k] * wrong); m.add(p.view(), calm); }
            const double d = ahead(m), far = at - .425, row = (far * far + .66 * .66) / .66 * .05;      // how deep one row of cells is there
            if (wrong > 1 || d > 90) std::printf("%-10s at %.1f m, distance x %.1f: placed at %.2f\n", o.name, at, wrong, d);
            CHECK(d < at + .15 + (wrong > 1 ? 1.5 * row : 0)); CHECK(d > at * (wrong < 1 ? .85 : .9) - .15 - (wrong > 1 ? row : 0));
        }
    }
    {   // a part of a person that reads as an obstacle, with a distance much too short, is his; what reaches lower than his feet is a thing, and so is what stands apart
        World w; w.boxes = {{2, .2, 2.3, .8, 0, 1.7, Cls::person}}; const Picture p = draw(w, {}, mount(0), still.at(.1).t_ns); int i0 = 99, i1 = 0, j0 = 99, j1 = 0;
        for (int j = 0; j < 36; ++j) for (int i = 0; i < 48; ++i) if (p.cls[size_t(j * 48 + i)] == 9) { i0 = std::min(i0, i); i1 = std::max(i1, i); j0 = std::min(j0, j); j1 = std::max(j1, j); }
        auto seen = [&](int a0, int b0, int a1, int b1, float d) { auto m = std::make_unique<GroundMap>(); Picture q = p; paint(q, a0, b0, a1, b1, Cls::other_obstacle, d); m->add(q.view(), calm); return m; };
        CHECK(ringed(*seen(i0, j0 + 3, i1, j1 - 5, .45f), -.8, -1, 4, 1.5) == 0); CHECK(ringed(*seen(i0, j1 - 4, i1, j1, .45f), -.8, -1, 4, 1.5) > 0);      // his legs: it reaches lower than what is left of him
        CHECK(ringed(*seen(i0, j1 - 1, i1, j1 + 2, 1.4f), .9, -1, 4, 1.5) > 0); CHECK(ringed(*seen(i1 + 3, j1 - 4, i1 + 5, j1, 1.6f), .9, -1, 4, 1.5) > 0);
        World all = w; all.boxes[0].cls = Cls::other_obstacle; GroundMap m; m.add(draw(all, {}, mount(0), still.at(.1).t_ns).view(), calm); CHECK(ringed(m, 1.8, 0, 2.4, 1) > 0);      // all of him misread: a thing
    }
    {   // a thing that would stand where no lens sees the floor, with its lowest cell high in the picture: one look holds 0.5 s, a second one for good
        auto odd = [&](double t, float d = .5f) { Picture p = draw(World{}, {}, mount(2), still.at(t).t_ns); paint(p, 20, 8, 26, 14, Cls::other_obstacle, d); return p; };
        auto there = [&](const GroundMap& m) { return ringed(m, -.9, -.2, 0, 1.2); };
        auto begin = [&] { auto m = std::make_unique<GroundMap>(); for (double t : {.1, .4, .6}) set(*m, calm, World{}, still, t); m->vouch(still.at(.7), still.at(.7).t_ns); return m; };
        auto one = begin(); one->add(odd(1).view(), calm); CHECK(there(*one) > 0); one->settle(still.at(1.45).t_ns, calm); CHECK(there(*one) > 0); one->settle(still.at(1.6).t_ns, calm); CHECK(there(*one) == 0);
        CHECK(unseen(*one, {}) == 0);                                                     // and the ground is what it was
        auto two = begin(); two->add(odd(1).view(), calm); two->add(odd(1.1).view(), calm); two->settle(still.at(1.65).t_ns, calm); CHECK(there(*two) == 0);      // two of one moment are one
        auto more = begin(); more->add(odd(1).view(), calm); more->add(odd(1.25).view(), calm); more->settle(still.at(3.9).t_ns, calm); CHECK(there(*more) > 0);
        auto else_ = begin(); else_->add(odd(1).view(), calm); else_->add(odd(1.25, .95f).view(), calm); CHECK(there(*else_) > 0);      // elsewhere
        auto rim = begin(); Picture p = draw(World{}, {}, mount(2), still.at(1).t_ns); paint(p, 20, 20, 26, 35, Cls::other_obstacle, .5f); rim->add(p.view(), calm); rim->settle(still.at(3.9).t_ns, calm); CHECK(there(*rim) > 0);      // off the lower rim: real at once
    }
    // what hangs or is thin, driven at: from 3.5 m on never lost, until the chair is there, and still there when it has stood 5 s. At no time later than an ordinary thing
    for (double speed : {0.7, 1.5}) for (Range r : {Range::exact, Range::binned}) for (const auto& o : {std::pair<const char*, Box>{"table edge", {6, -.5, 6.8, .5, .68, .74, Cls::furniture}}, {"branch", {6, -.6, 6.3, .6, 1.2, 1.4, Cls::vegetation}}, {"barrier", {6, -1.5, 6.06, 1.5, .85, .95, Cls::other_obstacle}},
                                                            {"pole", {6, -.05, 6.1, .05, 0, 1.6, Cls::other_obstacle}}, {"low box", {6, -.2, 6.3, .2, 0, .25, Cls::other_obstacle}}, {"bag", {6, -.15, 6.3, .15, 0, .4, Cls::other_obstacle}}}) {
        const double stop = (6 - chair::num::hull_front - .1) / speed; PoseHistory h; GroundMap m; World w; w.boxes = {o.second}; int lost = 0, looks = 0; double first = 0, off = 0;
        auto pose = [&](double t) { chair::PoseAt p; p.t_ns = T0 + uint64_t(t * 1e9); p.epoch = 1; p.p.x = speed * std::min(t, stop); p.v = float(t < stop ? speed : 0); return p; };
        int n = 0; for (double t = 0.1; t < stop + 5; t += 1 / 15.0) {
            for (; n * .04 < t + .04; ++n) h.add(pose(n * .04));
            for (int c = 0; c < 2; ++c) { Picture p = draw(w, pose(t).p, mount(c), pose(t).t_ns, r); m.add(p.view(), h); }
            m.settle(pose(t).t_ns, h); const double gap = 6 - pose(t).p.x; double d = 99; const chair::MapView k = m.view();
            for (double x = pose(t).p.x + .6; x < 7.2 && d > 90; x += .05) for (double y = -.3; y < .31; y += .1) { const Cellv c = look(k, x, y); if (c.age < 255 && !free_(c)) { d = x; break; } }
            if (d < 90 && !first) first = gap;
            if (gap < 3.5) { ++looks; lost += d > 6.35; off = std::max(off, d > 90 ? 0 : d - 6); }
        }
        std::printf("%-10s at %.1f m/s: first %.1f m ahead, lost in %d of %d looks, at most %.2f m too far\n", o.first, speed, first, lost, looks, off); CHECK(lost == 0); CHECK(first > 3.5);
    }
    // Sidewalk only where it is joined to the chair's own ground. The chair stands, a person's word is given, it looks for 0.6 s
    using drawn::Patch;
    const Cls flat = Cls::floor, kerb = Cls::stairs_or_drop; const Use side = Use::sidewalk, road = Use::road;
    auto share = [&](const GroundMap& m, double x0, double y0, double x1, double y1) { const chair::MapView k = m.view(); int yes = 0, all = 0;
        for (double x = x0; x <= x1; x += 0.05) for (double y = y0; y <= y1; y += 0.05) { const Cellv c = look(k, x, y); ++all; yes += free_(c) && c.use == Use::sidewalk; } return double(yes) / all; };
    auto stand = [&](const World& w, bool word = true, double to = 0.6) { auto m = std::make_unique<GroundMap>(); const PoseHistory h = history(still, 3); for (double t = 0.1; t <= to + 1e-9; t += 0.1) { set(*m, h, w, still, t); if (word && t < 0.15) m->vouch(still.at(t), still.at(t).t_ns); } return m; };
    {
        World w; CHECK(share(*stand(w), 1.6, -.4, 3, .4) > 0.99); CHECK(share(*stand(w, true, 0.3), 1.6, -.4, 3, .4) == 0);      // not before the second look
        CHECK(share(*stand(w, false), 1.6, -.4, 3, .4) == 0);                             // without the word the ring is unseen: joined to nothing
        // the network sees a sidewalk on the road: behind a kerb, behind a strip of road, behind grass, behind what nobody can name
        const double near_ = 1.7; struct Case { const char* name; Patch strip; };
        for (const Case& c : {Case{"kerb", {2, -9, 2.2, 9, kerb, road}}, Case{"road", {2, -9, 2.5, 9, flat, road}}, Case{"grass", {2, -9, 2.5, 9, flat, Use::terrain}}, Case{"unknown", {2, -9, 2.5, 9, flat, Use::unknown}}, Case{"cycle way", {2, -9, 2.5, 9, flat, Use::bike_lane}}}) {
            World r; r.patches = {c.strip}; const auto m = stand(r); const double here = share(*m, 1.5, -.4, near_, .4), there = share(*m, 2.6, -1, 4, 1);
            std::printf("sidewalk behind %s: %.2f of it open, before it %.2f\n", c.name, there, here); CHECK(there == 0); CHECK(here > 0.99);
        }
        // a gap in a marked drop: 0.4 m is an edge, 1.6 m is a way down
        for (double gap : {0.2, 0.4, 1.6}) {
            World r; r.patches = {{2, -9, 2.2, -gap / 2, kerb, road}, {2, gap / 2, 2.2, 9, kerb, road}}; const auto m = stand(r); const double there = share(*m, 2.6, -.3, 3.5, .3);
            int open = 0; for (double y = -gap / 2 - .05; y < gap / 2 + .05; y += .05) { bool shut = false; for (double x = 1.95; x < 2.3; x += .05) shut |= !free_(look(m->view(), x, y)); open += !shut; }
            std::printf("gap of %.1f m in a drop: %.2f open behind it, %d ways through\n", gap, there, open); if (gap < 1) { CHECK(there == 0); CHECK(open == 0); } else { CHECK(there > 0.99); CHECK(open > 5); }
        }
        // a way through that is narrower than the driving box is none
        for (double wide : {0.6, 1.4}) {
            World r; r.patches = {{2, -9, 2.6, -wide / 2, flat, road}, {2, wide / 2, 2.6, 9, flat, road}}; const double there = share(*stand(r), 2.9, -.3, 3.6, .3);
            std::printf("way of %.1f m through a road: %.2f open behind it\n", wide, there); CHECK(wide < 0.9 ? there == 0 : there > 0.99);
        }
        // somebody in the way does not take the sidewalk behind him away
        World p; p.boxes = {{2, -.25, 2.4, .25, 0, 1.7, Cls::person}}; CHECK(share(*stand(p), 2, -1.3, 2.8, -.7) > 0.99);
    }
    {   // a view to the side closes, it does not open. A straight look from 0.2 m further on is a second one
        const PoseHistory h = history(still, 3); World w, r; r.ground = Use::road;
        auto at = [&](const World& q, double t, uint32_t view) { Picture p = draw(q, {}, mount(0), still.at(t).t_ns); p.v.view = view; return p; };
        auto spot = [&](const GroundMap& m) { return look(m.view(), 2, .6).use; };
        ground::MapSettings alone; alone.joined = false;
        GroundMap m(alone); for (double t = 0.1; t < 1.2; t += 0.1) m.add(at(w, t, 4).view(), h); CHECK(free_(look(m.view(), 2, .6))); CHECK(spot(m) == Use::unknown);
        m.add(at(w, 1.3, 0).view(), h); CHECK(spot(m) != Use::sidewalk); for (double t = 1.37; t < 1.72; t += 1 / 15.0) m.add(at(w, t, 0).view(), h); CHECK(spot(m) == Use::sidewalk);
        m.add(at(w, 1.8, 4).view(), h); CHECK(spot(m) == Use::sidewalk);                  // it may say so too
        m.add(at(r, 1.9, 4).view(), h); m.add(at(r, 2.0, 4).view(), h); CHECK(spot(m) == Use::road);
        for (double t = 2.1; t < 2.6; t += 0.1) m.add(at(w, t, 4).view(), h); CHECK(spot(m) != Use::sidewalk);
        // the two in turn, as they come: one that agrees does not put off the second straight look, nor is it one
        GroundMap a(alone); a.add(at(w, 0.1, 0).view(), h); for (double t = 0.15; t < 1; t += 0.1) { a.add(at(w, t, 4).view(), h); CHECK(spot(a) != Use::sidewalk); }
        GroundMap b(alone); for (double t = 0.1; t < 0.45; t += 0.1) { CHECK(spot(b) != Use::sidewalk); b.add(at(w, t, 0).view(), h); b.add(at(w, t + 0.03, 4).view(), h); } CHECK(spot(b) == Use::sidewalk);
        GroundMap d(alone); d.add(at(w, 0.1, 0).view(), h); for (double t = 0.2; t < 0.45; t += 0.1) d.add(at(r, t, 4).view(), h); d.add(at(w, 0.5, 0).view(), h); CHECK(spot(d) != Use::sidewalk);      // one that says road does
        const Motion fast{1.5, 0, {0, 0, 0}}; const PoseHistory f = history(fast, 1); GroundMap n(alone), o(alone);
        set(n, f, w, fast, 0.1); set(o, f, w, fast, 0.1); set(n, f, w, fast, 0.17); CHECK(spot(n) != Use::sidewalk); set(o, f, w, fast, 0.27); CHECK(spot(o) == Use::sidewalk);
    }
    for (const Motion& mo : {Motion{1.5, 0, {0, 0, 0}}, Motion{0.7, 0.5, {0, 0, 0}}, Motion{0.3, 0, {0, 0, 0}}}) {     // driving: the way ahead stays joined, pose by pose, also long after the word
        GroundMap m; World w; PoseHistory h; int n = 0, shut = 0; feed(h, n, mo, 0.5); for (double t = 0.1; t < 0.45; t += 1 / 15.0) set(m, h, w, mo, t);
        m.vouch(mo.at(0.5), mo.at(0.5).t_ns);
        for (double t = 0.5; t < (mo.v < 0.5 ? 16 : 8); t += 0.1) { feed(h, n, mo, t + 0.04); set(m, h, w, mo, t); m.settle(mo.at(t).t_ns, h); if (t < 1) continue; const chair::MapView k = m.view(); uint32_t i = 0; for (double x = 0; x < 2.5; x += .1) for (double y = -.4; y < .41; y += .1) { const bool in = k.cell(x, y, i); CHECK(in); shut += !(k.use[i] == uint8_t(side) && k.age[i] != 255); } }
        std::printf("driving %.1f m/s, %.1f rad/s: %d points ahead not open\n", mo.v, mo.w, shut); CHECK(shut == 0);
    }
    {   // what is held against the word is said: a thing, a kerb
        GroundMap m; World w; w.boxes = {{0.95, 0.35, 1.2, 0.8, 0, 1, Cls::furniture}}; const PoseHistory h = history(still, 1); set(m, h, w, still, 0.3); GroundMap::Left left; m.vouch(still.at(0.4), still.at(0.4).t_ns, nullptr, &left); CHECK(left.thing > 0); CHECK(left.drop == 0); CHECK(left.renewed > 0);
        GroundMap q; World k; k.road_x = 1.3; k.kerb = 0.15; set(q, h, k, still, 0.3); q.vouch(still.at(0.4), still.at(0.4).t_ns, nullptr, &left); CHECK(left.drop > 0);
        int open = 0; for (double x = 1.15; x < 1.29; x += 0.03) for (double y = -.5; y < .5; y += .05) open += free_(look(q.view(), x, y)) && look(q.view(), x, y).use == Use::sidewalk && x > 1.2; CHECK(open == 0);
        // a lens that is unsure takes no word back; one that sees a thing there does
        GroundMap u; set(u, h, World{}, still, 0.3, Range::exact, 12); u.vouch(still.at(0.4), still.at(0.4).t_ns); CHECK(free_(look(u.view(), 1.3, 0)));
        Picture p = draw(World{}, {}, mount(0), still.at(0.5).t_ns); for (auto& c : p.cls) c = 0; u.add(p.view(), h); CHECK(free_(look(u.view(), 1.3, 0)));
    }
    {   // a look beats the word, also one from just before it; and the word of somebody does not hide what is seen later
        GroundMap m; World w; const PoseHistory h = history(still, 1); set(m, h, w, still, 0.3, Range::exact, 12); m.vouch(still.at(0.4), still.at(0.4).t_ns);
        CHECK(free_(look(m.view(), 1.35, 0))); World t; t.boxes = {{1.2, -.3, 1.5, .3, 0, 1, Cls::furniture}}; set(m, h, t, still, 0.35, Range::exact, 3); CHECK(!free_(look(m.view(), 1.25, 0)));
    }
    // driving on after one word at the start: the outline is known at every pose, with pictures 100 ms old
    auto drive = [&](const char* name, std::vector<std::pair<Motion, double>> legs, bool word) {
        GroundMap m; World w; PoseHistory h; int n = 0, bare = 0, edge = 0, worst = 0; double t0 = 0, next = 0; 
        auto pose = [&](double t) { double a = 0; for (auto& l : legs) { if (t < a + l.second || &l == &legs.back()) { chair::PoseAt p = l.first.at(t - a); p.t_ns = T0 + uint64_t(std::llround(t * 1e9)); return p; } a += l.second; } return chair::PoseAt{}; };
        double a = 0; for (size_t i = 0; i < legs.size(); ++i) { if (i) { legs[i].first.start = legs[i - 1].first.at(legs[i - 1].second).p; } a += legs[i].second; }
        for (double t = 0; t < a; t += 0.02) {
            for (; n * 0.04 <= t; ++n) h.add(pose(n * 0.04));
            if (t >= next + 0.1) { for (int c = 0; c < 4; ++c) m.add(draw(w, pose(next).p, mount(c), pose(next).t_ns).view(), h); next += 1 / 15.0; }
            if (t < 0.3) continue;
            if (t0 == 0) { t0 = t; if (word) CHECK(m.vouch(pose(t), pose(t).t_ns) > 0); }
            CHECK(m.settle(pose(t).t_ns, h)); const int k = holes(m.view(), pose(t).p, 0), e = holes(m.view(), pose(t).p, 0.05); bare += k > 0; edge += e > 0; worst = std::max(worst, e);
        }
        std::printf("%-44s %s: outline not wholly known at %d poses, with 5 cm more at %d (%d points at most)\n", name, word ? "word   " : "no word", bare, edge, worst);
        return bare + edge;
    };
    const Motion rest{0, 0, {0, 0, 0.4}};
    CHECK(drive("1.5 m/s", {{rest, 0.5}, {{1.5, 0, {}}, 3}}, true) == 0);
    CHECK(drive("1.5 m/s, 0.8 rad/s", {{rest, 0.5}, {{1.5, 0.8, {}}, 4}}, true) == 0);
    CHECK(drive("1 m/s, then turning hard to the right", {{rest, 0.5}, {{1, 0, {}}, 2}, {{0.4, -1, {}}, 3}}, true) == 0);
    CHECK(drive("turning on the spot", {{rest, 0.5}, {{0, 1, {}}, 4}}, true) == 0);
    CHECK(drive("forward, then back over the same ground", {{rest, 0.5}, {{1.2, 0.3, {}}, 2}, {{-0.5, -0.125, {}}, 3}}, true) == 0);
    CHECK(drive("1.5 m/s", {{rest, 0.5}, {{1.5, 0, {}}, 3}}, false) > 0);
    {   // back into what was never seen: no word makes it known beyond the ring, and without the rear cameras it stays so
        GroundMap m; World w; const PoseHistory h = history(still, 1); set(m, h, w, still, 0.3, Range::exact, 3); m.vouch(still.at(0.4), still.at(0.4).t_ns);
        CHECK(look(m.view(), -1.0, 0).age == 255); CHECK(holes(m.view(), {-0.9, 0, 0}, 0) > 0);
    }
    {   // another odometry frame: nothing of the old one stays
        GroundMap m; World w; PoseHistory h = history(still, 0.4); set(m, h, w, still, 0.2); CHECK(free_(look(m.view(), 2, 0)));
        chair::PoseAt p = still.at(0.44); p.epoch = 2; h.add(p); CHECK(!m.settle(p.t_ns, h)); CHECK(!m.view().valid());
        World e; Picture q = draw(e, {}, mount(2), p.t_ns); CHECK(m.add(q.view(), h) == A::taken); CHECK(look(m.view(), 2, 0).age == 255); CHECK(m.view().epoch == 2);
    }
    {   // what it costs: the best of the runs, this computer may be busy
        World w; w.boxes = {{3, -2, 3.2, 2, 0, 2, Cls::wall}, {-4, -3, -3.5, 3, 0, 2, Cls::wall}, {1, 1.2, 6, 1.4, 0, 2, Cls::wall}}; const Motion mo{1, 0.5, {0, 0, 0}};
        const PoseHistory h = history(mo, 2);
        for (const World& x : {World{}, w}) {
            GroundMap m; double add = 1e9, show = 1e9;
            for (int i = 0; i < 20; ++i) {
                std::vector<Picture> p; for (int c = 0; c < 4; ++c) p.push_back(draw(x, mo.at(0.02 * i).p, mount(c), mo.at(0.02 * i).t_ns));
                const auto a = std::chrono::steady_clock::now(); for (Picture& q : p) m.add(q.view(), h);
                const auto b = std::chrono::steady_clock::now(); m.view(); const auto e = std::chrono::steady_clock::now();
                add = std::min(add, std::chrono::duration<double, std::milli>(b - a).count()); show = std::min(show, std::chrono::duration<double, std::milli>(e - b).count());
            }
            std::printf("%s: four views into the map %.2f ms, the map for the readers %.2f ms\n", x.boxes.empty() ? "empty ground" : "three walls", add, show);
        }
    }
    std::printf(bad ? "%d FAILED\n" : "ok\n", bad);
    return bad != 0;
}
