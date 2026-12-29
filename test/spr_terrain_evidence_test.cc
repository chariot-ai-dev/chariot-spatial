// spr_terrain_evidence_test — what the fused map says about a cell, and whose evidence that is (HAND-OWNED). The rules
// D1-D5, D8 and D9 of terrain/README.md. Expected numbers are worked out from the rule or the reference's formula, not
// copied from a run.
#include "test/terrain_fixture.hh"

#include <algorithm>
#include <limits>

using namespace terrain_fixture;

namespace {

const double AX = 1.05, AY = 0.25;                  // the cell under test
const size_t A = idx(AX, AY);

struct Run {                                        // a chair that stands still, 10 Hz unless told
    t::Memory m{kRig, bare()};
    double time = 0, dt = 0.1, last = 0;
    t::Out step(const Scene& s) {
        if (time - last > 2) m.resume();            // a test's long pause, said as a node would say it
        last = time;
        const auto r = m.update(s.frame(), {}, time);
        CHECKF(r == t::Update::ACCEPTED, "%s", t::to_string(r));
        time += dt;
        return m.publish({});
    }
    t::Out steps(const Scene& s, int n) { t::Out o; for (int i = 0; i < n; ++i) o = step(s); return o; }
};

Scene strip() { Scene s; for (int i = 0; i < 13; ++i) s.put(AX + 0.1 * i, AY); return s; }
Scene only(const Obs& o) { return Scene().put(AX, AY, o); }

// frames of `floor` until A is plain floor again
int frames_to_clear(Run& r, const Scene& floor, size_t cell = A) {
    for (int k = 1; k <= 60; ++k) if (plain_floor(r.step(floor), cell)) return k;
    return 999;
}

void appears() {
    for (int cls : {2, 3, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 200}) {
        Run r;
        CHECK(plain_floor(r.steps(strip(), 8), A));
        const auto o = r.step(only(hazard(cls)));
        CHECKF(!plain_floor(o, A), "class %d", cls);
        CHECKF(o.cls[A] == std::min(cls, 13), "class %d came out as %d", cls, o.cls[A]);
        CHECK(o.observed[A] == 0 && o.age[A] == 0 && o.class_conf[A] == 200);
        CHECKF(o.step[A] == -128 && o.elevation[A] == NOEL && o.elevation_conf[A] == 0 && o.sigma[A] == 255,
               "class %d: the floor's old height is not this thing's (step %d, elevation %d)", cls, o.step[A], o.elevation[A]);
        CHECK(cls <= 3 || occupied(o, A));
        CHECKF(frames_to_clear(r, strip()) == 3, "class %d", cls);          // one false detection
    }
    // an occupied static band is an obstacle whatever the class says; an obstacle without a band still occupies
    for (int cls : {0, 1, 4}) {
        Run r; r.steps(strip(), 8);
        Obs o; o.cls = cls; o.band = 3;
        CHECK(r.step(only(o)).cls[A] == 13);
    }
    { Run r; r.steps(strip(), 8); Obs o = hazard(9); o.band = 1; CHECK(occupied(r.step(only(o)), A) && r.m.objects(1).empty()); }
    { Run r; Obs o = hazard(5); o.band = 1; r.step(only(o)); CHECK(r.m.objects(1).size() == 1); }
    // the overhead band alone does not make floor an obstacle, and stays visible
    { Run r; Obs o; o.band = 9; const auto q = r.steps(only(o), 3); CHECK(q.cls[A] == 1 && (q.height_band[A] & 8)); }
    // in one frame, a hazard and floor in the same memory cell: the hazard, in either order
    for (int side : {1, -1}) {                      // 5 cm cells at 1.03 and 1.08 m, or 1.07 and 1.02 m
        t::Memory m(kRig, bare());
        Scene s; s.set(A, hazard(5)).set(A + size_t(N + side) - N);
        t::Frame f = s.frame(); f.res = 0.05; f.ox = AX - 0.05 * double((A % N)) - 0.02 * side; f.oy = AY - 0.05 * double(A / N);
        CHECK(m.update(f, {}, 0) == t::Update::ACCEPTED);
        CHECK(occupied(m.publish({}), A));
    }
}

// Whole objects among floor, with every ray: a wall 0.4 m wide and a person, 10 Hz and 5 Hz, near and far.
Scene room(double x0 = 9, int cls = 1) {
    return Scene().fill([=](double x, double y, Obs& o) {
        if (!(x > 0.6 && x < 4 && std::fabs(y) < 1.5)) return false;
        const bool in = x > x0 && x < x0 + 0.4 && std::fabs(y) < 0.2;
        if (x >= x0 + 0.4 && std::fabs(y) / x < 0.2 / x0) return false;     // hidden behind it
        if (in) { const int cam = o.cam; o = hazard(cls); o.cam = cam; }
        return true;
    });
}
void objects_appear() {
    for (double dt : {0.1, 0.2})
        for (int cls : {5, 9})
            for (double x0 : {1.5, 3.0}) {
                Run r; r.dt = dt;
                r.steps(room(), 20);
                const Scene s = room(x0, cls);
                auto count = [&](const t::Out& o) {
                    int n = 0;
                    for (size_t i = 0; i < s.cls.size(); ++i) n += s.cls[i] == cls && !occupied(o, i);
                    return n;
                };
                CHECK(count(r.step(s)) == 0);
                // seen once and gone: gone from the map after 3 frames that see floor there
                Run once = r;
                auto left = [&](const t::Out& o) { int n = 0; for (size_t i = 0; i < s.cls.size(); ++i) n += s.cls[i] == cls && !plain_floor(o, i); return n; };
                CHECK(left(once.steps(room(), 2)) == 16);
                CHECKF(left(once.step(room())) == 0, "class %d at %.1f m", cls, x0);
                // seen for a second, then gone
                CHECK(count(r.steps(s, 9)) == 0);
                int k = 1;
                while (k < 60 && left(r.step(room()))) ++k;
                std::printf("class %d at %.1f m, %2.0f Hz: in the map from frame 1; seen once gone after 3 floor frames, seen 10 times after %d\n",
                            cls, x0, 1 / dt, k);
                CHECKF(k == 5, "class %d at %.1f m: %d", cls, x0, k);
            }
}

void unresolved_over_floor() {
    Run r; r.steps(strip(), 8);
    auto o = r.step(only(unresolved()));
    CHECK(o.observed[A] == 0 && o.cls[A] == 0 && o.class_conf[A] == 0 && o.age[A] == 0);
    CHECK(o.step[A] == -128 && o.elevation[A] == NOEL);
    o = r.steps(Scene(), 5);                        // looking away does not resolve it
    CHECK(o.cls[A] == 0 && o.observed[A] == 5);
    CHECK(plain_floor(r.step(strip()), A));         // floor seen again does
    Obs f; f.conf = 0;                              // "floor" with no confidence is no floor
    CHECK(!plain_floor(r.step(only(f)), A));
    // an unresolved view neither clears a hazard nor resets it
    Run h; h.steps(strip(), 8); h.step(only(hazard(9)));
    CHECK(h.steps(only(unresolved()), 6).cls[A] == 9);
}

void clearing() {
    {   // seen one frame in three, it stays
        Run r; r.steps(strip(), 8);
        int lost = 0;
        for (int i = 0; i < 30; ++i) lost += plain_floor(r.step(i % 3 ? strip() : only(hazard(9))), A);
        CHECK(lost == 0);
    }
    {   // a lesser hazard does not replace a person at once
        Run r; r.steps(strip(), 8); r.step(only(hazard(9)));
        CHECK(r.step(only(hazard(2))).cls[A] == 9);
    }
    {   // a person who leaves the view leaves unknown behind, not the floor of before
        Run r; r.steps(strip(), 8); r.steps(only(hazard(9)), 3);
        int floor = 0; t::Out o;
        for (int i = 0; i < 40; ++i) { o = r.step(Scene()); floor += plain_floor(o, A); }
        CHECK(floor == 0 && o.observed[A] == 255 && o.cls[A] == 0);
    }
    {   // rays passing over it are no observation of its floor
        Run r; r.steps(strip(), 8); r.step(only(hazard(5)));
        Scene beyond; for (int i = 5; i < 13; ++i) beyond.put(AX + 0.1 * i, AY);
        CHECK(r.steps(beyond, 10).cls[A] == 5);
    }
}

// Any hazard renews the warning; only ground counts it down. Each kind keeps its own evidence and its own expiry.
void mixed_hazards() {
    const int kinds[] = {2, 3, 5, 9, 13};
    for (int first : kinds)
        for (int then : kinds)
            for (int n : {1, 2, 5}) {
                Run r; r.steps(strip(), 8);
                r.step(only(hazard(first)));
                t::Out o = r.steps(only(hazard(then)), n);
                CHECK(o.observed[A] <= n && !plain_floor(o, A));
                o = r.steps(strip(), 2);            // seen last 2 floor frames ago: 3 are needed
                CHECKF(!plain_floor(o, A) && o.cls[A] > 1, "%d, then %d x %d, 2 floor frames: class %d", first, n, then, o.cls[A]);
                const int more = frames_to_clear(r, strip());
                CHECKF(more == 3, "%d, then %d x %d: gone after 2 + %d", first, n, then, more);
            }
    {   // the review's sequence: a person, two kerbs, one floor
        Run r; r.steps(strip(), 8);
        Obs p = hazard(9); r.step(only(p)); r.steps(only(hazard(2)), 2);
        const auto o = r.step(only({}));
        CHECKF(o.cls[A] == 9, "person, kerb, kerb, floor: class %d", o.cls[A]);
    }
    for (int cls : {9, 5, 3}) for (int n : {1, 8}) {    // the lesser hazard stands when the greater one expires
        Run r; if (n == 1) r.steps(strip(), 8);     // to 0.7 s
        r.steps(only(hazard(cls)), n);              // the last at 0.8 s, or 0.7 s without floor before it
        r.time += 0.1 * (n == 8);
        r.time = 2.7;
        const int lesser = cls == 3 ? 2 : 3;
        auto o = r.step(only(hazard(lesser, 77)));
        CHECK(o.cls[A] == cls && o.observed[A] == 1 && o.age[A] == (n == 1 ? 19 : 20));
        const double late = cls == 9 ? 2.81 : 20.9;
        o = r.m.publish({}, 0, 0, late);
        CHECKF(o.cls[A] == lesser && o.class_conf[A] == 77 && o.observed[A] == 0, "class %d expired: %d", cls, o.cls[A]);
        r.time = late;
        o = r.step(only({}));
        CHECKF(o.cls[A] == lesser && o.observed[A] == 1, "class %d expired, one floor frame: %d", cls, o.cls[A]);
        CHECK(!plain_floor(r.step(only({})), A));
    }
    {   // what expired counts no more: seen once afterwards, it is gone after 3 floor frames like any other
        Run r; r.steps(only(hazard(9)), 8); r.steps(Scene(), 25); r.step(only(hazard(9)));
        const int k = frames_to_clear(r, strip());
        CHECKF(k == 3, "%d", k);
    }
    // of a wall and a person the last one seen is shown, and what both occupy
    for (auto [was, is] : {std::pair{5, 9}, std::pair{9, 5}}) {
        Obs low = hazard(was), body = hazard(is); low.band = 2; body.band = 4;
        Run r; r.step(only(low));
        r.step(only(body));
        r.time = 1.9;                               // by then the smoothed map alone would say less
        const auto o = r.step(Scene());
        CHECKF(o.cls[A] == is && o.height_band[A] == 6, "%d, then %d: class %d bands %d", was, is, o.cls[A], o.height_band[A]);
        const auto late = r.m.publish({}, 0, 0, 2.5);       // the person expired, and his band with him
        CHECKF(late.cls[A] == 5 && late.height_band[A] == (was == 5 ? 2 : 4), "class %d bands %d", late.cls[A], late.height_band[A]);
    }
    // two input cells of 5 cm in one memory cell, in either order: the surer class, both bands; and unresolved beats ground
    auto pair = [](Obs a, Obs b, bool turned, double later = 0) {
        if (turned) std::swap(a, b);
        Scene s; s.set(A, a).set(A + 1, b);
        t::Frame f = s.frame(); f.res = 0.05; f.ox = AX - 0.025 - 0.05 * double(A % N); f.oy = AY - 0.05 * double(A / N);
        t::Memory m(kRig, bare());
        CHECK(m.update(f, {}, 0) == t::Update::ACCEPTED);
        if (later > 0) { m.resume(); CHECK(m.update(Scene().frame(), {}, later) == t::Update::ACCEPTED); }
        return m.publish({});
    };
    for (bool turned : {false, true}) {
        Obs sure = hazard(5, 200), vague = hazard(7, 90); sure.band = 2; vague.band = 4;
        auto o = pair(sure, vague, turned);
        CHECKF(o.cls[A] == 5 && o.class_conf[A] == 200 && o.height_band[A] == 6, "class %d confidence %d bands %d", o.cls[A], o.class_conf[A], o.height_band[A]);
        CHECK(pair(sure, vague, turned, 12).height_band[A] == 6);   // the smoothed map has forgotten its hit
        o = pair(unresolved(), {}, turned);
        CHECKF(o.cls[A] == 0 && o.observed[A] == 0, "unresolved beside ground: class %d", o.cls[A]);
    }
    {   // the greater one that expires takes the floor of before with it, and does not come back
        Run r; r.steps(strip(), 8); r.step(only(hazard(9))); r.step(only(hazard(2)));
        auto o = r.steps(Scene(), 25);
        CHECK(o.cls[A] == 2);
        o = r.steps(only({}), 12);
        CHECK(plain_floor(o, A));
    }
}

void one_vote_a_frame() {
    // The reference took -0.2 from a cell for every 5 cm of every ray. Now one frame takes at most 0.4 and adds at most
    // 0.85: seven rays through a wall cell, eight times. Weights: L halves in 10 s.
    Run r; r.step(only(hazard(5)));
    auto L = [&] { for (auto& [n, v] : r.m.state()) if (n == "L") return (*v)[0 * N * N + A]; return 0.0; };
    CHECK(std::fabs(L() - 0.85) < 1e-12);
    Scene beyond; for (int i = 1; i < 20; ++i) beyond.put(AX + 0.1 * i, AY + 0.0);
    r.step(beyond);
    const double lam = std::pow(0.5, 0.1 / 10);
    CHECKF(L() >= 0.85 * lam - 0.4 - 1e-12, "%.3f", L());
    // the wall itself keeps its hit in a frame whose other rays pass through it, and floor seen between two walls takes none
    Run w; w.step(Scene(beyond).put(AX, AY, hazard(5)));
    for (auto& [n, v] : w.m.state()) if (n == "L") CHECK(std::fabs((*v)[A] - 0.85) < 1e-12);
    Run e; e.steps(Scene().put(4.85, AY, hazard(5)).put(4.95, AY).put(5.05, AY, hazard(5)), 10);
    for (auto& [n, v] : e.m.state()) if (n == "L") CHECK((*v)[idx(4.95, AY)] < 0);
    // points crowding around a cell are one frame's evidence too
    Run q; Scene s; for (int y = -2; y <= 2; ++y) for (int x = -2; x <= 2; ++x) s.put(AX + .1 * x, AY + .1 * y, hazard(5));
    q.step(s);
    for (auto& [n, v] : q.m.state()) if (n == "L") CHECK(std::fabs((*v)[A] - 0.85) < 1e-12);
    for (int side : {1, -1}) {                      // a wall and floor in one memory cell, in either order: nothing is taken
        Scene two; two.set(A, hazard(5)).set(size_t(long(A) + side));
        t::Frame f = two.frame(); f.res = 0.05; f.ox = AX - 0.05 * double(A % N) - 0.02 * side; f.oy = AY - 0.05 * double(A / N);
        t::Memory b(kRig, bare());
        CHECK(b.update(f, {}, 0) == t::Update::ACCEPTED);
        for (auto& [n, v] : b.state()) if (n == "L") CHECKF((*v)[A] >= 0.85 - 1e-12, "%.3f", (*v)[A]);
    }
    // an unresolved cell clears nothing on its way
    Run u; u.step(Scene().put(3.05, AY, unresolved()));
    for (auto& [n, v] : u.m.state()) if (n == "L") CHECK(std::all_of(v->begin(), v->end(), [](double x) { return x == 0; }));
}

void inferred() {
    const size_t P = idx(5.05, 0.25), Q = idx(4.95, 0.25);
    Run r;
    auto o = r.step(Scene().set(P));
    CHECK(o.observed[P] == 0 && o.age[P] == 0 && o.elevation_conf[P] == 255);
    CHECKF(o.cls[Q] == 0 && o.class_conf[Q] == 0 && o.observed[Q] == t::kInferred && o.age[Q] == 255 && o.elevation_conf[Q] == 0,
           "a neighbour's floor is no floor here: class %d observed %d age %d", o.cls[Q], o.observed[Q], o.age[Q]);
    CHECK(o.elevation[Q] == NOEL && o.step[Q] == -128);     // nor is the height that its neighbour gives it
    {   // a neighbour's wall is a warning
        Run w; const auto v = w.step(Scene().set(P, hazard(5)));
        CHECK(v.cls[Q] == 5 && v.observed[Q] == t::kInferred && v.age[Q] == 255 && (v.height_band[Q] & 6));
    }
    // the footprint splat (points = 0) is no direct observation, and adds nothing
    Obs splat; splat.points = 0;
    CHECK(Run().step(only(splat)).observed[A] == 255);

    // a neighbour does not refresh a cell's age
    Run s; s.step(strip()); s.time = 10;
    o = s.step(Scene().put(AX + 0.1, AY));
    CHECKF(o.age[A] == 100 && o.observed[A] == 1, "age %d observed %d", o.age[A], o.observed[A]);
    CHECK(o.age[idx(AX + 0.1, AY)] == 0);
    // nor a different kind of evidence: the age of a hazard is the hazard's
    Run k; k.step(only(hazard(5))); o = k.steps(strip(), 2);
    CHECK(o.cls[A] == 5 && o.age[A] == 2 && o.observed[A] == 2);
    // the height's own confidence ages while the class is refreshed: half in 10 s
    Run e; e.step(strip()); Obs flat; flat.elev = NOEL;
    e.time = 10; o = e.step(only(flat));
    CHECKF(o.observed[A] == 0 && o.elevation_conf[A] == 128, "%d", o.elevation_conf[A]);
}

void expires() {
    for (int cls : {1, 5}) {                        // 20 s, on the clock of the frames
        Run r; for (int i = 0; i < 10; ++i) r.step(cls == 1 ? strip() : only(hazard(5)));
        const double last = r.time - 0.1;
        r.time = last + 19.9; CHECK(r.step(Scene()).age[A] == (r.m.publish({}).observed[A] == 255 ? 255 : 199));
        r.time = last + 20.1;
        const auto o = r.step(Scene());
        CHECKF(o.observed[A] == 255 && o.cls[A] == 0 && o.age[A] == 255 && o.elevation[A] == NOEL, "class %d", cls);
    }
    {   // a wall stays in the map for all of it
        Run r; r.steps(only(hazard(5)), 3); r.time = 0.2 + 19.9;
        const auto o = r.step(Scene());
        CHECK(o.cls[A] == 5 && o.age[A] == 199);
    }
    {   // 10 m of driving
        t::Memory m(kRig, bare()); const Scene wall = only(hazard(5)), none;
        m.update(wall.frame(), {}, 0);
        auto turn = [&](int k) { return t::Pose{0.25 * (k % 2), 0, 0}; };   // to and fro, 0.25 m a time
        int k = 1;
        for (; k <= 38; ++k) m.update(none.frame(), turn(k), 0.1 * k);
        CHECK(m.fused().veto[A] == 4);              // 9.5 m
        for (; k <= 41; ++k) m.update(none.frame(), turn(k), 0.1 * k);
        const auto F = m.fused();
        CHECK(std::count(F.seen.begin(), F.seen.end(), 1) == 0);
    }
    {   // an old height does not come back with fresh ground
        Obs up; up.elev = 20; up.sigma = 1; Obs flat; flat.elev = NOEL;
        Run r; r.step(Scene().put(AX, AY, up).put(AX + 0.1, AY, up)); r.time = 201;
        const auto o = r.step(Scene().put(AX, AY, flat).put(AX + 0.1, AY, flat));
        CHECK(o.cls[A] == 1 && o.age[A] == 0 && o.elevation[A] == NOEL && o.step[A] == -128 && o.sigma[A] == 255);
    }
    for (double later : {0.5, 1.0, 1.9}) {          // a publish at a later time says what an empty frame then would
        Run a; Scene s = strip(); s.put(5.05, AY, hazard(9)).put(5.05, 1.05, hazard(5)).put(3.05, 1.05, {}).put(3.05, 1.15, hazard(10));
        Obs weak; weak.conf = 120; s.put(4.85, AY, weak);          // 4.95 lies between: a person by votes, then no longer
        a.steps(s, 3);
        const auto o = a.m.publish({}, 0, 0, 0.2 + later);
        Run b = a; b.time = 0.2 + later;
        const auto q = b.step(Scene());
        CHECKF(o.cls == q.cls && o.height_band == q.height_band && o.age == q.age, "%.1f s", later);
        CHECK(a.m.publish({}).cls[idx(4.95, AY)] == 9 && o.cls[idx(4.95, AY)] == 0);
    }
    {   // a stream that stopped: the caller's clock ages the map, and must agree with the stamps
        Run r; r.steps(strip(), 8); r.step(only(hazard(9)));
        const double last = r.time - 0.1, nan = std::numeric_limits<double>::quiet_NaN();
        CHECK(r.m.publish({}, 0, 0, last + 1.5).age[A] == 15);
        CHECK(r.m.publish({}, 0, 0, last + 2.1).observed[A] == 255);        // the person
        const size_t B = idx(AX + 0.5, AY);
        CHECK(r.m.publish({}, 0, 0, last + 5).age[B] == 51);
        CHECK(r.m.publish({}, 0, 0, last + 30).observed[B] == 255);
        CHECK(r.m.publish({}, 0, 0, last - 1).observed[B] == 255);
        CHECK(r.m.publish({}, 0, 0, nan).observed[B] == 255);
    }
}

void kerbs() {
    // 15 cm between two floors, sigma 1 cm, lips labelled KERB or not, up and down, along x and y, near and far
    for (int lip : {2, 1})
        for (int up : {15, -15})
            for (bool along_y : {false, true})
                for (double x0 : {1.4, 3.0, 5.0, 6.5}) {
                    Scene s;
                    auto P = [&](int i) { return along_y ? idx(0.25, x0 - 0.45 + 0.1 * i) : idx(x0 - 0.45 + 0.1 * i, 0.25); };
                    for (int i = 0; i < 10; ++i) {
                        Obs o; o.sigma = 1; o.elev = i >= 5 ? up : 0; o.cls = i == 4 || i == 5 ? lip : 1;
                        s.set(P(i), o);
                    }
                    Run r;
                    for (int k = 0; k < 8; ++k) {
                        const auto o = r.step(s);
                        CHECKF(o.cls[P(4)] == 2 && o.cls[P(5)] == 2 && o.step[P(4)] == up && o.step[P(5)] == -up &&
                                   o.elevation[P(4)] == 0 && o.elevation[P(5)] == up,
                               "lip %d, %d cm at %.1f m, frame %d: classes %d %d steps %d %d elevations %d %d", lip, up, x0, k + 1,
                               o.cls[P(4)], o.cls[P(5)], o.step[P(4)], o.step[P(5)], o.elevation[P(4)], o.elevation[P(5)]);
                        CHECK(o.cls[P(2)] == 1 && o.cls[P(7)] == 1 && o.step[P(2)] == 0);
                    }
                }
    {   // a deep step is a drop; it shows over floor history in its first frame
        Run r; r.steps(strip(), 8);
        Scene s; for (int i = 0; i < 6; ++i) { Obs o; o.sigma = 1; o.elev = i >= 3 ? -60 : 0; s.put(AX + 0.1 * i, AY, o); }
        const auto o = r.step(s);
        CHECK(o.cls[idx(AX + 0.2, AY)] == 3 && o.step[idx(AX + 0.2, AY)] == -60 && o.elevation[idx(AX + 0.3, AY)] == -60);
    }
    {   // one side only seen again: its height does not leak over the step
        Scene s, high; for (int i = 0; i < 6; ++i) { Obs o; o.sigma = 1; o.elev = i >= 3 ? 15 : 0; s.put(5 + 0.1 * i, AY, o); if (i >= 3) high.put(5 + 0.1 * i, AY, o); }
        Run r; r.steps(s, 3); const auto o = r.steps(high, 8);
        CHECKF(o.elevation[idx(5.2, AY)] == 0, "%d", o.elevation[idx(5.2, AY)]);
    }
    {   // the two sides never seen in one frame: the smoothed heights still show the kerb between them
        Scene side[2]; for (int i = 0; i < 10; ++i) { Obs o; o.sigma = 1; o.elev = i >= 5 ? 15 : 0; side[i >= 5].put(AX + 0.1 * i, AY, o); }
        Run r; t::Out o; for (int k = 0; k < 8; ++k) o = r.step(side[k % 2]);
        const size_t a = idx(AX + 0.4, AY), b = idx(AX + 0.5, AY);
        CHECKF(o.cls[a] == 2 && o.cls[b] == 2 && o.step[a] == 15 && o.step[b] == -15 && o.class_conf[a] > 240 && o.age[a] == 1,
               "classes %d %d, step %d, confidence %d, age %d", o.cls[a], o.cls[b], o.step[a], o.class_conf[a], o.age[a]);
    }
    {   // the same with 50 cm between them: what shows such a step is named a drop
        Scene side[2]; for (int i = 0; i < 10; ++i) { Obs o; o.sigma = 1; o.elev = i >= 5 ? 50 : 0; side[i >= 5].put(AX + 0.1 * i, AY, o); }
        Run r; t::Out o; for (int k = 0; k < 8; ++k) o = r.step(side[k % 2]);
        const size_t a = idx(AX + 0.4, AY);
        CHECKF(o.cls[a] == 3 && o.step[a] == 50, "class %d step %d", o.cls[a], o.step[a]);
    }
    // two steps at one cell, 15 and 50 cm, in either order: it is the drop; a wall's height beside it is no step of the floor
    for (bool turned : {false, true}) {
        const int e[] = {0, 15, -35};
        Scene s;
        for (int i = 0; i < 3; ++i) { Obs o; o.sigma = 1; o.elev = e[turned ? 2 - i : i]; s.put(AX - 0.1 + 0.1 * i, AY, o); }
        t::Memory m(kRig, bare()); m.update(s.frame(), {}, 0);
        const auto F = m.fused();
        CHECKF(F.cls[A] == 3 && std::fabs(std::fabs(F.step[A]) - 0.5) < 1e-6, "class %d step %.2f", F.cls[A], F.step[A]);
    }
    for (bool turned : {false, true}) {             // the same from the cell before it on each axis
        Obs a, b, o; a.sigma = b.sigma = o.sigma = 1; a.elev = turned ? 50 : 15; b.elev = turned ? 15 : 50;
        t::Memory m(kRig, bare()); m.update(Scene().put(AX, AY, o).put(AX - 0.1, AY, a).put(AX, AY - 0.1, b).frame(), {}, 0);
        const auto F = m.fused();
        CHECKF(F.cls[A] == 3 && std::fabs(F.step[A] - 0.5) < 1e-6, "class %d step %.2f", F.cls[A], F.step[A]);
    }
    {
        Obs a, b, w = hazard(5); a.sigma = b.sigma = w.sigma = 1; b.elev = 15; w.elev = 95;
        t::Memory m(kRig, bare()); m.update(Scene().put(AX - 0.1, AY, a).put(AX, AY, b).put(AX + 0.1, AY, w).frame(), {}, 0);
        const auto F = m.fused();
        CHECKF(F.cls[A] == 2 && std::fabs(F.step[A] + 0.15) < 1e-6, "class %d step %.2f", F.cls[A], F.step[A]);
    }
    // noise is no kerb: 6 cm with sigma 3 cm. Its raw step is kept, with its sign, though far away the smoothed one shrinks
    for (double x0 : {AX, 5.05}) {
        Scene s; for (int i = 0; i < 10; ++i) { Obs o; o.elev = i == 5 ? 6 : 0; s.put(x0 + 0.1 * i, AY, o); }
        const auto o = Run().step(s);
        const size_t a = idx(x0 + 0.4, AY), b = idx(x0 + 0.5, AY);
        CHECK(o.cls[b] == 1 && o.step[a] == 6 && o.step[b] == -6);
        CHECK(x0 < 2 || o.elevation[b] < 4);
    }
    {   // the producer's own step
        Scene s = strip(); std::vector<int8_t> st(N * N, -128); st[A] = -9;
        t::Frame f = s.frame(); f.step = st.data();
        t::Memory m(kRig, bare()); m.update(f, {}, 0); CHECK(m.publish({}).step[A] == -9);
    }
}

void numbers() {
    // the reference's formulas at A, camera 0, one mono floor sample, sigma 3 cm
    const double dx = AX - 0.4, dy = AY - 0.3, rng = std::sqrt(dx * dx + dy * dy + 0.49), bias = 0.05 * rng * (0.7 / rng);
    auto at = [&](const t::Memory& m, const char* n, size_t i) { for (auto& [k, v] : m.state()) if (k == n) return (*v)[i]; return -1.0; };
    t::Memory m(kRig, bare());
    const Scene floor = only({}), none;
    m.update(floor.frame(), {}, 0);
    CHECK(std::fabs(m.fused().sigma[A] - std::hypot(0.03, bias)) < 1e-9);
    t::Memory truth(kRig, bare()); truth.update(floor.frame(), {}, 0, false);
    CHECK(std::fabs(truth.fused().sigma[A] - 0.03) < 1e-9);
    // forgetting: 10 s halve the weight
    m.resume(); m.update(none.frame(), {}, 10);
    CHECK(std::fabs(at(m, "w", A) - 0.5) < 1e-9);
    // 5 m of driving halve it; the window rolls, the cell keeps its place in the odometry frame
    t::Memory d(kRig, bare()); d.update(floor.frame(), {}, 0);
    for (int k = 1; k <= 20; ++k) d.update(none.frame(), {0.25 * k, 0, 0}, 1e-3 * k);
    CHECKF(d.count(t::Update::ACCEPTED) == 21 && std::fabs(at(d, "w", A - 50) - 0.5 * std::pow(0.5, 0.002)) < 1e-9, "w %.4f", at(d, "w", A - 50));
    // a yaw of +90 degrees: base_link (1.05, 0.25) is odometry (-0.25, 1.05)
    t::Memory y(kRig, bare()); y.update(only(hazard(5)).frame(), {0, 0, std::acos(-1.0) / 2}, 0);
    CHECK(y.fused().cls[idx(-0.25, 1.05)] == 5 && y.fused().seen[idx(0.25, -1.05)] == 0);
    CHECK(occupied(y.publish({0, 0, std::acos(-1.0) / 2}), A));
    // hits, static and mover apart
    for (auto [cls, on, off] : {std::tuple{5, "L", "Lm"}, std::tuple{9, "Lm", "L"}}) {
        t::Memory h(kRig, bare()); h.update(only(hazard(cls)).frame(), {}, 0);
        CHECK(std::fabs(at(h, on, A) - 0.85) < 1e-12 && at(h, off, A) == 0 && std::fabs(at(h, on, N * N + A) - 0.85) < 1e-12);
    }
    // old bias goes with the old evidence. 60 cm up the ray is flatter: another bias. 10 s later that evidence, and its
    // bias, weigh half.
    {
        Obs near; near.sigma = 30; near.elev = 0; Obs high = near; high.elev = 20;
        t::Memory b(kRig, bare()); b.update(only(high).frame(), {}, 0); b.resume(); b.update(only(near).frame(), {}, 10);
        const double r2 = std::sqrt(dx * dx + dy * dy + 0.25), b2 = 0.05 * r2 * (0.5 / r2);
        const double want = std::sqrt(1 / (1.5 / 0.09) + (0.5 * b2 * b2 + bias * bias) / 1.5);
        CHECKF(std::fabs(b.fused().sigma[A] - want) < 1e-9, "%.6f for %.6f", b.fused().sigma[A], want);
    }
    // a height the producer has no confidence in is no height
    { std::vector<uint8_t> ec(N * N, 0); const Scene s = strip(); t::Frame f = s.frame(); f.elevation_conf = ec.data();
      t::Memory q(kRig, bare()); q.update(f, {}, 0); CHECK(q.publish({}).elevation[A] == NOEL); }
}

void confidence() {
    // eight floors, then four persons at A: occupied by votes, though most class votes are floor's. The score is the person's
    Run r; r.steps(only({}), 8);
    auto o = r.step(only(hazard(9, 120)));
    CHECK(o.cls[A] == 9 && o.class_conf[A] == 120);
    // votes hold nothing that enough ground has cleared
    { Run s; s.steps(only(hazard(5, 255)), 12); CHECK(occupied(s.steps(only({}), 4), A) && plain_floor(s.step(only({})), A)); }
    // the smoothed map alone: a wall that only the neighbour's kernel gives has the votes' share
    Run s; const size_t Q = idx(4.95, 0.25);
    o = s.step(Scene().put(5.05, 0.25, hazard(5, 255)));
    CHECK(o.cls[Q] == 5 && o.observed[Q] == t::kInferred);
    double wall = 0, tot = 0;
    for (auto& [n, v] : s.m.state()) if (n == "alpha") for (int c = 0; c < 14; ++c) { tot += (*v)[size_t(c) * N * N + Q]; if (c == 5) wall = (*v)[size_t(c) * N * N + Q]; }
    CHECKF(std::abs(o.class_conf[Q] - int(std::lround(255 * wall / tot))) <= 1, "%d for %.1f", o.class_conf[Q], 255 * wall / tot);
    // a kerb made from heights is as sure as the heights differ: 15 cm with sigma 1 cm each side
    Scene k; for (int i = 0; i < 10; ++i) { Obs q; q.sigma = 1; q.elev = i >= 5 ? 15 : 0; k.put(AX + 0.1 * i, AY, q); }
    CHECK(Run().step(k).class_conf[idx(AX + 0.5, AY)] == 255);
}

}  // namespace

int main() {
    appears();
    objects_appear();
    unresolved_over_floor();
    clearing();
    mixed_hazards();
    one_vote_a_frame();
    inferred();
    expires();
    kerbs();
    numbers();
    confidence();
    return finish("spr_terrain_evidence_test");
}
