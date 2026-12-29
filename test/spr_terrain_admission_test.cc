// spr_terrain_admission_test — which frames the terrain memory takes (HAND-OWNED): rules D7 and D8 of terrain/README.md.
// A refused frame leaves the memory as it was, bit for bit. Then random frames, poses and stamps, for the sanitizers.
#include "test/terrain_fixture.hh"

#include <algorithm>
#include <functional>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>

using namespace terrain_fixture;

namespace {

using U = t::Update;
const double NaN = std::numeric_limits<double>::quiet_NaN(), Inf = std::numeric_limits<double>::infinity();
const size_t A = idx(1.05, 0.25);

struct Snap {
    std::vector<std::vector<double>> state;
    t::Out out;
    double odo;
    explicit Snap(const t::Memory& m) : out(m.publish({})), odo(m.odometer()) { for (auto& [n, v] : m.state()) state.push_back(*v); }
    bool operator==(const Snap& o) const {
        return state == o.state && odo == o.odo && out.cls == o.out.cls && out.observed == o.out.observed && out.age == o.out.age &&
               out.class_conf == o.out.class_conf && out.elevation == o.out.elevation && out.step == o.out.step &&
               out.height_band == o.out.height_band;
    }
};

void refuses() {
    const Scene floor = Scene().put(1.05, 0.25).put(1.15, 0.25), wall = Scene().put(1.05, 0.25, hazard(5));
    struct Case { const char* what; U want; double t; t::Pose p; bool mono; std::function<void(t::Frame&)> f; };
    const auto same = [](t::Frame&) {};
    const Case cases[] = {
        {"NaN stamp", U::BAD_STAMP, NaN, {}, true, same},
        {"infinite stamp", U::BAD_STAMP, Inf, {}, true, same},
        {"the stamp again", U::REPEATED_STAMP, 100, {}, true, same},
        {"an earlier stamp", U::BACKWARD_STAMP, 90, {}, true, same},
        {"2.1 s ahead", U::STAMP_JUMP, 102.1, {}, true, same},
        {"1e300 s ahead", U::STAMP_JUMP, 1e300, {}, true, same},
        {"NaN x", U::BAD_POSE, 100.1, {NaN, 0, 0}, true, same},
        {"infinite y", U::BAD_POSE, 100.1, {0, -Inf, 0}, true, same},
        {"NaN yaw", U::BAD_POSE, 100.1, {0, 0, NaN}, true, same},
        {"x = 1e25 m", U::BAD_POSE, 100.1, {1e25, 0, 0}, true, same},
        {"yaw = 1e20", U::BAD_POSE, 100.1, {0, 0, 1e20}, true, same},
        {"5 m in 0.1 s", U::POSE_JUMP, 100.1, {5, 0, 0}, true, same},
        {"a half turn in 0.1 s", U::POSE_JUMP, 100.1, {0, 0, 3.14}, true, same},
        {"truth after mono", U::OTHER_STREAM, 100.1, {}, false, same},
        {"another stream", U::OTHER_STREAM, 100.1, {}, true, [](t::Frame& f) { f.stream = 9; }},
        {"no observed plane", U::BAD_FRAME, 100.1, {}, true, [](t::Frame& f) { f.observed = nullptr; }},
        {"no class plane", U::BAD_FRAME, 100.1, {}, true, [](t::Frame& f) { f.cls = nullptr; }},
        {"no confidence plane", U::BAD_FRAME, 100.1, {}, true, [](t::Frame& f) { f.class_conf = nullptr; }},
        {"no band plane", U::BAD_FRAME, 100.1, {}, true, [](t::Frame& f) { f.height_band = nullptr; }},
        {"no cells", U::BAD_FRAME, 100.1, {}, true, [](t::Frame& f) { f.width = 0; }},
        {"too many cells", U::BAD_FRAME, 100.1, {}, true, [](t::Frame& f) { f.height = 1u << 31; }},
        {"NaN resolution", U::BAD_FRAME, 100.1, {}, true, [](t::Frame& f) { f.res = NaN; }},
        {"resolution 0", U::BAD_FRAME, 100.1, {}, true, [](t::Frame& f) { f.res = 0; }},
        {"infinite resolution", U::BAD_FRAME, 100.1, {}, true, [](t::Frame& f) { f.res = Inf; }},
        {"NaN origin", U::BAD_FRAME, 100.1, {}, true, [](t::Frame& f) { f.oy = NaN; }},
        {"an origin 1e30 m away", U::BAD_FRAME, 100.1, {}, true, [](t::Frame& f) { f.ox = 1e30; }},
    };
    t::Memory m(kRig);
    CHECK(m.update(floor.frame(), {}, 100) == U::ACCEPTED);
    const Snap before(m);
    uint64_t bad = 0;
    for (const auto& k : cases) {
        t::Frame f = wall.frame();
        k.f(f);
        const U got = m.update(f, k.p, k.t, k.mono);
        CHECKF(got == k.want, "%s: %s", k.what, t::to_string(got));
        CHECKF(Snap(m) == before, "%s changed the memory", k.what);
        ++bad;
    }
    uint64_t counted = 0;
    for (int u = 1; u < t::kUpdateResults; ++u) counted += m.count(U(u));
    CHECK(counted == bad && m.count(U::POSE_JUMP) == 2 && m.count(U::ACCEPTED) == 1);
    CHECK(m.update(wall.frame(), {0.2, 0, 0.1}, 100.1) == U::ACCEPTED);     // and it goes on
    // a pause that is real is announced, for one frame
    m.resume();
    CHECK(m.update(floor.frame(), {NaN, 0, 0}, 107) == U::BAD_POSE);        // whatever becomes of it
    CHECK(m.update(floor.frame(), {}, 107) == U::STAMP_JUMP);
    m.resume();
    CHECK(m.update(floor.frame(), {}, 107) == U::ACCEPTED && m.update(floor.frame(), {}, 112) == U::STAMP_JUMP);
    CHECK(m.update(floor.frame(), {}, 107.1) == U::ACCEPTED);               // and a wrong stamp locks nothing
    // the first frame has nothing to jump from, but must be sound
    t::Memory n(kRig);
    CHECK(n.update(floor.frame(), {NaN, 0, 0}, 0) == U::BAD_POSE && !n.started());
    CHECK(n.update(floor.frame(), {500, -900, 40}, -5) == U::ACCEPTED);
}

void reset_starts_over() {
    const Scene floor = Scene().put(1.05, 0.25);
    t::Memory m(kRig);
    m.update(floor.frame(), {}, 100);
    CHECK(m.update(Scene().frame(), {5, 0, 0}, 100.1) == U::POSE_JUMP);
    CHECK(m.publish({5, 0, 0}).observed[idx(-3.95, 0.25)] == 255);          // nor can the old map be read there
    m.reset();
    CHECK(!m.started() && m.publish({}).observed[A] == 255 && m.odometer() == 0);
    t::Frame f = floor.frame(); f.stream = 3;
    CHECK(m.update(f, {5, 0, 0}, 1, false) == U::ACCEPTED);                 // an earlier epoch, another source and place
    const auto o = m.publish({5, 0, 0});
    CHECK(o.observed[A] == 0 && std::count(o.observed.begin(), o.observed.end(), 0) == 1);
    CHECK(o.observed[idx(-3.95, 0.25)] == 255);
}

// The first pose was wrong, or the chair was relocalised: three refused poses that agree say so, one never does.
void relocated() {
    const Scene floor = Scene().put(1.05, 0.25);
    t::Memory m(kRig);
    m.update(floor.frame(), {}, 0);
    for (int k = 1; k <= 20; ++k) {                 // every second pose wild: the good ones go on
        CHECK(m.update(floor.frame(), {500.0 + 100 * k, 0, 0}, 0.1 * k - 0.05) == U::POSE_JUMP && !m.relocated());
        CHECK(m.update(floor.frame(), {}, 0.1 * k) == U::ACCEPTED);
    }
    for (int k = 1; k <= 9; ++k) CHECK(m.update(floor.frame(), {100.0 * k, 0, 0}, 2 + 0.1 * k) == U::POSE_JUMP && !m.relocated());
    const t::Pose there{-40, 7, 1};
    for (int k = 1; k <= 6; ++k) {                  // the same wild pose, two of three: not in a row
        const bool good = k % 3 == 0;
        CHECK(m.update(floor.frame(), good ? t::Pose{} : there, 2.9 + 0.01 * k) == (good ? U::ACCEPTED : U::POSE_JUMP) && !m.relocated());
    }
    for (int k = 1; k <= 3; ++k) { CHECK(!m.relocated()); CHECK(m.update(floor.frame(), there, 3 + 0.1 * k) == U::POSE_JUMP); }
    CHECK(m.relocated());
    // another refusal between them breaks the run
    CHECK(m.update(floor.frame(), {NaN, 0, 0}, 3.31) == U::BAD_POSE && !m.relocated());
    for (int k = 1; k <= 4; ++k) {
        CHECK(m.update(floor.frame(), there, 3.3 + 0.1 * k) == U::POSE_JUMP);
        CHECK(!m.relocated());
        CHECK(m.update(floor.frame(), {NaN, 0, 0}, 3.35 + 0.1 * k) == U::BAD_POSE);
    }
    for (int k = 1; k <= 3; ++k) m.update(floor.frame(), there, 4 + 0.1 * k);
    CHECK(m.relocated());
    m.reset();
    CHECK(!m.relocated() && m.update(floor.frame(), there, 3.3) == U::ACCEPTED);
}

void publish_is_guarded() {
    t::Memory m(kRig);
    CHECK(m.publish({}).observed[A] == 255);        // before any frame
    m.update(Scene().put(1.05, 0.25).frame(), {}, 0);
    for (const t::Pose& p : {t::Pose{NaN, 0, 0}, {0, 0, Inf}, {1e25, 0, 0}, {0, 0, 1e20}, {3, 0, 0}, {0, 0, 2}}) {
        const auto o = m.publish(p);
        CHECK(std::count(o.observed.begin(), o.observed.end(), 255) == N * N);
    }
    CHECK(m.publish({}, NaN, -4).size == N && m.publish({}, 1e30, 10).size == 10 && m.publish({}, 1e-30, 4).size == 4);
    for (t::Params p : {[] { t::Params q; q.res = 0; return q; }(), [] { t::Params q; q.size = 0; return q; }(),
                        [] { t::Params q; q.res = NaN; return q; }(), [] { t::Params q; q.size = 1 << 30; return q; }(),
                        [] { t::Params q; q.guard = -1; return q; }(), [] { t::Params q; q.cadence.period_s = 3; return q; }(),
                        [] { t::Params q; q.cadence.period_s = 0.001; return q; }(), [] { t::Params q; q.cadence.period_s = NaN; return q; }()}) {
        bool threw = false;
        try { t::Memory bad(kRig, p); } catch (const std::invalid_argument&) { threw = true; }
        CHECK(threw);
    }
}

// Every byte value in every plane, odd grids, wild poses and stamps, planes allocated to the exact size.
void random_frames() {
    std::mt19937 g(20261229);
    auto pick = [&](int n) { return int(g() % uint32_t(n)); };
    const double odd[] = {NaN, Inf, -Inf, 1e300, -1e300, 0, -0.1, 1e-300};
    uint64_t taken = 0, refused = 0;
    t::Params small; small.size = 40;
    for (int run = 0; run < 12; ++run) {
        t::Memory m(kRig, small);
        t::Pose p; double time = 0;
        for (int k = 0; k < 40; ++k) {
            const uint32_t w = 1 + uint32_t(pick(48)), h = 1 + uint32_t(pick(48)); const size_t n = size_t(w) * h;
            std::vector<std::vector<uint8_t>> b(8, std::vector<uint8_t>(n));
            std::vector<int16_t> e(n); std::vector<int8_t> st(n);
            const bool tame = pick(2);
            for (auto& v : b) for (auto& x : v) x = uint8_t(g());
            for (size_t i = 0; i < n; ++i) { if (pick(3)) b[0][i] = 0; if (tame) b[1][i] %= 16; e[i] = int16_t(tame ? pick(60) - 30 : int(g())); st[i] = int8_t(g()); }
            t::Frame f; f.width = w; f.height = h; f.res = pick(8) ? 0.1 : 0.4; f.ox = -0.05 * w; f.oy = -0.05 * h;
            f.observed = b[0].data(); f.cls = b[1].data(); f.class_conf = b[2].data(); f.height_band = b[3].data();
            if (pick(5)) f.elevation = e.data();
            if (pick(5)) f.points = b[4].data();
            if (pick(5)) f.sigma_z = b[5].data();
            if (pick(5)) f.cams = b[6].data();
            if (pick(5)) f.elevation_conf = b[7].data();
            if (pick(5)) f.step = st.data();
            p.x += 0.01 * (pick(41) - 20); p.y += 0.01 * (pick(41) - 20); p.yaw += 0.01 * (pick(41) - 20);
            if (pick(10)) time += 0.1; else { time += 8.0; m.resume(); }
            t::Pose q = p; double at = time;
            switch (pick(12)) {
                case 0: q.x = odd[pick(8)]; break;
                case 1: q.yaw = odd[pick(8)]; break;
                case 2: at = odd[pick(8)]; break;
                case 3: f.res = odd[pick(8)]; break;
                case 4: f.ox = odd[pick(8)]; break;
                case 5: f.width = 0; break;
                case 6: f.cls = nullptr; break;
                default: break;
            }
            const U u = m.update(f, q, at);
            (u == U::ACCEPTED ? taken : refused)++;
            const auto o = m.publish(q, 0, 0, at);
            (void)m.objects(1);
            bool sound = true;
            for (size_t i = 0; i < o.cls.size(); ++i) {
                const bool never = o.observed[i] == 255;
                sound &= o.cls[i] <= 13 && !(never && (o.cls[i] || o.class_conf[i] || o.height_band[i] || o.elevation[i] != NOEL || o.age[i] != 255));
                sound &= (o.observed[i] == 254) == (!never && o.age[i] == 255);   // inferred is told from observed
                sound &= never || o.elevation[i] != NOEL || o.elevation_conf[i] == 0;
                sound &= never || o.cls[i] != 0 || o.class_conf[i] == 0;
                sound &= never || o.height_band[i] != 0;
                sound &= o.cls[i] != 0 || (o.elevation[i] == NOEL && o.elevation_conf[i] == 0 && o.step[i] == -128 && o.sigma[i] == 255);
            }
            CHECKF(sound, "run %d frame %d", run, k);
            if (u == U::ACCEPTED) {                 // nothing directly bad comes out as floor in its own frame
                p = q; int lost = 0;
                for (uint32_t iy = 0; iy < h; ++iy)
                    for (uint32_t ix = 0; ix < w; ++ix) {
                        const size_t i = size_t(iy) * w + ix;
                        if (b[0][i]) continue;                  // with or without a direct point
                        const uint8_t cl = b[1][i];
                        if (!(cl > 4 || cl == 2 || cl == 3 || cl == 0 || (b[3][i] & 6) || b[2][i] == 0)) continue;
                        const double bx = f.ox + ix * f.res, by = f.oy + iy * f.res;
                        const double fx = std::floor((bx - o.origin) / o.res + 0.5), fy = std::floor((by - o.origin) / o.res + 0.5);
                        if (fx < 0 || fy < 0 || fx >= o.size || fy >= o.size) continue;
                        // the window rolls in whole cells: its rim may lie outside the memory
                        if (fx < 9 || fy < 9 || fx >= o.size - 9 || fy >= o.size - 9) continue;
                        lost += plain_floor(o, size_t(fy) * size_t(o.size) + size_t(fx));
                    }
                CHECKF(lost == 0, "run %d frame %d: %d", run, k, lost);
            }
        }
    }
    std::printf("random frames: %llu taken, %llu refused\n", (unsigned long long)taken, (unsigned long long)refused);
    CHECK(taken > 200 && refused > 50);
}

}  // namespace

int main() {
    refuses();
    reset_starts_over();
    relocated();
    publish_is_guarded();
    random_frames();
    return finish("spr_terrain_admission_test");
}
