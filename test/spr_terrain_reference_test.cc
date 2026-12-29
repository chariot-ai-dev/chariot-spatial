// spr_terrain_reference_test — where no rule of terrain/README.md acts, the memory is still the reference (HAND-OWNED).
// The oracle is the frozen port, test/reference/terrain_reference.cc. Compared in the raw state and in what is published.
// Tolerance 1e-12 relative: the kernel now visits its offsets nearest first, so sums are taken in another order.
#include "test/reference/terrain_reference.hh"
#include "test/terrain_fixture.hh"

#include <algorithm>
#include <random>
#include <set>
#include <string>

using namespace terrain_fixture;
namespace ref = ::ara::spr::terrain_reference;

namespace {

struct Both {
    t::Memory a{kRig, [] { t::Params p; p.guard = 0; p.mover_expire_s = p.expire_s = p.expire_m = 1e9; return p; }()};   // D4 off
    ref::Memory b{[] { std::vector<ref::Cam> r; for (auto& c : kRig) r.push_back({c.x, c.y, c.z, c.yaw_deg, c.pitch_deg}); return r; }()};
    void update(const Scene& s, const t::Pose& p, double time, bool mono = true) {
        CHECK(a.update(s.frame(), p, time, mono) == t::Update::ACCEPTED);
        b.update(s.as<ref::Frame>(), {p.x, p.y, p.yaw}, time, mono);
    }
    // the largest relative difference of a state array
    double off(const std::string& name) const {
        const std::vector<double>*u = nullptr, *v = nullptr;
        for (auto& [n, x] : a.state()) if (n == name) u = x;
        for (auto& [n, x] : b.state()) if (n == name) v = x;
        double d = 0;
        for (size_t i = 0; i < u->size(); ++i)
            if ((*u)[i] != (*v)[i]) d = std::max(d, std::fabs((*u)[i] - (*v)[i]) / std::max(1.0, std::fabs((*v)[i])));
        return d;
    }
    void same(std::initializer_list<const char*> names, const char* what) const {
        for (auto* n : names) CHECKF(off(n) < 1e-12, "%s: %s differs by %g", what, n, off(n));
    }
};

// Driving and turning through walls, people, kerb labels, overhangs, splat cells and unknown cells; gentle heights. The
// weights, class votes, heights and times are the reference's in every cell; only the occupancy (L, Lm, and
// t_mover, the time of a mover hit) follows D3.
void everything_but_the_caps() {
    for (bool mono : {true, false}) {
        std::mt19937 g(11);
        Both m;
        t::Pose p;
        for (int k = 0; k < 60; ++k) {
            const Scene s = Scene().fill([&](double x, double y, Obs& o) {
                if (std::hypot(x, y) < 0.6 || std::hypot(x, y) > 5 || g() % 4 == 0) return false;
                const int cam = x > 0 ? (y > 0 ? 1 : 2) : (y > 0 ? 4 : 8);
                const int what = int(g() % 40);
                o.elev = int(g() % 3); o.sigma = 3 + int(g() % 5); o.conf = 100 + int(g() % 156); o.points = int(g() % 4);
                if (what < 6) { const int cls[] = {5, 9, 2, 3, 13, 0}; o.cls = cls[what]; o.band = what == 2 || what == 3 ? 1 : 2 + int(g() % 14); }
                o.cam = g() % 5 ? cam : 0;
                return true;
            });
            p.x += 0.08; p.y += 0.02; p.yaw += 0.05;
            m.update(s, p, 0.1 * k, mono);
        }
        m.same({"w", "alpha", "prec", "pm", "t_seen", "d_seen"}, mono ? "mono" : "truth");
        CHECK(m.off("L") > 0);                      // the caps do act here
    }
}

// One point a frame along a camera's own row: a cell meets one ray and one hit, so no cap acts. All the state.
void occupancy_without_the_caps() {
    for (int cls : {1, 5, 9}) {
        Both m;
        for (int k = 0; k < 40; ++k) {
            Obs o = cls == 1 ? Obs{} : hazard(cls);
            o.cam = 1; o.elev = NOEL;
            m.update(Scene().put(1.05 + 0.1 * (k % 25), 0.25, o), {}, 0.1 * k);
        }
        m.same({"L", "Lm", "w", "alpha"}, "one ray");
    }
}

// Floor seen directly everywhere, a few hills: the published grid is the reference's, cell for cell. bias: a chair at
// rest gets the same bias every frame, so forgetting it changes nothing.
void the_published_floor() {
    Both m;
    const Scene s = Scene().fill([](double x, double y, Obs& o) {
        o.elev = int(std::lround(4 * std::sin(x) + 3 * std::cos(y)));
        return std::hypot(x, y) < 6;
    });
    for (int k = 0; k < 12; ++k) m.update(s, {}, 0.1 * k);
    const auto a = m.a.publish({});
    const auto b = m.b.publish({});
    int n = 0, sigma = 0, elev = 0, step = 0, inferred = 0;
    for (size_t i = 0; i < a.cls.size(); ++i) {
        CHECK((a.observed[i] == 255) == (b.observed[i] == 255));
        if (s.obs[i]) { inferred += a.observed[i] == t::kInferred; CHECK(a.cls[i] == 0); continue; }      // D2
        CHECK(a.cls[i] == b.cls[i] && a.class_conf[i] == b.class_conf[i] && a.height_band[i] == b.height_band[i]);
        ++n;
        CHECK(a.observed[i] == 0 && a.age[i] == b.age[i]);
        sigma += a.sigma[i] != b.sigma[i]; elev += a.elevation[i] != b.elevation[i];
        step += a.step[i] != b.step[i] && std::abs(a.step[i]) < std::abs(b.step[i]);    // the raw step may be larger
    }
    CHECKF(n > 10000 && inferred > 100 && !sigma && !elev && !step, "%d cells: sigma %d elevation %d step %d", n, sigma, elev, step);
}

}  // namespace

int main() {
    everything_but_the_caps();
    occupancy_without_the_caps();
    the_published_floor();
    return finish("spr_terrain_reference_test");
}
