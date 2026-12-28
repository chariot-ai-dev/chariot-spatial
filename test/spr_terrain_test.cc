// spr_terrain_test — the terrain memory on synthetic frames (the numpy reference's tests/test_terrain.py cases; the
// replays' cell-for-cell parity is percept tools/terrain_parity.py): a real kerb, a floor sinking with range is none,
// a remembered elevation keeps its mean while driving, a walker leaves no trail.
#include "terrain/spr_terrain.hh"

#include <cmath>
#include <cstdio>
#include <functional>
#include <vector>

namespace t = ::ara::spr::terrain;

namespace {
int fails = 0;
#define CHECK(c) do { if (!(c)) { std::fprintf(stderr, "FAIL %s:%d %s\n", __FILE__, __LINE__, #c); ++fails; } } while (0)

constexpr int N = 160;
constexpr double RES = 0.10, O = -0.5 * N * RES + 0.5 * RES;

struct F {
    std::vector<uint8_t> obs, cls, conf, band, pts, sz, cams;
    std::vector<int16_t> elev;
    t::Frame f;
};

F frame(std::function<double(double, double)> e, std::function<int(double, double)> c = nullptr,
        std::function<int(double, double)> b = nullptr, bool seen_any = true) {
    F r;
    const size_t M = size_t(N) * N;
    r.obs.assign(M, 255); r.cls.assign(M, 0); r.conf.assign(M, 0); r.band.assign(M, 0); r.pts.assign(M, 0);
    r.sz.assign(M, 255); r.cams.assign(M, 0); r.elev.assign(M, -32768);
    for (int iy = 0; iy < N; ++iy)
        for (int ix = 0; ix < N; ++ix) {
            const double x = O + ix * RES, y = O + iy * RES;
            if (!seen_any || !(x > 0.6 && x < 4.0 && std::fabs(y) < 1.5)) continue;
            const size_t i = size_t(iy) * N + ix;
            r.obs[i] = 0; r.cls[i] = uint8_t(c ? c(x, y) : 1); r.conf[i] = 230; r.band[i] = uint8_t(b ? b(x, y) : 1);
            r.elev[i] = int16_t(std::lround(e(x, y) * 100)); r.pts[i] = 3; r.sz[i] = 3; r.cams[i] = y > 0 ? 1 : 2;
        }
    r.f.width = r.f.height = N; r.f.res = RES; r.f.ox = r.f.oy = O;
    r.f.observed = r.obs.data(); r.f.cls = r.cls.data(); r.f.class_conf = r.conf.data(); r.f.height_band = r.band.data();
    r.f.elevation = r.elev.data(); r.f.points = r.pts.data(); r.f.sigma_z = r.sz.data(); r.f.cams = r.cams.data();
    return r;
}

size_t cell(double x, double y) { return size_t(std::lround((y - O) / RES)) * N + size_t(std::lround((x - O) / RES)); }

t::Out run(t::Memory& m, const F& f, int frames = 8) {
    for (int i = 0; i < frames; ++i) m.update(f.f, {0, 0, 0}, 0.2 * i);
    return m.publish({0, 0, 0});
}
}  // namespace

int main() {
    {   // a real kerb is a kerb
        t::Memory m;
        const auto o = run(m, frame([](double x, double) { return x > 2.0 ? 0.15 : 0.0; }));
        int k = 0;
        for (auto c : o.cls) k += c == 2;
        CHECK(k >= 10);
        CHECK(o.cls[cell(2.0, 0)] == 2 || o.cls[cell(2.1, 0)] == 2);
        CHECK(o.cls[cell(1.2, 0)] == 1 && o.cls[cell(3.0, 0)] == 1);
    }
    {   // the teacher's open-ground bias: a floor sinking with range is no kerb
        t::Memory m;
        const auto o = run(m, frame([](double x, double) { return x > 1.0 ? -0.4 * (x - 1.0) : 0.0; }));
        int k = 0;
        for (auto c : o.cls) k += c == 2;
        CHECK(k == 0);
    }
    {   // a remembered elevation keeps its mean while driving (the reference's b9f4688 fix)
        t::Memory m;
        const F f = frame([](double, double) { return 0.12; });
        for (int i = 0; i < 5; ++i) m.update(f.f, {0, 0, 0}, 0.2 * i);
        const F empty = frame([](double, double) { return 0.0; }, nullptr, nullptr, false);
        for (int k = 1; k <= 8; ++k) m.update(empty.f, {0.25 * k, 0, 0}, 1.0 + 0.2 * k);
        const auto F_ = m.fused();
        int n = 0, bad = 0;
        for (double e : F_.elev) if (std::isfinite(e)) { ++n; bad += std::fabs(e - 0.12) > 1e-9; }
        CHECK(n > 0 && bad == 0);
    }
    {   // a walker leaves no trail
        t::Memory m;
        for (int i = 0; i < 10; ++i) {
            const double wx = 1.5 + 0.13 * i;
            const F f = frame([](double, double) { return 0.0; },
                              [wx](double x, double y) { return std::hypot(x - wx, y) < 0.25 ? 9 : 1; },
                              [wx](double x, double y) { return std::hypot(x - wx, y) < 0.25 ? 6 : 1; });
            m.update(f.f, {0, 0, 0}, 0.1 * i);
        }
        const F f = frame([](double, double) { return 0.0; });
        for (int i = 10; i < 22; ++i) m.update(f.f, {0, 0, 0}, 0.1 * i);
        const auto o = m.publish({0, 0, 0});
        int movers = 0, persons = 0;
        for (size_t i = 0; i < o.cls.size(); ++i) { movers += (o.height_band[i] & 6) != 0; persons += o.cls[i] == 9; }
        CHECK(movers == 0 && persons == 0);
    }
    std::printf(fails ? "spr_terrain_test: %d FAILED\n" : "spr_terrain_test: all passed\n", fails);
    return fails ? 1 : 0;
}
