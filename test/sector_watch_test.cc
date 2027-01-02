// What the age of the pictures lets the chair do, per direction of travel; lost cameras too.
#include <cstdio>
#include <limits>

#include "chair/chair.hh"
#include "ground/sector_watch.hh"

using ground::SectorWatch;
using ground::Sight;
static int bad = 0;
#define CHECK(c) do { if (!(c)) { ++bad; std::printf("%d: %s\n", __LINE__, #c); } } while (0)
constexpr uint64_t ms = 1000000, NOW = 100000 * ms;

SectorWatch belt(int fl, int fr, int rl, int rr) {               // ages in ms; negative: never seen
    SectorWatch s; const float d = float(chair::kPi / 180), yaw[4] = {25, -25, 140, -140}; const int age[4] = {fl, fr, rl, rr};
    for (uint32_t i = 0; i < 4; ++i) {
        CHECK(s.expect(i, uint8_t(i), yaw[i] * d, 50 * d));
        meteor::NetView v; v.view = i; v.camera = uint8_t(i); v.t_ns = NOW - uint64_t(age[i]) * ms; if (age[i] >= 0) s.seen(v);
    }
    return s;
}

int main() {
    const Sight fine = Sight::fine, slow = Sight::slow, stop = Sight::stop;
    CHECK(belt(80, 80, 80, 80).motion(NOW, 1, 0) == fine); CHECK(belt(199, 199, 299, 299).motion(NOW, 1, 0) == fine);
    CHECK(belt(210, 80, 80, 80).motion(NOW, 1, 0) == slow); CHECK(belt(80, 80, 310, 80).motion(NOW, 1, 0) == slow);
    CHECK(belt(610, 610, 80, 80).motion(NOW, 1, 0) == stop); CHECK(belt(610, 610, 80, 80).motion(NOW, -0.5f, 0) == slow);
    CHECK(belt(80, 80, 610, 610).motion(NOW, -0.5f, 0) == stop); CHECK(belt(80, 80, 610, 610).motion(NOW, 1, 0) == slow);
    CHECK(belt(80, 80, 250, 250).motion(NOW, -0.5f, 0) == slow);                 // behind is ahead when going back
    // one camera gone: on, but slow; not towards what only it saw
    CHECK(belt(-1, 80, 80, 80).motion(NOW, 1, 0) == slow); CHECK(belt(-1, 80, 80, 80).motion(NOW, 1, 1) == stop); CHECK(belt(-1, 80, 80, 80).motion(NOW, 1, -1) == slow);
    CHECK(belt(80, 80, -1, 80).motion(NOW, -0.5f, 0) == slow);
    CHECK(belt(80, 80, -1, 80).motion(NOW, -0.5f, 1) != stop); CHECK(belt(80, 80, 80, -1).motion(NOW, -0.5f, 1) == stop);     // back and turning left: towards the right
    CHECK(belt(-1, 80, 80, 80).motion(NOW, 0, 1) == stop); CHECK(belt(-1, 80, 80, 80).motion(NOW, 0, -1) == slow);
    SectorWatch s = belt(80, 80, 80, 80); s.lost(0, true); CHECK(s.motion(NOW, 1, 0) == slow); CHECK(!s.ok(0, NOW)); s.lost(1, true); CHECK(s.motion(NOW, 1, 0) == stop);
    s.lost(0, false); s.lost(1, false); CHECK(s.motion(NOW, 1, 0) == fine);
    // never a friendly answer without knowledge
    CHECK(SectorWatch().motion(NOW, 0.5f, 0) == stop); CHECK(belt(-1, -1, -1, -1).motion(NOW, 1, 0) == stop);
    CHECK(belt(80, 80, 80, 80).motion(NOW, std::numeric_limits<float>::quiet_NaN(), 0) == stop); CHECK(belt(80, 80, 80, 80).motion(0, 1, 0) == stop);
    CHECK(belt(80, 80, 80, 80).motion(NOW - 500 * ms, 1, 0) == stop);            // pictures from the future
    CHECK(belt(-1, -1, -1, -1).motion(NOW, 0, 0) == fine);
    SectorWatch x; CHECK(!x.expect(0, 4, 0, 1)); CHECK(!x.expect(0, 0, std::numeric_limits<float>::quiet_NaN(), 1)); CHECK(x.expect(0, 0, 0, 1)); CHECK(!x.expect(0, 1, 0, 1)); CHECK(!x.ok(3, NOW));
    std::printf(bad ? "%d FAILED\n" : "ok\n", bad);
    return bad != 0;
}
