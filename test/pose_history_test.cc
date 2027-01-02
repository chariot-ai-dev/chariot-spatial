// A known motion in, past poses out within 1 cm and 2 mrad (step S2 of the plan); and everything that must be "not known".
#include <cmath>
#include <cstdio>
#include <limits>

#include "ground/pose_history.hh"

using chair::PoseAt;
using ground::PoseHistory;
using A = PoseHistory::Added;
static int bad = 0;
#define CHECK(c) do { if (!(c)) { ++bad; std::printf("%d: %s\n", __LINE__, #c); } } while (0)
constexpr uint64_t ms = 1000000, T0 = 1000000 * ms;

// speed and turn rate that change all the time, integrated finely
struct Drive {
    double x = 0, y = 0, h = 3.0, t = 0;
    double v() const { return 0.9 + 0.6 * std::sin(0.8 * t); }
    double w() const { return 1.0 * std::sin(0.9 * t + 0.5); }
    void to(double end) { while (t < end - 1e-9) { const double d = std::fmin(1e-4, end - t); x += v() * std::cos(h) * d; y += v() * std::sin(h) * d; h += w() * d; t += d; } }
    PoseAt pose(uint32_t epoch = 1) const { PoseAt p; p.t_ns = T0 + uint64_t(std::llround(t * 1e9)); p.epoch = epoch; p.p = {x, y, chair::wrap(h)}; p.v = float(v()); p.w = float(w()); return p; }
};

int main() {
    {   // 25 samples a second; asked at odd times, up to a second back
        PoseHistory h; Drive a; double far = 0, turned = 0, late = 0;
        PoseAt truth[2000]; int n = 0;
        for (int i = 0; i < 1000; ++i) { a.to(i * 0.01 + 0.003); truth[n++] = a.pose(); }
        Drive b; int next = 0;
        for (int i = 0; i < 250; ++i) {
            b.to(i * 0.04); CHECK(h.add(b.pose()) == (i ? A::taken : A::restarted));
            PoseAt q;
            for (; next < n && truth[next].t_ns < b.pose().t_ns; ++next) {}
            for (int k = 1; k <= 100 && next - k >= 0; ++k) {
                if (!h.at(truth[next - k].t_ns, q)) { CHECK(false); continue; }
                far = std::fmax(far, std::hypot(q.p.x - truth[next - k].p.x, q.p.y - truth[next - k].p.y));
                turned = std::fmax(turned, std::fabs(chair::wrap(q.p.heading - truth[next - k].p.heading)));
            }
            for (int k = 0; k < 10 && next + k < n; ++k)
                if (h.at(truth[next + k].t_ns, q)) late = std::fmax(late, std::hypot(q.p.x - truth[next + k].p.x, q.p.y - truth[next + k].p.y));
        }
        std::printf("past: %.2f mm, %.2f mrad; up to 0.1 s ahead: %.1f mm\n", far * 1e3, turned * 1e3, late * 1e3);
        CHECK(far < 0.01); CHECK(turned < 0.002); CHECK(late < 0.01);
    }
    auto at = [](uint64_t t, double x, uint32_t e = 1, float v = 1) { PoseAt p; p.t_ns = T0 + t; p.epoch = e; p.p.x = x; p.v = v; return p; };
    PoseAt q;
    {   // not known
        PoseHistory h; CHECK(!h.at(T0, q)); CHECK(!h.newest(q));
        h.add(at(0, 0)); h.add(at(40 * ms, .04));
        CHECK(!h.at(0, q)); CHECK(!h.at(T0 - 1, q)); CHECK(h.at(T0, q));
        CHECK(h.at(T0 + 240 * ms, q)); CHECK(std::fabs(q.p.x - 0.24) < 1e-6); CHECK(q.sigma_xy > 0.01f);
        CHECK(!h.at(T0 + 241 * ms, q));
        h.add(at(540 * ms, .54)); CHECK(!h.at(T0 + 200 * ms, q)); CHECK(h.at(T0 + 540 * ms, q));      // a gap stays a gap
    }
    {   // refused, and the history is as it was
        PoseHistory h; h.add(at(0, 0)); h.add(at(40 * ms, .04));
        PoseAt n = at(80 * ms, .08); n.t_ns = 0; CHECK(h.add(n) == A::no_time);
        n = at(80 * ms, std::numeric_limits<double>::quiet_NaN()); CHECK(h.add(n) == A::nonsense);
        n = at(80 * ms, .08); n.v = std::numeric_limits<float>::infinity(); CHECK(h.add(n) == A::nonsense);
        n = at(80 * ms, .08); n.w = 50; CHECK(h.add(n) == A::nonsense);
        n = at(80 * ms, .08); n.sigma_xy = -1; CHECK(h.add(n) == A::nonsense);
        CHECK(h.add(at(40 * ms, .04)) == A::old); CHECK(h.add(at(20 * ms, .02)) == A::old);
        CHECK(h.add(at(80 * ms, 3)) == A::jump); CHECK(h.size() == 2);
        CHECK(h.add(at(80 * ms, .08)) == A::taken); CHECK(h.size() == 3);
    }
    {   // another epoch: the past is gone. What keeps contradicting wins after five
        PoseHistory h; h.add(at(0, 0)); h.add(at(40 * ms, .04));
        CHECK(h.add(at(80 * ms, 77, 2)) == A::restarted); CHECK(!h.at(T0 + 40 * ms, q)); CHECK(h.at(T0 + 80 * ms, q) && q.epoch == 2 && q.p.x == 77);
        for (int i = 0; i < 4; ++i) CHECK(h.add(at((120 + 40 * i) * ms, 5, 2)) == A::jump);
        CHECK(h.add(at(280 * ms, 5, 2)) == A::restarted); CHECK(h.size() == 1); CHECK(!h.at(T0 + 80 * ms, q));
    }
    {   // the ring turns over; the turn across pi
        PoseHistory h;
        for (int i = 0; i < 1000; ++i) { PoseAt p = at(uint64_t(i) * 20 * ms, 0, 1, 0); p.p.heading = chair::wrap(3.0 + i * 0.01); p.w = 0.5f; h.add(p); }
        CHECK(h.size() == PoseHistory::kSize); CHECK(h.at(T0 + 999 * 20 * ms - 1000 * ms, q)); CHECK(std::fabs(chair::wrap(q.p.heading - (3.0 + 949 * 0.01))) < 1e-6);
        CHECK(!h.at(T0, q));
    }
    std::printf(bad ? "%d FAILED\n" : "ok\n", bad);
    return bad != 0;
}
