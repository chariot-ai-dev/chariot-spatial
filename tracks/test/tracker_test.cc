// What the tracker must and must not do, case by case: two persons side by side, missing distances, late and repeated
// views, a view that is broken, a new odometry frame, silence, hidden and gone, too many, times to come.
#include <algorithm>
#include <chrono>
#include <limits>
#include <memory>

#include "tracks/tracker.hh"
#include "world.hh"
using namespace world;
using chair::Cls;
using tracks::Tracker;

constexpr uint64_t T0 = 5000000000ull, kMs = 1000000ull;

struct Rig {                                          // a chair that stands at the origin, or moves as told
    std::vector<View> v; ground::PoseHistory h; std::unique_ptr<Tracker> k = std::make_unique<Tracker>(params());
    std::mt19937 g{1}; Noise q{0.0, false, 0.0, 0.0, 0.4}; meteor::NetView n[4]; uint64_t t = T0; uint32_t epoch = 1;
    Rig() { for (int c = 0; c < 4; ++c) v.emplace_back(c); }
    void poses(uint64_t to) { chair::PoseAt p, l; if (h.newest(l) && l.t_ns >= to && l.epoch == epoch) return; p.epoch = epoch; p.t_ns = to; h.add(p); }
    void draw(const std::vector<Body>& b) { for (int c = 0; c < 4; ++c) { v[size_t(c)].draw(t, {}, b, q, g); n[c] = v[size_t(c)].n; } }
    void look(const std::vector<Body>& b) { poses(t); draw(b); k->look(n, 4, h); }
    void looks(const std::vector<Body>& b, int m) { for (int i = 0; i < m; ++i) { look(b); t += 66 * kMs; } }
    chair::Tracks now() { return k->at(t); }
};

int main() {
    {   // one person: two looks, then it is told; kind, place, no speed
        Rig r; r.looks({{2.5, 0.3}}, 1);
        CHECK(r.now().t_ns == r.t && r.now().n == 0);
        r.looks({{2.5, 0.3}}, 14);
        const auto s = r.now(); CHECK(s.n == 1);
        CHECK(s.t[0].kind == chair::TrackKind::person && std::hypot(s.t[0].x - 2.5, s.t[0].y - 0.3) < 0.12 && std::hypot(s.t[0].vx, s.t[0].vy) < 0.05);
        CHECK(s.t[0].seen_ns == r.t - 66 * kMs && s.t[0].looks == 15 && s.epoch == 1);
        CHECK(s.t[0].p_xx > 0 && s.t[0].p_yy > 0 && s.t[0].p_xx * s.t[0].p_yy > s.t[0].p_xy * s.t[0].p_xy);
        const auto l = r.k->at(r.t + 400 * kMs); CHECK(l.n == 1 && l.t[0].p_xx + l.t[0].p_yy > s.t[0].p_xx + s.t[0].p_yy);      // less sure later
        // nothing in the past or the far future; 0 is no time
        CHECK(r.k->at(0).t_ns == 0 && r.k->at(r.t + 700 * kMs).t_ns == 0 && r.k->at(r.t - 900 * kMs).t_ns == 0 && r.k->at(~0ull).t_ns == 0);
    }
    {   // two side by side, shoulder to shoulder, and two one behind the other
        for (double d : {1.5, 2.5, 3.5}) {
            Rig r; r.looks({{d + 0.4, 0.27}, {d + 0.4, -0.27}}, 12);
            const auto s = r.now(); CHECK(s.n == 2);
            if (s.n == 2) CHECK(std::fabs(std::fabs(s.t[0].y - s.t[1].y) - 0.54) < 0.2);
        }
        Rig r; r.looks({{2.0, 0.2}, {3.6, -0.35}}, 12); CHECK(r.now().n == 2);
    }
    {   // a walker: its speed, and where it will be
        Rig r; Body b{4, -2, -0.3, 1.0};
        for (int i = 0; i < 25; ++i) { r.look({b}); r.t += 66 * kMs; b.x += b.vx * 0.066; b.y += b.vy * 0.066; }
        const auto s = r.k->at(r.t + 200 * kMs); CHECK(s.n == 1);
        CHECK(std::hypot(s.t[0].vx + 0.3, s.t[0].vy - 1.0) < 0.3 && std::hypot(s.t[0].x - b.x + 0.06, s.t[0].y - b.y - 0.2) < 0.25);
        double m[4]; CHECK(r.k->modes(s.t[0].id, m)); CHECK(std::fabs(m[0] + m[1] + m[2] + m[3] - 1) < 1e-9 && m[0] > 0.5); CHECK(!r.k->modes(999, m));
    }
    {   // views in the wrong order give the same as in the right one
        Rig a, b; Body p{4, -2, -0.3, 1.0};
        std::vector<Rig*> both{&a, &b};
        std::vector<std::vector<View>> kept;
        for (int i = 0; i < 24; ++i) {
            a.look({p}); kept.emplace_back(); for (int c = 0; c < 4; ++c) { kept.back().emplace_back(c); View& w = kept.back().back(); w.cls = a.v[size_t(c)].cls; w.conf = a.v[size_t(c)].conf; w.dist = a.v[size_t(c)].dist; w.n.t_ns = a.t; w.n.cls = w.cls.data(); w.n.cls_conf = w.n.dist_conf = w.conf.data(); w.n.dist_m = w.dist.data(); }
            a.t += 66 * kMs; p.x += p.vx * 0.066; p.y += p.vy * 0.066;
        }
        auto give = [&](size_t i) { meteor::NetView n[4]; for (int c = 0; c < 4; ++c) n[c] = kept[i][size_t(c)].n; b.poses(n[0].t_ns); b.k->look(n, 4, b.h); };
        for (size_t i = 0; i < 12; ++i) give(i);
        for (size_t i = 12; i + 1 < 24; i += 2) { give(i + 1); give(i); }      // each pair exchanged
        const auto s = a.k->at(a.t), q = b.k->at(a.t); CHECK(s.n == 1 && q.n == 1);
        CHECK(std::hypot(s.t[0].x - q.t[0].x, s.t[0].y - q.t[0].y) < 0.02 && std::hypot(s.t[0].vx - q.t[0].vx, s.t[0].vy - q.t[0].vy) < 0.05);
        const auto c0 = b.k->counts(); give(20); CHECK(b.k->counts().same_view == c0.same_view + 4);      // once more: no new look
        give(2); CHECK(b.k->counts().too_late >= c0.too_late + 1);      // older than what is kept
        CHECK(std::fabs(b.k->at(a.t).t[0].x - q.t[0].x) < 1e-6);
    }
    {   // no distance at all, and something before the feet: not placed by a guess, but told apart
        Rig r;
        for (int i = 0; i < 5; ++i) {
            r.poses(r.t); r.draw({{2.4, 0.3}});
            for (View& w : r.v) { std::fill(w.dist.begin(), w.dist.end(), 0.0f); for (size_t j = 48 * 18; j < w.cls.size(); ++j) w.cls[j] = 8; }
            r.k->look(r.n, 4, r.h); r.t += 66 * kMs;
        }
        tracks::Unplaced u[4]; const int m = r.k->unplaced(u, 4);
        CHECK(r.now().n == 0 && m >= 1); if (m) CHECK(u[0].nearer_than == 0 && std::fabs(u[0].bearing) < 0.3);
    }
    {   // very near, where the network reads far too much (invented): a person who comes close beside the chair stays and is not pushed away
        Rig r; Body b{2.2, 1.0}; uint32_t id = 0; double worst = 0;
        for (int i = 0; i < 110; ++i) {
            r.poses(r.t); r.draw({b});
            for (View& w : r.v) for (size_t j = 0; j < w.cls.size(); ++j) if (w.cls[j] == 9 && w.dist[j] < 0.6f) w.dist[j] *= 2.5f;
            r.k->look(r.n, 4, r.h); const auto s = r.now();
            if (i == 20 && s.n) id = s.t[0].id;
            if (i >= 20) { CHECK(s.n == 1); if (s.n == 1) { CHECK(s.t[0].id == id); const double e = std::hypot(s.t[0].x - b.x, s.t[0].y - b.y); worst = std::max(worst, e); CHECK(e < 3 * std::sqrt(s.t[0].p_xx + s.t[0].p_yy)); } }
            r.t += 66 * kMs;
            if (b.x > 0.85) { b.x -= 0.6 * 0.066; b.y -= 0.12 * 0.066; }      // to half a metre from the left front lens, and stands
        }
        std::printf("to half a metre from the lens: never off by more than %.2f m\n", worst); CHECK(worst < 0.3);
        // and one who is there at the first look
        Rig q; for (int i = 0; i < 10; ++i) { q.poses(q.t); q.draw({b}); for (View& w : q.v) for (size_t j = 0; j < w.cls.size(); ++j) if (w.cls[j] == 9) w.dist[j] *= 2.5f; q.k->look(q.n, 4, q.h); q.t += 66 * kMs; }
        const auto s = q.now(); CHECK(s.n == 1); if (s.n) CHECK(std::hypot(s.t[0].x - b.x, s.t[0].y - b.y) < 0.3);
    }
    {   // marked as running off the lower rim: the rim bounds it and not the distance, also where the lowest rows read as a thing
        Rig r; const Body b{1.1, 0.3}; r.poses(r.t); r.draw({b});
        View& w = r.v[0]; std::vector<uint8_t> mark = w.conf; int low = 0;
        for (size_t j = 0; j < w.cls.size(); ++j) if (w.cls[j] == 9) { mark[j] = tracks::kRunsOff; w.dist[j] = 2.5f; low = std::max(low, int(j / 48)); }
        for (size_t j = 0; j < w.cls.size(); ++j) if (w.cls[j] == 9 && int(j / 48) >= low - 1) w.cls[j] = 8;
        r.n[0].dist_conf = mark.data();
        tracks::Detection d[4]; CHECK(tracks::group(r.n[0], {}, d, 4) == 1);
        CHECK(d[0].cut_bottom && d[0].dist == 0 && d[0].foot == 0 && !d[0].far && d[0].nearer_than > 0 && d[0].nearer_than < 1.0);
    }
    {   // the rule for the near ones must not hold on to somebody who leaves
        Rig r; Body b{0.95, 0.6}; double worst = 0; uint32_t id = 0; int doubled = 0;
        for (int i = 0; i < 70; ++i) {
            r.look({b}); const auto s = r.now(); r.t += 66 * kMs;
            if (i < 15) continue;
            if (i == 15) { CHECK(s.n == 1); id = s.t[0].id; }
            bool there = false;
            for (int k = 0; k < int(s.n); ++k) if (s.t[k].id == id) { there = true; worst = std::max(worst, std::hypot(s.t[k].x - b.x, s.t[k].y - b.y)); }
            CHECK(there); doubled += s.n > 1; b.x += 0.8 * 0.066;
        }
        std::printf("walks away from beside the chair: never off by more than %.2f m, doubled at a picture's edge in %d of 55\n", worst, doubled); CHECK(worst < 0.5); CHECK(doubled <= 2);
    }
    {   // the network's distance is wrong by the same part in every picture: many looks do not make it sure
        for (double wrong : {0.25, -0.20}) for (bool feet : {true, false}) {
            Rig r; const Body b{1.9, 0.1};
            for (int i = 0; i < 60; ++i) {
                r.poses(r.t); r.draw({b});
                for (View& w : r.v) for (size_t j = 0; j < w.cls.size(); ++j) if (w.cls[j] == 9) { w.dist[j] *= float(1 + wrong); if (!feet && j / 48 > 18) { w.cls[j] = 8; w.dist[j] = 0.6f; } }      // something near hides the legs
                r.k->look(r.n, 4, r.h); r.t += 66 * kMs;
            }
            const auto s = r.now(); CHECK(s.n == 1); if (!s.n) continue;
            const double e = std::hypot(s.t[0].x - b.x, s.t[0].y - b.y), sd = std::sqrt(s.t[0].p_xx);
            std::printf("network's distance %+.0f %%, feet %s: off by %.3f m, one sigma %.3f\n", wrong * 100, feet ? "seen" : "hidden", e, sd);
            CHECK(e < 3 * sd); CHECK(!feet || e < 0.15); CHECK(feet || sd > 0.08);
        }
    }
    {   // one floor cell beside the thing that hides the feet does not make them seen, however poor the network's distance is said to be
        Rig r; r.q.miss = 0; r.poses(r.t); r.draw({{1.9, 0.1}}); View& w = r.v[0]; bool floor = false; int low = 0;
        for (size_t j = 0; j < w.cls.size(); ++j) if (w.cls[j] == 9 && j / 48 > 18) { w.cls[j] = 8; w.dist[j] = 0.6f; }
        for (size_t j = 0; j < w.cls.size(); ++j) if (w.cls[j] == 9) low = int(j / 48);
        for (size_t j = size_t(low) * 48; j < size_t(low + 1) * 48 && !floor; ++j) if (w.cls[j] == 9) { w.cls[j + 48] = 1; w.dist[j + 48] = 2.5f; floor = true; }
        tracks::Detection d[4]; CHECK(floor && tracks::group(r.n[0], {}, d, 4) == 1 && d[0].foot == 0 && d[0].dist > 0);
    }
    {   // a followed person of whom a part, or for a second everything, is read as another thing does not vanish
        Rig r; r.q.miss = 0.05; r.looks({{2.0, 0.3}}, 10); const uint32_t id = r.now().t[0].id;
        for (int i = 0; i < 60; ++i) {
            r.poses(r.t); r.draw({{2.0, 0.3}});
            for (View& w : r.v) for (size_t j = 0; j < w.cls.size(); ++j) if (w.cls[j] == 9 && (i / 15 == 2 || int(j / 48) % 9 == i % 9)) w.cls[j] = i % 2 ? 8 : 13;
            r.k->look(r.n, 4, r.h); r.t += 66 * kMs;
            const auto s = r.now(); CHECK(s.n == 1 && s.t[0].id == id);
        }
    }
    {   // 8 m or farther: neither a track nor somebody who cannot be placed
        Rig r; Body b{10.5, 0}; b.r = b.leg = 0.5; r.looks({b}, 5); tracks::Unplaced u[4]; CHECK(r.now().t_ns && r.now().n == 0 && r.k->unplaced(u, 4) == 0);
        tracks::Detection d[4]; CHECK(tracks::group(r.n[0], {}, d, 4) == 1 && d[0].far);
    }
    {   // hidden: lives on and gets less sure; the place seen empty: gone
        Rig r; r.looks({{4.0, 0.0}}, 15); const float before = r.now().t[0].p_xx;
        Body wall{2.0, 0.0}; wall.r = wall.leg = 0.5; wall.h = 2; wall.cls = 6;
        r.looks({{4.0, 0.0}, wall}, 20); const auto s = r.now(); CHECK(s.n == 1 && s.t[0].p_xx > before && s.t[0].seen_ns < r.t - 1200 * kMs);
        r.looks({}, 6); CHECK(r.now().n == 1); r.looks({}, 8); CHECK(r.now().n == 0);
        // the network says "unknown" there: that is not "nobody"
        Rig q; q.looks({{3.0, 0.0}}, 15);
        for (int i = 0; i < 20; ++i) { q.poses(q.t); q.draw({}); for (View& w : q.v) std::fill(w.cls.begin(), w.cls.end(), uint8_t(0)); q.k->look(q.n, 4, q.h); q.t += 66 * kMs; }
        CHECK(q.now().n == 1);
    }
    {   // broken input is not a look: no answer after a while, never "nobody"
        Rig r; r.looks({{2.5, 0.0}}, 6);
        for (int i = 0; i < 12; ++i) {
            r.poses(r.t); r.draw({});
            r.n[0].t_ns = 0; r.n[1].cam_z = std::numeric_limits<float>::quiet_NaN(); r.n[2].cls = nullptr; r.n[3].w = 4000; r.n[3].h = 4000;
            r.k->look(r.n, 4, r.h); r.t += 66 * kMs;
        }
        CHECK(r.k->counts().bad_view == 48 && r.now().t_ns == 0);
        r.k->look(nullptr, 4, r.h); r.k->look(r.n, 0, r.h); r.k->look(r.n, -3, r.h);
        // distances that are no numbers are no distances
        Rig q; for (int i = 0; i < 6; ++i) { q.poses(q.t); q.draw({{2.5, 0.0}}); for (View& w : q.v) for (size_t j = 0; j < w.dist.size(); j += 2) w.dist[j] = j % 4 ? std::numeric_limits<float>::quiet_NaN() : -3; q.k->look(q.n, 4, q.h); q.t += 66 * kMs; }
        const auto s = q.now(); CHECK(s.n == 1 && std::isfinite(s.t[0].x) && std::hypot(s.t[0].x - 2.5, s.t[0].y) < 0.3);
        // a pose that is not known, a picture from the future
        Rig f; f.poses(T0); f.t = T0 + 900 * kMs; f.draw({{2.5, 0.0}}); f.k->look(f.n, 4, f.h); CHECK(f.k->counts().no_pose == 4 && f.now().t_ns == 0);
    }
    {   // another odometry frame: nothing older is joined with it
        Rig r; r.looks({{2.5, 0.0}}, 10); CHECK(r.now().n == 1); r.epoch = 2; r.looks({{2.5, 0.0}}, 1);
        CHECK(r.now().epoch == 2 && r.now().n == 0 && r.k->counts().resets == 1); r.looks({{2.5, 0.0}}, 2); CHECK(r.now().n == 1);
    }
    {   // a distance measured apart: taken, and refused when it is far off, unknown, too old or nonsense
        Rig r; r.looks({{3.0, 0.0}}, 12); const auto s = r.now(); const uint32_t id = s.t[0].id; const double ox = 0.425, oy = 0.29;
        const double d = std::hypot(3.0 - ox, oy) - Body{}.r + tracks::TrackerParams{}.stereo_body;      // as StereoPair tells it: surface and half a depth
        CHECK(r.k->range(id, r.t - 66 * kMs, ox, oy, d, 0.0004)); CHECK(!r.k->range(id, r.t - 66 * kMs, ox, oy, d + 1.5, 0.0004)); CHECK(!r.k->range(77, r.t - 66 * kMs, ox, oy, d, 0.0004));
        CHECK(!r.k->range(id, r.t - 900 * kMs, ox, oy, d, 0.0004) && !r.k->range(id, r.t - 66 * kMs, ox, oy, NAN, 0.0004) && !r.k->range(id, r.t - 66 * kMs, ox, oy, d, 0));
        CHECK(std::fabs(r.now().t[0].x - 3.0) < 0.06 && r.now().t[0].p_xx < s.t[0].p_xx);
        double x, y, q, w; CHECK(r.k->foot(id, r.t - 66 * kMs, 0.05, x, y, q, w) && std::fabs(q - d) < 0.5);
    }
    {   // a crowd: never more than fit, the nearest stay; the time of one look
        Rig r; std::vector<Body> b;
        for (int i = 0; i < 60; ++i) { const double a = i * 0.45, d = 1.6 + 0.09 * i; b.push_back({0.2 + d * std::cos(a), d * std::sin(a)}); }
        double worst = 0, sum = 0; const int m = 30;
        for (int i = 0; i < m; ++i) {
            r.poses(r.t); r.draw(b); const auto t = std::chrono::steady_clock::now(); r.k->look(r.n, 4, r.h); (void)r.k->at(r.t + 50 * kMs);
            const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t).count(); worst = std::max(worst, ms); sum += ms; r.t += 66 * kMs;
        }
        const auto s = r.now(); CHECK(s.n > 15 && s.n <= 32);
        for (uint32_t i = 1; i < s.n; ++i) CHECK(std::hypot(s.t[i].x, s.t[i].y) > std::hypot(s.t[i - 1].x, s.t[i - 1].y) - 0.3);
        std::printf("crowd of 60: %u tracks, %.2f ms a call in the mean, %.2f at most\n", s.n, sum / m, worst);
        Rig q; sum = 0; for (int i = 0; i < m; ++i) { q.poses(q.t); q.draw({{2, 0.5}, {3, -1}, {-2, 0.4}}); const auto t = std::chrono::steady_clock::now(); q.k->look(q.n, 4, q.h); (void)q.k->at(q.t); sum += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t).count(); q.t += 66 * kMs; }
        std::printf("three persons: %.3f ms a call\n", sum / m);
    }
    {   // The outline towards the chair is where the body is: nearer would stop the chair for everybody who passes, farther would be a danger.
        // Persons pass within a metre, on both sides, before and behind, whole and cut off by the picture's edge.
        // What is told wider because nobody measured the network is taken off: it must be there, and nothing else.
        const double told = params().group.error.reserve; CHECK(tracks::PersonError{}.reserve > 0);
        std::vector<double> err; int lost = 0;
        for (double d : {0.45, 0.65, 0.9, 1.15}) for (int way = 0; way < 6; ++way) {
            Rig r; const double side = way % 2 ? 1 : -1, v = way < 4 ? 0.8 : 1.3, y = side * (0.32 + d);
            Body b{way < 4 ? -2.5 : 3.0, y}; b.leg = b.r; b.vx = way < 4 ? v : -v;
            if (way == 2 || way == 3) b = [&] { Body c{way == 2 ? 0.85 + d : -0.16 - d, -2.5}; c.leg = c.r; c.vy = v; return c; }();
            for (int i = 0; i < 70; ++i) {
                r.look({b}); const auto s = r.now(); r.t += 66 * kMs;
                auto gap = [](double x, double yy, double R) { return std::hypot(x - std::clamp(x, -0.159, 0.848), yy - std::clamp(yy, -0.32, 0.32)) - R; };
                const double g = gap(b.x, b.y, b.r);
                if (i > 12 && g < 1) { if (s.n) { err.push_back(gap(s.t[0].x, s.t[0].y, s.t[0].radius - told) - g); CHECK(std::fabs(s.t[0].radius - told - params().group.body) < 1e-5); } else ++lost; }
                b.x += b.vx * 0.066; b.y += b.vy * 0.066;
            }
        }
        std::sort(err.begin(), err.end()); const size_t m = err.size(); CHECK(m > 400 && lost < 10);
        const double mid = err[m / 2]; size_t far = 0; for (double e : err) far += e > 0.10;
        std::printf("outline of who passes within 1 m: %zu looks, median %+.3f m, 5 %% %+.3f, 95 %% %+.3f, more than 0.1 m too far %.1f %%\n", m, mid, err[m / 20], err[m * 19 / 20], 100.0 * double(far) / double(m));
        CHECK(std::fabs(mid) < 0.03); CHECK(far * 100 < m * 4); CHECK(err[m / 20] > -0.10);
    }
    return result("tracker_test");
}
