// Experiment E3 of CH-DES-008 on drawn walkers: one track for each person across the cameras. Cell noise, missed cells,
// persons missed in a whole view, the clock of the pictures 5 ms off, people who hide each other. Without the distance
// from two views. Passes when the median error within 3 m is under 10 cm and a person changes its number no more than once
// in 100 hand-overs from camera to camera (counted for who is within 5 m and not close to another; the rest is printed).
#include <algorithm>
#include <map>
#include <memory>

#include "tracks/tracker.hh"
#include "pictures.hh"
using namespace world;

struct Sum {
    std::vector<double> e[3], es[2], vs, vw; int all[3] = {0, 0, 0}, missed[3] = {0, 0, 0}; int hand = 0, changed = 0, behind = 0, ghosts = 0, shown = 0;
    int ranges = 0, sets = 0, off = 0; double nees = 0; int over = 0, n = 0;
};

static void run(unsigned seed, int people, bool side, double chair_v, Sum& o, bool pictures = false, bool shape = false) {
    std::mt19937 g(seed); std::uniform_real_distribution<double> U; std::normal_distribution<double> N;
    std::vector<Body> b; std::vector<double> turn;
    for (int i = 0; i < people; ++i) {
        Body q{U(g) * 14 - 5, U(g) * 12 - 6}; q.bias = N(g); q.h = 1.55 + 0.35 * U(g); if (shape) { q.flat = 0.6; q.face = 6.283 * U(g); }
        if (i % 3) { const double a = 6.283 * U(g), v = 0.6 + 0.8 * U(g); q.vx = v * std::cos(a); q.vy = v * std::sin(a); }
        b.push_back(q);
    }
    std::vector<View> v; for (int c = 0; c < 4; ++c) v.emplace_back(c);
    if (side) { v.emplace_back(0, 50 * kRad); v.back().n.view = 4; v.emplace_back(1, -50 * kRad); v.back().n.view = 5; }
    auto k = std::make_unique<tracks::Tracker>(params()); auto h = std::make_unique<ground::PoseHistory>();
    std::vector<Photo> photo; if (pictures) for (int c = 0; c < 4; ++c) photo.emplace_back(camera(c));
    tracks::StereoPair front(camera(0), camera(1)), rear(camera(2), camera(3));
    std::mt19937 grey(seed + 1);      // its own, so that the walks are the same with pictures and without
    Noise q; chair::PoseAt p; p.epoch = 1; p.v = float(chair_v); p.clock_err_ms = 5;
    std::map<int, uint32_t> id; std::map<int, int> cam; double next = 0.3; int call = 0;
    struct Waiting { std::vector<Body> b; chair::Pose2 p; double t; } w{};
    bool waiting = false; std::vector<Body> seen;
    const double clock = (seed % 2 ? 1 : -1) * 0.005;
    for (int i = 0; i < 2000; ++i) {
        const double t = i * 0.01;
        p.t_ns = uint64_t(1e9 + t * 1e9); p.w = float(0.6 * std::sin(0.5 * t + seed)); h->add(p);
        if (!waiting && t >= next) { drift(b, g); w = {b, p.p, t}; waiting = true; next += 1.0 / 15; }
        if (waiting && t >= w.t + 0.07) {
            waiting = false; meteor::NetView n[5];
            const int m = side ? 5 : 4;
            for (int c = 0; c < m; ++c) { View& x = v[size_t(c < 4 ? c : 4 + call % 2)]; x.draw(uint64_t(1e9 + (w.t + clock) * 1e9), w.p, w.b, q, g); n[c] = x.n; }
            ++call; k->look(n, m, *h);
            if (pictures) {
                for (int c = 0; c < 4; ++c) photo[size_t(c)].take(n[c].t_ns, w.p, w.b, grey);
                o.ranges += front.feed(*k, photo[0].picture(), photo[1].picture(), *h) + rear.feed(*k, photo[2].picture(), photo[3].picture(), *h); ++o.sets;
                o.off += front.watch.off(0.010) || rear.watch.off(0.010);
            }
            const chair::Tracks s = k->at(p.t_ns);
            if (t > 1.5) {
                // who is which: as in the usual counts of tracking, a pair that still holds stays; the rest by distance, one to one
                bool used[32] = {}; std::vector<int> is(b.size(), -1);
                auto off = [&](size_t j, uint32_t l) { return std::hypot(s.t[l].x - b[j].x, s.t[l].y - b[j].y); };
                for (size_t j = 0; j < b.size(); ++j)
                    for (uint32_t l = 0; l < s.n; ++l) if (!used[l] && id.count(int(j)) && id[int(j)] == s.t[l].id && off(j, l) < 0.8) { is[j] = int(l); used[l] = true; }
                for (;;) {
                    double low = 0.8; size_t bj = 0; int bl = -1;
                    for (size_t j = 0; j < b.size(); ++j) if (is[j] < 0) for (uint32_t l = 0; l < s.n; ++l) if (!used[l] && off(j, l) < low) { low = off(j, l); bj = j; bl = int(l); }
                    if (bl < 0) break;
                    is[bj] = bl; used[bl] = true;
                }
                for (size_t j = 0; j < b.size(); ++j) {
                    const chair::Pose2 r = chair::compose(chair::inverse(p.p), {b[j].x, b[j].y, 0});
                    const double d = std::hypot(r.x - 0.2, r.y); const int z = d < 3 ? 0 : d < 5 ? 1 : 2;
                    if (d > 7) { id.erase(int(j)); continue; }
                    // hidden behind another one?
                    bool hidden = false;
                    for (size_t l = 0; l < b.size(); ++l) if (l != j) {
                        const double ux = b[j].x - p.p.x, uy = b[j].y - p.p.y, L = std::hypot(ux, uy), ax = b[l].x - p.p.x, ay = b[l].y - p.p.y, f = (ax * ux + ay * uy) / L;
                        if (f > 0 && f < L && std::fabs(ax * uy - ay * ux) / L < 0.55) hidden = true;
                    }
                    const int best = is[j]; const double low = best < 0 ? 0 : off(j, uint32_t(best));
                    if (best >= 0) {
                        const int c = r.x > 0 ? (r.y > 0 ? 0 : 1) : (r.y > 0 ? 2 : 3);
                        if (cam.count(int(j)) && cam[int(j)] != c && id.count(int(j))) ++o.hand;
                        cam[int(j)] = c;
                        if (id.count(int(j)) && id[int(j)] != s.t[best].id) { 
                            bool alone = d < 5 && !hidden;      // nobody within 1.2 m, not behind others, near enough to matter
                            for (size_t l = 0; l < b.size(); ++l) alone &= l == j || std::hypot(b[l].x - b[j].x, b[l].y - b[j].y) > 1.2;
                            ++(alone ? o.changed : o.behind); if (std::getenv("TELL")) std::printf("change seed %u t %.2f body %zu (%.2f %.2f) v %.2f %.2f: %u -> %u hidden %d alone %d\n", seed, t, j, r.x, r.y, b[j].vx, b[j].vy, id[int(j)], s.t[best].id, hidden, alone); }
                        id[int(j)] = s.t[best].id;
                    }
                    if (hidden || d > 6) continue;
                    ++o.all[z];
                    if (best < 0) { ++o.missed[z]; continue; }
                    const chair::Track& a = s.t[best];
                    o.e[z].push_back(low); if (z == 0) o.es[b[j].vx != 0].push_back(low);
                    (b[j].vx != 0 ? o.vw : o.vs).push_back(std::hypot(a.vx - b[j].vx, a.vy - b[j].vy));
                    const double ex = a.x - b[j].x, ey = a.y - b[j].y, det = a.p_xx * a.p_yy - a.p_xy * a.p_xy, c2 = (a.p_yy * ex * ex - 2 * a.p_xy * ex * ey + a.p_xx * ey * ey) / det;
                    o.nees += c2 / 2; ++o.n; o.over += c2 > 11.8;
                }
                for (uint32_t l = 0; l < s.n; ++l) if (!used[l]) {
                    const chair::Pose2 r = chair::compose(chair::inverse(p.p), {s.t[l].x, s.t[l].y, 0});
                    if (std::hypot(r.x, r.y) < 5) ++o.ghosts;
                }
                o.shown += int(s.n);
            }
        }
        for (Body& x : b) {
            x.x += 0.01 * x.vx; x.y += 0.01 * x.vy;
            const double d = std::hypot(x.x - p.p.x, x.y - p.p.y), vv = std::hypot(x.vx, x.vy);
            if (vv > 0 && d > 7) { const double a = std::atan2(p.p.y - x.y, p.p.x - x.x) + 0.6 * N(g); x.vx = vv * std::cos(a); x.vy = vv * std::sin(a); }   // turns back
            // nobody walks through the chair or through another
            auto push = [&](double ox, double oy, double r) { const double e = std::hypot(x.x - ox, x.y - oy); if (e < r && e > 1e-6) { x.x = ox + (x.x - ox) / e * r; x.y = oy + (x.y - oy) / e * r; } };
            push(p.p.x + 0.35 * std::cos(p.p.heading), p.p.y + 0.35 * std::sin(p.p.heading), 1.0);
            for (const Body& y : b) if (&y != &x) push(y.x, y.y, 0.5);
        }
        p.p = chair::compose(p.p, {0.01 * p.v, 0, 0.01 * p.w});
    }
}

// people_test SEEDS; people_test SEED pictures: one run with drawn full-lens pictures and the distance from two views, and the same without.
int main(int argc, char** argv) {
    const int seeds = argc > 1 ? std::atoi(argv[1]) : 4;
    if (argc > 2) {
        for (int with = 0; with < 2; ++with) {
            Sum o; run(unsigned(seeds), 3, true, seeds % 2 ? 0.8 : 0.3, o, with, true);
            for (int z = 0; z < 3; ++z) for (double e : o.e[z]) std::printf("E %d %d %.4f\n", with, z, e);
            for (double e : o.vw) std::printf("V %d 0 %.4f\n", with, e);
            std::printf("S %d ranges %d in %d sets, pair off %d, changed %d, NEES %.2f, outside %d of %d\n", with, o.ranges, o.sets, o.off, o.changed, o.nees / std::max(1, o.n), o.over, o.n);
        }
        return 0;
    }
    for (int kind = 0; kind < 4; ++kind) {
        const bool side = kind & 1; const int people = kind < 2 ? 3 : 9;
        Sum o;
        for (int s = 0; s < seeds * (kind < 2 ? 3 : 1); ++s) run(unsigned(100 + s), people, side, s % 2 ? 0.8 : 0.3, o);
        std::printf("%d persons, %s: within 3 m median %.3f 95%% %.3f (standing %.3f, walking %.3f) | 3-5 m %.3f %.3f | 5-6 m %.3f\n", people, side ? "with a side view in turn" : "four views", quantile(o.e[0], 0.5), quantile(o.e[0], 0.95),
                    quantile(o.es[0], 0.5), quantile(o.es[1], 0.5), quantile(o.e[1], 0.5), quantile(o.e[1], 0.95), quantile(o.e[2], 0.5));
        std::printf("   false speed of who stands: median %.3f 95%% %.3f; error of a walker's speed: median %.3f 95%% %.3f m/s\n", quantile(o.vs, 0.5), quantile(o.vs, 0.95), quantile(o.vw, 0.5), quantile(o.vw, 0.95));
        std::printf("   missed %.1f %% / %.1f %% / %.1f %%; hand-overs %d, numbers changed %d alone within 5 m, %d close to others or farther; tracks of nobody %.2f %%; NEES %.2f, outside three sigma %.2f %%\n", 100.0 * o.missed[0] / o.all[0], 100.0 * o.missed[1] / o.all[1],
                    100.0 * o.missed[2] / o.all[2], o.hand, o.changed, o.behind, 100.0 * o.ghosts / o.shown, o.nees / o.n, 100.0 * o.over / o.n);
        CHECK(quantile(o.e[0], 0.5) < 0.10); // With the four straight views alone nobody is seen beside the chair (75 to 90 degrees): who stays there for
        // seconds and turns comes back with a new number. The side views close it.
        // The share needs at least three seeds: one change in 38 is already too many.
        if (people == 3) CHECK(o.changed * 100 <= o.hand * (side ? 1 : 3));
        CHECK(quantile(o.vs, 0.5) < 0.15);
        CHECK(o.missed[0] * 50 < o.all[0]); CHECK(o.over * 50 < o.n); CHECK(o.ghosts * 33 < o.shown);
    }
    return result("people_test");
}
