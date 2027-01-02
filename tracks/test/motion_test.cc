// Experiment E1 of CH-DES-008 on drawn data: things that stand, seen from a chair that turns at 1 rad/s and drives at
// 1.5 m/s, with the results 60, 100 and 200 ms late. The chair's motion not taken out, only its turning, all of it.
// Passes when with all of it, at 3 m and 200 ms, 95 % of the places are right within 0.15 m, the median of the false
// speeds is under 0.15 m/s, and 60 and 200 ms differ by less than 5 cm.
#include <algorithm>
#include <memory>

#include "tracks/tracker.hh"
#include "world.hh"
using namespace world;

struct Out { std::vector<double> e[3], v[3]; int missing[3] = {0, 0, 0}, all[3] = {0, 0, 0}; double ratio = 0; int nr = 0, over = 0; };

static chair::PoseAt chair_at(double t) {             // 4 s of a left bend, 4 s of a right one
    chair::PoseAt p; p.epoch = 1; p.v = 1.5f;
    double x = 0, y = 0, h = 0, left = t;
    for (int k = 0; left > 0; ++k) {
        const double d = std::min(left, 4.0), w = k % 2 ? -1.0 : 1.0;
        x += 1.5 / w * (std::sin(h + w * d) - std::sin(h)); y -= 1.5 / w * (std::cos(h + w * d) - std::cos(h)); h += w * d; left -= d; p.w = float(w);
    }
    p.p = {x, y, chair::wrap(h)}; p.t_ns = uint64_t(1e9 + t * 1e9);
    return p;
}

static Out run(int mode, double delay, unsigned seed, double gyro, double clock) {
    std::mt19937 g(seed); std::uniform_real_distribution<double> U; std::normal_distribution<double> N;
    std::vector<Body> b;
    for (int tries = 0; tries < 20000 && b.size() < 26; ++tries) {
        Body q{U(g) * 24 - 10, U(g) * 20 - 10}; q.bias = N(g);
        if (b.size() < 6) { const auto p = chair_at(2 + 12 * U(g)).p; const double a = 6.28 * U(g); q.x = p.x + std::cos(a); q.y = p.y + std::sin(a); }    // some stand close to the way
        if (b.size() % 2) { q.r = q.leg = 0.15; q.h = 1.2 + 0.6 * U(g); }        // a post
        bool free = true;
        for (const Body& o : b) free &= std::hypot(o.x - q.x, o.y - q.y) > 1.6;
        for (double t = 0; t < 16; t += 0.1) { const auto p = chair_at(t).p; free &= std::hypot(p.x - q.x, p.y - q.y) > 0.9; }
        if (free) b.push_back(q);
    }
    std::vector<View> v; for (int c = 0; c < 4; ++c) v.emplace_back(c);
    auto k = std::make_unique<tracks::Tracker>(params());
    auto h = std::make_unique<ground::PoseHistory>();
    Out out; Noise q; double next = 0.5, off = 0; double x = 0, y = 0;
    chair::PoseAt last = chair_at(0);
    std::vector<chair::PoseAt> told;                       // what the chair believes: with an error that grows slowly
    for (int i = 0; i < 1700; ++i) {
        chair::PoseAt p = chair_at(i * 0.01);
        const double scale = 1 + gyro;
        const double dx = p.p.x - last.p.x, dy = p.p.y - last.p.y;
        x += scale * (std::cos(off) * dx - std::sin(off) * dy); y += scale * (std::sin(off) * dx + std::cos(off) * dy);
        off += gyro * 0.3 * chair::wrap(p.p.heading - last.p.heading);
        last = p; chair::PoseAt e = p; e.p = {x, y, chair::wrap(p.p.heading + off)}; e.clock_err_ms = 3;
        told.push_back(e);
    }
    for (int i = 0; i < 1600; ++i) {
        const double t = i * 0.01;                         // now
        // the history with the error of this mode: where the chair is taken to have been at the time of a picture
        chair::PoseAt p = told[size_t(i)];
        const chair::PoseAt& late = told[size_t(std::min(1699, i + int(delay * 100 + 0.5)))];
        if (mode == 0) p.p = late.p;
        if (mode == 1) { p.p.x = late.p.x; p.p.y = late.p.y; }
        h->add(p);
        if (t < next + delay) continue;
        const double taken = next; next += 1.0 / 15;
        const chair::PoseAt there = chair_at(taken + clock);
        meteor::NetView n[4]; drift(b, g);
        for (int c = 0; c < 4; ++c) { v[size_t(c)].draw(uint64_t(1e9 + taken * 1e9), there.p, b, q, g); n[c] = v[size_t(c)].n; }
        k->look(n, 4, *h);
        if (taken < 2) continue;
        const uint64_t now = uint64_t(1e9 + t * 1e9);
        const chair::Tracks s = k->at(now);
        CHECK(s.t_ns == now);
        const chair::PoseAt truth = chair_at(t), belief = told[size_t(i)];
        for (const Body& o : b) {
            const chair::Pose2 r = chair::compose(chair::inverse(truth.p), {o.x, o.y, 0});
            const double d = std::hypot(r.x - 0.2, r.y);
            const int z = d > 0.7 && d < 1.5 ? 0 : d > 2.5 && d < 3.5 ? 1 : d > 4.5 && d < 5.5 ? 2 : -1;
            if (z < 0) continue;
            double best = 1.2; const chair::Track* m = nullptr;
            for (uint32_t j = 0; j < s.n; ++j) {
                const chair::Pose2 a = chair::compose(chair::inverse(belief.p), {s.t[j].x, s.t[j].y, 0});    // to the chair, as it is used
                if (std::hypot(a.x - r.x, a.y - r.y) < best) { best = std::hypot(a.x - r.x, a.y - r.y); m = &s.t[j]; }
            }
            if (m && now - m->seen_ns > uint64_t((delay + 0.1) * 1e9)) continue;       // hidden just now
            ++out.all[z];
            if (!m) { ++out.missing[z]; continue; }
            if (std::getenv("TELL")) std::printf("T %d %d %.2f %.3f %.3f %u %.3f\n", mode, z, d, best, std::hypot(belief.p.x-m->x, belief.p.y-m->y)-std::hypot(r.x,r.y), m->looks, std::sqrt(m->p_xx+m->p_yy));
            out.e[z].push_back(best); out.v[z].push_back(std::hypot(m->vx, m->vy));
            const double var = 0.5 * (m->p_xx + m->p_yy); out.ratio += best * best / (2 * var); ++out.nr;
            out.over += best > 3 * std::sqrt(m->p_xx + m->p_yy);
        }
    }
    return out;
}

int main(int argc, char** argv) {
    const int seeds = argc > 1 ? std::atoi(argv[1]) : 3;
    const char* name[3] = {"off", "turning only", "all"};
    const double at[3] = {0.06, 0.10, 0.20};
    double p95[3][3], med[3][3], spd[3][3];
    std::printf("mode          delay |  1 m: median  95%%  speed  missed |  3 m: median  95%%  speed  missed |  5 m: median  95%%  speed  missed | NEES  >3s\n");
    for (int m = 0; m < 3; ++m)
        for (int d = 0; d < 3; ++d) {
            Out a;
            // the limit below is for this mode, and three runs scatter by a centimetre around it
            for (int s = 0; s < (m == 2 ? std::max(seeds, 8) : seeds); ++s) {
                const Out b = run(m, at[d], unsigned(10 + s), (s % 3 - 1) * 0.01, (s % 3 - 1) * 0.003);
                for (int z = 0; z < 3; ++z) { a.e[z].insert(a.e[z].end(), b.e[z].begin(), b.e[z].end()); a.v[z].insert(a.v[z].end(), b.v[z].begin(), b.v[z].end()); a.missing[z] += b.missing[z]; a.all[z] += b.all[z]; }
                a.ratio += b.ratio; a.nr += b.nr; a.over += b.over;
            }
            std::printf("%-13s %3.0f ms |", name[m], at[d] * 1e3);
            for (int z = 0; z < 3; ++z) {
                std::printf("      %.3f %.3f  %.3f  %4.1f %% |", quantile(a.e[z], 0.5), quantile(a.e[z], 0.95), quantile(a.v[z], 0.5), 100.0 * a.missing[z] / std::max(1, a.all[z]));
                if (z == 1) { med[m][d] = quantile(a.e[z], 0.5); p95[m][d] = quantile(a.e[z], 0.95); spd[m][d] = quantile(a.v[z], 0.5); }
            }
            std::printf(" %.2f  %.1f %%\n", a.ratio / a.nr, 100.0 * a.over / a.nr);
        }
    CHECK(p95[2][2] < 0.15); CHECK(spd[2][2] < 0.15);
    CHECK(std::fabs(p95[2][2] - p95[2][0]) < 0.05); CHECK(std::fabs(med[2][2] - med[2][0]) < 0.05);
    CHECK(p95[0][2] > 2 * p95[2][2]);                      // and it is needed
    return result("motion_test");
}
