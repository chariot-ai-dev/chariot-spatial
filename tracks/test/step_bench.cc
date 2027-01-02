// CPU time of one step of the tracker: a look with five views (four straight ones and a side view in turn), then the list for
// a moment later. 30 persons around a chair that drives and turns. The views are drawn before anything is measured.
//   step_bench [persons] [looks]
#include <algorithm>
#include <cstdlib>
#include <ctime>
#include "tracks/tracker.hh"
#include "world.hh"

using namespace world;

static double cpu_ms() { timespec t; clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t); return double(t.tv_sec) * 1e3 + double(t.tv_nsec) * 1e-6; }

struct Times {
    std::vector<double> ms;
    void tell(const char* name) {
        std::sort(ms.begin(), ms.end());
        double sum = 0; for (double x : ms) sum += x;
        std::printf("%-44s mean %7.3f  median %7.3f  99 %% %7.3f  most %7.3f ms\n", name, sum / double(ms.size()), ms[ms.size() / 2], ms[ms.size() * 99 / 100], ms.back());
    }
};

int main(int argc, char** argv) {
    const int people = argc > 1 ? std::clamp(std::atoi(argv[1]), 1, 200) : 30, looks = argc > 2 ? std::clamp(std::atoi(argv[2]), 20, 5000) : 300;
    constexpr uint64_t T0 = 1000000000, kMs = 1000000;
    std::mt19937 g{7}; std::uniform_real_distribution<double> U; std::normal_distribution<double> N;
    std::vector<Body> b;
    for (int i = 0; i < people; ++i) {
        const double a = i * 2.4, d = 1.4 + 4.6 * std::sqrt((i + 0.5) / people), w = 6.283 * U(g), v = i % 3 ? 0.5 + 0.7 * U(g) : 0;
        Body q{d * std::cos(a), d * std::sin(a), v * std::cos(w), v * std::sin(w)}; q.bias = N(g); b.push_back(q);
    }
    std::vector<View> draw; for (int c = 0; c < 4; ++c) draw.emplace_back(c);
    draw.emplace_back(0, 50 * kRad); draw.back().n.view = 4; draw.emplace_back(1, -50 * kRad); draw.back().n.view = 5;

    struct Kept { std::vector<uint8_t> cls, conf, use; std::vector<float> dist; meteor::NetView n; };
    struct Look { Kept v[5]; chair::PoseAt pose[7]; };      // a pose every 10 ms
    std::vector<Look> all(static_cast<size_t>(looks));
    chair::PoseAt p; p.epoch = 1; p.v = 0.5f; p.clock_err_ms = 5; p.t_ns = T0;
    for (int i = 0; i < looks; ++i) {
        Look& l = all[size_t(i)];
        for (chair::PoseAt& q : l.pose) { q = p; p.t_ns += 10 * kMs; p.w = float(0.5 * std::sin(i * 0.05)); p.p = chair::compose(p.p, {0.01 * p.v, 0, 0.01 * p.w}); }
        drift(b, g);
        for (int c = 0; c < 5; ++c) {
            View& w = draw[size_t(c < 4 ? c : 4 + i % 2)]; w.draw(l.pose[0].t_ns, l.pose[0].p, b, {}, g);
            Kept& k = l.v[c]; k.cls = w.cls; k.conf = w.conf; k.use = w.use; k.dist = w.dist; k.n = w.n;
            k.n.cls = k.cls.data(); k.n.cls_conf = k.n.dist_conf = k.conf.data(); k.n.use = k.n.use_conf = k.use.data(); k.n.dist_m = k.dist.data();
        }
        for (Body& x : b) {
            x.x += 0.07 * x.vx; x.y += 0.07 * x.vy;
            const double dx = x.x - p.p.x, dy = x.y - p.p.y, d = std::hypot(dx, dy), v = std::hypot(x.vx, x.vy);
            if (d > 6.5) { const double a = std::atan2(-dy, -dx) + 0.6 * N(g); const double s = std::max(v, 0.6); x.vx = s * std::cos(a); x.vy = s * std::sin(a); }
            if (d < 1.2) { x.x = p.p.x + dx / d * 1.2; x.y = p.p.y + dy / d * 1.2; }
        }
    }

    std::printf("%d persons, %d looks of five views, one thread, CPU time\n", people, looks);
    for (int late = 0; late < 2; ++late) {
        auto k = std::make_unique<tracks::Tracker>(params()); auto h = std::make_unique<ground::PoseHistory>();
        Times cells, look, at, step; double shown = 0; meteor::NetView n[5];
        for (int i = 0; i < looks; ++i) {
            for (const chair::PoseAt& q : all[size_t(i)].pose) h->add(q);
            for (int c = 0; c < 5; ++c) n[c] = all[size_t(i)].v[c].n;
            // late: the side view is the one of two looks ago, so that the newer looks are worked through again
            if (late && i >= 2) n[4] = all[size_t(i - 2)].v[4].n;
            tracks::Detection d[tracks::kMaxDetections]; int found = 0;
            const double t0 = cpu_ms();
            for (const meteor::NetView& x : n) found += tracks::group(x, {}, d, tracks::kMaxDetections);
            const double t1 = cpu_ms();
            k->look(n, 5, *h);
            const double t2 = cpu_ms();
            const chair::Tracks s = k->at(all[size_t(i)].pose[6].t_ns);
            const double t3 = cpu_ms();
            if (i < 10 || found < 0) continue;            // until the tracks are there
            cells.ms.push_back(t1 - t0); look.ms.push_back(t2 - t1); at.ms.push_back(t3 - t2); step.ms.push_back(t3 - t1); shown += s.n;
        }
        std::printf("-- %s; %.1f tracks in the mean\n", late ? "side view two looks late" : "all views of one moment", shown / double(step.ms.size()));
        cells.tell("cells to persons, five views (part of look)"); look.tell("look"); at.tell("at"); step.tell("step: look and at");
    }
    return 0;
}
