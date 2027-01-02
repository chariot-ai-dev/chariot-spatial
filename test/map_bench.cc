// CPU time and memory of the ground map, for the target: four views in, what follows them, and the map for the readers.
//   map_bench [looks]
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <memory>
#include <sys/resource.h>
#include <vector>

#include "drawn_views.hh"
#include "ground/ground_map.hh"

using namespace drawn;
using chair::Cls;
using chair::Use;

static double cpu_ms() { timespec t; clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t); return double(t.tv_sec) * 1e3 + double(t.tv_nsec) * 1e-6; }
static long peak_kb() { rusage r; getrusage(RUSAGE_SELF, &r); return r.ru_maxrss; }

static void tell(const char* name, std::vector<double>& ms) {
    std::sort(ms.begin(), ms.end());
    double sum = 0;
    for (double x : ms) sum += x;
    std::printf("  %-34s mean %6.3f  median %6.3f  99 %% %6.3f  most %6.3f ms\n", name, sum / double(ms.size()), ms[ms.size() / 2], ms[ms.size() * 99 / 100], ms.back());
}

int main(int argc, char** argv) {
    const int looks = argc > 1 ? std::clamp(std::atoi(argv[1]), 20, 3000) : 200;
    constexpr uint64_t T0 = 1000000000000ull;
    auto pose = [](double t) { chair::PoseAt p; p.t_ns = T0 + uint64_t(t * 1e9); p.epoch = 1; p.v = 1; p.w = 0.3f; p.p = {std::sin(0.3 * t) / 0.3, (1 - std::cos(0.3 * t)) / 0.3, 0.3 * t}; return p; };
    std::printf("%d looks of four views, one thread, CPU time. The chair drives a curve at 1 m/s\n", looks);
    for (int scene = 0; scene < 3; ++scene) {
        std::vector<std::vector<Picture>> all;
        std::vector<chair::Tracks> who;
        for (int i = 0; i < looks; ++i) {                        // all drawn before anything is measured
            const double t = 0.1 + i / 15.0;
            const chair::Pose2 at = pose(t).p;
            World w;
            chair::Tracks tr; tr.t_ns = pose(t).t_ns; tr.epoch = 1;
            if (scene == 1) w.boxes = {{-9, 9, 9, 9.3, 0, 2, Cls::wall}, {5, -9, 5.3, 9, 0, 2, Cls::wall}, {-9, -2, 9, -1.7, 0, 2, Cls::wall}};
            if (scene == 2) {
                w.patches = {{3, -9, 3.2, 9, Cls::stairs_or_drop, Use::road}, {3.2, -9, 9, 9, Cls::floor, Use::road}};
                for (int k = 0; k < 24; ++k) {
                    const double a = k * 2.4, d = 1.3 + 0.2 * k, x = at.x + d * std::cos(a) + 0.3 * std::sin(t + k), y = at.y + d * std::sin(a) + 0.3 * std::cos(t + k);
                    w.boxes.push_back({x - .2, y - .2, x + .2, y + .2, 0, 1.7, k % 6 ? Cls::person : Cls::other_obstacle});
                    chair::Track& q = tr.t[tr.n++]; q.id = uint32_t(k + 1); q.kind = chair::TrackKind::person; q.x = float(x); q.y = float(y); q.vx = 0.6f; q.seen_ns = tr.t_ns;
                }
            }
            all.emplace_back();
            for (int c = 0; c < 4; ++c) all.back().push_back(draw(w, at, mount(c), pose(t).t_ns, Range::binned));
            who.push_back(tr);
        }
        const long before = peak_kb();
        auto m = std::make_unique<ground::GroundMap>();
        auto h = std::make_unique<ground::PoseHistory>();
        std::vector<double> in, after, out, whole, word;
        int n = 0;
        unsigned sum = 0;
        for (int i = 0; i < looks; ++i) {
            const double t = 0.1 + i / 15.0;
            for (; n * 0.02 < t + 0.05; ++n) h->add(pose(n * 0.02));
            const double a = cpu_ms();
            for (Picture& p : all[size_t(i)]) m->add(p.view(), *h);
            const double b = cpu_ms();
            m->settle(pose(t + 0.03).t_ns, *h);
            m->passed(who[size_t(i)]);
            const double c = cpu_ms();
            sum += m->view().age[sum % 1000];
            const double d = cpu_ms();
            in.push_back(b - a); after.push_back(c - b); out.push_back(d - c); whole.push_back(d - a);
            if (i % 10 == 0) { const double e = cpu_ms(); m->vouch(pose(t + 0.03), pose(t + 0.03).t_ns, &who[size_t(i)]); word.push_back(cpu_ms() - e); }
        }
        const char* name[] = {"empty ground", "three walls", "24 people, a kerb and a road"};
        std::printf("%s (%u)\n", name[scene], sum);
        tell("four views in", in); tell("chair's place, who has passed", after); tell("the map for the readers", out); tell("all of it, once a look", whole); tell("a person's word", word);
        if (!scene) std::printf("  memory of map and pose history: %ld KB more at the peak\n", peak_kb() - before);
    }
    std::printf("the map and the history are allocated once; objects themselves %zu and %zu bytes\n", sizeof(ground::GroundMap), sizeof(ground::PoseHistory));
}
