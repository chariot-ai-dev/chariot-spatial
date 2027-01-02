// The distance of a followed person from two drawn full-lens pictures.
#include <chrono>

#include "pictures.hh"
using namespace world;
using tracks::StereoWhy;

struct Case { double v = 0, w = 0, gap = 0; Cloth cloth = Cloth::pattern; double off_r = 0, sigma = 0.15, twist = 0; bool nobody = false; };
struct Got { std::vector<double> e, z, score; int n = 0, ok = 0, why[10] = {}; double ms = 0; };

static Got run(int a, int b, const Case& q, double r0, double r1, double side, int n, unsigned seed) {
    std::mt19937 g(seed); std::uniform_real_distribution<double> U; std::normal_distribution<double> N; Got out;
    tracks::Camera ca = camera(a), cb = camera(b), real = cb; real.yaw += q.twist;
    Photo pa(ca), pb(real); tracks::StereoPair pair(ca, cb);
    const double mid = a < 2 ? 0 : chair::kPi;
    for (int i = 0; i < n; ++i) {
        ground::PoseHistory h;
        for (int k = 0; k < 30; ++k) { chair::PoseAt p; p.t_ns = uint64_t(1e9 + k * 2e7); p.epoch = 1; const double t = k * 0.02, c = q.w * t; p.v = float(q.v); p.w = float(q.w); p.p = std::fabs(q.w) > 0 ? chair::Pose2{q.v / q.w * std::sin(c), q.v / q.w * (1 - std::cos(c)), c} : chair::Pose2{q.v * t, 0, 0}; h.add(p); }
        const uint64_t ta = 1400000000ull, tb = ta + uint64_t(q.gap * 1e9);
        chair::PoseAt xa, xb; h.at(ta, xa); h.at(tb, xb);
        const double r = r0 + (r1 - r0) * U(g), az = mid + side * (2 * U(g) - 1);
        const double cx = 0.5 * (ca.x + cb.x);
        const chair::Pose2 at = chair::compose(xa.p, {cx + r * std::cos(az), r * std::sin(az), 0});
        Body body{at.x, at.y}; body.h = 1.6 + 0.2 * U(g); body.leg = 0.18; body.flat = 0.6; body.face = 6.283 * U(g);
        std::vector<Body> all; if (!q.nobody) all.push_back(body);
        pa.take(ta, xa.p, all, g, q.cloth); pb.take(tb, xb.p, all, g, q.cloth);
        const double e = (q.off_r + q.sigma * N(g));
        chair::Track t; t.id = 1; t.kind = chair::TrackKind::person;
        const double lx = at.x - xa.p.x, ly = at.y - xa.p.y, L = std::hypot(lx, ly);
        t.x = float(at.x + e * lx / L - 0.03 * N(g) * ly / L); t.y = float(at.y + e * ly / L + 0.03 * N(g) * lx / L);
        t.p_xx = t.p_yy = float(q.sigma * q.sigma);
        const auto c0 = std::chrono::steady_clock::now();
        const tracks::StereoRange s = pair.measure(t, pa.picture(), pb.picture(), h);
        out.ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - c0).count();
        out.score.push_back(s.score); ++out.n; ++out.why[int(s.why)];
        if (!s.ok()) continue;
        ++out.ok; const double err = s.r - std::hypot(at.x - s.ox, at.y - s.oy); out.e.push_back(err); out.z.push_back(std::fabs(err) / std::sqrt(s.var));
    }
    out.ms /= out.n;
    return out;
}
static double med_abs(std::vector<double> v) { for (double& x : v) x = std::fabs(x); return quantile(v, 0.5); }
static void tell(const char* name, const Got& g) {
    std::vector<double> a = g.e; for (double& x : a) x = std::fabs(x);
    std::printf("%-46s %3d of %3d, error median %+.3f, |error| median %.3f 95%% %.3f m, in sigmas 95%% %.1f | %.3f ms, score %.2f |", name, g.ok, g.n, quantile(g.e, 0.5), quantile(a, 0.5), quantile(a, 0.95), quantile(g.z, 0.95), g.ms, quantile(g.score, 0.5));
    const char* w[10] = {"", "no picture", "no pose", "reach", "not in both", "plain", "no match", "not clear", "at the end", "off"}; for (int i = 1; i < 10; ++i) if (g.why[i]) std::printf(" %s %d", w[i], g.why[i]);
    std::printf("\n");
}

int main(int argc, char** argv) {
    const int n = argc > 1 ? std::atoi(argv[1]) : 24;
    const Case still;
    for (int pair = 0; pair < 2; ++pair) {
        const int a = pair * 2, b = a + 1; const char* who = pair ? "rear" : "front"; char name[80];
        for (double r : {0.9, 1.5, 3.0, 4.5}) {
            const Got g = run(a, b, still, r - 0.3, r + 0.3, r < 1.2 ? 0.25 : pair ? 0.3 : 0.5, n, unsigned(r * 10) + unsigned(pair)); std::snprintf(name, sizeof name, "%s pair, %.1f m", who, r); tell(name, g);
            // Nearer than 2 m the two cameras see different sides of a person: it mostly says "no", and the foot point is good there.
            if (r > 2) CHECK(g.ok * 3 >= g.n * 2);
            if (g.ok > 4) { CHECK(med_abs(g.e) < 0.03 + 0.006 * r * r); CHECK(quantile(g.z, 0.95) < 3); }
        }
    }
    Case c; c.v = 1.5; c.w = 1; Got g = run(0, 1, c, 2, 3.5, 0.5, n, 50); tell("front, turning and driving, same moment", g); CHECK(med_abs(g.e) < 0.08 && g.ok * 2 >= g.n);
    c.gap = 0.02; g = run(0, 1, c, 2, 3.5, 0.5, n, 51); tell("the same, second picture 20 ms later", g); CHECK(med_abs(g.e) < 0.08 && g.ok * 2 >= g.n);
    c = {}; c.off_r = 0.5; c.sigma = 0.3; g = run(0, 1, c, 2, 3.5, 0.5, n, 52); tell("the track is 0.5 m off", g); CHECK(med_abs(g.e) < 0.08 && g.ok * 2 >= g.n);
    // what must not give an answer, or at least not a wrong one
    c = {}; c.cloth = Cloth::plain; g = run(0, 1, c, 1.5, 3, 0.5, n, 53); tell("plain clothes", g); CHECK(g.ok * 4 <= g.n || med_abs(g.e) < 0.15);
    c = {}; c.cloth = Cloth::stripes; c.sigma = 0.3; g = run(0, 1, c, 1.5, 3, 0.5, n, 54); tell("stripes that repeat", g); CHECK(g.ok * 4 <= g.n || quantile(g.z, 0.9) < 3);
    c = {}; c.nobody = true; g = run(0, 1, c, 1.5, 3, 0.4, n, 55); tell("nobody where the track is", g); CHECK(g.ok * 5 <= g.n);
    {   // nonsense in, no answer out
        tracks::StereoPair p(camera(0), camera(1)); ground::PoseHistory h; chair::Track t; t.x = 2; Photo a(camera(0)), b(camera(1)); a.t = b.t = 1000000000ull;
        CHECK(p.measure(t, {}, b.picture(), h).why == StereoWhy::no_picture); CHECK(p.measure(t, a.picture(), b.picture(), h).why == StereoWhy::no_pose);
        chair::PoseAt q; q.t_ns = 1000000000ull; q.epoch = 1; h.add(q); t.x = NAN; CHECK(!p.measure(t, a.picture(), b.picture(), h).ok()); t.x = 2; CHECK(p.measure(t, a.picture(), b.picture(), h).why == StereoWhy::plain);
        t.x = 0.42f; t.y = 2; CHECK(p.measure(t, a.picture(), b.picture(), h).why == StereoWhy::out_of_reach);    // in line with both cameras
        b.t += 80000000; CHECK(p.measure(t, a.picture(), b.picture(), h).why == StereoWhy::no_picture);           // not of one moment
    }
    {   // the watch over the pair: a camera turned by 20 mrad is found, one in place is not accused
        std::mt19937 g0(3); std::normal_distribution<double> N;
        for (double twist : {0.0, 0.020}) {
            tracks::PairWatch w; int when = 0;
            for (int i = 1; i <= 3000; ++i) { const double r = 1.2 + 2.8 * std::fabs(std::sin(i * 0.01)), lever = 0.55, vf = std::pow(0.05 * r * r, 2), vs = std::pow(0.003 * r * r / lever, 2); w.add(r + r * r / lever * twist + std::sqrt(vs) * N(g0), vs, r + std::sqrt(vf) * N(g0), vf, lever); if (w.off(0.010) && !when) when = i; }
            std::printf("camera turned by %.0f mrad: the watch says %.1f +- %.1f mrad, off after %d\n", twist * 1e3, w.mean() * 1e3, w.sigma() * 1e3, when);
            CHECK(twist > 0 ? when > 0 && std::fabs(w.mean() - twist) < 0.006 : when == 0);
        }
    }
    return result("stereo_test");
}
