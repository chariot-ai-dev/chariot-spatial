// spr_sequence_test — random drives through the pairer and the terrain memory together, against exact truth
// (HAND-OWNED). Hazards of every class, still and moving, are sets of points; an input cell shows a hazard when it holds
// a point. Views are partial, detections are missed and invented, poses move and turn by less than a cell, frames are
// dropped and corrupted.
//
// Two things hold in every sequence:
//   (a) An output cell that holds a point which a taken frame directly showed as a hazard, within the expiry of its
//       kind, is not floor, and says nothing milder than that kind, unless ground was seen on that very point as often
//       as the rule asks: 3 times after one sight, 5 after more. At any pose, and at a time after the last frame.
//   (b) After a bad frame the pairer and the memory take a sound one again after refusing at most 5 at 10 Hz, 2 more after
//       a gap or when the bad one was the first. A new epoch starts only after such a first
//       one, or when the random faults happen to give three frames of another source in a row, and on the way back.
// And the map does not stay full: when everything is gone and floor is seen, the floor comes back.
//
//   spr_sequence_test [sequences [first seed]]     default 40 from 1
#include "terrain/spr_terrain.hh"
#include "test/frame_fixture.hh"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <limits>
#include <random>

using namespace frame_fixture;
namespace t = ::ara::spr::terrain;

namespace {

constexpr double RES = 0.10, O = -7.95, PI = 3.14159265358979323846, VIEW = 2.3;
constexpr uint64_t MS = 1000000;
constexpr int NOEL = -32768;
const std::vector<t::Cam> kRig = {{0.4, 0.3, 0.7, 30, -15}, {0.4, -0.3, 0.7, -30, -15}, {0.0, 0.2, 0.9, 140, -15}, {0.0, -0.2, 0.9, -140, -15}};

int fails = 0;

int kind_of(int cls) { return cls == 2 ? 0 : cls == 3 ? 1 : cls >= 9 && cls <= 11 ? 3 : 2; }
int veto_of_kind(int k) { return k == 0 ? 2 : k == 1 ? 3 : 4; }
int veto_of(int cls) { return cls == 2 ? 2 : cls == 3 ? 3 : cls > 4 ? 4 : cls == 0 ? 1 : 0; }

// A place where a hazard was shown, and what the rule still owes it.
struct Mark { double x, y; int score = 0; std::array<double, 4> seen{-1e9, -1e9, -1e9, -1e9}; };
struct Thing { std::vector<std::array<double, 2>> points; double vx, vy; int cls; int from, to; };

struct Totals { uint64_t frames = 0, taken = 0, bad = 0, dropped = 0, checks = 0; int worst = 0; };

class Sequence {
public:
    Sequence(uint32_t seed, Totals& n) : g_(seed), seed_(seed), n_(n), blank_(build()), mem_(kRig, [] { t::Params p; p.size = 72; return p; }()) {
        for (int j = 0; j < 12; ++j) {                    // every cell unseen
            const auto& T = blank_.tab()[j];
            for (uint32_t i = 0; i < CELLS; ++i)
                if (wire::dtype_size(T.dtype) == 2) { const int16_t e = int16_t(T.unknown); std::memcpy(blank_.plane(j) + 2 * i, &e, 2); }
                else blank_.plane(j)[i] = uint8_t(T.unknown);
        }
        const int classes[] = {2, 3, 5, 6, 7, 8, 9, 10, 11, 12, 13};
        for (int k = 1 + pick(8); k > 0; --k) {
            Thing h{{}, 0, 0, classes[pick(11)], pick(20), 0};
            h.to = h.from + 1 + pick(40);
            const double x = real(-2, 2), y = real(-2, 2), size = real(0, 0.3);
            for (int j = 1 + pick(10); j > 0; --j) h.points.push_back({x + real(-size, size), y + real(-size, size)});
            if (kind_of(h.cls) == 3) { h.vx = real(-1, 1); h.vy = real(-1, 1); }
            things_.push_back(h);
        }
    }

    void run() {
        const int frames = 50;
        for (int k = 0; k < frames; ++k) {
            advance(k);
            frame(k);
        }
        // everything gone, floor in full view
        things_.clear(); calm_ = true;
        for (int k = 0; k < 24; ++k) { advance(frames + k); frame(frames + k); }
        const auto o = mem_.publish(pose_, 0, 72);
        int left = 0;
        for (size_t i = 0; i < o.cls.size(); ++i) {
            const double bx = o.origin + double(i % 72) * RES, by = o.origin + double(i / 72) * RES;
            if (std::hypot(bx, by) < 1.8) left += o.observed[i] > 5 || o.cls[i] != 1;
        }
        fail(left == 0, "the floor does not come back: cells", left, 0);
    }

private:
    int pick(int n) { return int(g_() % uint32_t(n)); }
    bool chance(double p) { return real(0, 1) < p; }
    double real(double a, double b) { return a + (b - a) * double(g_()) / 4294967296.0; }
    void fail(bool ok, const char* what, double a, double b) {
        if (ok) return;
        if (++fails <= 20) std::printf("FAIL seed %u frame %d: %s %g %g\n", seed_, k_, what, a, b);
    }

    void advance(int k) {
        k_ = k;
        gap_ = !calm_ && chance(0.02);
        time_ += gap_ ? uint64_t(pick(2500) + 600) * MS : 100 * MS;
        now_ += 100 * MS;
        const double dt = 0.1;
        for (auto& h : things_) for (auto& p : h.points) { p[0] += h.vx * dt; p[1] += h.vy * dt; }
        if (chance(0.3)) { vx_ = real(-0.8, 0.8); vy_ = real(-0.3, 0.3); w_ = real(-1, 1); }   // a few cm a frame
        pose_.x = std::min(std::max(pose_.x + vx_ * dt, -0.5), 0.5);
        pose_.y = std::min(std::max(pose_.y + vy_ * dt, -0.5), 0.5);
        pose_.yaw += w_ * dt;
    }

    bool cell_of(double X, double Y, const t::Pose& p, int size, size_t& i) const {
        const double dx = X - p.x, dy = Y - p.y, c = std::cos(p.yaw), s = std::sin(p.yaw), o = -0.5 * size * RES + 0.5 * RES;
        const double fx = std::floor((c * dx + s * dy - o) / RES + 0.5), fy = std::floor((-s * dx + c * dy - o) / RES + 0.5);
        if (fx < 0 || fy < 0 || fx >= size || fy >= size) return false;
        i = size_t(fy) * size_t(size) + size_t(fx);
        return true;
    }

    // What the cameras show: 0 not seen, 255 seen and not resolved, else a class. And the points behind each hazard.
    void look(std::vector<uint8_t>& shown, std::vector<Mark>& sights) {
        shown.assign(CELLS, 0); sights.clear();
        std::vector<uint8_t> holds(CELLS, 0);
        std::vector<std::pair<size_t, std::array<double, 2>>> at;
        for (const auto& h : things_)
            if (k_ >= h.from && k_ < h.to)
                for (const auto& p : h.points) {
                    size_t i;
                    if (!cell_of(p[0], p[1], pose_, int(W), i)) continue;
                    if (veto_of(h.cls) > veto_of(holds[i])) holds[i] = uint8_t(h.cls);
                    at.push_back({i, p});
                }
        const int view = calm_ ? 0 : pick(4);             // all, a sector, half with holes, a few cells
        const double a0 = real(-PI, PI), wide = real(0.5, 2.5), holes = view == 2 ? 0.3 : view == 3 ? 0.9 : 0.02;
        for (size_t i = 0; i < CELLS; ++i) {
            const double bx = O + double(i % W) * RES, by = O + double(i / W) * RES;
            if (std::hypot(bx, by) > VIEW) continue;
            if (calm_) { shown[i] = 1; continue; }
            if (view && view < 3 && std::fabs(std::remainder(std::atan2(by, bx) - a0, 2 * PI)) > wide) continue;
            if (chance(holes)) continue;
            shown[i] = holds[i] && !chance(0.1) ? holds[i] : 1;                    // one in ten is missed
            if (shown[i] == 1 && chance(0.01)) shown[i] = 255;
            if (shown[i] == 1 && chance(0.002)) {                                  // and some are invented
                shown[i] = uint8_t(chance(0.5) ? 2 + pick(2) : 5 + pick(12));
                const double fx = bx + real(-0.049, 0.049), fy = by + real(-0.049, 0.049), c = std::cos(pose_.yaw), s = std::sin(pose_.yaw);
                at.push_back({i, {pose_.x + c * fx - s * fy, pose_.y + s * fx + c * fy}});
            }
        }
        for (auto& [i, p] : at)
            if (shown[i] > 1 && shown[i] != 255) {
                Mark m; m.x = p[0]; m.y = p[1]; m.score = shown[i]; sights.push_back(m);
            }
    }

    void frame(int k) {
        ++n_.frames;
        std::vector<uint8_t> shown; std::vector<Mark> sights;
        look(shown, sights);
        Frame f; *f.h = *blank_.h; f.words = blank_.words; f.size = blank_.size;
        for (size_t i = 0; i < CELLS; ++i) {
            if (!shown[i]) continue;
            const int c = shown[i] == 255 ? 0 : shown[i];
            const int16_t e = int16_t(c == 1 ? 0 : NOEL);
            const int v[] = {0, c, c ? 100 + pick(156) : 0, c == 1 || c == 0 || veto_of(c) < 4 ? 1 : 6, 0, c == 1 ? 200 : 0, c == 1 ? 0 : -128, 1, 3,
                             O + double(i / W) * RES > 0 ? 1 : 2};
            for (int j = 0; j < 10; ++j) if (j != 4) f.plane(j)[i] = uint8_t(v[j]);
            std::memcpy(f.plane(4) + 2 * i, &e, 2);
        }
        restamp(f, uint64_t(k) + 1, time_, now_ - 20 * MS);
        t::Pose pose = pose_;
        bool bad = false, other = false;
        if (!calm_ && chance(0.2)) {
            bad = true;
            switch (pick(12)) {
                case 0: f.h->stamp_ns = ~0ull; break;
                case 1: f.h->stamp_ns = f.ch().stamp_ns = ~0ull; break;
                case 2: f.h->stamp_ns = f.ch().stamp_ns = 0; break;
                case 3: f.h->stamp_ns = f.ch().stamp_ns = time_ + uint64_t(1 + pick(400)) * MS; break;   // not to be told from a sound one
                case 4: f.h->stamp_ns = f.ch().stamp_ns = uint64_t(g_()) << 32 | g_(); break;
                case 5: f.h->source = system_spr_SprSource(1); other = true; break;
                case 6: f.h->grid.resolution_m = f.ch().resolution_m = 0.2f; break;
                case 7: f.h->layers[pick(12)].size_bytes += 64; break;
                case 8: f.h->pub_ns = f.ch().pub_ns = ~0ull; break;
                case 9: pose.x = std::numeric_limits<double>::quiet_NaN(); break;
                case 10: pose.y += 30; break;
                default: f.size = 100; break;
            }
        }
        const bool lost = !calm_ && chance(0.1);
        const int half = pick(3);                         // of a lost frame nothing, the header or the chunk arrives
        bool taken = false;
        if (!lost) foreign_ = other ? foreign_ + 1 : bad ? foreign_ : 0;
        held_.push_back(std::move(f));                    // a lone chunk waits in the pairer for a second
        if (held_.size() > 15) held_.pop_front();
        if (!lost || half == 1) pairer_.on_header(*held_.back().h);
        if (!lost || half == 2) pairer_.on_chunk(0, held_.back().ref());
        pairer_.pump(now_, [&](const frame::Header& h, const std::vector<frame::Part>&, const frame::Delivery& d) {
            // the glue a node needs (terrain/README.md)
            if (d.step == frame::Step::NEW_EPOCH) start_over();
            if (d.step == frame::Step::RESUMED) mem_.resume();
            t::Frame q;
            q.width = d.view.width; q.height = d.view.height;
            q.res = double(h.grid.resolution_m); q.ox = double(h.grid.origin_x_m); q.oy = double(h.grid.origin_y_m);
            q.observed = d.view.plane[1]; q.cls = d.view.plane[2]; q.class_conf = d.view.plane[3]; q.height_band = d.view.plane[4];
            q.elevation = reinterpret_cast<const int16_t*>(d.view.plane[5]); q.elevation_conf = d.view.plane[6];
            q.points = d.view.plane[14]; q.sigma_z = d.view.plane[15]; q.cams = d.view.plane[16];
            const double at = 1e-9 * double(h.stamp_ns);
            auto u = mem_.update(q, pose, at);
            if (u == t::Update::POSE_JUMP && mem_.relocated()) { start_over(); u = mem_.update(q, pose, at); }
            if (u != t::Update::ACCEPTED) return false;
            taken = true;
            used_ = pose;
            settle(shown, sights, at);
            return true;
        });
        // (b)
        n_.bad += bad; n_.dropped += lost; n_.taken += taken;
        if (bad) { since_ = 0; allowed_ = std::max(allowed_, 5); }
        if (gap_ || lost || (bad && !any_)) { since_ = 0; allowed_ = 7; }
        if (taken) { tainted_ = bad && (!any_ || tainted_ || foreign_ >= t::Memory::kConfirm); any_ = true; }
        if (!bad && !lost) {
            since_ = taken ? 0 : since_ + 1;
            n_.worst = std::max(n_.worst, since_);
            fail(since_ <= allowed_, "sound frames refused in a row", since_, allowed_);
            if (taken) allowed_ = 0;
        }
        if (any_) check();
    }

    void start_over() {
        fail(!any_ || tainted_ || foreign_ >= t::Memory::kConfirm, "started over", foreign_, 0);
        mem_.reset();
        marks_.clear();
    }

    // The rule, on points: any sight raises, ground on the very point lowers.
    void settle(const std::vector<uint8_t>& shown, const std::vector<Mark>& sights, double at) {
        last_ = at;
        std::vector<Mark> keep;
        for (auto m : marks_) {
            bool any = false;
            for (int j = 0; j < 4; ++j) {
                if (at - m.seen[size_t(j)] > (j == 3 ? 2.0 : 20.0)) m.seen[size_t(j)] = -1e9;
                any |= m.seen[size_t(j)] > -1e8;
            }
            size_t i;
            if (any && cell_of(m.x, m.y, used_, int(W), i)) {
                if (shown[i] == 1) --m.score;
                else if (shown[i] > 1 && shown[i] != 255) { m.score = std::min(m.score + 3, 5); m.seen[size_t(kind_of(shown[i]))] = at; }
            }
            if (any && m.score > 0) keep.push_back(m);
        }
        for (auto m : sights) {
            const int cls = m.score;
            bool known = false;
            for (auto& o : keep) known |= o.x == m.x && o.y == m.y;
            if (known) continue;                          // raised above
            m.score = 3; m.seen[size_t(kind_of(cls))] = at;
            keep.push_back(m);
        }
        marks_ = keep;
    }

    // (a)
    void check() {
        for (int j = 0; j < 3; ++j) {
            t::Pose p = used_;
            double now = last_;
            if (j) { p.x += real(-0.1, 0.1); p.y += real(-0.1, 0.1); p.yaw += real(-0.25, 0.25); }
            if (j == 2) now += real(0, 2.5);
            const auto o = mem_.publish(p, 0, 64, now);
            for (const auto& m : marks_) {
                int veto = 0;
                for (int k = 0; k < 4; ++k) if (now - m.seen[size_t(k)] < (k == 3 ? 2.0 : 20.0) - 1e-6) veto = std::max(veto, veto_of_kind(k));
                size_t i;
                if (!veto || std::hypot(m.x - p.x, m.y - p.y) > 2.8 || !cell_of(m.x, m.y, p, 64, i)) continue;
                ++n_.checks;
                fail(o.observed[i] != 255 && veto_of(o.cls[i]) >= veto, "a hazard seen, class shown and veto owed", o.cls[i], veto);
            }
        }
    }

    std::mt19937 g_;
    uint32_t seed_;
    Totals& n_;
    Frame blank_;
    std::deque<Frame> held_;
    t::Memory mem_;
    frame::Pairer pairer_{1, [](frame::Part&) {}};
    std::vector<Thing> things_;
    std::vector<Mark> marks_;
    t::Pose pose_, used_;                                 // the chair's, and the last one the memory took
    double vx_ = 0, vy_ = 0, w_ = 0, last_ = 0;
    uint64_t time_ = 1000 * MS, now_ = 77000000 * MS;
    int k_ = 0, since_ = 0, allowed_ = 0, foreign_ = 0;           // foreign: frames of another source since a sound one
    bool calm_ = false, gap_ = false, any_ = false, tainted_ = false;         // tainted: all the memory has is of bad frames
};

}  // namespace

int main(int argc, char** argv) {
    const int count = argc > 1 ? std::atoi(argv[1]) : 40;
    const uint32_t first = argc > 2 ? uint32_t(std::atoi(argv[2])) : 1;
    Totals n;
    for (int k = 0; k < count; ++k) Sequence(first + uint32_t(k), n).run();
    std::printf("%d sequences from seed %u: %llu frames, %llu taken, %llu bad, %llu dropped; %llu hazard points checked; "
                "at most %d sound frames refused in a row\n", count, first, (unsigned long long)n.frames, (unsigned long long)n.taken,
                (unsigned long long)n.bad, (unsigned long long)n.dropped, (unsigned long long)n.checks, n.worst);
    if (count >= 40 && (n.checks < 10000 || n.bad < 100 || n.dropped < 50)) { ++fails; std::printf("FAIL the sequences show too little\n"); }
    std::printf("%s (%d failures)\n", fails ? "FAILED" : "PASSED", fails);
    return fails ? 1 : 0;
}
