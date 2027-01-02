#include "ground/sector_watch.hh"

#include <algorithm>
#include <cmath>
#include <limits>

#include "chair/chair.hh"
#include "chair/numbers.hh"

namespace ground {

namespace {
constexpr float kInf = std::numeric_limits<float>::infinity();
constexpr double kCore = 0.17;                                   // rad each side of where it goes: two views overlap so much behind
constexpr double kLookAhead = 1.0;                               // s: a turn sweeps the directions it leads to in this time
constexpr float kClockMs = 5;                                    // a picture may seem so much younger than now
}  // namespace

bool SectorWatch::expect(uint32_t view, uint8_t camera, float yaw, float half_fov) {
    if (n_ >= kViews || camera > 3 || !std::isfinite(yaw) || !(half_fov > 0) || half_fov > float(chair::kPi)) return false;
    for (size_t i = 0; i < n_; ++i) if (v_[i].view == view) return false;
    v_[n_++] = {view, camera, yaw, half_fov, 0, false};
    return true;
}

void SectorWatch::seen(const NetView& v) {
    for (size_t i = 0; i < n_; ++i)
        if (v_[i].view == v.view && v_[i].camera == v.camera && v.t_ns > v_[i].t_ns) v_[i].t_ns = v.t_ns;
}

void SectorWatch::lost(uint8_t camera, bool is) {
    for (size_t i = 0; i < n_; ++i) if (v_[i].camera == camera) v_[i].lost = is;
}

float SectorWatch::age(const View& v, uint64_t now) const {
    if (v.lost || !v.t_ns || !now || v.t_ns > now + uint64_t(kClockMs * 1e6f)) return kInf;
    return now > v.t_ns ? float(double(now - v.t_ns) * 1e-9) : 0.0f;
}

bool SectorWatch::ok(size_t i, uint64_t now) const {
    if (i >= n_) return false;
    const bool front = std::cos(v_[i].yaw) > 0.5;                // within 60 degrees of straight ahead
    return age(v_[i], now) <= float(front ? chair::num::view_age_front : chair::num::view_age_other);
}

Sight SectorWatch::motion(uint64_t now, float v, float w) const {
    if (!std::isfinite(v) || !std::isfinite(w)) return Sight::stop;
    if (std::fabs(v) < 0.01f && std::fabs(w) < 0.01f) return Sight::fine;
    Sight s = Sight::fine;
    for (size_t i = 0; i < n_; ++i) if (!ok(i, now)) s = Sight::slow;
    // from a to b: the directions the motion leads to
    auto look = [&](double a, double b) {
        for (int k = 0; k <= 8; ++k) {
            const double dir = a + (b - a) * k / 8;
            float best = kInf;
            for (size_t i = 0; i < n_; ++i)
                if (std::fabs(chair::wrap(dir - v_[i].yaw)) <= v_[i].half_fov + 1e-3) best = std::min(best, age(v_[i], now));
            if (!(best <= float(chair::num::view_age_stop))) s = Sight::stop;
            else if (best > float(chair::num::view_age_front) && s == Sight::fine) s = Sight::slow;
        }
    };
    if (std::fabs(v) >= 0.05f) {
        const double end = std::clamp(0.5 * std::fabs(double(w)) * kLookAhead, 0.0, 0.8) * (w < 0 ? -1 : 1);
        const double mid = v > 0 ? 0 : chair::kPi;               // the way turns with the chair, ahead as backwards
        look(mid + std::min(0.0, end) - kCore, mid + std::max(0.0, end) + kCore);
    } else {                                                     // on the spot: the front swings to one side, the back to the other
        const double side = w > 0 ? 1 : -1;
        look(side * 0.8 - kCore, side * 0.8 + kCore);
        look(chair::kPi + side * 0.8 - kCore, chair::kPi + side * 0.8 + kCore);
    }
    return s;
}

}  // namespace ground
