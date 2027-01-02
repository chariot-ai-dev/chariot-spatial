#include "ground/pose_history.hh"

#include <algorithm>
#include <cmath>

namespace ground {

namespace {
constexpr double kSpeedMost = 5.0, kTurnMost = 6.0;              // beyond these it is no chair: nonsense, not a limit for driving
constexpr double kJumpM = 0.15, kJumpRad = 0.15;                 // what two samples may differ beyond their own motion
constexpr int kDoubts = 5;                                       // so many refused in a row: what is held is wrong, not they

bool sane(const chair::PoseAt& p) {
    return std::isfinite(p.p.x) && std::isfinite(p.p.y) && std::isfinite(p.p.heading) && std::isfinite(p.v) && std::isfinite(p.w) &&
           std::fabs(p.p.x) < 1e6 && std::fabs(p.p.y) < 1e6 && std::fabs(p.p.heading) < 1e3 &&
           std::fabs(p.v) <= kSpeedMost && std::fabs(p.w) <= kTurnMost &&
           std::isfinite(p.sigma_xy) && p.sigma_xy >= 0 && std::isfinite(p.sigma_heading) && p.sigma_heading >= 0 &&
           std::isfinite(p.clock_err_ms) && p.clock_err_ms >= 0;
}

// Motion with one speed and one turn rate (an arc): x and y it covers, from sin(a)/a and (1-cos(a))/a.
void arc(double a, double& s, double& c) {
    if (std::fabs(a) < 1e-4) { s = 1 - a * a / 6; c = a / 2; }
    else { s = std::sin(a) / a; c = (1 - std::cos(a)) / a; }
}
}  // namespace

PoseHistory::Added PoseHistory::take(const chair::PoseAt& p, bool restart) {
    if (restart) n_ = 0;
    ring_[head_] = p; ring_[head_].p.heading = chair::wrap(p.p.heading);
    head_ = (head_ + 1) % kSize; n_ = std::min(n_ + 1, kSize); doubts_ = 0;
    return restart ? Added::restarted : Added::taken;
}

PoseHistory::Added PoseHistory::add(const chair::PoseAt& p) {
    if (!p.t_ns) return Added::no_time;
    if (!sane(p)) return Added::nonsense;
    if (!n_) return take(p, true);
    const chair::PoseAt& l = back(0);
    if (p.t_ns <= l.t_ns) return ++doubts_ >= kDoubts ? take(p, true) : Added::old;
    if (p.epoch != l.epoch || p.t_ns - l.t_ns > 4 * kGapNs) return take(p, true);
    const double dt = double(p.t_ns - l.t_ns) * 1e-9;
    const double way = std::max(std::fabs(p.v), std::fabs(l.v)) * dt + 0.5 * dt * dt + kJumpM;
    const double turn = std::max(std::fabs(p.w), std::fabs(l.w)) * dt + dt * dt + kJumpRad;
    if (std::hypot(p.p.x - l.p.x, p.p.y - l.p.y) > way || std::fabs(chair::wrap(p.p.heading - l.p.heading)) > turn)
        return ++doubts_ >= kDoubts ? take(p, true) : Added::jump;
    return take(p, false);
}

bool PoseHistory::newest(chair::PoseAt& out) const {
    if (!n_) return false;
    out = back(0); return true;
}

bool PoseHistory::at(uint64_t t, chair::PoseAt& out) const {
    if (!n_ || !t || t < back(n_ - 1).t_ns) return false;
    const chair::PoseAt& l = back(0);
    if (t >= l.t_ns) {
        if (t - l.t_ns > kAheadNs) return false;
        const double dt = double(t - l.t_ns) * 1e-9, a = l.w * dt;
        double s, c; arc(a, s, c);
        out = l; out.t_ns = t;
        out.p = chair::compose(l.p, {l.v * dt * s, l.v * dt * c, a});
        // what braking and a change of the turn rate can do in this time and nobody has told yet
        out.sigma_xy = float(l.sigma_xy + 0.5 * chair::num::decel_sure * dt * dt);
        out.sigma_heading = float(l.sigma_heading + 0.5 * chair::num::turn_accel_max * dt * dt);
        return true;
    }
    size_t lo = 0, hi = n_ - 1;                                  // back(lo) is after t, back(hi) at or before it
    while (hi - lo > 1) { const size_t m = (lo + hi) / 2; (back(m).t_ns > t ? lo : hi) = m; }
    const chair::PoseAt &b = back(lo), &a = back(hi);
    if (a.t_ns == t) { out = a; return true; }
    if (b.t_ns - a.t_ns > kGapNs) return false;
    const double f = double(t - a.t_ns) / double(b.t_ns - a.t_ns);
    const chair::Pose2 d = chair::compose(chair::inverse(a.p), b.p);      // one even motion from a to b, a part of it
    double s1, c1, s2, c2; arc(d.heading, s1, c1); arc(f * d.heading, s2, c2);
    const double q = s1 * s1 + c1 * c1, ux = (s1 * d.x + c1 * d.y) / q, uy = (-c1 * d.x + s1 * d.y) / q;
    out = a; out.t_ns = t;
    out.p = chair::compose(a.p, {f * (s2 * ux - c2 * uy), f * (c2 * ux + s2 * uy), f * d.heading});
    out.v = float(a.v + f * (b.v - a.v)); out.w = float(a.w + f * (b.w - a.w));
    out.sigma_xy = std::max(a.sigma_xy, b.sigma_xy); out.sigma_heading = std::max(a.sigma_heading, b.sigma_heading);
    out.clock_err_ms = std::max(a.clock_err_ms, b.clock_err_ms);
    return true;
}

}  // namespace ground
