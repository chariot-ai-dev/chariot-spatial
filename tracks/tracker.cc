#include "tracks/tracker.hh"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "chair/numbers.hh"

namespace tracks {
namespace {

using chair::TrackKind;
constexpr int kTracks = 40, kRecords = 24, kDets = 64, kViews = 12, kKeys = 64;
constexpr double kGate1 = 9.0, kGate2 = 11.8;              // three sigma for one and for two dimensions

double sec(uint64_t a, uint64_t b) { return a >= b ? double(a - b) * 1e-9 : -double(b - a) * 1e-9; }

// ---- one filter: place and speed; standing and walking at once ------------------------------------------------------------
struct Gauss { double x[4], p[4][4]; };
struct Mix { Gauss g[2]; double mu[2]; };                  // 0 stands, 1 walks

void blend(const Mix& m, Gauss& o) {
    for (int i = 0; i < 4; ++i) o.x[i] = m.mu[0] * m.g[0].x[i] + m.mu[1] * m.g[1].x[i];
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j) {
            o.p[i][j] = 0;
            for (int k = 0; k < 2; ++k) o.p[i][j] += m.mu[k] * (m.g[k].p[i][j] + (m.g[k].x[i] - o.x[i]) * (m.g[k].x[j] - o.x[j]));
        }
}

// dt may be negative, for a look older than the first one kept: the place goes back, the uncertainty grows all the same
void step(Mix& m, double dt, const TrackerParams& c) {
    if (dt == 0) return;
    const double a = std::fabs(dt), l0 = 1 - std::exp(-a / c.stay_stand), l1 = 1 - std::exp(-a / c.stay_walk);
    const double go[2][2] = {{1 - l0, l0}, {l1, 1 - l1}};
    double n[2]; Gauss g[2];
    for (int j = 0; j < 2; ++j) {
        n[j] = m.mu[0] * go[0][j] + m.mu[1] * go[1][j];
        const double w[2] = {m.mu[0] * go[0][j] / n[j], m.mu[1] * go[1][j] / n[j]};
        for (int i = 0; i < 4; ++i) g[j].x[i] = w[0] * m.g[0].x[i] + w[1] * m.g[1].x[i];
        for (int i = 0; i < 4; ++i)
            for (int k = 0; k < 4; ++k) {
                g[j].p[i][k] = 0;
                for (int q = 0; q < 2; ++q) g[j].p[i][k] += w[q] * (m.g[q].p[i][k] + (m.g[q].x[i] - g[j].x[i]) * (m.g[q].x[k] - g[j].x[k]));
            }
        if (j == 1) for (int i = 2; i < 4; ++i) g[j].p[i][i] += w[0] * c.start_v * c.start_v;
    }
    // stands: no speed at all; the place wanders a little
    Gauss& s = g[0];
    s.x[2] = s.x[3] = 0;
    for (int i = 0; i < 4; ++i) for (int k = 0; k < 4; ++k) if (i > 1 || k > 1) s.p[i][k] = i == k ? 1e-4 : 0;
    s.p[0][0] += c.stand_q * a; s.p[1][1] += c.stand_q * a;
    // walks: nearly the same speed
    Gauss& v = g[1];
    for (int i = 0; i < 2; ++i) v.x[i] += dt * v.x[i + 2];
    for (int i = 0; i < 2; ++i) for (int k = 0; k < 4; ++k) v.p[i][k] += dt * v.p[i + 2][k];
    for (int i = 0; i < 4; ++i) for (int k = 0; k < 2; ++k) v.p[i][k] += dt * v.p[i][k + 2];
    for (int i = 0; i < 2; ++i) {                          // unseen, its speed gets no less sure than that of any walker
        const double q = c.walk_q * std::clamp(1 - v.p[i + 2][i + 2] / (c.any_v * c.any_v), 0.0, 1.0);
        v.p[i][i] += q * a * a * a / 3; v.p[i + 2][i + 2] += q * a;
        v.p[i][i + 2] += q * dt * a / 2; v.p[i + 2][i] += q * dt * a / 2;
    }
    m.g[0] = g[0]; m.g[1] = g[1]; m.mu[0] = n[0]; m.mu[1] = n[1];
}

// One scalar measurement with the row h over the place; returns the log of its likelihood.
double correct(Gauss& g, double hx, double hy, double e, double var) {
    double ph[4];
    for (int i = 0; i < 4; ++i) ph[i] = g.p[i][0] * hx + g.p[i][1] * hy;
    const double s = hx * ph[0] + hy * ph[1] + var;
    for (int i = 0; i < 4; ++i) g.x[i] += ph[i] / s * e;
    for (int i = 0; i < 4; ++i) for (int k = i; k < 4; ++k) g.p[i][k] = g.p[k][i] = g.p[i][k] - ph[i] * ph[k] / s;
    return -0.5 * (e * e / s + std::log(s));
}

// ---- what is kept of a look at one person ------------------------------------------------------------------------------------
enum Source { kFoot, kNet, kStereo, kSources };
struct Seen {
    double edge = 0;                                       // m: the foot distance is a guess between outline and picture edge, one sigma; 0: it was seen
    uint64_t t = 0;
    double ox = 0, oy = 0;                                 // the lens, odom
    double b = 0, vb = 0;                                  // direction, odom; vb 0: none
    double r[kSources] = {0, 0, 0}, vr[kSources] = {0, 0, 0};      // distances; 0: none
    double lo = 0, hi = 0;                                 // the middle is not nearer and not farther than this; hi 0: no such bounds
    double rim = 0, side = 0;                              // the picture's side cuts it: the edge that is seen, and on which side of it (+1 left) the middle lies
    bool cut = false;                                      // by one side of the picture
    bool first = true;                                     // of its moment: what the course filter takes
};

void polar(const double* x, const Seen& z, double& r, double& b, double& ux, double& uy) {
    const double dx = x[0] - z.ox, dy = x[1] - z.oy;
    r = std::max(0.05, std::hypot(dx, dy)); b = std::atan2(dy, dx); ux = dx / r; uy = dy / r;
}

// The line that touches the body runs along the edge that is seen. How far the middle lies beside it depends on the distance,
// so the edge is compared and not the middle: taken at the distance believed so far, it would draw the track nearer and nearer.
double turn_to(const Seen& z, double r, double b, double R) { return z.side == 0 ? chair::wrap(z.b - b) : chair::wrap(z.rim + z.side * std::asin(std::min(1.0, R / std::max(r, R))) - b); }
double with_r(const Seen& z, double r, double R) { return z.side == 0 ? 0 : z.side * R / (r * std::sqrt(std::max(r * r - R * R, 0.25 * R * R))); }

struct Full { Mix m; Course c; uint64_t course_t; double floor; };      // floor: m2 along the line of sight that no number of looks takes away
struct Record { Seen z; Full s; };                         // s: after z

// What stays of each source's error however often it is asked: a tilted chair for the feet, the pair's angles for two
// views, and for the network most of its error, which belongs to the person.
double floor_of(int source, const Seen& z, const PersonError& net) {
    const double r = z.r[source];
    const double s = source == kFoot ? std::max(z.edge, 0.04 + 0.006 * r * r) : source == kStereo ? 0.04 + 0.004 * r * r : PersonError::stays * double(net.sigma_rel(float(r))) * r;
    return s * s;
}

// the distances of one look joined; false: there is none
bool joined(const Seen& z, double& r, double& var) {
    double w = 0, q = 0;
    for (int k = 0; k < kSources; ++k) if (z.vr[k] > 0) { w += 1 / z.vr[k]; q += z.r[k] / z.vr[k]; }
    if (!(w > 0)) return false;
    r = q / w; var = 1 / w; return true;
}

void place(const Seen& z, double r, double vr, double sway, double& x, double& y, double R[3]) {
    const double c = std::cos(z.b), s = std::sin(z.b), vt = z.vb * r * r + sway * sway;
    x = z.ox + r * c; y = z.oy + r * s;
    R[0] = vr * c * c + vt * s * s; R[1] = (vr - vt) * c * s; R[2] = vr * s * s + vt * c * c;
}

// A normal distribution cut off at a and b (in sigmas): what share of it was inside, and mean and variance of what is left.
double inside(double a, double b, double& mean, double& var) {
    a = std::max(a, -8.0); b = std::min(b, 8.0);
    const double pa = std::exp(-0.5 * a * a) / std::sqrt(2 * chair::kPi), pb = std::exp(-0.5 * b * b) / std::sqrt(2 * chair::kPi);
    const double in = 0.5 * (std::erf(b / std::sqrt(2.0)) - std::erf(a / std::sqrt(2.0)));
    if (!(in > 1e-4)) { mean = std::clamp(0.0, std::min(a, b), std::max(a, b)); var = 0.05; return std::max(0.0, in); }
    mean = (pa - pb) / in; var = std::clamp(1 + (a * pa - b * pb) / in - mean * mean, 0.01, 1.0);
    return in;
}

void apply(Full& f, const Seen& z, const TrackerParams& c, bool wheels) {
    Gauss a; blend(f.m, a);
    double ll[2] = {0, 0};
    const double R = c.group.body;
    double r, b, ux, uy;
    // Somebody who stops or turns at once is far from where the filter expects it, and sure of that. When the direction, or
    // two distances alike, say so, the speed and the place are taken to be less well known, and the look is not refused.
    if (z.vb > 0) {
        polar(a.x, z, r, b, ux, uy);
        const double e = turn_to(z, r, b, R) * r, s = uy * uy * a.p[0][0] - 2 * ux * uy * a.p[0][1] + ux * ux * a.p[1][1] + z.vb * r * r + c.sway * c.sway;
        const double l = ux * ux * a.p[0][0] + 2 * ux * uy * a.p[0][1] + uy * uy * a.p[1][1] + c.sway * c.sway;
        const double ef = z.r[kFoot] - r, en = z.r[kNet] - r;
        const bool along = z.vr[kFoot] > 0 && z.vr[kNet] > 0 && ef * en > 0 && ef * ef > 4 * (l + z.vr[kFoot]) && en * en > 2 * (l + z.vr[kNet]);
        if (e * e > 5 * s || along) {
            for (Gauss& g : f.m.g) for (int i = 0; i < 2; ++i) g.p[i][i] += c.turn_m * c.turn_m;
            for (int i = 2; i < 4; ++i) f.m.g[1].p[i][i] += c.start_v * c.start_v;
            blend(f.m, a);
        }
    }
    if (z.vb > 0) {
        polar(a.x, z, r, b, ux, uy);
        const double v = z.vb + c.sway * c.sway / (r * r), e = turn_to(z, r, b, R);
        const double s = (uy * uy * a.p[0][0] - 2 * ux * uy * a.p[0][1] + ux * ux * a.p[1][1]) / (r * r) + v;
        if (e * e < 2 * kGate2 * s)
            for (int k = 0; k < 2; ++k) {
                double rk, bk, x, y; polar(f.m.g[k].x, z, rk, bk, x, y);
                const double h = with_r(z, rk, R); ll[k] += correct(f.m.g[k], -y / rk + h * x, x / rk + h * y, turn_to(z, rk, bk, R), v);
            }
    }
    // Its feet are below the picture: that is a bound and no place. What was believed is cut off there and keeps its width
    // inside: on the bound itself it would be the farthest it can be. Its speed learns, too: who is inside by now came faster.
    if (z.hi > 0) {
        const double half = 0.5 * (z.hi - z.lo), most = std::max(0.04 * 0.04, half * half / 3), soft = std::hypot(0.04, c.sway);
        for (int k = 0; k < 2; ++k) {
            Gauss& g = f.m.g[k];
            double rk, bk, x, y; polar(g.x, z, rk, bk, x, y);
            const auto along = [&] { return x * x * g.p[0][0] + 2 * x * y * g.p[0][1] + y * y * g.p[1][1]; };
            const double e = std::clamp(rk, z.lo, z.hi) - rk;
            if (e != 0) { g.p[0][0] += e * e * x * x; g.p[0][1] += e * e * x * y; g.p[1][0] += e * e * x * y; g.p[1][1] += e * e * y * y; }      // it was wrong by so much
            const double l = along() + soft * soft, sd = std::sqrt(l);
            double mean, var;
            const double in = inside((z.lo - rk) / sd, (z.hi - rk) / sd, mean, var);
            ll[k] += std::log(std::max(in, 1e-6));
            if (in > c.bound_sure || !(var < 0.999)) continue;      // enough of it is inside: the same bound again teaches nothing
            const double v = l * var / (1 - var);          // the measurement that makes exactly this of it
            correct(g, x, y, sd * mean * (l + v) / l, v + soft * soft);
        }
        f.floor = std::min(f.floor, most);
    }
    for (int q = kSources - 1; q >= 0; --q) {              // the surest first
        if (!(z.vr[q] > 0)) continue;
        // one bad distance is left out, for both motions alike; the direction stays
        Mix t = f.m; const double top = std::max(ll[0], ll[1]);
        for (int k = 0; k < 2; ++k) t.mu[k] *= std::exp(ll[k] - top);
        const double sum = t.mu[0] + t.mu[1];
        if (sum > 0) { t.mu[0] /= sum; t.mu[1] /= sum; } else t = f.m;
        blend(t, a); polar(a.x, z, r, b, ux, uy);
        if (q == kNet && r < c.blind_m && z.r[q] > r) continue;      // no witness there: it would push the person away
        // what the track rests on may be worse than this source: then it is that much less sure than it thinks
        const double own = floor_of(q, z, c.group.error), more = std::max(0.0, f.floor - own);
        a.p[0][0] += more * ux * ux; a.p[0][1] += more * ux * uy; a.p[1][1] += more * uy * uy;
        const double v = z.vr[q] + c.sway * c.sway, e = z.r[q] - r, loose = std::min(f.floor, own) + std::max(0.0, own - f.floor);
        const double s = ux * ux * a.p[0][0] + 2 * ux * uy * a.p[0][1] + uy * uy * a.p[1][1] + v;
        if (e * e > kGate1 * (s + loose)) continue;
        if (more > 0) for (Gauss& g : f.m.g) { g.p[0][0] += more * ux * ux; g.p[0][1] += more * ux * uy; g.p[1][0] += more * ux * uy; g.p[1][1] += more * uy * uy; }
        f.floor = std::min(f.floor, own);
        for (int k = 0; k < 2; ++k) {
            double rk, bk, x, y; polar(f.m.g[k].x, z, rk, bk, x, y);
            ll[k] += correct(f.m.g[k], x, y, z.r[q] - rk, v);
        }
    }
    const double top = std::max(ll[0], ll[1]);
    double sum = 0;
    for (int k = 0; k < 2; ++k) { f.m.mu[k] = std::max(0.02, f.m.mu[k] * std::exp(ll[k] - top)); sum += f.m.mu[k]; }
    for (double& m : f.m.mu) m /= sum;

    f.c.wheels = wheels;
    if (z.first && z.vb > 0) {
        double d, vd, x, y, R[3];
        if (!joined(z, d, vd)) { blend(f.m, a); polar(a.x, z, d, b, ux, uy); vd = 9.0; }    // along the line of sight this says nothing
        place(z, d, vd, c.sway, x, y, R);
        f.c.see(x, y, sec(z.t, f.course_t), R[0], R[1], R[2]);
        if (z.t > f.course_t) f.course_t = z.t;
    }
}

struct One {                                               // a track
    uint32_t id = 0;
    TrackKind kind = TrackKind::unknown;
    float votes[5] = {0, 0, 0, 0, 0};
    float width = 0;
    uint32_t looks = 0;
    uint64_t seen = 0, checked = 0;
    double unseen = 0;                                     // s it was missed in plain sight
    int n = 0;
    Record rec[kRecords];                                  // by time
};

struct Found {                                             // a detection in odom
    Detection d; Seen z;
    bool ranged = false;
    double x = 0, y = 0, R[3] = {0, 0, 0};
    int group = -1, view = 0;
};
struct Group { double x, y, R[3]; int first; TrackKind kind; uint64_t t; int track; };

bool people(TrackKind k) { return k == TrackKind::person || k == TrackKind::cyclist || k == TrackKind::unknown; }
bool fits(TrackKind a, TrackKind b) { return people(a) == people(b) || a == TrackKind::unknown || b == TrackKind::unknown; }

// m from a point of the chair to its outline in this direction
double outline(double x, double y, double b) {
    namespace num = chair::num;
    const double c = std::cos(b), s = std::sin(b);
    const double tx = c > 1e-6 ? (num::hull_front - x) / c : c < -1e-6 ? (-num::hull_rear - x) / c : 1e9;
    const double ty = s > 1e-6 ? (num::hull_side - y) / s : s < -1e-6 ? (-num::hull_side - y) / s : 1e9;
    return std::max(0.0, std::min(tx, ty));
}

// A round body of which the picture's side cuts a part off. Its visible edge is the line that touches it, so the middle lies
// half its width further in, and what was measured is its flank and not its nearest point.
// s: m to a point of it that lies `in` rad from the visible edge -> m to the middle
double middle(double s, double in, double R) {
    double r = s + R;
    for (int k = 0; k < 8; ++k) {
        const double a = std::max(0.0, std::asin(std::min(1.0, R / std::max(r, R))) - in), q = R * R - s * s * std::sin(a) * std::sin(a);
        r = s * std::cos(a) + std::sqrt(std::max(0.0, q));
    }
    return r;
}

double apart(double dx, double dy, double a, double b, double c) {     // squared, in sigmas
    const double det = a * c - b * b;
    return det > 0 ? (c * dx * dx - 2 * b * dx * dy + a * dy * dy) / det : 1e18;
}

}  // namespace

struct Tracker::State {
    TrackerParams p;
    One t[kTracks];
    int n = 0;
    uint32_t next = 1, epoch = 0;
    bool any = false;
    uint64_t newest = 0;
    chair::PoseAt pose;                                    // at the newest look
    struct Key { uint64_t t; uint32_t view; uint8_t cam; float yaw; } key[kKeys] = {};
    int keys = 0;
    Found f[kDets]; int nf = 0;
    Group g[kDets]; int ng = 0;
    Unplaced lost[kDets]; int nlost = 0;
    TrackerCounts c;
    uint8_t both[kTracks][kTracks] = {};                   // how often these two were seen in one picture of late: then they are two
    double cost[kTracks + 1][kDets + kTracks + 1];

    void clear() { n = 0; any = false; newest = 0; keys = 0; nlost = 0; std::memset(key, 0, sizeof key); }

    One* find(uint32_t id) { for (int i = 0; i < n; ++i) if (t[i].id == id) return &t[i]; return nullptr; }

    void state_at(const One& o, uint64_t when, Full& out) const {
        int k = o.n - 1;
        while (k > 0 && o.rec[k].z.t > when) --k;
        out = o.rec[k].s;
        const double dt = sec(when, o.rec[k].z.t);
        step(out.m, dt, p);
        out.floor = std::min(4.0, out.floor * (1 + std::fabs(dt) / 0.5));
    }

    void begin(Full& s, const Seen& z, double x, double y, const double R[3], bool wheels) const {
        for (int k = 0; k < 2; ++k) {
            Gauss& q = s.m.g[k];
            std::memset(&q, 0, sizeof q);
            q.x[0] = x; q.x[1] = y; q.p[0][0] = R[0]; q.p[0][1] = q.p[1][0] = R[1]; q.p[1][1] = R[2];
            q.p[2][2] = q.p[3][3] = k ? (z.cut ? p.cut_v * p.cut_v : 0.5) : 1e-4;
            s.m.mu[k] = z.cut ? (k ? p.cut_walks : 1 - p.cut_walks) : 0.5;
        }
        s.c.start(x, y, 0, 0, wheels, std::sqrt(0.5 * (R[0] + R[2])));
        s.course_t = z.t; s.floor = 4.0;
        for (int k = 0; k < kSources; ++k) if (z.vr[k] > 0) s.floor = std::min(s.floor, floor_of(k, z, p.group.error));
    }

    bool put(One& o, const Seen& z) {                      // at its time, and the later ones again
        int k = o.n;
        while (k > 0 && o.rec[k - 1].z.t > z.t) --k;
        if (k == 0) { ++c.too_late; return false; }        // older than all that is kept of it
        if (o.n == kRecords) {
            std::memmove(&o.rec[0], &o.rec[1], sizeof(Record) * (kRecords - 1)); --o.n; --k;
            if (k == 0) { ++c.too_late; return false; }
        }
        std::memmove(static_cast<void*>(&o.rec[k + 1]), &o.rec[k], sizeof(Record) * (o.n - k)); ++o.n;
        o.rec[k].z = z;
        for (int i = k; i < o.n; ++i) {
            Full s = o.rec[i - 1].s;
            step(s.m, sec(o.rec[i].z.t, o.rec[i - 1].z.t), p);
            s.floor = std::min(4.0, s.floor * (1 + sec(o.rec[i].z.t, o.rec[i - 1].z.t) / 0.5));      // an old good distance is worth less
            apply(s, o.rec[i].z, p, o.kind == TrackKind::cyclist || o.kind == TrackKind::vehicle);
            o.rec[i].s = s;
        }
        return true;
    }

    void vote(One& o, const Detection& d) {
        for (float& v : o.votes) v *= 0.9f;
        if (d.kind != TrackKind::unknown) o.votes[int(d.kind)] += d.conf + 0.1f;
        int best = 0;
        for (int k = 1; k < 5; ++k) if (o.votes[k] > (best ? o.votes[best] : 0)) best = k;
        if (best) o.kind = TrackKind(best);
        if (d.width > 0 && !d.cut_left && !d.cut_right) o.width += (o.width > 0 ? 0.1f : 1.0f) * (d.width - o.width);
    }

    // m to a person who is followed, stands in this direction and is nearer than reach; 0: none
    double followed_near(uint64_t when, double ox, double oy, double b, double reach) const {
        for (int k = 0; k < n; ++k) {
            if (t[k].looks < 2 || !people(t[k].kind)) continue;
            Full f; state_at(t[k], when, f);
            Gauss a; blend(f.m, a);
            const double dx = a.x[0] - ox, dy = a.x[1] - oy, r = std::hypot(dx, dy);
            // with a margin: the track has its own error, and parts of a near person read too far begin tracks of nobody
            if (r < reach && std::fabs(chair::wrap(std::atan2(dy, dx) - b)) < std::atan2(0.35, r)) return std::max(0.05, r);
        }
        return 0;
    }

    bool seen_before(const meteor::NetView& v) {           // the same picture again is not a new look
        for (const Key& k : key) if (k.t == v.t_ns && k.view == v.view && k.cam == v.camera && k.yaw == v.yaw) return true;
        key[keys++ % kKeys] = {v.t_ns, v.view, v.camera, v.yaw};
        return false;
    }

    void assign();
    bool in_plain_sight(const meteor::NetView& v, const ViewAxes& ax, const chair::PoseAt& q, const Gauss& a) const;
};

// Groups to tracks, the cheapest sum over all (the Hungarian method, rows = tracks). A track may stay without.
void Tracker::State::assign() {
    const int R = n, C = ng + n;
    if (!R || !ng) return;
    for (int i = 1; i <= R; ++i) {
        for (int j = 1; j <= C; ++j) cost[i][j] = j > ng ? (j - ng == i ? 20.0 : 1e6) : 1e6;
        for (int j = 1; j <= ng; ++j) {
            const Group& q = g[j - 1];
            if (!fits(q.kind, t[i - 1].kind)) continue;
            Full s; state_at(t[i - 1], q.t, s);
            Gauss a; blend(s.m, a);
            double r, b, ux, uy; polar(a.x, f[q.first].z, r, b, ux, uy);
            const double s0 = a.p[0][0] + q.R[0] + s.floor * ux * ux, s1 = a.p[0][1] + q.R[1] + s.floor * ux * uy, s2 = a.p[1][1] + q.R[2] + s.floor * uy * uy;
            const double d2 = apart(q.x - a.x[0], q.y - a.x[1], s0, s1, s2), play = p.turn_m * p.turn_m;
            // a track known badly must not take what belongs to one known well
            if (apart(q.x - a.x[0], q.y - a.x[1], s0 + play, s1, s2 + play) < kGate2) cost[i][j] = std::min(d2, 14.0) + std::clamp(std::log(s0 * s2 - s1 * s1) + 9.0, -4.0, 7.0) * 0.5;      // never above the 20 of staying alone
        }
    }
    double u[kTracks + 1] = {}, v[kDets + kTracks + 1] = {};
    int at[kDets + kTracks + 1] = {}, way[kDets + kTracks + 1] = {};
    for (int i = 1; i <= R; ++i) {
        double low[kDets + kTracks + 1]; bool used[kDets + kTracks + 1] = {};
        for (int j = 0; j <= C; ++j) low[j] = 1e18;
        int j0 = 0; at[0] = i;
        do {
            used[j0] = true;
            const int i0 = at[j0]; int j1 = 0; double delta = 1e18;
            for (int j = 1; j <= C; ++j) {
                if (used[j]) continue;
                const double cur = cost[i0][j] - u[i0] - v[j];
                if (cur < low[j]) { low[j] = cur; way[j] = j0; }
                if (low[j] < delta) { delta = low[j]; j1 = j; }
            }
            for (int j = 0; j <= C; ++j) if (used[j]) { u[at[j]] += delta; v[j] -= delta; } else low[j] -= delta;
            j0 = j1;
        } while (at[j0]);
        do { const int j1 = way[j0]; at[j0] = at[j1]; j0 = j1; } while (j0);
    }
    for (int j = 1; j <= ng; ++j) if (at[j] && cost[at[j]][j] < 20.0) g[j - 1].track = at[j] - 1;
}

// Would this view have shown it? Only where the picture is open at least as far as it stands.
bool Tracker::State::in_plain_sight(const meteor::NetView& v, const ViewAxes& ax, const chair::PoseAt& q, const Gauss& a) const {
    const chair::Pose2 b = chair::compose(chair::inverse(q.p), {a.x[0], a.x[1], 0});
    const double dx = b.x - v.cam_x, dy = b.y - v.cam_y, r = std::hypot(dx, dy);
    if (r < p.blind_m || r > 7.0) return false;
    const double s = std::sqrt(std::max(0.0, 0.5 * (a.p[0][0] + a.p[1][1]))), side = std::max(0.12, s);
    int open = 0;
    for (int i = -1; i <= 1; ++i)
        for (int k = 0; k < 3; ++k) {
            const double z = (k == 0 ? 0.4 : k == 1 ? 0.9 : 1.3) - v.cam_z, x = dx - i * side * dy / r, y = dy + i * side * dx / r;
            double cu, cv;
            if (!ax.cell(x, y, z, cu, cv) || cu < 0 || cv < 0 || cu >= v.w || cv >= v.h) continue;
            const int c0 = int(cv) * v.w + int(cu);
            const chair::Cls cl = chair::Cls(v.cls[c0]);
            if (cl == chair::Cls::unknown || cl == chair::Cls::person || cl == chair::Cls::mobility) continue;    // cannot say
            const double d = v.dist_m[c0];
            if (d > 0 && (d >= meteor::kFarM || d > std::sqrt(r * r + z * z) + std::max(0.5, 2 * s))) ++open;
            else if (d <= 0 && cl == chair::Cls::floor && k == 0) ++open;
        }
    return open >= 6;
}

Tracker::Tracker(const TrackerParams& p) : s_(new State) { s_->p = p; }
Tracker::~Tracker() = default;
Tracker::Tracker(Tracker&&) noexcept = default;
Tracker& Tracker::operator=(Tracker&&) noexcept = default;
const TrackerCounts& Tracker::counts() const { return s_->c; }
void Tracker::clear() { s_->clear(); }

void Tracker::look(const meteor::NetView* v, int n, const ground::PoseHistory& poses) {
    State& s = *s_;
    const TrackerParams& p = s.p;
    if (!v || n <= 0) return;
    n = std::min(n, kViews);
    chair::PoseAt pose[kViews]; bool use[kViews] = {};
    Detection det[kMaxDetections];
    s.nf = s.ng = 0;
    bool fresh = false;
    for (int i = 0; i < n; ++i) {
        if (!v[i].ok() || int(v[i].w) * v[i].h > kMaxCells || v[i].w > kMaxWide) { ++s.c.bad_view; continue; }
        if (!poses.at(v[i].t_ns, pose[i]) || !std::isfinite(pose[i].p.x + pose[i].p.y + pose[i].p.heading)) { ++s.c.no_pose; continue; }
        if (s.any && pose[i].epoch != s.epoch) {           // another odometry frame: nothing older may be joined with it
            if (v[i].t_ns <= s.newest) { ++s.c.too_late; continue; }
            s.clear(); ++s.c.resets;
            for (int k = 0; k < i; ++k) use[k] = false;
            s.nf = 0;
        }
        if (s.any && sec(s.newest, v[i].t_ns) > p.late_s) { ++s.c.too_late; continue; }
        if (s.seen_before(v[i])) { ++s.c.same_view; continue; }
        use[i] = true; ++s.c.looks;
        s.epoch = pose[i].epoch; s.any = true;
        if (v[i].t_ns > s.newest) { s.newest = v[i].t_ns; s.pose = pose[i]; fresh = true; }

        const chair::PoseAt& q = pose[i];
        const int m = group(v[i], p.group, det, kMaxDetections);
        for (int k = 0; k < m; ++k) {
            const Detection& d = det[k];
            if (d.kind == TrackKind::unknown || d.far) continue;      // a bicycle that nobody rides is the map's
            const chair::Pose2 lens = chair::compose(q.p, {v[i].cam_x, v[i].cam_y, 0});
            double to = chair::wrap(q.p.heading + d.bearing), rim = 0, side = 0; const double R = p.group.body;
            // Somebody followed stands there, very near: a longer distance from the network is left out.
            const double near = s.followed_near(v[i].t_ns, lens.x, lens.y, to, p.blind_m + 0.2);
            Detection e = d;
            double hi = e.nearer_than > 0 ? e.nearer_than + R : 0;      // of its middle
            if (e.cut_left != e.cut_right && people(e.kind) && !e.divided) {
                const double span = e.left - e.right;
                auto in = [&](float a) { return std::clamp(double(chair::wrap(e.cut_left ? a - e.right : e.left - a)), 0.0, span); };      // from the edge that is seen
                if (e.foot > 0) e.foot = float(middle(e.foot_m, in(e.foot_at), R));
                if (e.dist > 0) e.dist = float(middle(e.dist - 0.9 * R, in(e.cells_at), R));
                if (hi > 0) hi = middle(hi - R, span, R);
                const double r = e.foot > 0 ? e.foot : e.dist > 0 ? e.dist : near > 0 ? near : hi, half = std::asin(std::min(1.0, R / std::max(r, R)));
                if (span < 2 * half) { side = e.cut_left ? 1 : -1; rim = chair::wrap(q.p.heading + (e.cut_left ? e.right : e.left)); e.bearing = float(chair::wrap(e.cut_left ? e.right + half : e.left - half)); }
                to = chair::wrap(q.p.heading + e.bearing);
            }
            const double out = outline(v[i].cam_x, v[i].cam_y, e.bearing) + R;
            // So is that of a narrow piece of the same body, which would begin a track of nobody beside it.
            const bool piece = near > 0 && !e.cut_left && !e.cut_right && e.foot <= 0 && e.left - e.right < std::asin(std::min(1.0, R / near));
            if (near > 0 && e.dist > (piece ? near - R : near)) e.dist = e.dist_sigma = 0;
            if (hi > 0) hi = std::max(hi, out);
            const bool bound = e.foot <= 0 && hi > 0;
            if (bound && e.dist <= 0 && s.followed_near(v[i].t_ns, lens.x, lens.y, to, hi + 0.5) <= 0) {
                // nobody knows more: in the middle between the chair's outline and the bound, with that error
                e.foot = float(0.5 * (out + hi)); e.foot_sigma = float(std::max(0.05, 0.29 * (hi - out)));
            }
            const double at = e.foot > 0 ? e.foot : e.dist > 0 ? e.dist : hi > 0 ? hi : 1e9;
            if (near <= 0 && at < out - 0.1) { ++s.c.own_hull; continue; }      // the rider's own knees and the chair itself
            if (s.nf == kDets) { ++s.c.full; break; }
            Found& f = s.f[s.nf++];
            f = Found{}; f.d = e; f.view = i;
            const double clock = std::max(0.0f, q.clock_err_ms) * 1e-3;
            Seen& z = f.z;
            if (bound) { z.lo = out; z.hi = hi; }
            z.t = e.t_ns; z.ox = lens.x; z.oy = lens.y; z.b = to; z.rim = rim; z.side = side; z.cut = e.cut_left != e.cut_right;
            z.vb = double(e.sigma_b) * e.sigma_b + std::pow(clock * q.w, 2);
            const double move = std::pow(clock * q.v, 2);
            if (e.foot > 0) { z.r[kFoot] = e.foot; z.vr[kFoot] = p.repeat_foot * e.foot_sigma * e.foot_sigma + move; if (d.foot <= 0) z.edge = e.foot_sigma; }
            if (e.dist > 0) { z.r[kNet] = e.dist; z.vr[kNet] = p.group.error.repeat() * e.dist_sigma * e.dist_sigma + move; }
            if (e.cut_left || e.cut_right) {
                // Only a part of it: the middle comes from a width that nobody measured, and every look repeats that error.
                // Two views from both sides would make a distance of it, so it counts little.
                double r = e.dist > 0 ? e.dist : e.foot > 0 ? e.foot : 1.0;
                z.vb += std::pow((side != 0 ? 0.35 : 0.15) / std::max(0.3, r), 2);
            }
            double r, vr;
            Seen once = z; once.vr[kFoot] /= p.repeat_foot; once.vr[kNet] /= p.group.error.repeat();      // what this one look knows
            f.ranged = joined(once, r, vr);
            if (f.ranged) place(once, r, vr, p.sway, f.x, f.y, f.R);
        }
    }

    // One person in several views of one moment is one: joined before the tracks are asked.
    for (int i = 0; i < s.nf; ++i) {
        Found& a = s.f[i];
        if (!a.ranged) continue;
        int best = -1; double low = kGate2;
        for (int j = 0; j < s.ng; ++j) {
            const Group& g = s.g[j];
            if (!fits(g.kind, a.d.kind) || std::fabs(sec(g.t, a.z.t)) > 0.05) continue;
            bool same = false;
            for (int k = 0; k < i; ++k) same |= s.f[k].group == j && s.f[k].view == a.view;
            const double dx = a.x - g.x, dy = a.y - g.y, d2 = apart(dx, dy, g.R[0] + a.R[0] + 0.01, g.R[1] + a.R[1], g.R[2] + a.R[2] + 0.01);
            if (!same && d2 < low && dx * dx + dy * dy < 1.0) { low = d2; best = j; }
        }
        if (best < 0) {
            a.group = s.ng;
            s.g[s.ng++] = {a.x, a.y, {a.R[0], a.R[1], a.R[2]}, i, a.d.kind, a.z.t, -1};
            continue;
        }
        Group& g = s.g[best]; a.group = best;
        const double dg = g.R[0] * g.R[2] - g.R[1] * g.R[1], da = a.R[0] * a.R[2] - a.R[1] * a.R[1];
        const double i0 = g.R[2] / dg + a.R[2] / da, i1 = -g.R[1] / dg - a.R[1] / da, i2 = g.R[0] / dg + a.R[0] / da, det2 = i0 * i2 - i1 * i1;
        const double vx = (g.R[2] * g.x - g.R[1] * g.y) / dg + (a.R[2] * a.x - a.R[1] * a.y) / da;
        const double vy = (-g.R[1] * g.x + g.R[0] * g.y) / dg + (-a.R[1] * a.x + a.R[0] * a.y) / da;
        g.R[0] = i2 / det2; g.R[1] = -i1 / det2; g.R[2] = i0 / det2;
        g.x = g.R[0] * vx + g.R[1] * vy; g.y = g.R[1] * vx + g.R[2] * vy;
    }

    s.assign();
    bool hit[kTracks + kDets] = {};
    bool fed[kTracks][kViews] = {};                        // and by which view
    const int had = s.n;
    auto give = [&](int k, Found& f, bool first) {
        One& o = s.t[k];
        // two views out of the same picture say the same: only the first counts
        for (int i = 0; i < n; ++i) if (fed[k][i] && v[i].camera == v[f.view].camera && v[i].t_ns == v[f.view].t_ns) { fed[k][f.view] = true; return; }
        f.z.first = first;
        if (!s.put(o, f.z)) return;
        fed[k][f.view] = true;
        s.vote(o, f.d);
        if (!hit[k]) { ++o.looks; hit[k] = true; }
        if (f.z.t > o.seen) o.seen = f.z.t;
        o.unseen = 0;
    };
    for (int i = 0; i < s.nf; ++i) {
        Found& f = s.f[i];
        if (f.group >= 0 && s.g[f.group].track >= 0) give(s.g[f.group].track, f, s.g[f.group].first == i);
    }
    // Without a distance, or left over from another view than the one that fed the track: to the nearest that fits.
    for (int i = 0; i < s.nf; ++i) {
        Found& f = s.f[i];
        if (f.group >= 0 && s.g[f.group].track >= 0) continue;
        int best = -1; double low = f.ranged ? kGate2 : kGate1;
        for (int k = 0; k < had; ++k) {
            if (fed[k][f.view] || !fits(s.t[k].kind, f.d.kind) || (f.ranged && !hit[k])) continue;
            Full st; s.state_at(s.t[k], f.z.t, st);
            Gauss a; blend(st.m, a);
            double d2;
            if (f.ranged) {
                if (std::hypot(f.x - a.x[0], f.y - a.x[1]) > 0.7) continue;
                d2 = apart(f.x - a.x[0], f.y - a.x[1], a.p[0][0] + f.R[0] + 0.01, a.p[0][1] + f.R[1], a.p[1][1] + f.R[2] + 0.01);
            } else {
                double r, b, ux, uy; polar(a.x, f.z, r, b, ux, uy);
                if (f.d.nearer_than > 0 && r > f.d.nearer_than + p.group.body + 0.5) continue;
                const double e = chair::wrap(f.z.b - b), wide = r < p.blind_m ? 0.12 : p.sway;      // near, a part of a person is seen
                d2 = e * e / (f.z.vb + (wide * wide + uy * uy * a.p[0][0] - 2 * ux * uy * a.p[0][1] + ux * ux * a.p[1][1]) / (r * r));
            }
            if (d2 < low) { low = d2; best = k; }
        }
        if (best >= 0) { if (f.group >= 0) s.g[f.group].track = best; give(best, f, !hit[best]); }
    }
    if (fresh) s.nlost = 0;
    for (int i = 0; i < s.nf; ++i) {
        const Found& f = s.f[i];
        if (f.ranged) continue;
        bool taken = false;
        for (int k = 0; k < had; ++k) for (int q = 0; q < s.t[k].n; ++q) taken |= s.t[k].rec[q].z.t == f.z.t && s.t[k].rec[q].z.b == f.z.b;
        if (!taken && fresh && s.nlost < kDets) s.lost[s.nlost++] = {f.z.t, f.d.kind, float(f.z.ox), float(f.z.oy), float(f.z.b), f.d.nearer_than};
    }

    // New ones. Only with a distance, and not from a late picture: the newer ones have shown or not shown it already.
    for (int j = 0; j < s.ng; ++j) {
        const Group& g = s.g[j];
        if (g.track >= 0 || sec(s.newest, g.t) > 0.1) continue;
        int k = s.n;
        if (k == kTracks) {                                // full: the farthest one that was seen only once goes, or nobody
            k = -1; double far = 0;
            for (int i = 0; i < s.n; ++i) {
                const double* x = s.t[i].rec[s.t[i].n - 1].s.m.g[1].x;
                const double d = std::hypot(x[0] - s.pose.p.x, x[1] - s.pose.p.y) + (s.t[i].looks < 2 ? 100 : 0);
                if (!hit[i] && d > far) { far = d; k = i; }
            }
            ++s.c.full;
            if (k < 0 || far < std::hypot(g.x - s.pose.p.x, g.y - s.pose.p.y)) continue;
        } else ++s.n;
        One& o = s.t[k];
        o.id = s.next++; if (!s.next) s.next = 1;
        o.kind = g.kind; std::fill(o.votes, o.votes + 5, 0.0f); o.width = 0; o.looks = 1; o.unseen = 0; o.n = 1; o.checked = 0;
        o.seen = g.t; hit[k] = true;
        for (int i = 0; i < kTracks; ++i) s.both[k][i] = s.both[i][k] = 0;
        for (int i = 0; i < s.nf; ++i) if (s.f[i].group == j) fed[k][s.f[i].view] = true;
        o.rec[0].z = s.f[g.first].z;
        s.begin(o.rec[0].s, o.rec[0].z, g.x, g.y, g.R, g.kind == TrackKind::cyclist || g.kind == TrackKind::vehicle);
        for (int i = 0; i < s.nf; ++i) if (s.f[i].group == j) s.vote(o, s.f[i].d);
    }

    // Who was not seen: missed in plain sight, or hidden?
    for (int k = 0; k < s.n; ++k) {
        One& o = s.t[k];
        if (hit[k]) continue;
        for (int i = 0; i < n; ++i) {
            if (!use[i] || v[i].t_ns <= o.seen || v[i].t_ns <= o.checked) continue;
            Full st; s.state_at(o, v[i].t_ns, st);
            Gauss a; blend(st.m, a);
            if (!s.in_plain_sight(v[i], ViewAxes(v[i]), pose[i], a)) continue;
            o.unseen += std::min(0.15, sec(v[i].t_ns, std::max(o.seen, o.checked)));
            o.checked = v[i].t_ns;
            break;
        }
    }
    // Two tracks at one place that no picture ever showed together are one person: the older number stays, with what was
    // seen last. It happens where a person is at the edge of a picture and its distance jumps.
    for (int a = 0; a < s.n; ++a)
        for (int b = a + 1; b < s.n; ++b) {
            bool one = false;
            for (int i = 0; i < n; ++i) one |= fed[a][i] && fed[b][i];
            uint8_t& q = s.both[a][b];
            if (one) q = uint8_t(std::min(200, q < 4 ? q + 1 : q + 4)); else if (hit[a] != hit[b] && q) --q;
            s.both[b][a] = q;
        }
    bool dead[kTracks] = {};
    auto now_both = [&](int a, int b) { for (int i = 0; i < n; ++i) if (fed[a][i] && fed[b][i]) return true; return false; };
    for (int a = 0; a < s.n; ++a)
        for (int b = a + 1; b < s.n; ++b) {
            if (dead[a] || dead[b] || s.both[a][b] >= 3 || now_both(a, b) || !fits(s.t[a].kind, s.t[b].kind)) continue;
            Full sa, sb; Gauss x, y;
            s.state_at(s.t[a], s.newest, sa); s.state_at(s.t[b], s.newest, sb); blend(sa.m, x); blend(sb.m, y);
            const double dx = x.x[0] - y.x[0], dy = x.x[1] - y.x[1], r = std::hypot(x.x[0] - s.pose.p.x, x.x[1] - s.pose.p.y);
            if (std::hypot(dx, dy) > std::max(p.same_m, 0.2 * r) || apart(dx, dy, x.p[0][0] + y.p[0][0] + 0.04, x.p[0][1] + y.p[0][1], x.p[1][1] + y.p[1][1] + 0.04) > kGate2) continue;
            One &p0 = s.t[a], &p1 = s.t[b];
            const bool first = p0.looks >= 2 && p1.looks >= 2 ? p0.id < p1.id : p0.looks >= p1.looks;      // whose number
            One &from = first ? p1 : p0, &to = first ? p0 : p1;
            const uint32_t id = to.id, looks = to.looks + from.looks;
            dead[first ? b : a] = true;
            for (int k = 0; k < kTracks; ++k) { uint8_t& q = s.both[first ? a : b][k]; q = s.both[k][first ? a : b] = std::max(q, s.both[first ? b : a][k]); }
            if (from.seen > to.seen && from.looks >= 2) { const TrackKind q = to.kind; to = from; if (to.kind == TrackKind::unknown) to.kind = q; }
            to.id = id; to.looks = looks; ++s.c.joined;
        }
    int keep = 0;
    for (int k = 0; k < s.n; ++k) {
        if (dead[k]) continue;
        const One& o = s.t[k];
        const double age = sec(s.newest, o.seen);
        Full st; s.state_at(o, s.newest, st);
        Gauss a; blend(st.m, a);
        const bool gone = o.looks < 2 ? (o.unseen > 0.1 || age > 0.5)
                                      : (o.unseen > p.gone_s || age > p.hidden_s || std::sqrt(0.5 * (a.p[0][0] + a.p[1][1])) > p.hidden_sigma);
        if (gone || !std::isfinite(a.x[0] + a.x[1] + a.p[0][0] + a.p[1][1])) continue;
        if (keep != k) {
            s.t[keep] = s.t[k];
            for (int i = 0; i < kTracks; ++i) s.both[keep][i] = s.both[k][i];
            for (int i = 0; i < kTracks; ++i) s.both[i][keep] = s.both[i][k];
        }
        ++keep;
    }
    s.n = keep;
}

bool Tracker::range(uint32_t id, uint64_t t_ns, double ox, double oy, double r, double var) {
    State& s = *s_;
    One* o = s.find(id);
    if (!o || !t_ns || !std::isfinite(ox + oy + r + var) || !(r > 0) || !(var > 0)) return false;
    if (t_ns > s.newest || sec(s.newest, t_ns) > s.p.late_s) { ++s.c.too_late; return false; }
    Seen z; z.t = t_ns; z.ox = ox; z.oy = oy; z.r[kStereo] = r + s.p.group.body - s.p.stereo_body; z.vr[kStereo] = var; z.first = false;
    Full st; s.state_at(*o, t_ns, st);
    Gauss a; blend(st.m, a);
    double rr, b, ux, uy; polar(a.x, z, rr, b, ux, uy);
    const double q = ux * ux * a.p[0][0] + 2 * ux * uy * a.p[0][1] + uy * uy * a.p[1][1] + var + s.p.sway * s.p.sway + st.floor;
    if ((r - rr) * (r - rr) > kGate1 * q) { ++s.c.range_refused; return false; }
    return s.put(*o, z);
}

chair::Tracks Tracker::at(uint64_t t_ns) const {
    const State& s = *s_;
    chair::Tracks out;
    out.epoch = s.epoch;
    if (!s.any || !t_ns || sec(t_ns, s.newest) > s.p.quiet_s || sec(s.newest, t_ns) > s.p.late_s) return out;
    out.t_ns = t_ns;
    struct Near { double d; int k; } order[kTracks]; int m = 0;
    for (int k = 0; k < s.n; ++k) {
        if (s.t[k].looks < 2) continue;
        const double* x = s.t[k].rec[s.t[k].n - 1].s.m.g[1].x;
        order[m++] = {std::hypot(x[0] - s.pose.p.x, x[1] - s.pose.p.y), k};
    }
    std::sort(order, order + m, [](const Near& a, const Near& b) { return a.d < b.d; });
    for (int i = 0; i < m && out.n < out.t.size(); ++i) {
        const One& o = s.t[order[i].k];
        Full st; s.state_at(o, t_ns, st);
        Gauss a; blend(st.m, a);
        chair::Track& q = out.t[out.n++];
        q.id = o.id; q.kind = o.kind; q.seen_ns = o.seen; q.looks = o.looks;
        q.x = float(a.x[0]); q.y = float(a.x[1]); q.vx = float(a.x[2]); q.vy = float(a.x[3]);
        // what does not average out: a tilted chair, a lens that is off. Along the line of sight it grows with the distance
        const Seen& z = o.rec[o.n - 1].z;
        double r, b, ux, uy; polar(a.x, z, r, b, ux, uy);
        const double along = st.floor, across = 0.02 * 0.02;
        q.p_xx = float(a.p[0][0] + along * ux * ux + across * uy * uy);
        q.p_xy = float(a.p[0][1] + (along - across) * ux * uy);
        q.p_yy = float(a.p[1][1] + along * uy * uy + across * ux * ux);
        q.sigma_v = float(std::sqrt(0.5 * (a.p[2][2] + a.p[3][3])));
        q.radius = o.kind == TrackKind::vehicle ? std::clamp(o.width / 2, 0.5f, 2.0f) : o.kind == TrackKind::cyclist ? std::clamp(o.width / 2, 0.35f, 0.9f) : s.p.group.body;
        // a bicycle or a car is larger than what the filter assumes: its middle is farther, its near side stays where it was seen
        const float more = q.radius - s.p.group.body;
        if (more > 0) { q.x += more * float(ux); q.y += more * float(uy); }
        q.radius += s.p.group.error.reserve;               // 0 when the network has been measured
    }
    return out;
}

bool Tracker::course(uint32_t id, Course& out) const {
    const One* o = s_->find(id);
    if (!o) return false;
    out = o->rec[o->n - 1].s.c; return true;
}
bool Tracker::modes(uint32_t id, double out[4]) const {
    const One* o = s_->find(id);
    if (!o) return false;
    std::copy(o->rec[o->n - 1].s.c.mu, o->rec[o->n - 1].s.c.mu + 4, out); return true;
}
bool Tracker::foot(uint32_t id, uint64_t t_ns, double dt, double& ox, double& oy, double& r, double& var) const {
    const One* o = s_->find(id);
    if (!o) return false;
    const Seen* best = nullptr; double low = dt;
    for (int i = 0; i < o->n; ++i) {
        const Seen& z = o->rec[i].z; const double d = std::fabs(sec(z.t, t_ns));
        if (z.vr[kFoot] > 0 && d <= low) { low = d; best = &z; }
    }
    if (!best) return false;
    ox = best->ox; oy = best->oy; r = best->r[kFoot]; var = best->vr[kFoot] / s_->p.repeat_foot; return true;
}
int Tracker::unplaced(Unplaced* out, int max) const {
    const int m = std::min(max, s_->nlost);
    for (int i = 0; i < m; ++i) out[i] = s_->lost[i];
    return std::max(0, m);
}

}  // namespace tracks
