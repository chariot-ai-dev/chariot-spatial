// spr_terrain.cc — the terrain memory (HAND-OWNED): see spr_terrain.hh. The smoothed map is a port of the numpy
// reference (metis-worlds semantic_world/terrain.py b9f4688) and keeps its names. The rules that leave the reference
// are marked [D1]..[D10] and listed in terrain/README.md.
#include "terrain/spr_terrain.hh"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace ara::spr::terrain {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr uint8_t FLOOR = 1, KERB = 2, DROP = 3, RAMP = 4, OTHER_OBSTACLE = 13;
constexpr uint8_t kBandBits[3] = {2, 4, 8};
constexpr double kBandZ[3][2] = {{0.05, 0.40}, {0.40, 1.20}, {1.20, 2.20}};

constexpr uint8_t kStaticBands = 2 | 4;       // low and body: what stands in the chair's way
constexpr uint8_t kOccBands = 2 | 4 | 8;
constexpr double kMaxCoord = 1e6, kMaxYaw = 1e4;   // a pose beyond these is absurd
constexpr double kMaxExtent = 200.0;          // m, a frame's reach from base_link
constexpr uint32_t kMaxSide = 1024;           // cells

bool is_mover(int c) { return c == 9 || c == 10 || c == 11; }

// How bad a class is to miss, and Fused::veto's values.
enum Veto : uint8_t { V_NONE = 0, V_UNRESOLVED = 1, V_KERB = 2, V_DROP = 3, V_OBSTACLE = 4 };
uint8_t veto_of(int cls) {
    return cls == KERB ? V_KERB : cls == DROP ? V_DROP : cls > RAMP ? V_OBSTACLE : V_NONE;
}

uint8_t veto_of_kind(int k) { return k == 0 ? V_KERB : k == 1 ? V_DROP : V_OBSTACLE; }

// The parts of a cell that hold a hazard: PARTS a side.
constexpr int PARTS = 4;
constexpr uint16_t kWhole = 0xffff;
uint64_t score_mask(uint16_t parts) {
    uint64_t m = 0;
    for (int b = 0; b < PARTS * PARTS; ++b) if (parts >> b & 1) m |= uint64_t(15) << 4 * b;
    return m;
}

// How sure two heights differ, from their difference and its sigma: the confidence of a class made from a height step.
double step_conf(double diff, double sigma) { return std::erf(std::fabs(diff) / (std::sqrt(2.0) * std::max(sigma, 1e-3))); }

// The sparse kernel of BKI (Melkumyan & Ramos): 1 at d = 0, 0 (with zero slope) at d >= r.
double sparse_kernel(double d, double r) {
    if (!(d < r)) return 0.0;
    double x = d / std::max(r, 1e-6);
    x = std::min(std::max(x, 0.0), 1.0);
    return (2 + std::cos(2 * kPi * x)) / 3 * (1 - x) + std::sin(2 * kPi * x) / (2 * kPi);
}

double wrap(double a) {                       // Python's (a + pi) % (2 pi) - pi
    const double m = 2 * kPi, v = a + kPi;
    return v - m * std::floor(v / m) - kPi;
}

// shift a [planes][n][n] window by whole cells: the new origin is (dx, dy) cells further; what enters is `fill`
template <class T>
void shift(std::vector<T>& a, int n, long dx, long dy, const T& fill) {
    const size_t N = size_t(n) * n, planes = a.size() / N;
    std::vector<T> out(a.size(), fill);
    if (std::labs(dx) < n && std::labs(dy) < n)
        for (size_t p = 0; p < planes; ++p)
            for (long y = 0; y < n; ++y) {
                const long sy = y + dy;
                if (sy < 0 || sy >= n) continue;
                for (long x = 0; x < n; ++x) {
                    const long sx = x + dx;
                    if (sx < 0 || sx >= n) continue;
                    out[p * N + size_t(y) * n + x] = a[p * N + size_t(sy) * n + sx];
                }
            }
    a.swap(out);
}

double round_half_even(double v) { return std::nearbyint(v); }   // np.round (FE_TONEAREST)

}  // namespace

Memory::Memory(std::vector<Cam> rig, Params p) : rig_(std::move(rig)), p_(p) {
    if (rig_.empty()) throw std::invalid_argument("terrain::Memory: no cameras");
    for (const auto& c : rig_)
        for (double v : {c.x, c.y, c.z, c.yaw_deg, c.pitch_deg})
            if (!std::isfinite(v)) throw std::invalid_argument("terrain::Memory: a camera pose is not finite");
    if (!(std::isfinite(p_.res) && p_.res > 0) || p_.size < 1 || p_.size > int(kMaxSide))
        throw std::invalid_argument("terrain::Memory: an impossible window");
    reset();
}

void Memory::reset() {
    const size_t n = N();
    prec_.assign(n, 0.0); pm_.assign(n, 0.0); bias2_.assign(n, 0.0); bw_.assign(n, 0.0); w_.assign(n, 0.0);
    t_seen_.assign(n, -kInf); d_seen_.assign(n, -kInf); t_mover_.assign(n, -kInf);
    L_.assign(3 * n, 0.0); Lm_.assign(3 * n, 0.0); alpha_.assign(size_t(kClasses) * n, p_.alpha0);
    cells_.assign(n, Cell{});
    hazards_.assign(n, Hazard{});
    resumed_ = false;
    far_n_ = 0;
    have_org_ = have_t_ = have_xy_ = false;
    org_x_ = org_y_ = 0;
    t_ = odo_ = last_x_ = last_y_ = last_yaw_ = 0;
    frame_ = 0; stream_ = 0; mono_ = true;
}

const char* to_string(Update u) {
    switch (u) {
        case Update::ACCEPTED: return "accepted";
        case Update::BAD_FRAME: return "a required plane is missing or the grid is impossible";
        case Update::BAD_STAMP: return "the stamp is not finite";
        case Update::REPEATED_STAMP: return "the stamp repeats the last one";
        case Update::BACKWARD_STAMP: return "the stamp is before the last one";
        case Update::STAMP_JUMP: return "the stamp is too far ahead of the last one";
        case Update::BAD_POSE: return "the pose is not finite or absurd";
        case Update::POSE_JUMP: return "the pose jumped further than motion explains";
        case Update::OTHER_STREAM: return "the frame is of another stream";
    }
    return "unknown";
}

namespace {
bool pose_ok(const Pose& p) {               // comparisons with a NaN are false
    return std::fabs(p.x) <= kMaxCoord && std::fabs(p.y) <= kMaxCoord && std::fabs(p.yaw) <= kMaxYaw;
}
}  // namespace

// [D7] Everything that can refuse a frame, before anything changes.
Update Memory::admit(const Frame& f, const Pose& pose, double t, bool mono) const {
    if (!f.observed || !f.cls || !f.class_conf || !f.height_band) return Update::BAD_FRAME;
    if (f.width < 1 || f.height < 1 || f.width > kMaxSide || f.height > kMaxSide || !(f.res > 0)) return Update::BAD_FRAME;
    const double x1 = f.ox + (f.width - 1.0) * f.res, y1 = f.oy + (f.height - 1.0) * f.res;
    for (double v : {f.ox, f.oy, x1, y1})
        if (!(std::fabs(v) <= kMaxExtent)) return Update::BAD_FRAME;
    if (!std::isfinite(t)) return Update::BAD_STAMP;
    if (!pose_ok(pose)) return Update::BAD_POSE;
    if (!have_t_) return Update::ACCEPTED;
    if (f.stream != stream_ || mono != mono_) return Update::OTHER_STREAM;
    if (t == t_) return Update::REPEATED_STAMP;
    if (t < t_) return Update::BACKWARD_STAMP;
    if (!resumed_ && t - t_ > p_.max_gap_s) return Update::STAMP_JUMP;
    return jumped(pose, t - t_) ? Update::POSE_JUMP : Update::ACCEPTED;
}

bool Memory::jumped(const Pose& from, const Pose& p, double dt) const {
    return std::hypot(p.x - from.x, p.y - from.y) > p_.max_speed_mps * dt + p_.jump_slack_m ||
           std::fabs(wrap(p.yaw - from.yaw)) > p_.max_yaw_rate * dt + p_.jump_slack_rad;
}

void Memory::shift_to(double x, double y) {
    const int n = p_.size;
    const long wx = long(std::floor(x / p_.res)) - n / 2, wy = long(std::floor(y / p_.res)) - n / 2;
    if (!have_org_) { org_x_ = wx; org_y_ = wy; have_org_ = true; return; }
    const long dx = wx - org_x_, dy = wy - org_y_;
    if (!dx && !dy) return;
    for (auto* a : {&prec_, &pm_, &bias2_, &bw_, &w_, &L_, &Lm_}) shift(*a, n, dx, dy, 0.0);
    for (auto* a : {&t_seen_, &d_seen_, &t_mover_}) shift(*a, n, dx, dy, -kInf);
    shift(alpha_, n, dx, dy, p_.alpha0);
    shift(cells_, n, dx, dy, Cell{});
    shift(hazards_, n, dx, dy, Hazard{});
    org_x_ = wx; org_y_ = wy;
}

void Memory::forget(double dt, double dd) {
    const double lam = std::pow(0.5, dt / p_.half_time_s + dd / p_.half_dist_m);
    const double lam_m = std::pow(0.5, dt / p_.mover_half_s);
    const size_t n = N();
    for (auto& v : L_) v *= lam;
    for (auto& v : Lm_) v *= lam_m;
    const double a0 = p_.alpha0;
    for (int c = 0; c < kClasses; ++c) {
        const double l = is_mover(c) ? lam_m : lam;
        double* a = alpha_.data() + size_t(c) * n;
        for (size_t i = 0; i < n; ++i) a[i] = a0 + (a[i] - a0) * l;
    }
    for (auto& v : w_) v *= lam;
    for (size_t i = 0; i < n; ++i) { prec_[i] *= lam; pm_[i] *= lam; }
    for (size_t i = 0; i < n; ++i) { bias2_[i] *= lam; bw_[i] *= lam; }   // [D9] the bias goes with its evidence
    const double q = (p_.drift_frac * dd) * (p_.drift_frac * dd);
    if (q > 0)
        for (size_t i = 0; i < n; ++i) {
            if (prec_[i] > 0) {
                const double newp = 1.0 / (1.0 / prec_[i] + q);
                pm_[i] = pm_[i] / prec_[i] * newp;
                prec_[i] = newp;
            } else { prec_[i] = 0.0; pm_[i] = 0.0; }
        }
}

Memory::Kind Memory::kind_of(int cls) {
    return cls == KERB ? K_KERB : cls == DROP ? K_DROP : cls > RAMP ? (is_mover(cls) ? K_MOVER : K_STATIC) : K_NONE;
}

// [D1] The worst kind with evidence that is still good. Of an obstacle and a mover, the one seen last, then the surer.
Memory::Standing Memory::standing(size_t i, double now) const {
    Standing s;
    const Hazard& h = hazards_[i];
    if (!h.score) return s;
    for (int k = 0; k < K_NONE; ++k) {
        const Evidence& e = h.kind[k];
        if (!e.parts) continue;
        if (!fresh(e.seen, now, k == K_MOVER ? p_.mover_expire_s : p_.expire_s)) { s.expired = true; continue; }
        s.parts |= e.parts;
        s.bands |= e.bands & kOccBands;
        s.frame = std::max(s.frame, e.frame);
        const Evidence* w = s.worst == K_NONE ? nullptr : &h.kind[s.worst];
        if (!w || veto_of_kind(k) > veto_of_kind(s.worst) || e.frame > w->frame || (e.frame == w->frame && e.conf > w->conf)) s.worst = Kind(k);
    }
    if (s.worst != K_NONE) s.bands |= h.kind[s.worst].bands;
    return s;
}

// [D4] What of a cell is too old to keep. A hazard that expires, a mover not seen again, takes with it the ground and
// the smoothed map of its cell: the floor seen before it is no evidence of the floor after it.
Memory::Expiry Memory::expiry(size_t i, double now) const {
    const Cell& e = cells_[i];
    const Standing s = standing(i, now);
    if (s.expired) return ALL;
    const bool any_direct = e.ground.ever() || e.unresolved.ever();
    if (any_direct && s.worst == K_NONE && !fresh(e.ground, now, p_.expire_s) && !fresh(e.unresolved, now, p_.expire_s)) return ALL;
    const Seen any{t_seen_[i], d_seen_[i]};
    if (any.ever() && !fresh(any, now, p_.expire_s)) return ALL;
    if ((e.height.ever() && !fresh(e.height, now, p_.expire_s)) ||
        (e.height_any.ever() && !fresh(e.height_any, now, p_.expire_s))) return HEIGHT;
    return KEEP;
}

void Memory::clear_height(size_t i) { prec_[i] = pm_[i] = bias2_[i] = bw_[i] = 0.0; }

void Memory::expire() {
    const size_t n = N();
    for (size_t i = 0; i < n; ++i) {
        Cell& e = cells_[i];
        if (e.step.ever() && !fresh(e.step, t_, p_.expire_s)) e.step = Seen{};
        const Expiry x = expiry(i, t_);
        if (x == KEEP) continue;
        clear_height(i);
        e.height = e.height_any = Seen{};
        if (x != ALL) continue;
        e = Cell{};
        Hazard& h = hazards_[i];                        // the kinds that did not expire stand
        uint16_t left = 0;
        for (int k = 0; k < K_NONE; ++k) {
            Evidence& v = h.kind[k];
            if (v.parts && !fresh(v.seen, t_, k == K_MOVER ? p_.mover_expire_s : p_.expire_s)) v = Evidence{};
            left |= v.parts;
        }
        h.score &= score_mask(left);
        w_[i] = 0.0; t_seen_[i] = d_seen_[i] = t_mover_[i] = -kInf;
        for (int b = 0; b < 3; ++b) L_[b * n + i] = Lm_[b * n + i] = 0.0;
        for (int c = 0; c < kClasses; ++c) alpha_[size_t(c) * n + i] = p_.alpha0;
    }
}

Update Memory::update(const Frame& f, const Pose& pose, double t, bool mono) {
    const Update verdict = admit(f, pose, t, mono);
    ++counts_[size_t(verdict)];
    if (verdict == Update::POSE_JUMP) {             // the memory stays as it is; only relocated() hears of it
        far_n_ = far_n_ > 0 && t > far_t_ && t - far_t_ <= p_.max_gap_s && !jumped(far_, pose, t - far_t_) ? far_n_ + 1 : 1;
        far_ = pose; far_t_ = t;
    }
    if (verdict != Update::ACCEPTED) return verdict;
    far_n_ = 0;
    resumed_ = false;
    if (!have_t_) { stream_ = f.stream; mono_ = mono; }
    ++frame_;

    const double x0 = pose.x, y0 = pose.y, yaw = pose.yaw;
    double dd = 0.0;
    if (have_xy_) { dd = std::hypot(x0 - last_x_, y0 - last_y_); odo_ += dd; }
    const double dt = have_t_ ? t - t_ : 0.0;
    shift_to(x0, y0);
    if (have_t_) forget(dt, dd);
    t_ = t; have_t_ = true; last_x_ = x0; last_y_ = y0; last_yaw_ = yaw; have_xy_ = true;
    expire();

    // the measurements: observed cells with direct points, in row-major order
    struct M { int cls; double conf; uint8_t band; bool has_e; double ez, sig, cx, cy, cz, zpt, rng, bias, R, X, Y, CX, CY;
               long gx, gy; uint8_t hazard; double hazard_conf; double step; };
    std::vector<M> ms;
    std::vector<int32_t> at(size_t(f.width) * f.height, -1);   // input cell -> its measurement
    const double c = std::cos(yaw), s = std::sin(yaw);
    const double w0 = mono ? p_.mono_weight : p_.truth_weight;
    const int ncam = int(rig_.size());
    for (uint32_t iy = 0; iy < f.height; ++iy)
        for (uint32_t ix = 0; ix < f.width; ++ix) {
            const size_t i = size_t(iy) * f.width + ix;
            if (f.observed[i] != 0) continue;
            if (f.points && f.points[i] == 0) continue;
            M m{};
            const double bx = f.ox + ix * f.res, by = f.oy + iy * f.res;
            m.cls = f.cls[i] < kClasses ? f.cls[i] : OTHER_OBSTACLE;   // [D8] a later schema's class is an obstacle
            m.conf = f.class_conf[i] / 255.0;
            m.band = f.height_band[i];
            const int16_t er = f.elevation ? f.elevation[i] : int16_t(-32768);
            m.has_e = er != -32768 && !(f.elevation_conf && f.elevation_conf[i] == 0);
            m.ez = (m.has_e ? double(er) : 0.0) * 0.01;
            if (f.sigma_z) m.sig = (f.sigma_z[i] == 255 ? p_.sigma_default * 100 : double(f.sigma_z[i])) * 0.01;
            else m.sig = p_.sigma_default;
            m.sig = std::max(m.sig, 0.01);
            int ci = -1;
            const uint8_t cb = f.cams ? f.cams[i] : 0;
            for (int k = std::min(ncam, 8) - 1; k >= 0; --k) if ((cb >> k) & 1) ci = k;
            if (ci < 0) {
                const double ang = std::atan2(by, bx);
                double best = kInf;
                for (int k = 0; k < ncam; ++k) {
                    const double d = std::fabs(wrap(ang - rig_[k].yaw_deg * kPi / 180.0));
                    if (d < best) { best = d; ci = k; }
                }
            }
            m.cx = rig_[ci].x; m.cy = rig_[ci].y; m.cz = rig_[ci].z;
            m.zpt = m.has_e ? m.ez : 0.0;
            m.rng = std::sqrt((bx - m.cx) * (bx - m.cx) + (by - m.cy) * (by - m.cy) + (m.cz - m.zpt) * (m.cz - m.zpt));
            const double sin_dep = std::min(std::max((m.cz - m.zpt) / std::max(m.rng, 1e-3), 0.05), 1.0);
            m.bias = mono ? p_.bias_frac * m.rng * sin_dep : 0.0;
            m.R = std::min(std::max(0.5 * m.rng * p_.pix_rad / sin_dep, p_.support_min_cells * p_.res), p_.support_max_m);
            m.X = x0 + c * bx - s * by; m.Y = y0 + s * bx + c * by;
            m.CX = x0 + c * m.cx - s * m.cy; m.CY = y0 + s * m.cx + c * m.cy;
            m.gx = long(std::floor(m.X / p_.res)) - org_x_; m.gy = long(std::floor(m.Y / p_.res)) - org_y_;
            // [D1] what this cell directly is: its class, or an obstacle when a static band is occupied over "ground"
            m.hazard = m.cls == KERB || m.cls == DROP || m.cls > RAMP ? uint8_t(m.cls)
                       : (m.band & kStaticBands) ? OTHER_OBSTACLE : 0;
            m.hazard_conf = m.conf;
            m.step = f.step && f.step[i] != -128 ? f.step[i] * 0.01 : kNaN;
            at[i] = int32_t(ms.size());
            ms.push_back(m);
        }
    if (ms.empty()) return verdict;

    // [D5] the raw height step between neighbouring direct heights of this frame, before any smoothing. The larger
    // one at a cell counts. Between two ground cells, a step that noise cannot explain is itself a hazard.
    auto steps = [&](size_t i, size_t j) {
        if (at[i] < 0 || at[j] < 0) return;
        M &a = ms[size_t(at[i])], &b = ms[size_t(at[j])];
        if (!a.has_e || !b.has_e) return;
        const double st = b.ez - a.ez, sg = std::hypot(a.sig, b.sig);
        if (!(std::fabs(st) <= std::fabs(a.step))) a.step = st;
        if (!(std::fabs(st) <= std::fabs(b.step))) b.step = -st;
        const bool ground = a.cls >= FLOOR && a.cls <= RAMP && b.cls >= FLOOR && b.cls <= RAMP;
        if (!ground || std::fabs(st) < std::max({p_.kerb_min_m - 1e-9, 3 * sg, a.bias, b.bias})) return;
        for (M* m : {&a, &b})
            if (!m->hazard) {
                m->hazard = std::fabs(st) > p_.drop_min_m ? DROP : KERB;
                m->hazard_conf = step_conf(st, sg);
            }
    };
    for (uint32_t iy = 0; iy < f.height; ++iy)
        for (uint32_t ix = 0; ix < f.width; ++ix) {
            const size_t i = size_t(iy) * f.width + ix;
            if (ix + 1 < f.width) steps(i, i + 1);
            if (iy + 1 < f.height) steps(i, i + f.width);
        }

    const long n = p_.size;
    const size_t NN = N();
    auto cell_at = [&](long tx, long ty) -> long { return tx < 0 || ty < 0 || tx >= n || ty >= n ? -1 : ty * n + tx; };

    // [D1] [D2] what this frame's points directly say of the cell they lie in: a hazard, else unresolved, else ground
    enum Now : uint8_t { NOTHING = 0, GROUND = 1, UNRESOLVED = 2, HAZARD = 3 };
    std::vector<uint8_t> now(NN, NOTHING), overhead(NN, 0);
    std::vector<uint16_t> marked(NN, 0);    // the parts of each memory cell that this frame's hazards reach
    for (const M& m : ms) {
        const long j = cell_at(m.gx, m.gy);
        if (j >= 0) {
            now[size_t(j)] = std::max<uint8_t>(now[size_t(j)], m.hazard ? HAZARD : m.cls == 0 || m.conf <= 0 ? UNRESOLVED : GROUND);
            overhead[size_t(j)] |= m.band & 8;
            Cell& e = cells_[size_t(j)];
            if (std::isfinite(m.step)) {
                if (e.step.t != t || std::fabs(m.step) > std::fabs(e.step_m)) e.step_m = float(m.step);
                e.step = {t, odo_};
            }
        }
        if (!m.hazard) continue;
        // [D10] the hazard is somewhere in its input cell: it takes every part of a memory cell that this cell reaches
        const double turn = std::fabs(c) + std::fabs(s), h = 0.5 * f.res, hp = 0.5 * p_.res / PARTS, reach = h * turn;
        const double lim_f = h + hp * turn - 1e-6, lim_m = hp + reach - 1e-6;   // along the frame's and the memory's axes
        const double pr = p_.res / PARTS;
        const double lx = m.X - double(org_x_) * p_.res, ly = m.Y - double(org_y_) * p_.res;
        const long np = n * PARTS;
        const long ax = std::max(long(std::floor((lx - reach) / pr)), 0L), bx = std::min(long(std::floor((lx + reach) / pr)), np - 1);
        const long ay = std::max(long(std::floor((ly - reach) / pr)), 0L), by = std::min(long(std::floor((ly + reach) / pr)), np - 1);
        const Kind kind = kind_of(m.hazard);
        const uint8_t occ = m.band & kOccBands;
        // an obstacle occupies something: the low band when the producer names none
        const uint8_t bands = veto_of(m.hazard) == V_OBSTACLE ? (occ ? occ : uint8_t(2)) : uint8_t(occ | 1);
        for (long ty = ay / PARTS; ty <= by / PARTS && ay <= by; ++ty)
            for (long tx = ax / PARTS; tx <= bx / PARTS && ax <= bx; ++tx) {
                uint16_t parts = 0;
                for (long py = std::max(ay, ty * PARTS); py <= std::min(by, ty * PARTS + PARTS - 1); ++py)
                    for (long px = std::max(ax, tx * PARTS); px <= std::min(bx, tx * PARTS + PARTS - 1); ++px) {
                        const double ex = (double(px) + 0.5) * pr - lx, ey = (double(py) + 0.5) * pr - ly;
                        if (std::fabs(ex) < lim_m && std::fabs(ey) < lim_m &&
                            std::fabs(c * ex + s * ey) < lim_f && std::fabs(-s * ex + c * ey) < lim_f)
                            parts = uint16_t(parts | 1u << ((py - ty * PARTS) * PARTS + px - tx * PARTS));
                    }
                if (!parts) continue;
                const size_t q = size_t(ty * n + tx);
                marked[q] |= parts;
                Evidence& v = hazards_[q].kind[kind];
                const bool first = v.frame != uint32_t(frame_) || v.seen.t != t;
                if (first || float(m.hazard_conf) > v.conf) { v.cls = m.hazard; v.conf = float(m.hazard_conf); }
                v.bands = first ? bands : uint8_t(v.bands | bands);
                v.seen = {t, odo_}; v.frame = uint32_t(frame_);
                v.parts |= parts;
            }
    }
    // [D1] which input cells show nothing but ground
    std::vector<uint8_t> clean(at.size(), 0);
    for (size_t i = 0; i < at.size(); ++i)
        if (at[i] >= 0) { const M& m = ms[size_t(at[i])]; clean[i] = !m.hazard && m.cls != 0 && m.conf > 0; }
    // ... and whether they hold all of the square of half side `half` around a memory point (a turned square's box)
    const double gx0 = f.ox - 0.5 * f.res, gy0 = f.oy - 0.5 * f.res;
    auto covered = [&](double X, double Y, double half) {
        const double dx = X - x0, dy = Y - y0, bx = c * dx + s * dy, by = -s * dx + c * dy;
        const double r = half * (std::fabs(c) + std::fabs(s)) - 1e-6;
        const double ax = std::floor((bx - r - gx0) / f.res), ex = std::floor((bx + r - gx0) / f.res);
        const double ay = std::floor((by - r - gy0) / f.res), ey = std::floor((by + r - gy0) / f.res);
        if (!(ax >= 0 && ay >= 0 && ex < f.width && ey < f.height)) return false;
        for (uint32_t iy = uint32_t(ay); iy <= uint32_t(ey); ++iy)
            for (uint32_t ix = uint32_t(ax); ix <= uint32_t(ex); ++ix)
                if (!clean[size_t(iy) * f.width + ix]) return false;
        return true;
    };
    const uint64_t hit_n = uint64_t(std::min(std::max(p_.hazard_hit, 1), 15)), max_n = uint64_t(std::min(std::max(p_.hazard_max, 1), 15));
    for (size_t q = 0; q < NN; ++q) {
        Cell& e = cells_[q];
        if (now[q] == UNRESOLVED) { e.unresolved = {t, odo_}; e.f_unresolved = frame_; }
        if (now[q] == GROUND) { e.ground = {t, odo_}; e.f_ground = frame_; e.overhead = overhead[q]; }
        Hazard& h = hazards_[q];
        if (!h.score && !marked[q]) continue;
        // any hazard raises the parts it reaches; ground lowers the parts it covers whole, and no other
        uint64_t score = 0;
        uint16_t left = 0;
        for (int b = 0; b < PARTS * PARTS; ++b) {
            uint64_t v = h.score >> 4 * b & 15;
            if (marked[q] >> b & 1) v = std::min(v + hit_n, max_n);
            else if (v) {
                const double px = (double(long(q) % n) + (b % PARTS + 0.5) / PARTS + double(org_x_)) * p_.res;
                const double py = (double(long(q) / n) + (b / PARTS + 0.5) / PARTS + double(org_y_)) * p_.res;
                v -= covered(px, py, 0.5 * p_.res / PARTS);
            }
            if (v) { score |= v << 4 * b; left = uint16_t(left | 1u << b); }
        }
        h.score = score;
        for (Evidence& v : h.kind) v.parts &= left;
    }

    // the kernel, nearest offsets first: the first height to reach a cell is the nearest one
    struct Off { double d; int x, y; };
    std::vector<Off> offs;
    const int rmax = int(std::ceil(p_.support_max_m / p_.res));
    for (int oxo = -rmax; oxo <= rmax; ++oxo)
        for (int oyo = -rmax; oyo <= rmax; ++oyo) {
            const double d = std::hypot(double(oxo), double(oyo)) * p_.res;
            if (d < p_.support_max_m) offs.push_back({d, oxo, oyo});
        }
    std::stable_sort(offs.begin(), offs.end(), [](const Off& a, const Off& b) { return a.d < b.d; });

    std::vector<double> hit(3 * NN, 0.0), hit_m(3 * NN, 0.0), carve(3 * NN, 0.0);
    std::vector<double> ref_e(NN, kNaN), ref_s(NN, 0.0);   // [D5] the height a cell's new heights must agree with
    auto agrees = [&](double e0, double s0, double e1, double s1) {
        return std::fabs(e0 - e1) <= std::max(p_.step_gate_m, 2 * std::hypot(s0, s1)) + 1e-9;
    };
    std::vector<double> support(ms.size());     // the radii side by side: most offsets are beyond most of them
    for (size_t q = 0; q < ms.size(); ++q) support[q] = ms[q].R;
    for (const auto& o : offs) {
        double last_R = -1.0, k = 0.0;
        const bool own = o.x == 0 && o.y == 0;
        for (size_t q = 0; q < ms.size(); ++q) {
            if (!(o.d < support[q])) continue;
            const M& m = ms[q];
            if (m.R != last_R) { last_R = m.R; k = sparse_kernel(o.d, m.R); }
            const long j = cell_at(m.gx + o.x, m.gy + o.y);
            if (!(k > 0) || j < 0) continue;
            const size_t ci = size_t(j);
            const double kk = k * w0;
            w_[ci] += kk;
            t_seen_[ci] = std::max(t_seen_[ci], t);
            d_seen_[ci] = std::max(d_seen_[ci], odo_);
            alpha_[size_t(m.cls) * NN + ci] += kk * m.conf;
            if (m.has_e) {
                Cell& e = cells_[ci];
                if (std::isnan(ref_e[ci])) {
                    const bool known = prec_[ci] > 0;
                    const double old = known ? pm_[ci] / prec_[ci] : 0.0, old_s = known ? std::sqrt(1.0 / prec_[ci]) : 0.0;
                    if (!own && known && e.height.ever()) { ref_e[ci] = old; ref_s[ci] = old_s; }
                    else {
                        // a direct height that contradicts the mean replaces it
                        if (known && !agrees(old, old_s, m.ez, m.sig)) clear_height(ci);
                        ref_e[ci] = m.ez; ref_s[ci] = m.sig;
                    }
                }
                if (agrees(ref_e[ci], ref_s[ci], m.ez, m.sig)) {
                    const double pe = kk / (m.sig * m.sig);
                    prec_[ci] += pe; pm_[ci] += pe * m.ez;
                    bias2_[ci] += kk * (m.bias * m.bias); bw_[ci] += kk;
                    e.height_any = {t, odo_};
                    if (own) e.height = {t, odo_};
                }
            }
            const bool mover = is_mover(m.cls), obst = m.cls > RAMP && !mover;
            // [D3] a cell that directly shows ground in this frame takes no occupancy from its neighbours
            if ((!mover && !obst) || (!own && now[ci] == GROUND)) continue;
            for (int b = 0; b < 3; ++b)
                if (m.band & kBandBits[b]) {
                    (mover ? hit_m : hit)[b * NN + ci] += kk * p_.l_hit;
                    if (mover) t_mover_[ci] = std::max(t_mover_[ci], t);
                }
        }
    }
    // carve along the camera rays (see the header)
    const double step = 0.5 * p_.res, dl = 0.5 * w0 * p_.l_free;
    for (const auto& m : ms) {
        if (!m.hazard && (m.cls == 0 || m.conf <= 0)) continue;   // [D3] what is not resolved clears nothing
        const bool ground = m.cls >= FLOOR && m.cls <= RAMP;
        const double top = (m.band & 8) ? kBandZ[2][1] : (m.band & 4) ? kBandZ[1][1] : kBandZ[0][1];
        const double zp = ground ? m.zpt : std::max(m.zpt, top);
        const double horiz = std::hypot(m.X - m.CX, m.Y - m.CY);
        const double stop = mono ? horiz - (p_.carve_margin_m + 2 * std::sqrt(m.sig * m.sig + m.bias * m.bias)) *
                                                (horiz / std::max(m.rng, 1e-3))
                                 : horiz - p_.res;
        for (long i = 0;; ++i) {
            const double sd = step + double(i) * step;
            if (!(sd < stop)) break;
            const double fr = sd / std::max(horiz, 1e-6);
            const double zr = m.cz + fr * (zp - m.cz);
            const double rx = m.CX + fr * (m.X - m.CX), ry = m.CY + fr * (m.Y - m.CY);
            const long j = cell_at(long(std::floor(rx / p_.res)) - org_x_, long(std::floor(ry / p_.res)) - org_y_);
            if (j < 0) continue;
            for (int b = 0; b < 3; ++b)
                if (zr >= kBandZ[b][0] && zr < kBandZ[b][1]) carve[b * NN + size_t(j)] += dl;
        }
    }
    // [D3] one frame is one piece of evidence: however many points and rays meet in a cell, it adds at most one hit
    // and takes at most one miss, and nothing is taken from a cell that directly shows a hazard in this frame
    const double cap_hit = w0 * p_.l_hit, cap_free = w0 * p_.l_free;
    for (int b = 0; b < 3; ++b)
        for (size_t q = 0; q < NN; ++q) {
            const size_t i = size_t(b) * NN + q;
            const bool seen_hazard = now[q] == HAZARD;
            const double own_free = b < 2 && now[q] == GROUND ? cap_free : 0.0;
            const double miss = seen_hazard ? 0.0 : std::max(carve[i] + own_free, cap_free);
            L_[i] = std::min(std::max(L_[i] + std::min(hit[i], cap_hit) + miss, p_.l_min), p_.l_max);
            Lm_[i] = std::min(std::max(Lm_[i] + std::min(hit_m[i], cap_hit) + (seen_hazard ? 0.0 : std::max(carve[i], cap_free)),
                                       p_.l_min), p_.l_max);
        }
    return verdict;
}

std::vector<uint8_t> Memory::kerbs(const std::vector<double>& elev, const std::vector<double>& sigma,
                                   const std::vector<uint8_t>& ground, const std::vector<double>& bias2,
                                   std::vector<double>& conf) const {
    const int n = p_.size;
    const size_t NN = N();
    std::vector<uint8_t> kerb(NN, 0);
    std::vector<double> e(NN);
    for (size_t i = 0; i < NN; ++i) e[i] = ground[i] ? elev[i] : kNaN;
    for (int axis = 0; axis < 2; ++axis) {
        // a[i + k] along the axis; [D6] beyond the window's border there is nothing to compare with
        auto at = [&](const std::vector<double>& a, int y, int x, int k) {
            (axis == 0 ? y : x) += k;
            return y < 0 || x < 0 || y >= n || x >= n ? kNaN : a[size_t(y) * n + x];
        };
        for (int y = 0; y < n; ++y)
            for (int x = 0; x < n; ++x) {
                const double e0 = at(e, y, x, 0), e1 = at(e, y, x, 1);
                const double st = e1 - e0;
                if (!std::isfinite(st)) continue;
                const double s0 = at(sigma, y, x, 0), s1 = at(sigma, y, x, 1);
                const double s2 = std::sqrt(s1 * s1 + s0 * s0);
                const double thr = std::max(p_.kerb_min_m, std::max(2 * s2, std::sqrt(std::max(at(bias2, y, x, 0), at(bias2, y, x, 1)))));
                const bool low = std::fabs(e0 - at(e, y, x, -1)) < p_.kerb_flat_m &&
                                 std::fabs(at(e, y, x, -1) - at(e, y, x, -2)) < p_.kerb_flat_m;
                const bool high = std::fabs(at(e, y, x, 2) - e1) < p_.kerb_flat_m &&
                                  std::fabs(at(e, y, x, 3) - at(e, y, x, 2)) < p_.kerb_flat_m;
                if (!(std::fabs(st) >= thr && low && high)) continue;
                const size_t i = size_t(y) * n + x;
                for (size_t j : {i, i + (axis == 0 ? size_t(n) : size_t(1))}) {   // both cells at the step
                    kerb[j] = 1;
                    conf[j] = std::max(conf[j], step_conf(st, s2));
                }
            }
    }
    return kerb;
}

Fused Memory::fused(double now) const {
    const size_t NN = N();
    Fused F;
    F.seen.assign(NN, 0); F.cls.assign(NN, 0); F.bands.assign(NN, 0); F.elev.assign(NN, kNaN); F.sigma.assign(NN, kNaN);
    F.conf.assign(NN, 0.0); F.age.assign(NN, kInf); F.weight = w_; F.dist_since.assign(NN, kInf); F.kerb.assign(NN, 0);
    F.observed.assign(NN, kNever); F.elev_conf.assign(NN, 0.0); F.step.assign(NN, kNaN); F.veto.assign(NN, V_NONE);
    F.support.assign(NN, 0); F.beside.assign(NN, 0);
    if (!have_t_ || !std::isfinite(now) || now < t_) return F;

    std::vector<double> b2(NN), kerb_conf(NN, 0.0);
    std::vector<uint8_t> ground(NN), occ01(NN), old(NN);
    for (size_t i = 0; i < NN; ++i) {
        old[i] = now > t_ ? expiry(i, now) : KEEP;      // up to t_, update() has done it
        const bool seen = w_[i] > p_.seen_weight && old[i] != ALL, known = prec_[i] > 0 && old[i] == KEEP;
        F.seen[i] = seen;
        F.elev[i] = known ? pm_[i] / prec_[i] : kNaN;
        b2[i] = bw_[i] > 0 ? bias2_[i] / bw_[i] : 0.0;
        F.sigma[i] = known ? std::sqrt(1.0 / prec_[i] + b2[i]) : kNaN;
        double best = -kInf; int cls = 0;
        for (int k = 0; k < kClasses; ++k) {
            const double a = alpha_[size_t(k) * NN + i];
            if (a > best) { best = a; cls = k; }
        }
        bool occ[3];
        uint8_t bands = 0;
        for (int b = 0; b < 3; ++b) {
            occ[b] = L_[b * NN + i] > p_.occ_thresh || Lm_[b * NN + i] > p_.occ_thresh;
            if (occ[b]) bands |= kBandBits[b];
        }
        ground[i] = seen && cls >= FLOOR && cls <= RAMP && !occ[0] && !occ[1];
        if (ground[i]) bands |= 1;                      // [D5] a KERB by votes stays one: it is a warning
        occ01[i] = occ[0] || occ[1];
        F.cls[i] = uint8_t(cls); F.bands[i] = bands;
        if (old[i] == ALL) { ground[i] = occ01[i] = F.cls[i] = F.bands[i] = 0; }   // as expire() will leave it
    }
    F.kerb = kerbs(F.elev, F.sigma, ground, b2, kerb_conf);

    for (size_t i = 0; i < NN; ++i) {
        const Cell& e = cells_[i];
        const Standing st = standing(i, now);
        const Hazard& h = hazards_[i];
        if (!F.seen[i] && st.worst == K_NONE) { F.cls[i] = 0; F.bands[i] = 0; F.elev[i] = F.sigma[i] = kNaN; continue; }
        F.seen[i] = 1;

        // the smoothed map's class
        int cls = F.kerb[i] ? KERB : F.cls[i];
        if (occ01[i] && cls <= RAMP) {                  // an occupied static band over ground: the best obstacle class
            cls = RAMP + 1;
            for (int k = RAMP + 2; k < kClasses; ++k)
                if (alpha_[size_t(k) * NN + i] > alpha_[size_t(cls) * NN + i]) cls = k;
        }
        // [D9] the confidence of the class that goes out
        double tot = 0;
        for (int k = 0; k < kClasses; ++k) tot += alpha_[size_t(k) * NN + i];
        F.conf[i] = cls == KERB && F.kerb[i] ? kerb_conf[i] : tot > 0 ? alpha_[size_t(cls) * NN + i] / tot : 0.0;

        // [D2] whose observation this class is
        const Seen none;
        const Seen* by = &none;
        uint64_t frame = 0;
        if (cls == 0) { by = &e.unresolved; frame = e.f_unresolved; }
        else if (veto_of(cls) == V_NONE) { by = &e.ground; frame = e.f_ground; }
        else if (cls == KERB && F.kerb[i]) by = &e.height;
        else { const Evidence& v = h.kind[kind_of(cls)]; by = &v.seen; frame = v.frame; }
        bool of_hazard = false;
        F.support[i] = kWhole;
        if (st.worst != K_NONE && veto_of_kind(st.worst) >= veto_of(cls)) {   // [D1] the direct hazard wins
            const Evidence& v = h.kind[st.worst];
            cls = v.cls;
            F.conf[i] = v.conf;
            F.bands[i] = uint8_t((F.bands[i] & kOccBands) | st.bands);
            by = &v.seen; frame = v.frame; of_hazard = true;
            // [D10] it is where it was seen, and the rest of the cell is what was seen there
            if (!F.kerb[i]) {
                F.support[i] = st.parts;
                F.beside[i] = old[i] != ALL && fresh(e.ground, now, p_.expire_s) && e.f_ground >= st.frame && e.f_ground >= e.f_unresolved;
            }
        } else if (veto_of(cls) == V_NONE && e.f_unresolved > e.f_ground) {   // [D1] seen since, and not resolved
            cls = 0;
            F.conf[i] = 0.0;
            by = &e.unresolved; frame = e.f_unresolved;
        }
        if (veto_of(cls) == V_NONE && cls != 0) F.bands[i] |= e.overhead;   // floor under something
        // SPR.md §8: a seen cell of unknown class has confidence 0, and every seen cell names a band: an obstacle that
        // no band shows occupied, the low one
        if (cls == 0) F.conf[i] = 0.0;
        if (veto_of(cls) == V_OBSTACLE && !(F.bands[i] & kOccBands)) F.bands[i] |= 2;
        if (F.bands[i] == 0) F.bands[i] = 1;
        F.cls[i] = uint8_t(cls);
        F.veto[i] = cls == 0 ? uint8_t(V_UNRESOLVED) : veto_of(cls);
        if (fresh(*by, now, p_.expire_s)) {
            if (by == &e.height) frame = frame_;        // heights keep no frame number: at least "remembered"
            const uint64_t since = by == &e.height && by->t < t_ ? 1 : frame_ - frame;
            F.observed[i] = uint8_t(std::min<uint64_t>(since, kMaxFramesSince));
            F.age[i] = now - by->t; F.dist_since[i] = odo_ - by->d;
        } else {
            F.observed[i] = kInferred;                  // only neighbours say this
        }

        // [D1] a height from before the hazard, or from its neighbours, does not describe the hazard
        const double since_t = of_hazard || by == &e.unresolved ? by->t : -kInf;
        if (e.height.t < since_t) F.elev[i] = F.sigma[i] = kNaN;
        if (std::isfinite(F.elev[i]) && e.height.ever())
            F.elev_conf[i] = std::pow(0.5, (now - e.height.t) / p_.half_time_s + (odo_ - e.height.d) / p_.half_dist_m);
        if (e.step.ever() && fresh(e.step, now, p_.expire_s) && e.step.t >= since_t)
            F.step[i] = e.step_m;
    }
    return F;
}

std::vector<Object> Memory::objects(int min_cells) const {
    const int n = p_.size;
    const size_t NN = N();
    std::vector<uint8_t> occ(NN);
    for (size_t i = 0; i < NN; ++i)
        occ[i] = ((L_[i] > p_.occ_thresh || L_[NN + i] > p_.occ_thresh) && w_[i] > p_.seen_weight) ||
                 (hazards_[i].kind[K_STATIC].parts && (hazards_[i].kind[K_STATIC].bands & kStaticBands));   // [D1]
    std::vector<int> lab(NN, 0);
    std::vector<Object> out;
    int nl = 0;
    std::vector<size_t> stack, cells;
    for (size_t i0 = 0; i0 < NN; ++i0) {
        if (!occ[i0] || lab[i0]) continue;
        ++nl; stack.assign(1, i0); lab[i0] = nl; cells.clear();
        while (!stack.empty()) {
            const size_t i = stack.back(); stack.pop_back(); cells.push_back(i);
            const int y = int(i / n), x = int(i % n);
            for (int dy = -1; dy <= 1; ++dy)
                for (int dx = -1; dx <= 1; ++dx) {
                    const int yy = y + dy, xx = x + dx;
                    if (yy < 0 || xx < 0 || yy >= n || xx >= n) continue;
                    const size_t j = size_t(yy) * n + xx;
                    if (occ[j] && !lab[j]) { lab[j] = nl; stack.push_back(j); }
                }
        }
        if (int(cells.size()) < min_cells) continue;
        // [D10] the box holds the parts where the thing was directly seen, and the whole of a cell only the smoothed map
        // calls occupied. In parts of a cell, from the window's corner.
        long x0 = n * PARTS, x1 = -1, y0 = n * PARTS, y1 = -1;
        for (size_t i : cells) {
            const uint16_t parts = hazards_[i].kind[K_STATIC].parts ? hazards_[i].kind[K_STATIC].parts : kWhole;
            for (int b = 0; b < PARTS * PARTS; ++b) {
                if (!(parts >> b & 1)) continue;
                const long x = long(i % n) * PARTS + b % PARTS, y = long(i / n) * PARTS + b / PARTS;
                x0 = std::min(x0, x); x1 = std::max(x1, x); y0 = std::min(y0, y); y1 = std::max(y1, y);
            }
        }
        const double half = 0.5 * p_.res / PARTS;
        out.push_back({(double(2 * PARTS * org_x_ + x0 + x1 + 1)) * half, (double(2 * PARTS * org_y_ + y0 + y1 + 1)) * half,
                       double(x1 - x0 + 1) * half, double(y1 - y0 + 1) * half, int(cells.size())});
    }
    return out;
}

Out Memory::publish(const Pose& pose, double res, int size, double now) const {
    res = std::isfinite(res) && res > 0 ? res : p_.res;
    size = size > 0 ? std::min(size, int(kMaxSide)) : p_.size;
    const int n = p_.size;
    const size_t M = size_t(size) * size;
    Out o;
    o.size = size; o.res = res; o.origin = -0.5 * size * res + 0.5 * res;
    o.observed.assign(M, kNever); o.cls.assign(M, 0); o.class_conf.assign(M, 0); o.height_band.assign(M, 0);
    o.sigma.assign(M, 255); o.age.assign(M, 255); o.elevation.assign(M, int16_t(-32768)); o.step.assign(M, int8_t(-128));
    o.elevation_conf.assign(M, 0);
    // [D7] a pose the memory cannot place, or one that jumped since the last frame, shows nothing
    if (!have_t_ || !pose_ok(pose) || !std::isfinite(now) || now < t_ || !(size * res <= 2 * kMaxExtent)) return o;
    if (jumped(pose, now - t_)) return o;
    const Fused F = fused(now);
    const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);

    std::vector<int32_t> from(M, -1);       // the memory cell an output cell shows: the one under its centre
    std::vector<uint8_t> beside(M, 0);      // ... its ground, not its hazard: the output cell reaches no part with one
    for (int iy = 0; iy < size; ++iy)
        for (int ix = 0; ix < size; ++ix) {
            const double bx = o.origin + ix * res, by = o.origin + iy * res;
            const long tx = long(std::floor((pose.x + c * bx - s * by) / p_.res)) - org_x_;
            const long ty = long(std::floor((pose.y + s * bx + c * by) / p_.res)) - org_y_;
            if (tx < 0 || ty < 0 || tx >= n || ty >= n) continue;
            const size_t j = size_t(ty) * n + tx;
            if (F.seen[j]) { from[size_t(iy) * size + ix] = int32_t(j); beside[size_t(iy) * size + ix] = F.beside[j]; }
        }
    // [D10] ... unless a worse one touches it: no occupied, kerb, drop or unresolved cell falls between two samples
    std::vector<double> dist(M, -1.0);      // -1: the cell under the centre
    const double turn = std::fabs(c) + std::fabs(s), hs = 0.5 * p_.res, ho = 0.5 * res;
    const double lim_o = ho + hs * turn - 1e-6, lim_s = hs + ho * turn - 1e-6;
    const double hp = hs / PARTS, lim_op = ho + hp * turn - 1e-6, lim_sp = hp + ho * turn - 1e-6;
    // does the hazard of memory cell j reach the output cell whose centre lies (dx, dy) from j's, along the memory's axes?
    auto reaches = [&](size_t j, double dx, double dy) {
        if (F.support[j] == kWhole) return true;
        for (int b = 0; b < PARTS * PARTS; ++b) {
            if (!(F.support[j] >> b & 1)) continue;
            const double ex = dx - (2 * (b % PARTS) + 1 - PARTS) * hp, ey = dy - (2 * (b / PARTS) + 1 - PARTS) * hp;
            if (std::fabs(ex) < lim_sp && std::fabs(ey) < lim_sp && std::fabs(c * ex + s * ey) < lim_op && std::fabs(-s * ex + c * ey) < lim_op)
                return true;
        }
        return false;
    };
    for (size_t j = 0; j < F.veto.size(); ++j) {
        if (F.veto[j] == V_NONE) continue;
        const double X = (double(org_x_ + long(j % n)) + 0.5) * p_.res - pose.x, Y = (double(org_y_ + long(j / n)) + 0.5) * p_.res - pose.y;
        const double bx = c * X + s * Y, by = -s * X + c * Y;
        const auto lo = [&](double v) { return int(std::min(std::max(std::ceil((v - lim_o - o.origin) / res), 0.0), double(size))); };
        const auto hi = [&](double v) { return int(std::min(std::max(std::floor((v + lim_o - o.origin) / res), -1.0), double(size - 1))); };
        for (int iy = lo(by); iy <= hi(by); ++iy)
            for (int ix = lo(bx); ix <= hi(bx); ++ix) {
                const double dx = o.origin + ix * res - bx, dy = o.origin + iy * res - by;
                const double mx = c * dx - s * dy, my = s * dx + c * dy;
                if (std::fabs(mx) >= lim_s || std::fabs(my) >= lim_s || !reaches(j, mx, my)) continue;
                const size_t i = size_t(iy) * size + ix;
                const uint8_t had = from[i] < 0 || beside[i] ? uint8_t(V_NONE) : F.veto[size_t(from[i])];
                const double d = std::hypot(dx, dy);
                if (F.veto[j] > had || (F.veto[j] == had && dist[i] >= 0 && d < dist[i])) {
                    from[i] = int32_t(j); dist[i] = d; beside[i] = 0;
                }
            }
    }
    for (size_t i = 0; i < M; ++i) {
        if (from[i] < 0) continue;
        const size_t j = size_t(from[i]);
        o.observed[i] = F.observed[j];
        o.cls[i] = F.cls[j];
        o.class_conf[i] = uint8_t(round_half_even(255 * F.conf[j]));
        o.height_band[i] = F.bands[j];
        if (beside[i]) {
            const Cell& e = cells_[j];
            const double* a = &alpha_[j];
            double tot = 0;
            for (int k = 0; k < kClasses; ++k) tot += a[size_t(k) * F.cls.size()];
            const uint8_t g = a[size_t(RAMP) * F.cls.size()] > a[size_t(FLOOR) * F.cls.size()] ? RAMP : FLOOR;
            o.observed[i] = uint8_t(std::min<uint64_t>(frame_ - e.f_ground, kMaxFramesSince));
            o.cls[i] = g;
            o.class_conf[i] = uint8_t(round_half_even(255 * a[size_t(g) * F.cls.size()] / tot));
            o.height_band[i] = uint8_t(1 | e.overhead);
            o.age[i] = uint8_t(std::min(round_half_even((now - e.ground.t) * 10), 254.0));
        }
        if (std::isfinite(F.elev[j])) {
            o.elevation[i] = int16_t(round_half_even(F.elev[j] * 100));
            o.elevation_conf[i] = F.elev_conf[j] > 0 ? uint8_t(std::max(round_half_even(255 * F.elev_conf[j]), 1.0)) : 0;
        }
        if (std::isfinite(F.sigma[j])) o.sigma[i] = uint8_t(std::min(std::max(round_half_even(F.sigma[j] * 100), 0.0), 254.0));
        if (!beside[i] && std::isfinite(F.age[j])) o.age[i] = uint8_t(std::min(std::max(round_half_even(F.age[j] * 10), 0.0), 254.0));
    }
    // step: the neighbour (of 4) with the largest |difference| of the smoothed height, or the raw step when larger
    const int D[4][2] = {{0, -1}, {0, 1}, {-1, 0}, {1, 0}};
    for (int y = 0; y < size; ++y)
        for (int x = 0; x < size; ++x) {
            const size_t i = size_t(y) * size + x;
            double st = kNaN;
            if (o.elevation[i] != -32768)
                for (const auto& d : D) {
                    const int yy = y + d[0], xx = x + d[1];
                    if (yy < 0 || xx < 0 || yy >= size || xx >= size) continue;   // [D6]
                    const int16_t nv = o.elevation[size_t(yy) * size + xx];
                    if (nv == -32768) continue;
                    const double dd = double(nv) - o.elevation[i];
                    if (std::isnan(st) || std::fabs(dd) > std::fabs(st)) st = dd;
                }
            if (from[i] >= 0) {
                const double raw = round_half_even(F.step[size_t(from[i])] * 100);
                if (std::isfinite(raw) && (std::isnan(st) || std::fabs(raw) > std::fabs(st))) st = raw;
            }
            if (std::isfinite(st)) o.step[i] = int8_t(std::min(std::max(st, -127.0), 127.0));
            else o.elevation_conf[i] = 0;               // SPR.md §8: the step's confidence is the elevation's
        }
    return o;
}

}  // namespace ara::spr::terrain
