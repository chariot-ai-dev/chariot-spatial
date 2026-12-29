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
constexpr double kContact = 1e-9;             // m. Less overlap than this is a shared edge, less of a gap is none: it covers
                                              //   the rounding of coordinates up to kMaxCoord, and nothing physical

bool is_mover(int c) { return c == 9 || c == 10 || c == 11; }

// How bad a class is to miss, and Fused::veto's values.
enum Veto : uint8_t { V_NONE = 0, V_UNRESOLVED = 1, V_KERB = 2, V_DROP = 3, V_OBSTACLE = 4 };
uint8_t veto_of(int cls) {
    return cls == KERB ? V_KERB : cls == DROP ? V_DROP : cls > RAMP ? V_OBSTACLE : V_NONE;
}

uint8_t veto_of_kind(int k) { return k == 0 ? V_KERB : k == 1 ? V_DROP : V_OBSTACLE; }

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
    n_ = p_.size + 2 * p_.guard;
    if (!(std::isfinite(p_.res) && p_.res > 0) || p_.size < 1 || p_.size > int(kMaxSide) || p_.guard < 0 || p_.guard > int(kMaxSide))
        throw std::invalid_argument("terrain::Memory: an impossible window");
    if (!p_.cadence.valid()) throw std::invalid_argument("terrain::Memory: a frame period outside 0.01 to 1 s");
    reset();
}

void Memory::reset() {
    const size_t n = N();
    prec_.assign(n, 0.0); pm_.assign(n, 0.0); bias2_.assign(n, 0.0); bw_.assign(n, 0.0); w_.assign(n, 0.0);
    t_seen_.assign(n, -kInf); d_seen_.assign(n, -kInf); t_mover_.assign(n, -kInf);
    L_.assign(3 * n, 0.0); Lm_.assign(3 * n, 0.0); alpha_.assign(size_t(kClasses) * n, p_.alpha0);
    cells_.assign(n, Cell{});
    parts_.assign(n, PartRow{});
    slot_of_.assign(n, -1); slots_.clear(); free_.clear();
    frames_.clear(); first_frame_ = 1;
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
    if (!resumed_ && t - t_ > p_.cadence.gap_s()) return Update::STAMP_JUMP;
    return jumped(pose, t - t_) ? Update::POSE_JUMP : Update::ACCEPTED;
}

bool Memory::jumped(const Pose& from, const Pose& p, double dt) const {
    return std::hypot(p.x - from.x, p.y - from.y) > p_.max_speed_mps * dt + p_.jump_slack_m ||
           std::fabs(wrap(p.yaw - from.yaw)) > p_.max_yaw_rate * dt + p_.jump_slack_rad;
}

void Memory::shift_to(double x, double y) {
    const int n = n_;
    const long wx = long(std::floor(x / p_.res)) - n / 2, wy = long(std::floor(y / p_.res)) - n / 2;
    if (!have_org_) { org_x_ = wx; org_y_ = wy; have_org_ = true; return; }
    const long dx = wx - org_x_, dy = wy - org_y_;
    if (!dx && !dy) return;
    for (auto* a : {&prec_, &pm_, &bias2_, &bw_, &w_, &L_, &Lm_}) shift(*a, n, dx, dy, 0.0);
    for (auto* a : {&t_seen_, &d_seen_, &t_mover_}) shift(*a, n, dx, dy, -kInf);
    shift(alpha_, n, dx, dy, p_.alpha0);
    shift(cells_, n, dx, dy, Cell{});
    shift(parts_, n, dx, dy, PartRow{});
    for (long y = 0; y < n; ++y)            // what leaves the window gives its slot back
        for (long x = 0; x < n; ++x)
            if (x < dx || y < dy || x >= n + dx || y >= n + dy) drop_slot(size_t(y * n + x));
    shift(slot_of_, n, dx, dy, int32_t(-1));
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
    return cls == KERB ? K_KERB : cls == DROP ? K_DROP : cls > RAMP ? (is_mover(cls) ? K_MOVER : K_STATIC) : K_STATIC;
}

Memory::Slot& Memory::slot(size_t q) {
    if (slot_of_[q] < 0) {
        if (free_.empty()) { slot_of_[q] = int32_t(slots_.size()); slots_.emplace_back(); }
        else { slot_of_[q] = free_.back(); free_.pop_back(); slots_[size_t(slot_of_[q])] = Slot{}; }
    }
    return slots_[size_t(slot_of_[q])];
}

void Memory::drop_slot(size_t q) {
    if (slot_of_[q] < 0) return;
    free_.push_back(slot_of_[q]);
    slot_of_[q] = -1;
}

// [D4] Evidence counts for 20 s and 10 m, a mover's for 2 s. Frames are in order, so an age is a frame number.
Memory::Limits Memory::limits(double now) const {
    Limits l{frame_ + 1, frame_ + 1};
    for (size_t i = frames_.size(); i-- > 0;) {
        const uint32_t f = first_frame_ + uint32_t(i);
        if (!fresh(frames_[i], now, p_.expire_s)) break;
        l.still = f;
        if (fresh(frames_[i], now, p_.mover_expire_s)) l.mover = f;
    }
    return l;
}

// The direct evidence of a cell in short, at the time of `lim`.
Memory::Brief Memory::brief(size_t q, const Limits& lim) const {
    Brief o;
    uint32_t open = 0;
    const PartRow& row = parts_[q];
    if (slot_of_[q] < 0 && row[0] >> 3 < lim.still && std::equal(row.begin() + 1, row.end(), row.begin())) return o;    // most cells
    for (int b = 0; b < NP; ++b) {
        const uint32_t p = row[size_t(b)], f = p >> 3;
        if (f < lim.still || (p & 3) == NOTHING) continue;
        o.known |= 1u << b;
        o.newest = std::max(o.newest, f);
        if ((p & 3) != CLEAR) { open = std::max(open, f); continue; }
        o.clear |= 1u << b;
        o.over |= (p >> 2 & 1) << b;
        o.oldest = std::min(o.oldest, f);
    }
    o.bad = open;
    if (slot_of_[q] < 0) return o;
    const Slot& h = slots_[size_t(slot_of_[q])];
    for (int k = 0; k < KINDS; ++k)
        for (int b = 0; b < NP; ++b)
            if ((h.score >> 4 * b & 15) && h.kind[k][b] >= (k == K_MOVER ? lim.mover : lim.still)) o.bad = std::max(o.bad, h.kind[k][b]);
    return o;
}

// The newest look at one of the parts in `mask` of cell q that found ground or something unresolved; 0: none.
uint32_t Memory::newest(size_t q, uint32_t mask, const Limits& lim) const {
    uint32_t f = 0;
    for (int b = 0; b < NP; ++b) {
        const uint32_t p = parts_[q][size_t(b)];
        if ((mask >> b & 1) && (p & 3) != NOTHING && p >> 3 >= lim.still) f = std::max(f, p >> 3);
    }
    return f;
}

// What the direct evidence says of the parts in `mask` of cell q, added to what it says of the rest of the area.
void Memory::look(size_t q, uint32_t mask, const Brief& o, const Limits& lim, double far, Sum& s) const {
    if (mask & o.known) s.newest = std::max(s.newest, o.newest);
    if (mask & o.clear) s.oldest = std::min(s.oldest, o.oldest);
    s.over |= (mask & o.over) != 0;
    s.clear &= (mask & ~o.clear) == 0;
    if (slot_of_[q] < 0) return;
    const Slot* h = &slots_[size_t(slot_of_[q])];
    for (int b = 0; b < NP; ++b) {
        if ((mask >> b & 1) && (h->score >> 4 * b & 15)) {
            for (int k = 0; k < KINDS; ++k) {
                const uint32_t f = h->kind[k][b];
                if (f < (k == K_MOVER ? lim.mover : lim.still)) continue;       // none, or expired
                // the worst; of an obstacle and a mover, or of two parts, the one seen last, the nearest, the surer
                const uint8_t v = veto_of_kind(k), c = h->conf[k][b];
                if (v > s.veto || (v == s.veto && (f > s.frame || (f == s.frame && (far < s.far || (far == s.far && c > s.conf)))))) {
                    s.veto = v; s.cls = h->cls[k][b]; s.conf = c; s.frame = f; s.from = q; s.far = far;
                }
                if (v < V_OBSTACLE) s.bands |= 1;
            }
            for (int m = 0; m < 2; ++m)
                for (int z = 0; z < 3; ++z)
                    if (h->band[m][z][b] >= (m ? lim.mover : lim.still)) s.bands |= kBandBits[z];
        }
    }
}

// Does a hazard in this cell no longer count?
bool Memory::expired_in(size_t q, const Limits& lim) const {
    if (slot_of_[q] < 0) return false;
    const Slot& h = slots_[size_t(slot_of_[q])];
    for (int k = 0; k < KINDS; ++k)
        for (int b = 0; b < NP; ++b)
            if (h.kind[k][b] && h.kind[k][b] < (k == K_MOVER ? lim.mover : lim.still)) return true;
    return false;
}

void Memory::clear_height(size_t i) { prec_[i] = pm_[i] = bias2_[i] = bw_[i] = 0.0; }

// The smoothed map of a cell starts over: what it says is of a time before what happened there.
void Memory::forget_cell(size_t q) {
    const size_t n = N();
    clear_height(q);
    cells_[q] = Cell{};
    w_[q] = 0.0; t_seen_[q] = d_seen_[q] = t_mover_[q] = -kInf;
    for (int b = 0; b < 3; ++b) L_[size_t(b) * n + q] = Lm_[size_t(b) * n + q] = 0.0;
    for (int c = 0; c < kClasses; ++c) alpha_[size_t(c) * n + q] = p_.alpha0;
}

void Memory::expire() {
    while (!frames_.empty() && !fresh(frames_.front(), t_, p_.expire_s)) { frames_.pop_front(); ++first_frame_; }
    const Limits lim = limits(t_);
    for (size_t q = 0; q < N(); ++q) {
        Cell& e = cells_[q];
        if (e.step.ever() && !fresh(e.step, t_, p_.expire_s)) e.step = Seen{};
        const Seen any{t_seen_[q], d_seen_[q]};
        if (any.ever() && !fresh(any, t_, p_.expire_s)) forget_cell(q);
        if ((e.height.ever() && !fresh(e.height, t_, p_.expire_s)) || (e.height_any.ever() && !fresh(e.height_any, t_, p_.expire_s))) {
            clear_height(q);
            e.height = e.height_any = Seen{};
        }
        if (!expired_in(q, lim)) continue;
        // [D4] the claims that expired go, the others stand. The parts they leave know nothing: neither the floor nor the
        // smoothed map from before says what is there now
        forget_cell(q);
        Slot& h = slots_[size_t(slot_of_[q])];
        for (int b = 0; b < NP; ++b) {
            bool left = false;
            for (int k = 0; k < KINDS; ++k) {
                if (h.kind[k][b] < (k == K_MOVER ? lim.mover : lim.still)) h.kind[k][b] = 0;
                left |= h.kind[k][b] != 0;
            }
            if (!left) h.score &= ~(uint64_t(15) << 4 * b);
        }
        if (!h.score) drop_slot(q);
    }
}

Update Memory::update(const Frame& f, const Pose& pose, double t, bool mono) {
    const Update verdict = admit(f, pose, t, mono);
    ++counts_[size_t(verdict)];
    const bool jump = verdict == Update::POSE_JUMP;     // the map stays as it is; only relocated() hears of it
    far_n_ = !jump ? 0 : far_n_ > 0 && t > far_t_ && t - far_t_ <= p_.cadence.gap_s() && !jumped(far_, pose, t - far_t_) ? far_n_ + 1 : 1;
    far_ = pose; far_t_ = t;
    resumed_ = false;
    if (verdict != Update::ACCEPTED) return verdict;
    if (!have_t_) { stream_ = f.stream; mono_ = mono; }
    ++frame_;

    const double x0 = pose.x, y0 = pose.y, yaw = pose.yaw;
    double dd = 0.0;
    if (have_xy_) { dd = std::hypot(x0 - last_x_, y0 - last_y_); odo_ += dd; }
    const double dt = have_t_ ? t - t_ : 0.0;
    shift_to(x0, y0);
    if (have_t_) forget(dt, dd);
    t_ = t; have_t_ = true; last_x_ = x0; last_y_ = y0; last_yaw_ = yaw; have_xy_ = true;
    frames_.push_back({t, odo_});
    expire();

    // the measurements: observed cells with direct points, in row-major order
    struct M { int cls; double conf; uint8_t band; bool has_e; double ez, sig, cx, cy, cz, zpt, rng, bias, R, X, Y, CX, CY;
               long gx, gy; uint8_t hazard; double hazard_conf; double step, hs, hs_conf; bool direct; };
    std::vector<M> ms;
    std::vector<int32_t> at(size_t(f.width) * f.height, -1);   // input cell -> its measurement
    const double c = std::cos(yaw), s = std::sin(yaw);
    const double w0 = mono ? p_.mono_weight : p_.truth_weight;
    const int ncam = int(rig_.size());
    for (uint32_t iy = 0; iy < f.height; ++iy)
        for (uint32_t ix = 0; ix < f.width; ++ix) {
            const size_t i = size_t(iy) * f.width + ix;
            if (f.observed[i] != 0) continue;
            // [D11] only a direct point proves ground. A footprint splat (points 0) shows none, but what it warns of counts
            const bool splat = f.points && f.points[i] == 0;
            if (splat && f.cls[i] != 0 && f.cls[i] != KERB && f.cls[i] != DROP && f.cls[i] <= RAMP && f.class_conf[i] != 0 && !(f.height_band[i] & kStaticBands)) continue;
            M m{};
            m.direct = !splat;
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
        if (!a.has_e || !b.has_e || !a.direct || !b.direct) return;
        const double st = b.ez - a.ez, sg = std::hypot(a.sig, b.sig);
        if (!(std::fabs(st) <= std::fabs(a.step))) a.step = st;
        if (!(std::fabs(st) <= std::fabs(b.step))) b.step = -st;
        const bool ground = a.cls >= FLOOR && a.cls <= RAMP && b.cls >= FLOOR && b.cls <= RAMP;
        if (!ground || std::fabs(st) < std::max({p_.kerb_min_m - 1e-9, 3 * sg, a.bias, b.bias})) return;
        if (std::fabs(st) > std::fabs(a.hs)) { a.hs = st; a.hs_conf = step_conf(st, sg); }
        if (std::fabs(st) > std::fabs(b.hs)) { b.hs = -st; b.hs_conf = step_conf(st, sg); }
    };
    for (uint32_t iy = 0; iy < f.height; ++iy)
        for (uint32_t ix = 0; ix < f.width; ++ix) {
            const size_t i = size_t(iy) * f.width + ix;
            if (ix + 1 < f.width) steps(i, i + 1);
            if (iy + 1 < f.height) steps(i, i + f.width);
        }
    for (M& m : ms) {                       // its class and its height are those of the most severe step
        if (m.hs == 0.0) continue;
        const uint8_t cls = std::fabs(m.hs) > p_.drop_min_m ? DROP : KERB;
        if (veto_of(cls) > veto_of(m.hazard)) { m.hazard = cls; m.hazard_conf = m.hs_conf; m.step = m.hs; }
    }

    const long n = n_;
    const size_t NN = N();
    auto cell_at = [&](long tx, long ty) -> long { return tx < 0 || ty < 0 || tx >= n || ty >= n ? -1 : ty * n + tx; };

    // for the smoothed map: what this frame's points say of the cell they lie in: a hazard, else unresolved, else ground
    enum Now : uint8_t { NONE = 0, GROUND = 1, UNRESOLVED = 2, HAZARD = 3 };
    std::vector<uint8_t> now(NN, NONE);
    // [D1] THE DIRECT EVIDENCE. An observation is somewhere in its input cell. A hazard or an unresolved view touches every
    // part that this cell reaches; ground covers a part only when input cells that show nothing else cover it whole.
    std::vector<uint16_t> marked(NN, 0), open(NN, 0);
    const double turn = std::fabs(c) + std::fabs(s), pr = p_.res / PARTS;
    const double reach = 0.5 * f.res * turn, lim_f = 0.5 * f.res + 0.5 * pr * turn - kContact, lim_m = 0.5 * pr + reach - kContact;
    std::vector<uint8_t> clean(at.size(), 0);
    for (size_t i = 0; i < at.size(); ++i) {
        if (at[i] < 0) continue;
        const M& m = ms[size_t(at[i])];
        const bool ground = !m.hazard && m.cls != 0 && m.conf > 0;      // it says so
        const bool above = f.points && !(m.band & 1);                   // but its direct points lie overhead only
        const bool resolved = m.hazard || (ground && !above);
        clean[i] = resolved && !m.hazard && f.points;
        const long j = cell_at(m.gx, m.gy);
        if (j >= 0) {
            now[size_t(j)] = std::max<uint8_t>(now[size_t(j)], m.hazard ? HAZARD : resolved ? GROUND : UNRESOLVED);
            Cell& e = cells_[size_t(j)];
            if (std::isfinite(m.step)) {
                if (e.step.t != t || std::fabs(m.step) > std::fabs(e.step_m)) e.step_m = float(m.step);
                e.step = {t, odo_};
            }
        }
        if (resolved && !m.hazard) continue;        // ground: proven, it clears below; else it says nothing
        const double lx = m.X - double(org_x_) * p_.res, ly = m.Y - double(org_y_) * p_.res;    // from the window's corner
        const long np = n * PARTS;
        const long ax = std::max(long(std::floor((lx - reach) / pr)), 0L), bx = std::min(long(std::floor((lx + reach) / pr)), np - 1);
        const long ay = std::max(long(std::floor((ly - reach) / pr)), 0L), by = std::min(long(std::floor((ly + reach) / pr)), np - 1);
        const Kind kind = kind_of(m.hazard);
        // an obstacle occupies something: the low band when the producer names none
        const uint8_t occ = (m.band & kOccBands) || veto_of(m.hazard) != V_OBSTACLE ? m.band & kOccBands : 2;
        const uint8_t conf = uint8_t(round_half_even(255 * m.hazard_conf));
        for (long py = ay; py <= by; ++py)
            for (long px = ax; px <= bx; ++px) {
                const double ex = (double(px) + 0.5) * pr - lx, ey = (double(py) + 0.5) * pr - ly;
                if (std::fabs(ex) >= lim_m || std::fabs(ey) >= lim_m || std::fabs(c * ex + s * ey) >= lim_f || std::fabs(-s * ex + c * ey) >= lim_f) continue;
                const size_t q = size_t(py / PARTS * n + px / PARTS);
                const int b = int(py % PARTS * PARTS + px % PARTS);
                if (!m.hazard) { open[q] = uint16_t(open[q] | 1u << b); continue; }
                marked[q] = uint16_t(marked[q] | 1u << b);
                Slot& h = slot(q);
                if (h.kind[kind][b] != frame_ || conf > h.conf[kind][b]) { h.cls[kind][b] = m.hazard; h.conf[kind][b] = conf; }
                h.kind[kind][b] = frame_;
                for (int z = 0; z < 3; ++z) if (occ & kBandBits[z]) h.band[kind == K_MOVER][z][b] = frame_;
            }
    }
    // how many clean cells, and clean cells under an overhang, lie before a corner of the frame: any box in four reads
    const size_t W1 = f.width + size_t(1);
    std::vector<uint32_t> cleans(W1 * (f.height + size_t(1)), 0), overs(cleans.size(), 0);
    for (size_t iy = 0; iy < f.height; ++iy)
        for (size_t ix = 0; ix < f.width; ++ix) {
            const size_t i = iy * f.width + ix, o = (iy + 1) * W1 + ix + 1;
            cleans[o] = cleans[o - 1] + cleans[o - W1] - cleans[o - W1 - 1] + clean[i];
            overs[o] = overs[o - 1] + overs[o - W1] - overs[o - W1 - 1] + (clean[i] && (ms[size_t(at[i])].band & 8));
        }
    // the clean input cells under the square of half side `half` around a point of the memory (under the box of the turned
    // square): 0 none, 1 some, 2 all of it
    const double gx0 = f.ox - 0.5 * f.res, gy0 = f.oy - 0.5 * f.res;
    auto ground_under = [&](double X, double Y, double half, bool& over) {
        const double dx = X - x0, dy = Y - y0, bx = c * dx + s * dy, by = -s * dx + c * dy, ext = half * turn - kContact;
        const long ax = long(std::floor((bx - ext - gx0) / f.res)), ex = long(std::floor((bx + ext - gx0) / f.res));
        const long ay = long(std::floor((by - ext - gy0) / f.res)), ey = long(std::floor((by + ext - gy0) / f.res));
        const long cx0 = std::max(ax, 0L), cy0 = std::max(ay, 0L), cx1 = std::min(ex, long(f.width) - 1), cy1 = std::min(ey, long(f.height) - 1);
        over = false;
        if (cx0 > cx1 || cy0 > cy1) return 0;
        auto box = [&](const std::vector<uint32_t>& a) {
            return a[size_t(cy1 + 1) * W1 + size_t(cx1 + 1)] - a[size_t(cy0) * W1 + size_t(cx1 + 1)] -
                   a[size_t(cy1 + 1) * W1 + size_t(cx0)] + a[size_t(cy0) * W1 + size_t(cx0)];
        };
        const uint32_t got = box(cleans);
        over = box(overs) > 0;
        return got == 0 ? 0 : long(got) == (ex - ax + 1) * (ey - ay + 1) ? 2 : 1;
    };
    const uint32_t mine = frame_ << 3;
    const uint64_t once = uint64_t(std::min(std::max(p_.hazard_hit, 1), 15)), again = uint64_t(std::min(std::max(p_.hazard_max, 1), 15));
    for (size_t q = 0; q < NN; ++q) {
        const double qx = double(org_x_ + long(q) % n) * p_.res, qy = double(org_y_ + long(q) / n) * p_.res;    // its corner
        bool over = false;
        const int whole = ground_under(qx + 0.5 * p_.res, qy + 0.5 * p_.res, 0.5 * p_.res, over);
        if (whole == 0 && !marked[q] && !open[q]) continue;
        Slot* h = slot_of_[q] < 0 ? nullptr : &slots_[size_t(slot_of_[q])];
        for (int b = 0; b < NP; ++b) {
            uint32_t& part = parts_[q][size_t(b)];
            const uint32_t bit = 1u << b;
            if (open[q] & bit) part = mine | OPEN;
            if (marked[q] & bit) {              // any hazard renews the warning, whatever its class
                uint64_t v = h->score >> 4 * b & 15;
                v = v ? std::max(v, again) : once;
                h->score = (h->score & ~(uint64_t(15) << 4 * b)) | v << 4 * b;
                if (!(open[q] & bit)) part = NOTHING;
            }
            if ((marked[q] | open[q]) & bit || whole == 0) continue;
            bool above = over;
            if (whole == 1 && ground_under(qx + (b % PARTS + 0.5) * pr, qy + (b / PARTS + 0.5) * pr, 0.5 * pr, above) != 2) {
                if (above && (part & 3) == CLEAR) part |= 4u;       // half covered: the ground is as old as it was, but
                continue;                                           //   what hangs over the half hangs over the part
            }
            if (h && (h->score >> 4 * b & 15)) {        // ground on a hazard counts it down, and once it is gone:
                h->score -= uint64_t(1) << 4 * b;
                if (h->score >> 4 * b & 15) continue;
                for (auto& k : h->kind) k[b] = 0;
                for (auto& m : h->band) for (auto& z : m) z[b] = 0;
            }
            part = mine | (above ? 4u : 0u) | CLEAR;
        }
        if (h && !h->score) drop_slot(q);
    }

    ms.erase(std::remove_if(ms.begin(), ms.end(), [](const M& m) { return !m.direct; }), ms.end());     // no splat in the smoothed map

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
            if (veto_of(m.cls)) cells_[ci].warned[is_mover(m.cls)] = {t, odo_};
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
    const int n = n_;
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

// The smoothed map at a time: heights, the kerbs in them, which ground a cell shows, and the warnings that only the
// neighbours' kernels give. It never says that a cell is ground.
Memory::Smooth Memory::smooth(double now, const Limits& lim) const {
    const size_t NN = N();
    Smooth m;
    m.elev.assign(NN, kNaN); m.sigma.assign(NN, kNaN); m.ground_conf.assign(NN, 1.0 / kClasses); m.kerb_conf.assign(NN, 0.0); m.conf.assign(NN, 0.0);
    m.seen.assign(NN, 0); m.ground_cls.assign(NN, FLOOR); m.kerb.assign(NN, 0); m.cls.assign(NN, 0); m.bands.assign(NN, 0);
    // what update() would forget until `now`
    const double lam = std::pow(0.5, (now - t_) / p_.half_time_s), lam_m = std::pow(0.5, (now - t_) / p_.mover_half_s);
    std::vector<double> b2(NN, 0.0);
    std::vector<uint8_t> ground(NN, 0);
    for (size_t i = 0; i < NN; ++i) {
        if (!(w_[i] > 0)) continue;
        if (now > t_ && (expired_in(i, lim) || !fresh({t_seen_[i], d_seen_[i]}, now, p_.expire_s))) continue;
        m.seen[i] = w_[i] * lam > p_.seen_weight;
        const Cell& e = cells_[i];
        const bool aged = (e.height.ever() && !fresh(e.height, now, p_.expire_s)) || (e.height_any.ever() && !fresh(e.height_any, now, p_.expire_s));
        if (prec_[i] > 0 && !aged) {
            b2[i] = bw_[i] > 0 ? bias2_[i] / bw_[i] : 0.0;
            m.elev[i] = pm_[i] / prec_[i];
            m.sigma[i] = std::sqrt(1.0 / prec_[i] + b2[i]);
        }
        // [D4] what a neighbour's sight gave expires with it
        const bool counts[2] = {fresh(e.warned[0], now, p_.expire_s), fresh(e.warned[1], now, p_.mover_expire_s)};
        double tot = 0, best = -kInf, worst = 0;
        int cls = 0, obst = RAMP + 1;
        double a[kClasses];
        for (int k = 0; k < kClasses; ++k) {
            a[k] = alpha_[size_t(k) * NN + i];
            if (veto_of(k) && !counts[is_mover(k)]) a[k] = p_.alpha0;
            else if (is_mover(k)) a[k] = p_.alpha0 + (a[k] - p_.alpha0) * lam_m;
            tot += a[k];
            if (a[k] > best) { best = a[k]; cls = k; }
            if (k > RAMP && a[k] > worst) { worst = a[k]; obst = k; }
        }
        bool occ[3];
        uint8_t bands = 0;
        for (size_t b = 0; b < 3; ++b) {
            occ[b] = (counts[0] && L_[b * NN + i] * lam > p_.occ_thresh) || (counts[1] && Lm_[b * NN + i] * lam_m > p_.occ_thresh);
            if (occ[b]) bands |= kBandBits[b];
        }
        m.ground_cls[i] = a[RAMP] > a[FLOOR] ? RAMP : FLOOR;
        m.ground_conf[i] = a[m.ground_cls[i]] / tot;
        ground[i] = m.seen[i] && cls >= FLOOR && cls <= RAMP && !occ[0] && !occ[1];
        if (!m.seen[i]) continue;
        if ((occ[0] || occ[1]) && cls <= RAMP) cls = obst;      // an occupied static band over ground
        if (veto_of(cls) == V_NONE) continue;                   // [D2] inferred ground is no ground
        m.cls[i] = uint8_t(cls); m.bands[i] = bands; m.conf[i] = a[cls] / tot;
    }
    m.kerb = kerbs(m.elev, m.sigma, ground, b2, m.kerb_conf);
    return m;
}

// THE RULE: what an area shows, from the direct evidence on its parts, and the smoothed map of the cells it touches.
Memory::Claim Memory::claim(const Sum& s, const Smooth& m, const size_t* cells, int n_cells, size_t centre, double now) const {
    Claim o;
    o.from = centre;
    auto seen_in = [&](uint32_t f) {
        o.observed = uint8_t(std::min<uint32_t>(frame_ - f, kMaxFramesSince));
        o.age = now - at_frame(f).t;
    };
    int kerb = -1, guess = -1;              // a kerb in the smoothed heights; the worst inferred warning
    for (int k = 0; k < n_cells; ++k) {
        const size_t q = cells[k];
        if (m.kerb[q] && (kerb < 0 || m.kerb_conf[q] > m.kerb_conf[cells[kerb]])) kerb = k;
        if (m.cls[q] && (guess < 0 || veto_of(m.cls[q]) > veto_of(m.cls[cells[guess]]))) guess = k;
    }
    if (s.veto >= V_KERB) {                 // [D1] a hazard stands on some part
        o.veto = s.veto; o.cls = s.cls; o.conf = s.conf / 255.0; o.bands = s.bands; o.from = s.from;
        seen_in(s.frame);
    } else if (kerb >= 0) {                 // [D5]
        o.veto = V_KERB; o.cls = KERB; o.from = cells[kerb]; o.conf = m.kerb_conf[o.from];
        const Seen& h = cells_[o.from].height;
        if (h.ever()) { o.observed = h.t < t_ ? 1 : 0; o.age = now - h.t; }     // heights keep no frame number
        else { o.observed = kInferred; o.age = kInf; }
    } else if (s.clear) {                   // every part has ground that is newer than all else there
        o.veto = V_NONE; o.cls = m.ground_cls[centre]; o.conf = m.ground_conf[centre];
        o.bands = s.over ? 1 | 8 : 1;
        seen_in(s.oldest);
    } else if (s.newest) {                  // seen, but not all of it, or not resolved
        o.veto = V_UNRESOLVED;
        seen_in(s.newest);
    } else if (guess >= 0) {                // [D2] a warning the neighbours give
        o.from = cells[guess];
        o.veto = veto_of(m.cls[o.from]); o.cls = m.cls[o.from]; o.conf = m.conf[o.from]; o.bands = m.bands[o.from];
        o.observed = kInferred; o.age = kInf;
    } else if (m.seen[centre] && std::isfinite(m.elev[centre])) {   // only its height is guessed
        o.veto = V_UNRESOLVED; o.observed = kInferred; o.age = kInf;
    } else {
        o.age = kInf;
        return o;
    }
    // SPR.md §8: every seen cell names a band; an obstacle that no band shows occupied, the low one
    if (o.veto == V_OBSTACLE && !(o.bands & kOccBands)) o.bands |= 2;
    if (!o.bands || o.veto == V_KERB || o.veto == V_DROP) o.bands |= 1;
    return o;
}

Fused Memory::fused(double now) const {
    const size_t NN = N();
    Fused F;
    F.seen.assign(NN, 0); F.cls.assign(NN, 0); F.bands.assign(NN, 0); F.elev.assign(NN, kNaN); F.sigma.assign(NN, kNaN);
    F.conf.assign(NN, 0.0); F.age.assign(NN, kInf); F.weight = w_; F.dist_since.assign(NN, kInf); F.kerb.assign(NN, 0);
    F.observed.assign(NN, kNever); F.elev_conf.assign(NN, 0.0); F.step.assign(NN, kNaN); F.veto.assign(NN, V_NONE);
    if (!ready(now)) return F;
    const Limits lim = limits(now);
    const Smooth m = smooth(now, lim);
    F.kerb = m.kerb;
    for (size_t i = 0; i < NN; ++i) {
        Sum s;
        const Brief b = brief(i, lim);
        look(i, 0xffff, b, lim, 0.0, s);
        const Claim o = claim(s, m, &i, 1, i, now);
        if (o.observed == kNever) continue;
        F.seen[i] = 1; F.cls[i] = o.cls; F.bands[i] = o.bands; F.conf[i] = o.conf; F.veto[i] = o.veto;
        F.observed[i] = o.observed; F.age[i] = o.age;
        if (o.observed != kInferred && o.observed < frames_.size()) F.dist_since[i] = odo_ - at_frame(frame_ - o.observed).d;
        if (!o.cls) continue;               // [D2] an unknown cell has no height and no step
        const Cell& e = cells_[i];
        // [D1] a height from before a hazard or an unresolved view in this cell does not describe it
        const double since = b.bad ? at_frame(b.bad).t : -kInf;
        if (!(e.height.t < since)) { F.elev[i] = m.elev[i]; F.sigma[i] = m.sigma[i]; }
        if (std::isfinite(F.elev[i]) && e.height.ever())
            F.elev_conf[i] = std::pow(0.5, (now - e.height.t) / p_.half_time_s + (odo_ - e.height.d) / p_.half_dist_m);
        if (e.step.ever() && fresh(e.step, now, p_.expire_s) && e.step.t >= since) F.step[i] = e.step_m;
    }
    return F;
}

std::vector<Object> Memory::objects(int min_cells, double now) const {
    const int n = n_;
    const size_t NN = N();
    std::vector<Object> out;
    if (!ready(now)) return out;
    const Limits lim = limits(now);
    const Smooth m = smooth(now, lim);
    std::vector<uint16_t> occ(NN, 0);       // the parts that hold a still obstacle in the chair's way
    for (size_t i = 0; i < NN; ++i) {
        if (slot_of_[i] >= 0) {
            const Slot& h = slots_[size_t(slot_of_[i])];
            for (int b = 0; b < NP; ++b)
                if ((h.score >> 4 * b & 15) && h.kind[K_STATIC][b] >= lim.still && (h.band[0][0][b] >= lim.still || h.band[0][1][b] >= lim.still))
                    occ[i] = uint16_t(occ[i] | 1u << b);
        }
        if (occ[i] || !(m.bands[i] & kStaticBands) || m.cls[i] <= RAMP || is_mover(m.cls[i])) continue;
        Sum s;
        look(i, 0xffff, brief(i, lim), lim, 0.0, s);
        if (!s.veto && !s.newest) occ[i] = 0xffff;      // nothing direct is known of it, and its neighbours say so
    }
    std::vector<uint8_t> done(NN, 0);
    std::vector<size_t> stack, cells;
    for (size_t i0 = 0; i0 < NN; ++i0) {
        if (!occ[i0] || done[i0]) continue;
        stack.assign(1, i0); done[i0] = 1; cells.clear();
        while (!stack.empty()) {
            const size_t i = stack.back(); stack.pop_back(); cells.push_back(i);
            const int y = int(i / size_t(n)), x = int(i % size_t(n));
            for (int dy = -1; dy <= 1; ++dy)
                for (int dx = -1; dx <= 1; ++dx) {
                    const int yy = y + dy, xx = x + dx;
                    if (yy < 0 || xx < 0 || yy >= n || xx >= n) continue;
                    const size_t j = size_t(yy) * size_t(n) + size_t(xx);
                    if (occ[j] && !done[j]) { done[j] = 1; stack.push_back(j); }
                }
        }
        if (int(cells.size()) < min_cells) continue;
        // [D10] the box holds the parts where the thing was directly seen, and the whole of an inferred cell. In parts of
        // a cell, from the window's corner.
        long x0 = long(n) * PARTS, x1 = -1, y0 = x0, y1 = -1;
        for (size_t i : cells)
            for (int b = 0; b < NP; ++b) {
                if (!(occ[i] >> b & 1)) continue;
                const long x = long(i) % n * PARTS + b % PARTS, y = long(i) / n * PARTS + b / PARTS;
                x0 = std::min(x0, x); x1 = std::max(x1, x); y0 = std::min(y0, y); y1 = std::max(y1, y);
            }
        const double half = 0.5 * p_.res / PARTS;
        out.push_back({(double(2 * PARTS * org_x_ + x0 + x1 + 1)) * half, (double(2 * PARTS * org_y_ + y0 + y1 + 1)) * half,
                       double(x1 - x0 + 1) * half, double(y1 - y0 + 1) * half, int(cells.size())});
    }
    return out;
}

Out Memory::publish(const Pose& pose, double res, int size, double now) const {
    const bool sound = std::isfinite(res) && res >= 0 && size >= 0 && size <= int(kMaxSide);
    if (!(std::isfinite(res) && res > 0)) res = p_.res;
    if (size <= 0 || size > int(kMaxSide)) size = p_.size;
    const long n = n_;
    const size_t M = size_t(size) * size_t(size);
    Out o;
    o.size = size; o.res = res; o.origin = -0.5 * size * res + 0.5 * res;
    o.observed.assign(M, kNever); o.cls.assign(M, 0); o.class_conf.assign(M, 0); o.height_band.assign(M, 0);
    o.sigma.assign(M, 255); o.age.assign(M, 255); o.elevation.assign(M, int16_t(-32768)); o.step.assign(M, int8_t(-128));
    o.elevation_conf.assign(M, 0);
    // [D7] a pose the memory cannot place, or one that jumped since the last frame, shows nothing
    if (!sound || !ready(now) || !pose_ok(pose) || !(size * res <= 2 * kMaxExtent)) return o;
    if (jumped(pose, now - t_)) return o;
    const Limits lim = limits(now);
    const Smooth sm = smooth(now, lim);
    const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);

    std::vector<Brief> briefs(N());
    for (size_t q = 0; q < N(); ++q) briefs[q] = brief(q, lim);
    // [D10] an output cell answers for all of its area: every part of a memory cell that it reaches
    const double turn = std::fabs(c) + std::fabs(s), hs = 0.5 * p_.res, ho = 0.5 * res, hp = hs / PARTS;
    const double lim_o = ho + hs * turn - kContact, lim_s = hs + ho * turn - kContact;
    const double lim_op = ho + hp * turn - kContact, lim_sp = hp + ho * turn - kContact;
    const double ext = ho * turn - kContact;
    // the parts' middles from their cell's middle, in the memory's and in the output's axes
    double px[NP], py[NP], pu[NP], pv[NP];
    for (int b = 0; b < NP; ++b) {
        const double ex = (2 * (b % PARTS) + 1 - PARTS) * hp, ey = (2 * (b / PARTS) + 1 - PARTS) * hp;
        px[b] = ex; py[b] = ey; pu[b] = c * ex + s * ey; pv[b] = -s * ex + c * ey;
    }
    // which parts of a memory cell the output cell reaches, given the way from its middle to the memory cell's
    auto reached = [&](double dx, double dy) {
        const double du = c * dx + s * dy, dv = -s * dx + c * dy;
        uint32_t mask = 0;
        for (int b = 0; b < NP; ++b)
            mask |= uint32_t((std::fabs(dx + px[b]) < lim_sp) & (std::fabs(dy + py[b]) < lim_sp) & (std::fabs(du + pu[b]) < lim_op) &
                             (std::fabs(dv + pv[b]) < lim_op)) << b;
        return mask;
    };
    std::vector<size_t> cells;
    std::vector<double> step_raw(M, kNaN);
    for (int iy = 0; iy < size; ++iy)
        for (int ix = 0; ix < size; ++ix) {
            const double bx = o.origin + ix * res, by = o.origin + iy * res;
            const double X = pose.x + c * bx - s * by, Y = pose.y + s * bx + c * by;
            const long tx0 = long(std::floor((X - ext) / p_.res)) - org_x_, tx1 = long(std::floor((X + ext) / p_.res)) - org_x_;
            const long ty0 = long(std::floor((Y - ext) / p_.res)) - org_y_, ty1 = long(std::floor((Y + ext) / p_.res)) - org_y_;
            if (tx1 < 0 || ty1 < 0 || tx0 >= n || ty0 >= n) continue;
            Sum sum;
            if (tx0 < 0 || ty0 < 0 || tx1 >= n || ty1 >= n) sum.clear = false;      // it reaches out of the window
            cells.clear();
            for (long ty = std::max(ty0, 0L); ty <= std::min(ty1, n - 1); ++ty)
                for (long tx = std::max(tx0, 0L); tx <= std::min(tx1, n - 1); ++tx) {
                    const double dx = (double(org_x_ + tx) + 0.5) * p_.res - X, dy = (double(org_y_ + ty) + 0.5) * p_.res - Y;
                    if (std::fabs(dx) >= lim_s || std::fabs(dy) >= lim_s || std::fabs(c * dx + s * dy) >= lim_o || std::fabs(-s * dx + c * dy) >= lim_o) continue;
                    const size_t q = size_t(ty * n + tx);
                    cells.push_back(q);
                    const Brief& o_q = briefs[q];
                    // most cells need no look at their parts: nothing is known of them, or all of them are clear
                    if (slot_of_[q] < 0 && (!o_q.known || (o_q.clear == 0xffff && (!o_q.over || o_q.over == 0xffff)))) { look(q, 0xffff, o_q, lim, 0.0, sum); continue; }
                    if (slot_of_[q] < 0 && !sum.clear && o_q.newest <= sum.newest) continue;    // it can add nothing
                    look(q, reached(dx, dy), o_q, lim, std::hypot(dx, dy), sum);
                }
            if (cells.empty()) continue;
            if (!sum.veto && !sum.clear && sum.newest) {    // unknown: when was a part that it reaches last looked at?
                sum.newest = 0;
                for (size_t q : cells) {
                    if (briefs[q].newest <= sum.newest) continue;
                    const double dx = (double(org_x_ + long(q) % n) + 0.5) * p_.res - X, dy = (double(org_y_ + long(q) / n) + 0.5) * p_.res - Y;
                    sum.newest = std::max(sum.newest, newest(q, reached(dx, dy), lim));
                }
            }
            const long gx = std::min(std::max(long(std::floor(X / p_.res)) - org_x_, 0L), n - 1), gy = std::min(std::max(long(std::floor(Y / p_.res)) - org_y_, 0L), n - 1);
            const Claim k = claim(sum, sm, cells.data(), int(cells.size()), size_t(gy * n + gx), now);
            if (k.observed == kNever) continue;
            const size_t i = size_t(iy) * size_t(size) + size_t(ix), j = k.from;
            o.observed[i] = k.observed;
            o.cls[i] = k.cls;
            o.class_conf[i] = uint8_t(round_half_even(255 * k.conf));
            o.height_band[i] = k.bands;
            if (std::isfinite(k.age)) o.age[i] = uint8_t(std::min(std::max(round_half_even(k.age * 10), 0.0), 254.0));
            // [D1] a height or a step from before a hazard or an unresolved view in its cell does not describe it
            const Cell& e = cells_[j];
            const double since = briefs[j].bad ? at_frame(briefs[j].bad).t : -kInf;
            if (std::isfinite(sm.elev[j]) && !(e.height.t < since)) {
                o.elevation[i] = int16_t(round_half_even(sm.elev[j] * 100));
                o.sigma[i] = uint8_t(std::min(std::max(round_half_even(sm.sigma[j] * 100), 0.0), 254.0));
                if (e.height.ever()) {
                    const double conf = std::pow(0.5, (now - e.height.t) / p_.half_time_s + (odo_ - e.height.d) / p_.half_dist_m);
                    o.elevation_conf[i] = uint8_t(std::max(round_half_even(255 * conf), 1.0));
                }
            }
            if (e.step.ever() && fresh(e.step, now, p_.expire_s) && e.step.t >= since) step_raw[i] = round_half_even(e.step_m * 100);
        }
    // step: the neighbour (of 4) with the largest |difference| of the smoothed height, or the raw step when larger
    const int D[4][2] = {{0, -1}, {0, 1}, {-1, 0}, {1, 0}};
    for (int y = 0; y < size; ++y)
        for (int x = 0; x < size; ++x) {
            const size_t i = size_t(y) * size_t(size) + size_t(x);
            double st = kNaN;
            if (o.elevation[i] != -32768)
                for (const auto& d : D) {
                    const int yy = y + d[0], xx = x + d[1];
                    if (yy < 0 || xx < 0 || yy >= size || xx >= size) continue;   // [D6]
                    const int16_t nv = o.elevation[size_t(yy) * size_t(size) + size_t(xx)];
                    if (nv == -32768) continue;
                    const double dd = double(nv) - o.elevation[i];
                    if (std::isnan(st) || std::fabs(dd) > std::fabs(st)) st = dd;
                }
            if (std::isfinite(step_raw[i]) && (std::isnan(st) || std::fabs(step_raw[i]) > std::fabs(st))) st = step_raw[i];
            if (!std::isfinite(st)) { o.elevation_conf[i] = 0; continue; }     // SPR.md §8: the step's confidence is the elevation's
            o.step[i] = int8_t(std::min(std::max(st, -127.0), 127.0));
            if (o.cls[i] == KERB && std::fabs(st) > 100 * p_.drop_min_m) o.cls[i] = DROP;     // [D5] the step it shows is one
        }
    // [D2] an unknown cell has no height and no step: they are of a memory cell, and say nothing for the area. Its
    // neighbours' steps have counted the height.
    for (size_t i = 0; i < M; ++i)
        if (o.cls[i] == 0) { o.elevation[i] = -32768; o.elevation_conf[i] = 0; o.step[i] = -128; o.sigma[i] = 255; }
    return o;
}

}  // namespace ara::spr::terrain
