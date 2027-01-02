#include "tracks/stereo.hh"

#include <algorithm>
#include <cmath>
#include <cstring>

#if defined(__ARM_NEON)
#include <arm_neon.h>
#endif

namespace tracks {
namespace {

struct V { double x, y, z; };
V operator+(V a, V b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
V operator-(V a, V b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
V operator*(double s, V a) { return {s * a.x, s * a.y, s * a.z}; }
double dot(V a, V b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
V cross(V a, V b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
V unit(V a) { return (1 / std::sqrt(dot(a, a))) * a; }

struct Eye { V at, right, down, ahead; };                  // a camera in odom at the time of its picture

Eye eye(const Camera& c, const chair::Pose2& p) {
    const double y = c.yaw + p.heading, cy = std::cos(y), sy = std::sin(y), cp = std::cos(c.pitch), sp = std::sin(c.pitch), cr = std::cos(c.roll), sr = std::sin(c.roll);
    const V f{cp * cy, cp * sy, sp}, r0{sy, -cy, 0}, d0{sp * cy, sp * sy, -cp};
    const chair::Pose2 o = chair::compose(p, {c.x, c.y, 0});
    return {{o.x, o.y, c.z}, cr * r0 + sr * d0, cr * d0 - sr * r0, f};
}

// A rectified piece: pixel (i, j) looks along z + (u0 + i) / f x + (v0 + j) / f y. The lens is asked every 8 pixels only.
// hole[i / 8][j / 8]: that block is not wholly in the picture.
template <int C, int R>
void cut(const Lens& l, const Eye& e, const Picture& q, V x, V y, V z, double f, double u0, double v0, int w, int h, int fine, int stride, uint8_t* out, uint8_t (&hole)[C][R]) {
    float gu[C][R], gv[C][R]; bool ok[C][R];
    const int nx = (w + 7) / 8 + 1, ny = (h + 7) / 8 + 1;
    for (int i = 0; i < nx; ++i)
        for (int j = 0; j < ny; ++j) {
            const V d = z + ((u0 + 8 * i) / f) * x + ((v0 + 8 * j) / f) * y;
            double u, v;
            ok[i][j] = l.project(dot(d, e.right), dot(d, e.down), dot(d, e.ahead), u, v) && u >= 0 && v >= 0 && u < q.w - 2.5 && v < q.h - 2.5;
            gu[i][j] = float(u); gv[i][j] = float(v);
        }
    for (int bi = 0; bi + 1 < nx; ++bi)
        for (int bj = 0; bj + 1 < ny; ++bj) {
            const bool good = ok[bi][bj] && ok[bi + 1][bj] && ok[bi][bj + 1] && ok[bi + 1][bj + 1];
            hole[bi][bj] = !good;
            const int x1 = std::min(8, w - 8 * bi), y1 = std::min(8, h - 8 * bj);
            for (int j = 0; j < y1; ++j) {
                uint8_t* o = out + (8 * bj + j) * stride + 8 * bi;
                if (!good) { std::memset(o, 0, size_t(x1)); continue; }
                int sum[8] = {};
                for (int m = 0; m < fine; ++m) {           // the mean of fine x fine points: a coarse piece of a sharp picture
                    const float b = (float(j) + (float(m) + 0.5f) / float(fine) - 0.5f) / 8, c0 = (0.5f / float(fine) - 0.5f) / 8;
                    const float ua = gu[bi][bj] + b * (gu[bi][bj + 1] - gu[bi][bj]), ub = gu[bi + 1][bj] + b * (gu[bi + 1][bj + 1] - gu[bi + 1][bj]);
                    const float va = gv[bi][bj] + b * (gv[bi][bj + 1] - gv[bi][bj]), vb = gv[bi + 1][bj] + b * (gv[bi + 1][bj + 1] - gv[bi + 1][bj]);
                    int fu = int((ua + c0 * (ub - ua)) * 65536), fv = int((va + c0 * (vb - va)) * 65536);
                    const int du = int((ub - ua) * 8192) / fine, dv = int((vb - va) * 8192) / fine;
                    for (int i = 0; i < x1; ++i) for (int l = 0; l < fine; ++l, fu += du, fv += dv) {
                        const uint8_t* s = q.luma + std::max(0, fv >> 16) * q.stride + std::max(0, fu >> 16);
                        const int a = (fu >> 8) & 255, c = (fv >> 8) & 255;
                        const int t = s[0] * (256 - a) + s[1] * a, d = s[q.stride] * (256 - a) + s[q.stride + 1] * a;
                        sum[i] += (t * (256 - c) + d * c + 32768) >> 16;
                    }
                }
                for (int i = 0; i < x1; ++i) o[i] = uint8_t((sum[i] + fine * fine / 2) / (fine * fine));
            }
        }
}

// sums over a patch of w x h: of b, of b squared, of a times b
inline void sums(const uint8_t* a, const uint8_t* b, int stride, int w, int h, int& sb, int& sbb, int& sab) {
    sb = sbb = sab = 0;
#if defined(__ARM_NEON)
    if (w % 8 == 0) {
        uint32x4_t vb = vdupq_n_u32(0), vbb = vb, vab = vb;
        for (int j = 0; j < h; ++j, a += stride, b += stride)
            for (int i = 0; i < w; i += 8) {
                const uint8x8_t p = vld1_u8(a + i), q = vld1_u8(b + i);
                vb = vpadalq_u16(vb, vmovl_u8(q)); vbb = vpadalq_u16(vbb, vmull_u8(q, q)); vab = vpadalq_u16(vab, vmull_u8(p, q));
            }
        sb = int(vaddvq_u32(vb)); sbb = int(vaddvq_u32(vbb)); sab = int(vaddvq_u32(vab));
        return;
    }
#endif
    for (int j = 0; j < h; ++j, a += stride, b += stride)
        for (int i = 0; i < w; ++i) { const int q = b[i]; sb += q; sbb += q * q; sab += a[i] * q; }
}

}  // namespace

bool Lens::project(double x, double y, double z, double& u, double& v) const {
    const double r = std::hypot(x, y), t = std::atan2(r, z);
    u = v = -1;
    if (!(t < max_theta)) return false;
    const double q = t * t, d = t * (1 + q * (k[0] + q * (k[1] + q * (k[2] + q * k[3])))), s = r > 1e-12 ? d / r : 1.0;
    u = fx * x * s + cx; v = fy * y * s + cy;
    return true;
}

StereoRange StereoPair::measure(const chair::Track& who, const Picture& a, const Picture& b, const ground::PoseHistory& poses) {
    StereoRange out;
    auto no = [&](StereoWhy w) { out.why = w; return out; };
    if (!a.luma || !b.luma || !a.t_ns || !b.t_ns || a.w != a_.lens.w || a.h != a_.lens.h || b.w != b_.lens.w || b.h != b_.lens.h || a.stride < a.w || b.stride < b.w) return no(StereoWhy::no_picture);
    chair::PoseAt pa, pb;
    if (!poses.at(a.t_ns, pa) || !poses.at(b.t_ns, pb) || pa.epoch != pb.epoch) return no(StereoWhy::no_pose);
    if (!std::isfinite(who.x + who.y + who.vx + who.vy + who.p_xx + who.p_xy + who.p_yy)) return no(StereoWhy::out_of_reach);
    const double gap = (b.t_ns >= a.t_ns ? double(b.t_ns - a.t_ns) : -double(a.t_ns - b.t_ns)) * 1e-9;
    if (std::fabs(gap) > 0.05) return no(StereoWhy::no_picture);
    Eye ea = eye(a_, pa.p), eb = eye(b_, pb.p);
    eb.at = eb.at - gap * V{who.vx, who.vy, 0};            // the person has gone on: as if the camera had gone back
    out.t_ns = a.t_ns; out.ox = ea.at.x; out.oy = ea.at.y;

    // two parallel cameras: x along the base, z square to it towards the person
    const V person{who.x, who.y, 0.5 * (p_.low + p_.high)}, base = eb.at - ea.at, x = unit(base), d = person - ea.at, m = person - 0.5 * (ea.at + eb.at);
    const double B = std::sqrt(dot(base, base)), R = std::hypot(d.x, d.y);
    if (R < p_.near || R > p_.far || B < 0.05) return no(StereoWhy::out_of_reach);
    const V q = m - dot(m, x) * x; const double Z = std::sqrt(dot(q, q)), slant = Z / std::sqrt(dot(m, m));
    if (slant < 0.35) return no(StereoWhy::out_of_reach);  // along the base there is nothing to measure
    const V z = unit(q), y = cross(z, x);
    out.lever = B * slant;
    const double ux = d.x / R, uy = d.y / R;
    const double sr = std::sqrt(std::max(0.0, ux * ux * double(who.p_xx) + 2 * ux * uy * double(who.p_xy) + uy * uy * double(who.p_yy)));
    const double reach = std::clamp(3 * sr, p_.search, 2.0), z0 = std::max(0.35, Z - (reach + p_.body)), z1 = Z + reach;

    double f = std::min(a_.lens.fx, kPatch * Z / p_.width);    // never finer than the lens; near, as coarse as is enough
    f = std::min(f, (kSteps - 4) / (B * (1 / z0 - 1 / z1)));
    const int cols = std::min(kPatch / kWide, int(f * p_.width / Z + 0.5) / kWide);    // patches of 8 x 16
    if (cols < 2) return no(StereoWhy::out_of_reach);
    const int w = cols * kWide, rows = std::clamp(int(f * (p_.high - p_.low) / Z) / kTall, 2, kRows / kTall), h = rows * kTall;
    const double ua = f * dot(d, x) / Z - w / 2.0, va = f * dot(d, y) / dot(d, z) - h / 2.0;
    const int steps = std::min(kSteps, int(std::ceil(f * B * (1 / z0 - 1 / z1))) + 3);
    const double far = f * B / z1 - 1;                     // the smallest shift; step s is the shift far + steps - 1 - s
    const int fine = std::clamp(int(a_.lens.fx / f + 0.4), 1, 3);
    cut(a_.lens, ea, a, x, y, z, f, ua, va, w, h, fine, kBand, left_, hole_[0]);
    cut(b_.lens, eb, b, x, y, z, f, ua - far - (steps - 1), va, w + steps - 1, h, fine, kBand, right_, hole_[1]);

    struct Curve { float s[kSteps]; int col; };
    Curve curve[kPatch / kWide * kRows / kTall]; int n = 0, seen = 0, plain = 0;
    constexpr int N = kWide * kTall;
    for (int r = 0; r < rows; ++r)
        for (int c = 0; c < cols; ++c) {
            const int px = c * kWide, py = r * kTall;
            if (hole_[0][c][py / 8] || hole_[0][c][py / 8 + 1]) continue;
            const uint8_t* l = left_ + py * kBand + px;
            int sa, saa, x0; sums(l, l, kBand, kWide, kTall, sa, saa, x0);
            const double va2 = double(N) * saa - double(sa) * sa;
            Curve& k = curve[n]; int valid = 0; k.col = c;
            for (int s = 0; s < steps; ++s) {
                k.s[s] = -1;
                const int i0 = (px + s) / 8, i1 = (px + s + kWide - 1) / 8, j = py / 8;
                if (hole_[1][i0][j] || hole_[1][i1][j] || hole_[1][i0][j + 1] || hole_[1][i1][j + 1]) continue;
                ++valid;
                int sb, sbb, sab; sums(l, right_ + py * kBand + px + s, kBand, kWide, kTall, sb, sbb, sab);
                const double vb2 = double(N) * sbb - double(sb) * sb;
                k.s[s] = vb2 > 4.0 * N * N ? float((double(N) * sab - double(sa) * sb) / std::sqrt(va2 * vb2 + 1)) : 0.0f;
            }
            if (!valid) continue;
            ++seen;
            if (va2 < 16.0 * N * N) ++plain; else ++n;     // a plain surface: under 4 grey steps
        }
    if (seen < 4) return no(StereoWhy::not_in_both);
    if (n < 4) return no(StereoWhy::plain);

    // A body is not flat, and near by its sides are some pixels off its middle: four shapes are tried, the best counts.
    constexpr int kShapes = 4;
    float off[kShapes][kPatch / kWide][kSteps];            // how many steps further a column finds its match
    for (int s = 0; s < steps; ++s) {
        const double Zs = f * B / (far + (steps - 1) - s);
        for (int c = 0; c < cols; ++c) {
            const double at_x = (c + 0.5 - cols / 2.0) * kWide * Zs / f;
            const double bow = 0.20 - std::sqrt(std::max(0.0, 0.04 - at_x * at_x));
            const double deep[kShapes] = {0, bow, 0.5 * at_x, -0.5 * at_x};
            for (int k = 0; k < kShapes; ++k) off[k][c][s] = float(f * B / Zs - f * B / (Zs + deep[k]));
        }
    }
    const int need = std::max(3, n * 2 / 3);
    float all[kSteps]; int shape[kSteps]; int best = -1; bool open = false;
    for (int s = 0; s < steps; ++s) {
        all[s] = -1; shape[s] = 0;
        for (int k = 0; k < kShapes; ++k) {
            float sum = 0; int have = 0;
            for (int i = 0; i < n; ++i) {
                const float t = float(s) + off[k][curve[i].col][s]; const int q0 = int(std::floor(t));
                if (q0 < 0 || q0 + 1 >= steps || curve[i].s[q0] <= -1 || curve[i].s[q0 + 1] <= -1) continue;
                sum += curve[i].s[q0] + (t - float(q0)) * (curve[i].s[q0 + 1] - curve[i].s[q0]); ++have;
            }
            if (have < need) continue;
            open = true;
            if (sum / float(have) > all[s]) { all[s] = sum / float(have); shape[s] = k; }
        }
        if (all[s] > -1 && (best < 0 || all[s] > all[best])) best = s;
    }
    if (!open || best < 0) return no(StereoWhy::not_in_both);
    out.score = all[best]; out.second = -1;
    for (int s = 0; s < steps; ++s) {                      // another hill, not the slope of this one
        if (std::abs(s - best) < 4) continue;
        if ((s == 0 || all[s] >= all[s - 1]) && (s + 1 == steps || all[s] >= all[s + 1])) out.second = std::max(out.second, all[s]);
    }
    if (out.score < p_.min_score) return no(StereoWhy::no_match);
    if (out.score - out.second < p_.min_lead) return no(StereoWhy::not_clear);
    if (best < 1 || best > steps - 2 || all[best - 1] <= -1 || all[best + 1] <= -1) return no(StereoWhy::at_the_end);

    // the patches that agree, each to a part of a pixel
    double sw = 0, sm = 0, ss = 0; int agree = 0;
    for (int i = 0; i < n; ++i) {
        const float* q0 = curve[i].s; const double o = off[shape[best]][curve[i].col][best]; const int mid = best + int(std::lround(o));
        if (mid < 1 || mid > steps - 2) continue;
        int t = mid;
        for (int s = std::max(1, mid - 2); s <= std::min(steps - 2, mid + 2); ++s) if (q0[s] > q0[t]) t = s;
        const double c0 = q0[t - 1], c1 = q0[t], c2 = q0[t + 1], bend = c0 - 2 * c1 + c2;
        if (c1 < 0.55 || c0 <= -1 || c2 <= -1 || c1 < c0 || c1 < c2 || bend > -1e-6) continue;
        const double at = t + 0.5 * (c0 - c2) / bend - o, wt = c1 * c1;
        sw += wt; sm += wt * at; ss += wt * at * at; ++agree;
    }
    if (agree < 4 || 2 * agree < n) return no(StereoWhy::not_clear);
    const double at = sm / sw, spread = std::sqrt(std::max(0.0, ss / sw - at * at) / agree);
    const double shift = far + (steps - 1) - at;
    if (!(shift > 0.5)) return no(StereoWhy::at_the_end);
    const double Zm = f * B / shift;
    const V hit = Zm * (z + ((ua + w / 2.0) / f) * x);        // from the first camera, in its level
    const double r = std::hypot(hit.x, hit.y) + p_.body;
    const double angle = std::hypot(std::hypot(p_.pixel_sigma, spread) / f, p_.angle_sigma);
    out.r = r; out.var = std::pow(r * r / out.lever * angle, 2) + std::pow(0.4 * p_.body, 2);
    out.why = StereoWhy::good;
    return out;
}

void PairWatch::add(double rs, double vs, double rf, double vf, double lever) {
    if (!(rs > 0 && rf > 0 && vs > 0 && vf > 0 && lever > 0) || !std::isfinite(rs + rf + vs + vf + lever)) return;
    const double k = lever / (rs * rs), e = (rs - rf) * k, w = 1 / ((vs + vf) * k * k);
    w_ = 0.9995 * w_ + w; m_ = 0.9995 * m_ + w * e; ++n_;  // the last two thousand
}
double PairWatch::sigma() const { return w_ > 0 ? std::sqrt(10 / w_) : 1e9; }      // ten looks at one person count as one
bool PairWatch::off(double limit) {
    const double m = std::fabs(mean());
    if (!off_) off_ = n_ >= 200 && m > limit && m > 3 * sigma();
    else if (m < limit / 2) off_ = false;
    return off_;
}

int StereoPair::feed(Tracker& t, const Picture& a, const Picture& b, const ground::PoseHistory& poses, int most) {
    const chair::Tracks s = t.at(a.t_ns);
    if (!s.t_ns) return 0;
    int taken = 0, tried = 0;
    const bool off = watch.off(p_.drift);
    for (uint32_t i = 0; i < s.n && tried < most; ++i) {
        if (s.t[i].kind != chair::TrackKind::person && s.t[i].kind != chair::TrackKind::cyclist) continue;
        const StereoRange r = measure(s.t[i], a, b, poses);
        if (r.why == StereoWhy::no_picture || r.why == StereoWhy::no_pose) return taken;
        if (r.why == StereoWhy::out_of_reach || r.why == StereoWhy::not_in_both) continue;     // costs next to nothing
        ++tried;
        if (!r.ok()) continue;
        double ox, oy, f, fv;
        if (t.foot(s.t[i].id, a.t_ns, 0.05, ox, oy, f, fv) && f > 0.8) {
            // the foot point was seen from another lens: the same ground distance from this one
            const double b0 = std::atan2(s.t[i].y - oy, s.t[i].x - ox), x = ox + f * std::cos(b0), y = oy + f * std::sin(b0);
            watch.add(r.r, r.var, std::hypot(x - r.ox, y - r.oy), fv, r.lever);
        }
        if (!off && t.range(s.t[i].id, r.t_ns, r.ox, r.oy, r.r, r.var)) ++taken;
    }
    return taken;
}

}  // namespace tracks
