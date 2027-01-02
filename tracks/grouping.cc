#include "tracks/grouping.hh"

#include <algorithm>
#include <cmath>

namespace tracks {
namespace {

using chair::Cls;
enum Kind : uint8_t { none, people, wheels, cars };       // wheels: a bicycle, a wheelchair; with a rider one thing

Kind kind_of(uint8_t c) {
    switch (Cls(c)) {
        case Cls::person: return people;
        case Cls::mobility: return wheels;
        case Cls::vehicle: return cars;
        default: return none;
    }
}
bool join(Kind a, Kind b) { return a == b || (a != cars && b != cars); }
bool known(float d) { return d > 0 && d < meteor::kFarM; }
bool ground(uint8_t c) { return Cls(c) == Cls::floor || Cls(c) == Cls::kerb || Cls(c) == Cls::ramp; }

struct Patch { int x0, x1, y0, y1; };                     // inclusive

}  // namespace

ViewAxes::ViewAxes(const meteor::NetView& n) : fx(n.fx), fy(n.fy), cx(n.cx), cy(n.cy) {
    const double cyw = std::cos(n.yaw), syw = std::sin(n.yaw), cp = std::cos(n.pitch), sp = std::sin(n.pitch);
    const double cr = std::cos(n.roll), sr = std::sin(n.roll);
    const double r0[3] = {syw, -cyw, 0}, d0[3] = {sp * cyw, sp * syw, -cp};
    f[0] = cp * cyw; f[1] = cp * syw; f[2] = sp;
    for (int i = 0; i < 3; ++i) { r[i] = cr * r0[i] + sr * d0[i]; d[i] = cr * d0[i] - sr * r0[i]; }
}

int group(const meteor::NetView& n, const GroupParams& p, Detection* out, int max) {
    if (!n.ok() || !out || int(n.w) * n.h > kMaxCells || n.w > kMaxWide) return 0;
    const int w = n.w, h = n.h, N = w * h;
    uint8_t kind[kMaxCells];
    int16_t up[kMaxCells];                                // union-find
    for (int i = 0; i < N; ++i) {
        kind[i] = n.cls_conf[i] >= 255 * p.min_conf ? kind_of(n.cls[i]) : none;
        up[i] = int16_t(i);
    }
    auto root = [&](int i) { while (up[i] != i) i = up[i] = up[up[i]]; return i; };
    auto tie = [&](int i, int x, int y) {
        if (x < 0 || x >= w || y >= h) return;
        const int j = y * w + x;
        if (!kind[j] || !join(Kind(kind[i]), Kind(kind[j]))) return;
        const float a = n.dist_m[i], b = n.dist_m[j];
        if (known(a) && known(b) && std::fabs(a - b) > p.agree_m + p.agree_rel * std::min(a, b)) return;
        const int q = root(i), s = root(j);
        if (q != s) up[std::max(q, s)] = int16_t(std::min(q, s));
    };
    for (int y = 0, i = 0; y < h; ++y)
        for (int x = 0; x < w; ++x, ++i) {
            if (!kind[i]) continue;
            tie(i, x + 1, y); tie(i, x - 1, y + 1); tie(i, x, y + 1); tie(i, x + 1, y + 1);
            tie(i, x, y + 2);                             // over one missed cell
        }

    const ViewAxes ax(n);
    auto azimuth = [&](double u, double v) { double x, y, z; ax.dir(u, v, x, y, z); return std::atan2(y, x); };
    auto blind = [&](int x, int y) { return n.cls[y * w + x] == 0 && n.cls_conf[y * w + x] == 0; };   // the lens sees nothing there
    int got = 0;
    for (int s = 0; s < N && got < max; ++s) {
        if (!kind[s] || root(s) != s) continue;
        Patch b{w, -1, h, -1};
        uint16_t col[kMaxWide];                          // cells in each column
        for (int x = 0; x < w; ++x) col[x] = 0;
        int cells = 0;
        for (int i = s; i < N; ++i)
            if (kind[i] && root(i) == s) {
                const int x = i % w, y = i / w;
                b.x0 = std::min(b.x0, x); b.x1 = std::max(b.x1, x); b.y0 = std::min(b.y0, y); b.y1 = std::max(b.y1, y);
                ++col[x]; ++cells;
            }
        if (cells < p.min_cells) continue;

        // One part of the patch, columns x0 .. x1. false: too few cells.
        auto part = [&](int x0, int x1, bool divided, Detection& d) {
            d = Detection{};
            float dist[256]; int nd = 0, nf = 0, no = 0, ns = 0, nc = 0, nk[4] = {0, 0, 0, 0}, top = h, low = -1;
            double az = 0, conf = 0, sx = 0, sy = 0, horiz = 0;
            double a0 = 1e9, a1 = -1e9;
            const double mid = azimuth((x0 + x1 + 1) * 0.5, (b.y0 + b.y1 + 1) * 0.5);
            for (int y = b.y0; y <= b.y1; ++y)
                for (int x = x0; x <= x1; ++x) {
                    const int i = y * w + x;
                    if (!kind[i] || root(i) != s) continue;
                    double rx, ry, rz; ax.dir(x + 0.5, y + 0.5, rx, ry, rz);
                    const double g = chair::wrap(std::atan2(ry, rx) - mid);
                    az += g; a0 = std::min(a0, g); a1 = std::max(a1, g);
                    const double c = std::hypot(rx, ry) / std::sqrt(rx * rx + ry * ry + rz * rz);
                    horiz += c; conf += n.cls_conf[i]; ++nc; ++nk[kind[i]]; sx += x + 0.5; sy += y + 0.5;
                    top = std::min(top, y); low = std::max(low, y);
                    nf += n.dist_m[i] >= meteor::kFarM; no += n.dist_conf[i] == kRunsOff; ns += known(n.dist_m[i]) && n.dist_m[i] <= meteor::kNearM + 0.01f;
                    if (known(n.dist_m[i]) && nd < 256) dist[nd++] = float(n.dist_m[i] * c);
                }
            if (nc < p.min_cells) return false;
            sx /= nc; sy /= nc;
            const double cell = std::fabs(chair::wrap(azimuth(sx + 0.5, sy) - azimuth(sx - 0.5, sy)));
            d.kind = nk[cars] > nc / 2 ? chair::TrackKind::vehicle : nk[people] == 0 ? chair::TrackKind::unknown
                     : nk[wheels] * 4 >= nc ? chair::TrackKind::cyclist : chair::TrackKind::person;
            d.camera = n.camera; d.view = n.view; d.t_ns = n.t_ns; d.cells = uint16_t(nc); d.divided = divided;
            d.conf = float(conf / nc / 255);
            // the middle: between the mean of the cells (good against single wrong ones) and the middle of the edges
            d.bearing = float(chair::wrap(mid + 0.5 * az / nc + 0.25 * (a0 + a1)));
            // the outermost of many rows lies nearer to the true edge than half a cell
            const double rest = cell / (low - top + 2);
            d.left = float(chair::wrap(mid + a1 + rest)); d.right = float(chair::wrap(mid + a0 - rest));
            d.sigma_b = float(0.35 * cell);

            d.cells_at = float(chair::wrap(mid + az / nc));

            // cut: at the picture's edge, or where the lens ends inside a side view
            int nl = 0, nr = 0, kl = 0, kr = 0, nb = 0, kb = 0, nt = 0, kt = 0;
            for (int y = top; y <= low; ++y) {
                int lo = -1, hi = -1;
                for (int x = x0; x <= x1; ++x) if (kind[y * w + x] && root(y * w + x) == s) { if (lo < 0) lo = x; hi = x; }
                if (lo < 0) continue;
                ++nl; ++nr; kl += lo == 0 || blind(lo - 1, y); kr += hi == w - 1 || blind(hi + 1, y);
            }
            double lx = 0; int ln = 0;
            int on_ground = 0, hidden = 0;
            for (int x = x0; x <= x1; ++x) {
                if (kind[low * w + x] && root(low * w + x) == s) {
                    ++nb; kb += low == h - 1 || blind(x, low + 1); lx += x + 0.5; ++ln;
                    if (low < h - 1) {
                        const int j = (low + 1) * w + x;
                        // what is under the feet: ground, or something nearer that hides them
                        if (ground(n.cls[j])) ++on_ground;
                        else if (n.cls[j] && !kind[j] && known(n.dist_m[j]) && nd && n.dist_m[j] < 0.9f * n.dist_m[low * w + x]) ++hidden;
                        else if (kind[j]) ++hidden;      // another person in front
                        else if (n.cls[j] && !known(n.dist_m[j])) ++hidden;      // cannot say
                    }
                }
                if (kind[top * w + x] && root(top * w + x) == s) { ++nt; kt += top == 0 || blind(x, top - 1); }
            }
            d.cut_left = 2 * kl > nl; d.cut_right = 2 * kr > nr; d.cut_bottom = kb > 0; d.cut_top = 2 * kt > nt;
            lx /= ln;

            auto at_floor = [&](double v) {               // m to where this line of sight meets the ground; 0: never
                double x, y, z; ax.dir(lx, v, x, y, z);
                return z < -1e-3 ? n.cam_z * std::hypot(x, y) / -z : 0.0;
            };
            // The network says it runs off the rim: then the rim bounds it, also where the lowest cells read as another thing.
            const bool off = 2 * no > nc;
            int rim = low + 1;
            if (off) { while (rim < h && !blind(std::clamp(int(lx), 0, w - 1), rim)) ++rim; d.cut_bottom = true; nd = 0; }
            const double e = at_floor(rim);
            if (d.cut_bottom) d.nearer_than = float(e);
            else if (e > 0 && e < p.foot_max && (!hidden || on_ground > hidden)) {
                const double far = at_floor(low + 0.5), near = at_floor(low + 1.5);
                const double row = far > 0 ? far - near : e;
                // The lowest cells need not lie in the line to the middle: then it is a point of the round body's flank.
                double fx, fy, fz; ax.dir(lx, rim, fx, fy, fz);
                d.foot_at = float(std::atan2(fy, fx));
                const double a = chair::wrap(d.foot_at - d.bearing), side = e * std::sin(a);
                d.foot = float(e * std::cos(a) + std::sqrt(std::max(0.0, double(p.body) * p.body - side * side)));
                d.foot_m = float(e);
                d.foot_sigma = float(std::hypot(std::hypot(p.foot_cells * row, p.foot_spread), p.pitch_sigma * (e * e + n.cam_z * n.cam_z) / n.cam_z));
            }
            d.far = !off && 2 * nf > nc;
            if (d.far) { d.foot = d.foot_sigma = 0; nd = 0; }
            if (nd) {
                std::nth_element(dist, dist + nd / 2, dist + nd);
                const float m = dist[nd / 2];
                for (int i = 0; i < nd; ++i) dist[i] = std::fabs(dist[i] - m);
                std::nth_element(dist, dist + nd / 2, dist + nd);
                d.dist = m + 0.9f * p.body;                   // the middle one of its cells does not lie on the nearest line of a round body
                d.dist_sigma = std::hypot(p.error.sigma_rel(m) * m + 0.03f, 1.48f * dist[nd / 2] / std::sqrt(float(nd)));
            }
            // The network's distances begin at kNearM: that one means "so near or nearer", a bound and no place.
            if (nd && 2 * ns > nd) { d.nearer_than = d.nearer_than > 0 ? std::min(d.nearer_than, d.dist - 0.9f * p.body) : d.dist - 0.9f * p.body; d.dist = d.dist_sigma = 0; }
            // Below the picture is nearer than the picture's edge, whatever the network's distance says.
            if (d.nearer_than > 0 && d.dist > d.nearer_than + p.body + 0.1f) d.dist = d.dist_sigma = 0;
            if (d.foot > 0 && d.dist > 0) {
                // They disagree: hidden feet put a person too far, a shadow or the network's own error the other way round.
                // The nearer one is kept: a person taken to be nearer than it is costs time, the opposite costs more.
                if (std::fabs(d.foot - d.dist) > 2 * std::hypot(d.foot_sigma, d.dist_sigma)) (d.foot < d.dist ? d.dist : d.foot) = 0;
                else if (d.foot < p.feet_first) d.dist = 0;
                if (d.foot <= 0) d.foot_sigma = 0;
                if (d.dist <= 0) d.dist_sigma = 0;
            }
            const float r = d.foot > 0 && (d.dist <= 0 || d.foot_sigma < d.dist_sigma) ? d.foot : d.dist;
            if (r > 0) {
                d.width = float(r * (a1 - a0 + cell));
                double x, y, z, tx, ty, tz; ax.dir(lx, low + 1.0, x, y, z); ax.dir(sx, top, tx, ty, tz);
                d.height = float(r * (tz / std::hypot(tx, ty) - z / std::hypot(x, y)));
            }
            return true;
        };

        Detection d;
        if (!part(b.x0, b.x1, false, d)) continue;
        int parts = 1;
        if (d.kind == chair::TrackKind::person && d.width > p.one_person)
            parts = std::min({8, b.x1 - b.x0 + 1, std::max(2, int(std::lround(d.width / p.person_width)))});
        if (parts == 1) { out[got++] = d; continue; }
        // Persons side by side: divide evenly, but where the patch is lowest, which is between two heads.
        int from = b.x0;
        for (int k = 1; k <= parts && got < max && from <= b.x1; ++k) {
            int to = b.x1;
            if (k < parts) {
                const double even = b.x0 + double(k) * (b.x1 - b.x0 + 1) / parts;      // the first column of the next
                const int c = int(std::lround(even)), play = std::max(1, (b.x1 - b.x0 + 1) / parts / 3);
                int best = c;
                for (int x = c - play; x <= c + play; ++x)
                    if (x > from && x <= b.x1 && (best <= from || col[x] + 0.1 * std::abs(x - c) < col[best] + 0.1 * std::abs(best - c))) best = x;
                to = std::min(b.x1, std::max(from, best - 1));
            }
            if (part(from, to, true, d)) {
                // an edge inside the patch is not an edge of the person: the middle is less sure
                d.sigma_b = float(std::hypot(d.sigma_b, d.has_range() ? 0.08 / std::max(0.3f, d.foot > 0 ? d.foot : d.dist) : 0.05));
                out[got++] = d;
            }
            from = to + 1;
        }
    }
    return got;
}

}  // namespace tracks
