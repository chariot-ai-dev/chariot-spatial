// pictures.hh: full-lens pictures of the drawn world (world.hh), with patterns on persons, floor and walls.
#pragma once
#include "tracks/stereo.hh"
#include "world.hh"

namespace world {

inline tracks::Lens lens() {          // the numbers of the one lens that was measured (chariot-perception calib/lenses.json)
    tracks::Lens l; l.fx = 280.775; l.fy = 280.422; l.cx = 323.249; l.cy = 217.131; l.k[0] = -0.033645; l.k[1] = 0.018403; l.k[2] = -0.039961; l.k[3] = 0.023022; l.w = 640; l.h = 480;
    return l;
}
inline tracks::Camera camera(int c) { return {lens(), kCams[c].x, kCams[c].y, kCams[c].z, kCams[c].yaw * kRad, kCams[c].pitch * kRad, 0}; }

inline double grain(double x, double y, unsigned s) {  // smooth noise, 0 .. 1, one grain per unit
    auto at = [s](int i, int j) { unsigned h = unsigned(i) * 374761393u + unsigned(j) * 668265263u + s * 2246822519u; h = (h ^ (h >> 13)) * 1274126177u; return double((h ^ (h >> 16)) & 1023) / 1023; };
    const double fx = std::floor(x), fy = std::floor(y); double a = x - fx, b = y - fy; a = a * a * (3 - 2 * a); b = b * b * (3 - 2 * b);
    const int i = int(fx), j = int(fy);
    return (at(i, j) * (1 - a) + at(i + 1, j) * a) * (1 - b) + (at(i, j + 1) * (1 - a) + at(i + 1, j + 1) * a) * b;
}
enum class Cloth { pattern, plain, stripes };

struct Photo {
    std::vector<uint8_t> px = std::vector<uint8_t>(640 * 480); std::vector<float> rx, ry, rz; tracks::Camera c; uint64_t t = 0;
    explicit Photo(const tracks::Camera& cam) : rx(640 * 480), ry(640 * 480), rz(640 * 480), c(cam) {      // the true camera: the pair may believe another
        const tracks::Lens& l = c.lens;
        const double cy = std::cos(c.yaw), sy = std::sin(c.yaw), cp = std::cos(c.pitch), sp = std::sin(c.pitch);
        for (int v = 0, i = 0; v < l.h; ++v) for (int u = 0; u < l.w; ++u, ++i) {
            const double a = (u - l.cx) / l.fx, b = (v - l.cy) / l.fy, d = std::hypot(a, b); double t0 = d;
            for (int k = 0; k < 12; ++k) { const double q = t0 * t0; t0 = d / (1 + q * (l.k[0] + q * (l.k[1] + q * (l.k[2] + q * l.k[3])))); }
            const double s = d > 1e-9 ? std::sin(t0) / d : 0, X = a * s, Y = b * s, Z = std::cos(t0);
            rx[size_t(i)] = float(Z * cp * cy + X * sy + Y * sp * cy); ry[size_t(i)] = float(Z * cp * sy - X * cy + Y * sp * sy); rz[size_t(i)] = float(Z * sp - Y * cp);
        }
    }
    void take(uint64_t when, const chair::Pose2& p, const std::vector<Body>& all, std::mt19937& g, Cloth cloth = Cloth::pattern) {
        t = when; std::normal_distribution<double> N(0, 2.5);
        const chair::Pose2 o = chair::compose(p, {c.x, c.y, 0}); const double ch = std::cos(p.heading), sh = std::sin(p.heading);
        for (size_t i = 0; i < px.size(); ++i) {
            const double dx = ch * rx[i] - sh * ry[i], dy = sh * rx[i] + ch * ry[i], dz = rz[i];
            double d = 1e9, g0 = 0; 
            if (dz < -1e-3) { d = -c.z / dz; const double x = o.x + d * dx, y = o.y + d * dy; g0 = 90 + 60 * grain(x * 9, y * 9, 1) + 30 * grain(x * 31, y * 31, 2); }
            for (double w : {-12.0, 12.0}) for (int ax = 0; ax < 2; ++ax) {
                const double v = ax ? dy : dx, q = (w - (ax ? o.y : o.x)) / (std::fabs(v) < 1e-9 ? 1e-9 : v);
                if (q > 0 && q < d) { const double s = ax ? o.x + q * dx : o.y + q * dy, z = c.z + q * dz; if (z > 0) { d = q; g0 = 120 + 70 * grain(s * 3, z * 3, 3) + 25 * grain(s * 11, z * 11, 4); } }
            }
            for (size_t k = 0; k < all.size(); ++k) {
                const double e = hit(all[k], o.x, o.y, c.z, dx, dy, dz);
                if (e <= 0 || e >= d) continue;
                d = e; const double a = std::atan2(o.y + e * dy - all[k].y, o.x + e * dx - all[k].x), z = c.z + e * dz; const unsigned s = unsigned(10 + 7 * k);
                g0 = cloth == Cloth::plain ? 100 : cloth == Cloth::stripes ? 100 + 60 * std::sin(a * 44) : 40 + 120 * grain((a + 4) * 3.2, z * 13, s) + 60 * grain((a + 4) * 9, z * 37, s + 1);
            }
            px[i] = uint8_t(std::clamp(g0 + N(g), 0.0, 255.0));
        }
    }
    tracks::Picture picture() const { return {px.data(), c.lens.w, c.lens.h, c.lens.w, t}; }
};

}  // namespace world
