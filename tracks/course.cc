#include "tracks/course.hh"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace tracks {
namespace {
constexpr double kStep = 0.5, kLean = 0.35, kWalks = 0.25, kStay = 1.2, kTakes = 0.35, kJerk = 0.5, kSlowly = 1.5;
}

void Course::start(double px, double py, double vx, double vy, bool on_wheels, double seen) {
    wheels = on_wheels; age = 0; base[0] = vx; base[1] = vy;
    std::memset(p, 0, sizeof p);
    for (int m = 0; m < 4; ++m) {
        x[m][0] = px; x[m][1] = py; x[m][2] = vx; x[m][3] = vy;
        p[m][0][0] = p[m][1][1] = seen * seen; p[m][2][2] = p[m][3][3] = 0.3;
        mu[m] = m ? 0.05 : 0.85;
    }
}

void Course::at(double o[4]) const {
    for (int i = 0; i < 4; ++i) { o[i] = 0; for (int m = 0; m < 4; ++m) o[i] += mu[m] * x[m][i]; }
}

void Course::see(double zx, double zy, double dt, double rxx, double rxy, double ryy) {
    if (!(dt > 0)) return;
    // the speed each motion is drawn to
    double to[4][2] = {{base[0], base[1]}, {base[0], base[1]}, {base[0], base[1]}, {0, 0}};
    const double n = std::hypot(base[0], base[1]);
    if (n >= kWalks) {
        const double ax = -base[1] / n, ay = base[0] / n, c = wheels ? std::cos(kLean) : 1.0, s = wheels ? std::sin(kLean) * n : kStep;
        for (int e = 0; e < 2; ++e) {
            to[1 + e][0] = c * base[0] + (e ? -s : s) * ax; to[1 + e][1] = c * base[1] + (e ? -s : s) * ay;
        }
    }
    const double leave = 1 - std::exp(-dt / kStay);
    double go[4][4], c[4], w[4][4];
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j) go[i][j] = i == j ? 1 - leave : i == 0 ? leave / 3 : j == 0 ? leave * 2 / 3 : leave / 6;
    for (int j = 0; j < 4; ++j) { c[j] = 0; for (int i = 0; i < 4; ++i) c[j] += mu[i] * go[i][j]; }
    for (int i = 0; i < 4; ++i) for (int j = 0; j < 4; ++j) w[i][j] = mu[i] * go[i][j] / c[j];
    const double k = 1 - std::exp(-dt / kTakes), a = dt * (1 - k / 2), q = kJerk * kJerk * dt;
    double nx[4][4], np[4][4][4], like[4], sum = 0;
    for (int j = 0; j < 4; ++j) {
        double m[4] = {0, 0, 0, 0}, P[4][4];
        for (int i = 0; i < 4; ++i) for (int r = 0; r < 4; ++r) m[r] += w[i][j] * x[i][r];
        for (int r = 0; r < 4; ++r)
            for (int s = 0; s < 4; ++s) {
                P[r][s] = 0;
                for (int i = 0; i < 4; ++i) P[r][s] += w[i][j] * (p[i][r][s] + (x[i][r] - m[r]) * (x[i][s] - m[s]));
            }
        // one step: F = [1 a; 0 1-k] per axis, and the pull to the motion's speed
        double f[4] = {m[0] + a * m[2] + to[j][0] * dt * k / 2, m[1] + a * m[3] + to[j][1] * dt * k / 2, (1 - k) * m[2] + to[j][0] * k, (1 - k) * m[3] + to[j][1] * k};
        double A[4][4], B[4][4];
        for (int s = 0; s < 4; ++s) for (int r = 0; r < 2; ++r) { A[r][s] = P[r][s] + a * P[r + 2][s]; A[r + 2][s] = (1 - k) * P[r + 2][s]; }
        for (int r = 0; r < 4; ++r) for (int s = 0; s < 2; ++s) { B[r][s] = A[r][s] + a * A[r][s + 2]; B[r][s + 2] = (1 - k) * A[r][s + 2]; }
        for (int i = 0; i < 2; ++i) { B[i][i] += q * dt * dt / 3; B[i + 2][i + 2] += q; }
        const double z0 = zx - f[0], z1 = zy - f[1];
        const double s00 = B[0][0] + rxx, s01 = B[0][1] + rxy, s11 = B[1][1] + ryy, det = s00 * s11 - s01 * s01;
        const double i00 = s11 / det, i01 = -s01 / det, i11 = s00 / det;
        double g[4][2];
        for (int r = 0; r < 4; ++r) { g[r][0] = B[r][0] * i00 + B[r][1] * i01; g[r][1] = B[r][0] * i01 + B[r][1] * i11; }
        for (int r = 0; r < 4; ++r) {
            nx[j][r] = f[r] + g[r][0] * z0 + g[r][1] * z1;
            for (int s = 0; s < 4; ++s) np[j][r][s] = B[r][s] - g[r][0] * B[0][s] - g[r][1] * B[1][s];
        }
        like[j] = std::exp(-0.5 * (z0 * (i00 * z0 + i01 * z1) + z1 * (i01 * z0 + i11 * z1))) / std::sqrt(det) + 1e-12;
    }
    std::memcpy(x, nx, sizeof x); std::memcpy(p, np, sizeof p);
    for (int j = 0; j < 4; ++j) { mu[j] = std::max(c[j] * like[j], 1e-6); sum += mu[j]; }
    for (double& m : mu) m /= sum;
    age += dt;
    double now[4]; at(now);
    if (age < 0.8) {                                      // new: whatever it is, it is their way
        const double e = std::min(1.0, dt / 0.4);
        for (int i = 0; i < 2; ++i) base[i] += e * (now[i + 2] - base[i]);
    } else {                                              // one on wheels that has turned goes on in the new direction
        const double e = std::min(1.0, dt / kSlowly) * (wheels ? std::max(mu[0], 0.4) : mu[0]);
        for (int i = 0; i < 2; ++i) base[i] += e * ((wheels ? now[i + 2] : x[0][i + 2]) - base[i]);
    }
}

}  // namespace tracks
