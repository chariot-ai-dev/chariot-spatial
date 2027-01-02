// grouping.hh: the cells of persons (and of vehicles, and of things on wheels with a rider) of ONE view -> detections.
// Everything is given from the lens, in base_link at the moment of the picture; horizontal distances, not along the ray.
#pragma once
#include <cstdint>

#include "chair/chair.hh"
#include "ground/net_view.hh"
#include "tracks/person_error.hh"

namespace tracks {

constexpr int kMaxCells = 4096;        // of a view; a larger one is refused
constexpr int kMaxWide = 256;
constexpr uint8_t kRunsOff = 1;     // NetView.dist_conf: this person's patch runs off the lower rim, dist_m is no measurement
constexpr int kMaxDetections = 24;     // of a view

struct Detection {
    chair::TrackKind kind = chair::TrackKind::unknown;
    uint8_t camera = 0;
    uint32_t view = 0;
    uint64_t t_ns = 0;                 // the picture's
    float bearing = 0, sigma_b = 0;    // rad, base_link, + left: the middle
    float left = 0, right = 0;         // rad, its edges
    float foot = 0, foot_sigma = 0;    // m from the lens to where it stands; 0: the feet are not seen
    float dist = 0, dist_sigma = 0;    // m from the lens, by the network's distance; 0: none
    float foot_m = 0, foot_at = 0;     // the point on the ground itself: m to it, and its direction
    float cells_at = 0;                // the mean direction of its cells; the middle of the distances belongs to it
    float nearer_than = 0;             // m: what is seen of it is nearer than this (the feet are below the picture, or the network's distances end); 0: no such bound
    float width = 0, height = 0;       // m; 0: not known
    bool cut_left = false, cut_right = false, cut_top = false, cut_bottom = false;
    bool far = false;                  // the network says 8 m or more: no place, and no matter for the tracks
    bool divided = false;              // one of several that were one patch of cells
    uint16_t cells = 0;
    float conf = 0;                    // 0 .. 1, mean of the class
    bool has_range() const { return foot > 0 || dist > 0; }
};

struct GroupParams {
    float min_conf = 0.3f;             // of a cell's class
    int min_cells = 2;
    float agree_m = 0.25f, agree_rel = 0.10f;      // neighbours belong together when their distances differ by less
    float person_width = 0.55f, one_person = 0.90f;    // m: a wider patch is divided
    float foot_cells = 0.35f;          // how exactly the lowest edge is known, in cells, one sigma
    float foot_spread = 0.08f;         // m: one foot is ahead of the other; seen on people drawn by a simulator
    float pitch_sigma = 0.0087f;       // rad: the chair's tilt, not known
    float feet_first = 2.0f;           // m: nearer than this the feet, where they are seen, and not the network's distance
    // m from the surface that is seen to the middle, and the radius that is told (Track.radius): ONE length, so that the
    // outline towards the chair is the surface that was seen. Two lengths would be a hidden reserve, or a hidden risk.
    float body = 0.25f;
    float foot_max = 9.0f;
    PersonError error;                 // of the network's distance: read_person_error() at the start
};

// The view's axes, to go from cells to directions and back without computing them for each cell.
struct ViewAxes {
    double f[3], r[3], d[3];           // ahead, right, down in base_link
    double fx, fy, cx, cy;
    explicit ViewAxes(const meteor::NetView& n);
    void dir(double u, double v, double& x, double& y, double& z) const {      // not of unit length
        const double a = (u - cx) / fx, b = (v - cy) / fy;
        x = f[0] + a * r[0] + b * d[0]; y = f[1] + a * r[1] + b * d[1]; z = f[2] + a * r[2] + b * d[2];
    }
    bool cell(double x, double y, double z, double& u, double& v) const {      // from the lens; false: behind
        const double q = f[0] * x + f[1] * y + f[2] * z;
        if (!(q > 1e-3)) return false;
        u = cx + fx * (r[0] * x + r[1] * y + r[2] * z) / q; v = cy + fy * (d[0] * x + d[1] * y + d[2] * z) / q;
        return true;
    }
};

// Returns how many. A view that is not ok() gives none: that is "not looked", the caller must know the difference.
int group(const meteor::NetView& n, const GroupParams& p, Detection* out, int max);

}  // namespace tracks
