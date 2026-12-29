// spr_terrain.hh — the TERRAIN MEMORY (HAND-OWNED): metis-worlds design/TERRAIN-MEMORY.md v2, a C++ port of the numpy
// reference (metis-worlds libs/semantic-world semantic_world/terrain.py, the oracle: percept tools/terrain_parity.py
// compares the two on chair replays).
//
// A chair-centred rolling window on the ODOMETRY frame, shifted in whole cells, never rotated (§3). Per cell (§4): an
// information-form elevation (precision, precision x mean) + a mono BIAS FLOOR averaging cannot remove (§5);
// occupancy log-odds per height band, static and mover apart; Dirichlet class counts; last seen (time, odometer, mover
// hit). The update: cells with DIRECT points (SPR `points` > 0; without that layer: observed) over a sparse kernel of
// the pixel's ground footprint; free space carved along the camera rays (mono: up to range - (0.3 m + 2 sigma); an
// obstacle's ray ends at its band top). Forgetting by time AND distance (§6), movers within ~1 s. KERB from the FUSED
// elevation (§8). Seen objects: 8-connected patches of fused static obstacle cells (§7).
//
// Arrays are row-major [y][x] (SPR order: i = iy * size + ix). np.roll's wrap-around at the window border is kept
// (the kerb rule and the step), so the two agree cell for cell.
#pragma once

#include <cstdint>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace ara::spr::terrain {

struct Params {
    double res = 0.10;
    int size = 160;                         // cells a side (16 m at 0.10 m: the wc SPR grid)
    double pix_rad = 100.0 * 3.14159265358979323846 / 180.0 / 96;   // the network's pixel angle (teacher stride 4)
    double support_min_cells = 1.5;
    double support_max_m = 0.6;
    double bias_frac = 0.05;                // mono: the range bias floor (fraction of the range)
    double sigma_default = 0.05;            // m, when the frame has no sigma_z layer
    double l_hit = 0.85, l_free = -0.4, l_min = -2.0, l_max = 3.5;
    double occ_thresh = 0.6;
    double alpha0 = 0.01;
    double half_time_s = 10.0, half_dist_m = 5.0, mover_half_s = 0.25;
    double drift_frac = 0.02;
    double carve_margin_m = 0.3;
    double kerb_min_m = 0.10, kerb_flat_m = 0.03;
    double seen_weight = 0.3;
    double mono_weight = 1.0, truth_weight = 1.0;

    // ---- not in the reference (terrain/README.md)
    double max_speed_mps = 4.0, max_yaw_rate = 6.0;   // more than this (and the slack) between two frames is a jump
    double jump_slack_m = 0.3, jump_slack_rad = 0.3;
};

// A camera's pose: x, y from base_link's origin, z above the GROUND (base_footprint), as in the master's generated
// config/geometry/cameras/rig_poses.json. The order is the bit order of the frame's `cams` layer: fl, fr, rl, rr.
struct Cam { double x, y, z, yaw_deg, pitch_deg; };

// One SPR frame in base_link: the planes (row-major [height][width]); points / sigma_z / cams may be null.
struct Frame {
    uint32_t width = 0, height = 0;
    double res = 0.10, ox = 0, oy = 0;      // the centre of cell (0, 0)
    const uint8_t* observed = nullptr;
    const uint8_t* cls = nullptr;
    const uint8_t* class_conf = nullptr;
    const uint8_t* height_band = nullptr;
    const int16_t* elevation = nullptr;     // cm, -32768 unknown (null: none)
    const uint8_t* points = nullptr;
    const uint8_t* sigma_z = nullptr;
    const uint8_t* cams = nullptr;
    // Who made the frame, on which clock, in which run, with which calibration: a key the caller chooses. A memory
    // serves ONE stream: a frame of another is refused until reset().
    uint64_t stream = 0;
};

struct Pose { double x = 0, y = 0, yaw = 0; };   // base_link in the odometry frame (rad)

// What update() did with a frame. Everything but ACCEPTED leaves the memory exactly as it was.
enum class Update : uint8_t {
    ACCEPTED = 0,
    BAD_FRAME,          // a required plane (observed, cls, class_conf, height_band) is missing, or an impossible grid
    BAD_STAMP,          // not finite
    REPEATED_STAMP,     // equal to the last accepted one
    BACKWARD_STAMP,     // before it: another epoch needs reset()
    BAD_POSE,           // not finite, or beyond 1000 km / 10000 rad
    POSE_JUMP,          // further than motion explains: a relocalisation needs reset()
    OTHER_STREAM,       // another stream key, or mono after truth (or the reverse): needs reset()
};
constexpr int kUpdateResults = 8;
const char* to_string(Update u);

// The window's fused layers (odometry-frame cells).
struct Fused {
    std::vector<uint8_t> seen, cls, bands, kerb;
    std::vector<double> elev, sigma, conf, age, weight, dist_since;   // NaN / inf as the reference
};

// The fused grid in base_link (the SPR wc layout).
struct Out {
    int size = 0;
    double res = 0, origin = 0;
    std::vector<uint8_t> observed, cls, class_conf, height_band, sigma, age;   // sigma cm (255), age 0.1 s (255)
    std::vector<int16_t> elevation;         // cm, -32768
    std::vector<int8_t> step;               // cm, -128
};

struct Object { double cx, cy, half_x, half_y; int cells; };

class Memory {
public:
    // rig: the cameras that took the frames. A replay passes the rig of its RECORDING, not the chair's current one.
    // There is no default. An empty rig or a value that is not finite throws std::invalid_argument.
    explicit Memory(std::vector<Cam> rig, Params p = Params());
    // pose AT THE CAPTURE STAMP, t = that stamp (s); mono: the reference's source "mono" (else truth).
    // The planes must hold width * height values: a caller takes them from a checked frame::View.
    Update update(const Frame& f, const Pose& pose, double t, bool mono = true);
    // Forget everything, the clock and the stream too: a new run, a relocalisation, another source.
    void reset();
    Fused fused() const;
    Out publish(const Pose& pose, double res = 0, int size = 0) const;
    std::vector<Object> objects(int min_cells = 4) const;

    const Params& params() const { return p_; }
    bool started() const { return have_org_; }
    // How many frames ended in each result, since construction (reset() keeps the counts).
    uint64_t count(Update u) const { return counts_[size_t(u)]; }
    double odometer() const { return odo_; }
    // the raw state, for the parity tool: name (as the reference's attribute) -> array
    std::vector<std::pair<std::string, const std::vector<double>*>> state() const {
        return {{"prec", &prec_}, {"pm", &pm_}, {"bias2", &bias2_}, {"bw", &bw_}, {"w", &w_}, {"t_seen", &t_seen_},
                {"d_seen", &d_seen_}, {"t_mover", &t_mover_}, {"L", &L_}, {"Lm", &Lm_}, {"alpha", &alpha_}};
    }

private:
    Update admit(const Frame& f, const Pose& pose, double t, bool mono) const;
    bool jumped(const Pose& pose, double dt) const;
    void shift_to(double x, double y);
    void forget(double dt, double dd);
    std::vector<uint8_t> kerbs(const std::vector<double>& elev, const std::vector<double>& sigma,
                               const std::vector<uint8_t>& ground, const std::vector<double>& bias2) const;
    size_t N() const { return size_t(p_.size) * size_t(p_.size); }

    std::vector<Cam> rig_;
    Params p_;
    bool have_org_ = false;
    long org_x_ = 0, org_y_ = 0;
    std::vector<double> prec_, pm_, bias2_, bw_, w_, t_seen_, d_seen_, t_mover_;
    std::vector<double> L_, Lm_;            // [3][N]
    std::vector<double> alpha_;             // [14][N]
    bool have_t_ = false;
    double t_ = 0, odo_ = 0;
    bool have_xy_ = false;
    double last_x_ = 0, last_y_ = 0, last_yaw_ = 0;
    uint64_t stream_ = 0;
    bool mono_ = true;
    uint64_t counts_[kUpdateResults] = {};
};

constexpr int kClasses = 14;

}  // namespace ara::spr::terrain
