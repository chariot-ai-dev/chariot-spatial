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
// THE RULE. Beside the smoothed map stands the DIRECT EVIDENCE, on 4 x 4 parts of each cell: which frame last covered
// the part with ground, and which hazards or unresolved observations touched it. A published cell is FLOOR or RAMP only
// if every part of its area has direct ground (points > 0, the ground band occupied) newer than every hazard,
// unresolved observation or expiry that ever touched that part. Otherwise it shows the warning, or it is unknown.
// terrain/README.md derives the rest from this and lists every rule that leaves the reference. The map reports evidence.
// It gives no verdict of free space.
//
// Arrays are row-major [y][x] (SPR order: i = iy * size + ix). Nothing is compared across the window's border.
#pragma once

#include "spr/spr_cadence.hh"

#include <array>
#include <cstdint>
#include <deque>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace ara::spr::terrain {

struct Params {
    double res = 0.10;
    int size = 160;                         // cells a side that publish() shows (16 m at 0.10 m: the wc SPR grid)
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
    int guard = 5;                          // cells the memory keeps beyond `size` on each side
    int hazard_hit = 3, hazard_max = 5;     // covering ground frames that clear a hazard: seen once, seen again before
                                            //   it was cleared
    double mover_expire_s = 2.0;            // a mover not seen again: its cells become unknown (never floor)
    double expire_s = 20.0, expire_m = 10.0;   // any evidence not seen again becomes unknown; < AGE's 25.5 s
    double step_gate_m = 0.06;              // heights further apart than this (and 2 sigma) are not averaged
    double drop_min_m = 0.35;               // a height step above this is STAIRS_OR_DROP, not KERB (SPR.md: 6-35 cm)
    double max_speed_mps = 4.0, max_yaw_rate = 6.0;   // more than this (and the slack) between two frames is a jump
    double jump_slack_m = 0.3, jump_slack_rad = 0.3;
    double blind_s = 0.5;                   // Map: without a frame for longer than this, no published cell is clear
    Cadence cadence;                        // the producer's; a stamp more than gap_s() ahead needs resume()
};

// A camera's pose: x, y from base_link's origin, z above the GROUND (base_footprint), as in the master's generated
// config/geometry/cameras/rig_poses.json. The order is the bit order of the frame's `cams` layer: fl, fr, rl, rr.
struct Cam { double x, y, z, yaw_deg, pitch_deg; };

// One SPR frame in base_link: the planes (row-major [height][width]); points / sigma_z / cams may be null. Without points
// no ground is proven to be direct: the frame can warn, and clears nothing.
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
    const uint8_t* elevation_conf = nullptr;   // 0 = the elevation is not known, whatever it says (null: all count)
    const int8_t* step = nullptr;           // cm, the producer's own height step, -128 unknown (null: none)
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
    STAMP_JUMP,         // more than cadence.gap_s() after it: a stream that really paused needs resume()
    BAD_POSE,           // not finite, or beyond 1000 km / 10000 rad
    POSE_JUMP,          // further than motion explains: a relocalisation needs reset()
    OTHER_STREAM,       // another stream key, or mono after truth (or the reverse): needs reset()
};
constexpr int kUpdateResults = 9;
const char* to_string(Update u);

// How long ago a frame DIRECTLY saw what the cell now says: frames, 0 = in the last one ... 253 (or more). The two
// other values: inferred (a warning or a height that only the neighbours' kernels give) and never.
constexpr uint8_t kMaxFramesSince = 253, kInferred = 254, kNever = 255;

// The window's cells on the memory's own axes, side() a side: what publish() would say of each.
struct Fused {
    std::vector<uint8_t> seen, cls, bands, kerb;
    std::vector<double> elev, sigma, conf, age, weight, dist_since;   // NaN / inf as the reference
    std::vector<uint8_t> observed;          // frames since the direct observation; kInferred, kNever
    std::vector<double> elev_conf, step;    // 0..1 (0: no direct height); m, the raw step at the cell (NaN: none)
    std::vector<uint8_t> veto;              // 0 none, 1 seen but unresolved, 2 kerb, 3 drop, 4 obstacle or mover:
};

// The fused grid in base_link (the SPR wc layout).
struct Out {
    int size = 0;
    double res = 0, origin = 0;
    // cls FLOOR or RAMP: the rule above holds for the whole cell. observed, age (0.1 s, at most 254): since the OLDEST
    // ground in the memory's cells under it. Of a warning: since the newest sight of it under this cell. 254 and 255: inferred.
    std::vector<uint8_t> observed, cls, class_conf, height_band, sigma, age;   // sigma cm (255)
    // Of an unknown cell (cls 0): since the newest look at one of the parts it reaches; it has no height and no step.
    std::vector<uint8_t> elevation_conf;    // 0: the height is unknown or only inferred, or no step is known
    std::vector<int16_t> elevation;         // cm, -32768
    std::vector<int8_t> step;               // cm, -128
};

// An axis-aligned box in the odometry frame that holds every cell of the patch, to the cells' outer edges.
struct Object { double cx, cy, half_x, half_y; int cells; };

class Memory {
public:
    // rig: the cameras that took the frames. A replay passes the rig of its RECORDING, not the chair's current one.
    // There is no default. An empty rig or a value that is not finite throws std::invalid_argument.
    explicit Memory(std::vector<Cam> rig, Params p = Params());
    // pose AT THE CAPTURE STAMP, t = that stamp (s); mono: the reference's source "mono" (else truth).
    // The planes must hold width * height values: a caller takes them from a checked frame::View.
    Update update(const Frame& f, const Pose& pose, double t, bool mono = true);
    // A result other than ACCEPTED leaves the map, its clock and its stream as they were.
    // Forget everything, the clock and the stream too: a new run, a relocalisation, another source.
    void reset();
    // The stream paused, and its clock really went on: the NEXT update may be any time after the last one, whether it is
    // taken or not. The caller says so when it has CONFIRMED it over several frames (Step::RESUMED), never for one.
    void resume() { resumed_ = true; }
    // The last frames were refused as POSE_JUMP, without another refusal between them, and agree with each other: the
    // chair was relocalised. The caller decides to start over (spr_map.hh). One wrong pose never says so.
    bool relocated() const { return far_n_ >= kConfirm; }
    // A frame that was offered to another map in this one's place was refused: it breaks that run, and nothing else changes.
    void interrupt() { far_n_ = 0; resumed_ = false; }
    static constexpr int kConfirm = 3;
    // now: the time to judge ages at, on the clock of the stamps. A stream that stopped does not move the memory's own
    // clock, so a caller that publishes on a timer passes it. Default: the last stamp. Before the last stamp or not
    // finite: the clocks do not agree, and nothing is known.
    Fused fused() const { return fused(t_); }
    Fused fused(double now) const;
    // res and size: 0 is the default. An invalid pose, resolution or size, or an incompatible `now`, gives a grid with
    // every cell unknown.
    Out publish(const Pose& pose, double res = 0, int size = 0) const { return publish(pose, res, size, t_); }
    Out publish(const Pose& pose, double res, int size, double now) const;
    // Still obstacles in the low or body band, at the time `now` as in publish().
    std::vector<Object> objects(int min_cells = 4) const { return objects(min_cells, t_); }
    std::vector<Object> objects(int min_cells, double now) const;

    const Params& params() const { return p_; }
    const std::vector<Cam>& rig() const { return rig_; }
    int side() const { return n_; }         // cells a side of the memory: size + 2 guard
    double last_stamp() const { return t_; }
    bool started() const { return have_org_; }
    // How many frames ended in each result, since construction (reset() keeps the counts).
    uint64_t count(Update u) const { return counts_[size_t(u)]; }
    double odometer() const { return odo_; }
    size_t hazard_slots() const { return slots_.size(); }   // cells' worth of hazard storage taken so far (0.8 kB each)
    // the raw state, for the parity tool: name (as the reference's attribute) -> array
    std::vector<std::pair<std::string, const std::vector<double>*>> state() const {
        return {{"prec", &prec_}, {"pm", &pm_}, {"bias2", &bias2_}, {"bw", &bw_}, {"w", &w_}, {"t_seen", &t_seen_},
                {"d_seen", &d_seen_}, {"t_mover", &t_mover_}, {"L", &L_}, {"Lm", &Lm_}, {"alpha", &alpha_}};
    }

private:
    // A time and an odometer reading: when a kind of evidence was last seen.
    struct Seen {
        double t = -std::numeric_limits<double>::infinity(), d = -std::numeric_limits<double>::infinity();
        bool ever() const { return t > -std::numeric_limits<double>::infinity(); }
    };
    // What of the smoothed map belongs to one cell, beside the arrays.
    struct Cell {
        Seen height, height_any;            // a direct height; any height, a neighbour's too
        Seen step;
        float step_m = 0;
        Seen warned[2];                     // the last hazard that reached it, a neighbour's too: [still, moving]
    };
    static constexpr int PARTS = 4, NP = PARTS * PARTS;     // the parts of a cell; bit 4 * iy + ix
    // A part without a standing hazard: the frame that last covered it with ground (CLEAR), or touched it with something
    // unresolved (OPEN), or 0: nothing known, which is also what an expired hazard leaves. frame << 3 | over << 2 | state
    enum State : uint32_t { NOTHING = 0, CLEAR = 1, OPEN = 2 };
    using PartRow = std::array<uint32_t, NP>;
    // The hazards of one cell, for the cells that have any. Each claim is a frame number, per part: a kind of hazard, and
    // each occupied band, still or moving. 0: no claim.
    enum Kind : uint8_t { K_KERB = 0, K_DROP = 1, K_STATIC = 2, K_MOVER = 3, KINDS = 4 };
    struct Slot {
        uint64_t score = 0;                 // 4 bits a part: > 0, a hazard stands there until as much ground covers it
        uint32_t kind[KINDS][NP] = {};
        uint32_t band[2][3][NP] = {};       // [still, moving][low, body, overhang]
        uint8_t cls[KINDS][NP] = {}, conf[KINDS][NP] = {};
    };
    struct Limits { uint32_t still, mover; };       // the oldest frames that still count at a time
    // A cell in short: its parts with valid ground, with valid ground or something unresolved, with an overhang above; the
    // frames of its oldest ground, of its newest view, and of the last hazard that stands or unresolved view.
    struct Brief { uint32_t clear = 0, known = 0, over = 0, oldest = UINT32_MAX, newest = 0, bad = 0; };
    // What the direct evidence says of an area.
    struct Sum {
        uint8_t veto = 0, cls = 0, conf = 0, bands = 0;     // the worst hazard; the bands of all
        uint32_t frame = 0;                 // when it was last seen
        size_t from = 0; double far = 0;    // its cell, and how far from the area's middle
        bool clear = true, over = false;    // every part has valid ground
        uint32_t oldest = UINT32_MAX, newest = 0;           // of the ground; of any ground or unresolved view
    };
    // What the smoothed map says, for all cells at one time.
    struct Smooth {
        std::vector<double> elev, sigma, ground_conf, kerb_conf, conf;
        std::vector<uint8_t> seen, ground_cls, kerb, cls, bands;    // cls: an inferred warning, else 0
    };
    struct Claim { uint8_t veto = 0, cls = 0, bands = 0, observed = kNever; double conf = 0, age = 0; size_t from = 0; };

    static Kind kind_of(int cls);
    Limits limits(double now) const;
    const Seen& at_frame(uint32_t f) const { return frames_[f - first_frame_]; }
    Brief brief(size_t q, const Limits& lim) const;
    uint32_t newest(size_t q, uint32_t mask, const Limits& lim) const;
    void look(size_t q, uint32_t mask, const Brief& o, const Limits& lim, double far, Sum& s) const;
    bool expired_in(size_t q, const Limits& lim) const;
    Smooth smooth(double now, const Limits& lim) const;
    Claim claim(const Sum& s, const Smooth& m, const size_t* cells, int n_cells, size_t centre, double now) const;
    bool ready(double now) const { return have_t_ && std::isfinite(now) && now >= t_; }
    Slot& slot(size_t q);
    void drop_slot(size_t q);
    void forget_cell(size_t q);
    Update admit(const Frame& f, const Pose& pose, double t, bool mono) const;
    bool jumped(const Pose& pose, double dt) const { return jumped({last_x_, last_y_, last_yaw_}, pose, dt); }
    bool jumped(const Pose& from, const Pose& to, double dt) const;
    void shift_to(double x, double y);
    void forget(double dt, double dd);
    bool fresh(const Seen& s, double now, double max_s) const {
        return s.ever() && now - s.t <= max_s && odo_ - s.d <= p_.expire_m;
    }
    void expire();
    void clear_height(size_t i);
    std::vector<uint8_t> kerbs(const std::vector<double>& elev, const std::vector<double>& sigma,
                               const std::vector<uint8_t>& ground, const std::vector<double>& bias2,
                               std::vector<double>& conf) const;
    size_t N() const { return size_t(n_) * size_t(n_); }

    std::vector<Cam> rig_;
    Params p_;
    int n_ = 0;
    bool have_org_ = false;
    long org_x_ = 0, org_y_ = 0;
    std::vector<double> prec_, pm_, bias2_, bw_, w_, t_seen_, d_seen_, t_mover_;
    std::vector<double> L_, Lm_;            // [3][N]
    std::vector<double> alpha_;             // [14][N]
    bool have_t_ = false;
    double t_ = 0, odo_ = 0;
    bool have_xy_ = false;
    double last_x_ = 0, last_y_ = 0, last_yaw_ = 0;
    std::vector<Cell> cells_;
    std::vector<PartRow> parts_;
    std::vector<int32_t> slot_of_;          // -1: no hazard
    std::vector<Slot> slots_;
    std::vector<int32_t> free_;
    std::deque<Seen> frames_;               // when each frame was, from first_frame_ on: those that may still count
    uint32_t first_frame_ = 1;
    bool resumed_ = false;
    int far_n_ = 0;                         // POSE_JUMPs in a row that agree, and the last one
    Pose far_;
    double far_t_ = 0;
    uint32_t frame_ = 0;                    // accepted frames since reset()
    uint64_t stream_ = 0;
    bool mono_ = true;
    uint64_t counts_[kUpdateResults] = {};
};

constexpr int kClasses = 14;

}  // namespace ara::spr::terrain
