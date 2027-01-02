// ground_map.hh: what is on the ground round the chair, from the network's views. Pure: no clock, no allocation after
// the constructor. One thread. README.md says how a picture becomes cells and why.
//
// WHAT A CELL SAYS (chair::MapView, 160 x 160 cells of 0.10 m, cell (0,0) at -7.95, -7.95):
//   age 255                not seen, or so long ago that it counts as not seen. NEVER FREE. cls and use are then unknown.
//   cls floor, ramp        ground, seen `age` * 0.05 s before the map's t_ns. use says what it is for. use unknown: ground, but the
//                          picture was too coarse there to tell on which side of a border it lies, or it looks like a sidewalk
//                          and is NOT JOINED to where the chair stands (README.md): no way for the chair either.
//   cls person             somebody stood here within the last 0.3 s. Not free. The tracks hold persons: a reader that has
//                          them may skip these cells; they never last.
//   any other cls          an obstacle, a kerb or a drop. Stays until ground is seen in its place, and ages meanwhile.
// GROUND NOBODY SAW is known in two cases, and a look always beats the second:
//   the chair stands or stood on it: every cell under the measured outline, at every pose up to the newest pose sample;
//   a person's word, vouch(): the ring round the chair that no lens can see. It says floor, sidewalk, and ages like a look.
// The age counts up to t_ns, not to now: a reader adds (now - t_ns).
#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>

#include "chair/chair.hh"
#include "ground/net_view.hh"
#include "ground/pose_history.hh"

namespace ground {

constexpr uint32_t kN = 160;
constexpr float kRes = 0.10f, kFirst = -7.95f;
constexpr size_t kCellBytes = 3 * size_t(kN) * kN;               // the three planes: cls, use, age
constexpr float kAgeStep = 0.05f;
constexpr uint8_t kNever = 255;

struct MapSettings {                                             // only this program needs them
    uint8_t ground_conf = 128;                                   // a class less sure than this is no ground
    uint8_t thing_conf = 77;                                     // ... and no obstacle; but what it covers is not free
    uint8_t use_conf = 128, dist_conf = 77;
    float ground_deep = 3.0f;                                    // m: a network cell that covers more ground than this says nothing
    float border_deep = 0.15f;                                   // m: deeper cells name no use beside a neighbour of another use
    float join = 0.6f;                                           // m: an opening no wider than this is none, the chair is wider
    uint32_t hold_ms = 150;                                      // an obstacle gives way only to ground seen so much later; two pictures at 15/s
    uint32_t person_ms = 300;
    uint32_t use_ms = 200;                                       // what several looks called a cell, one other look does not change; two within this do
    float blind = 0.65f;                                         // m beyond the outline: as far as a person's word reaches. Turning
                                                                 // on the spot the front corner swings 0.59 m out, and half a cell
    uint32_t brief_ms = 500, again_ms = 200; float again_m = 0.15f;      // a thing that contradicts itself (README.md) holds so long, unless a look this much
                                                                 // later puts it at the same place
    uint32_t straight = 4;                                       // views below this number look along a lens; the others, to the side, open no sidewalk
    uint32_t open_ms = 300; float open_m = 0.2f;                 // a cell is sidewalk at the second straight look that says so, this much later or from
                                                                 // so far away. 0 and 0: at the first
    bool joined = true;                                          // only what is joined to the chair's ground is sidewalk
    int neck = 5;                                                // cells from the middle of a way to what is none: half the driving box, 0.45 m, and half a cell
    int gap = 6;                                                 // cells between two of a drop that are one edge: 0.5 m free between them
    float top = float(chair::num::head_height + chair::num::head_room);     // higher than this is over the chair
};

class GroundMap {
public:
    explicit GroundMap(const MapSettings& s = {});
    ~GroundMap();
    GroundMap(const GroundMap&) = delete;
    GroundMap& operator=(const GroundMap&) = delete;

    enum class Added : uint8_t { taken, bad_view, no_pose, not_newer };
    // Writes one view with the pose at ITS capture time. Everything but `taken` leaves the cells as they were. The map's
    // reference becomes the newest capture. Another epoch in `h` empties the map first.
    Added add(const NetView& v, const PoseHistory& h);
    // Moves the reference to t_ns (say, now, just before publishing). false: no pose for it, or it is before the last.
    // Before the first picture it begins an EMPTY map at that pose: every cell unseen, also under the chair.
    bool settle(uint64_t t_ns, const PoseHistory& h);

    // A person (who wishes to go, or drives) answers for what no lens can see round the chair standing at `pose`, now.
    // Every cell of the ring that view() shows as unseen becomes ground, and ground there that no lens can look at now is
    // renewed, so that the ring ages as one. Not where something is held against it: `left` says what, and how many cells.
    // `people`: the tracks of now, if there are any; a person who passed is no longer on the map, but may still be there.
    // Call it on that word only, and once per word. Cells given; -1: refused (no map yet, another epoch, the pose is not of t_ns).
    struct Left {
        int thing = 0, drop = 0;                                 // an obstacle; a kerb or drop, or the doubt beside one. However old
        int person = 0;                                          // seen here within the last 0.3 s, or a track stands here
        int lens = 0;                                            // a lens used so far could see it from here, and shows no ground: the camera's to answer
        int renewed = 0;
    };
    int vouch(const chair::PoseAt& pose, uint64_t t_ns, const chair::Tracks* people = nullptr, Left* left = nullptr);

    // Who WALKED over a cell near the chair and was seen elsewhere since has left it as it was: the ground there is again what it was before,
    // with the age it has. Without this a passer-by leaves unseen ground in the blind ring, and where the network took a part of him for
    // an obstacle (other_obstacle) that stands for 12 s. Call it after every set of views, with the tracks of now. Cells given back.
    // Not given back: where any look that marked the cell was not covered by a person's track; where he stopped (he may have put something
    // down); what two looks or more showed while he was going away; beside another thing that stays; where a track stands; a kerb, a drop, a
    // wall, furniture; ground that was not known before.
    int passed(const chair::Tracks& tracks);

    // The cells in base_link of the reference pose. Valid until the next add(), settle() or clear(). !valid() while empty.
    chair::MapView view() const;
    // view()'s three planes in one piece (kCellBytes), as GroundMapHeader's chunk wants them.
    const uint8_t* cells() const;
    bool sim_truth() const { return sim_truth_; }                // at least one view since clear() was drawn, not seen
    void clear();

private:
    struct Work;
    struct Lens;
    enum class What : uint8_t { unseen, ground, thing, person };
    template <class C> What what(const C& m, uint32_t now) const;       // the one answer for view() and vouch()
    Lens& lens(const NetView& v);
    bool visible(float bx, float by) const;
    void patches(const NetView& v, const Lens& l);
    void join() const;
    bool refer(const chair::PoseAt& p, const PoseHistory& h);
    void stand(const chair::PoseAt& p);
    void scroll(double x, double y);
    MapSettings s_;
    std::unique_ptr<Work> w_;
    uint64_t t_ns_ = 0, t0_ns_ = 0, stood_ns_ = 0; double way_ = 0; uint32_t epoch_ = 0; chair::Pose2 pose_;
    bool sim_truth_ = false, looked_ = false;                    // looked_: a view was taken since clear()
};

}  // namespace ground
