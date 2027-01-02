// tracker.hh: one list of persons and other moving things for all cameras, in the odometry frame (CH-DES-008, "Persons").
//
// look() takes the views of one network call, each with its own capture time, and puts every detection in at THAT time
// with the chair's pose of that time. at() predicts to any time near now. A late view or a late range is put in at its
// place in the last half second and what came after it is computed again.
//
// Nothing is allocated after the construction; one Tracker is about 1 MB: do not put it on a stack.
#pragma once
#include <array>
#include <cstdint>
#include <memory>

#include "chair/chair.hh"
#include "ground/pose_history.hh"
#include "ground/net_view.hh"
#include "tracks/course.hh"
#include "tracks/grouping.hh"

namespace tracks {

struct TrackerParams {
    GroupParams group;
    double walk_q = 0.5;               // m2/s3: how restless a walker is
    double stand_q = 0.002;            // m2/s: how far one who stands sways
    double start_v = 0.6;              // m/s: the speed somebody who starts to walk may have, one sigma
    double any_v = 0.8;                // m/s: how far walkers' speeds lie apart, one sigma and axis
    double stay_stand = 2.0, stay_walk = 3.0;      // s that standing and walking last, about
    double turn_m = 0.15;              // m that somebody can be from where they were expected, after a sudden stop or turn
    double same_m = 0.5;               // m: two tracks nearer than this that no picture shows together are one person
    double repeat_foot = 3.0;          // so many pictures in a row count as one: their errors are not new each time. The network's: group.error
    double sway = 0.04;                // m: the middle of what is seen is not the middle of the person
    double stereo_body = 0.12;         // m from the surface to the middle in what StereoPair tells (StereoParams::body); here it becomes group.body
    double blind_m = 0.83;             // m from the lens: nearer, little of a person is in the picture. A look whose distance
                                       // is longer than the track's does not push the person away (direction, feet and the
                                       // picture's edge still count), and no empty place is believed
    double bound_sure = 0.5;           // feet below the picture bound the distance. Is more than this share of what is believed inside
                                       // the bounds, they say nothing new: asked again and again they would draw everybody nearer
    double cut_v = 1.0;                // m/s: who comes in at the picture's edge moves against it: speed, one sigma
    double cut_walks = 0.8;            // and walks, so surely
    double gone_s = 0.6;               // not seen where it should be seen for so long: it is not there
    double hidden_s = 4.0, hidden_sigma = 2.0;     // hidden or outside all views: kept so long, and while it is known so well
    double late_s = 0.5;
    double quiet_s = 0.6;              // no usable look for so long: the list says "not known", not "nobody"
};

// A person who is seen but cannot be placed, because nothing gives a distance. chair::Tracks has no place for it.
struct Unplaced { uint64_t t_ns; chair::TrackKind kind; float x, y, bearing, nearer_than; };    // the lens and the direction in odom; nearer_than 0: no bound

struct TrackerCounts {
    uint32_t looks = 0, no_pose = 0, bad_view = 0, same_view = 0, too_late = 0, full = 0, resets = 0, own_hull = 0, range_refused = 0, joined = 0;
};

class Tracker {
public:
    explicit Tracker(const TrackerParams& p = {});
    ~Tracker();
    Tracker(Tracker&&) noexcept;
    Tracker& operator=(Tracker&&) noexcept;

    void look(const meteor::NetView* v, int n, const ground::PoseHistory& poses);

    // A distance measured apart, by two views: r metres (horizontal, to the person's middle) from (ox, oy) in odom at
    // t_ns. false: no such track, too old, or more than three sigma away from it.
    bool range(uint32_t id, uint64_t t_ns, double ox, double oy, double r, double var);

    // All tracks that were seen at least twice, predicted to t_ns; the nearest first when there are more than fit.
    // t_ns == 0 in the answer: not known (no usable look for quiet_s, or a time outside what is kept). That is NOT
    // "nobody is there". A direction that no view covers is the ground map's to report.
    chair::Tracks at(uint64_t t_ns) const;

    // {goes on, left, right, stops}: what it does just now, as the planner wants it. false: no such track.
    bool modes(uint32_t id, double out[4]) const;
    bool course(uint32_t id, Course& out) const;

    // The distance of the foot point that went into this track nearest to t_ns, within dt: what watches the stereo pair.
    bool foot(uint32_t id, uint64_t t_ns, double dt_s, double& ox, double& oy, double& r, double& var) const;

    int unplaced(Unplaced* out, int max) const;            // of the newest look
    const TrackerCounts& counts() const;
    void clear();

private:
    struct State;
    std::unique_ptr<State> s_;
};

}  // namespace tracks
