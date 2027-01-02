// stereo.hh: how far one followed person is, from two full-lens pictures that overlap (CH-DES-008, "Range from two views").
// Not a depth picture: the track says where to look, a band is cut out of both pictures as if two parallel cameras looked
// at the person, and large patches are moved along it. Only one clear best place is an answer; everything else is "no".
//
// The pictures may be taken at different times: each is turned and moved to where its camera was at its own time.
#pragma once
#include <cstdint>

#include "chair/chair.hh"
#include "ground/pose_history.hh"
#include "tracks/tracker.hh"

namespace tracks {

struct Lens {                          // as cam::Fisheye of chariot-perception calib/: theta_d = theta (1 + k1 t^2 + k2 t^4 + k3 t^6 + k4 t^8)
    double fx = 0, fy = 0, cx = 0, cy = 0, k[4] = {0, 0, 0, 0};
    int w = 0, h = 0;
    double max_theta = 1.15;           // rad off the axis that the calibration covers
    bool project(double x, double y, double z, double& u, double& v) const;    // camera frame: right, down, ahead
};
struct Camera { Lens lens; double x = 0, y = 0, z = 0, yaw = 0, pitch = 0, roll = 0; };   // in base_link, angles as in NetView

struct Picture { const uint8_t* luma = nullptr; int w = 0, h = 0, stride = 0; uint64_t t_ns = 0; };   // one byte a pixel; full lens

struct StereoParams {
    double low = 0.35, high = 1.45;    // m above the ground: the part of a person that is compared
    double width = 0.40;               // m
    double search = 0.35;              // m: at least so far to both sides of where the track is
    double min_score = 0.65, min_lead = 0.08;      // of the best place, and over the second best
    double angle_sigma = 0.0025;       // rad: what the calibration of the pair leaves open
    double pixel_sigma = 0.20;
    double body = 0.12;                // m from what is seen to the middle
    double near = 0.5, far = 6.5;
    double drift = 0.010;              // rad of steady disagreement with the foot points: a camera has moved, or the chair
                                       // is tilted: half a degree of tilt looks like 7 mrad and cannot be told from it
};

enum class StereoWhy : uint8_t { good, no_picture, no_pose, out_of_reach, not_in_both, plain, no_match, not_clear, at_the_end, pair_off };

struct StereoRange {
    StereoWhy why = StereoWhy::no_picture;
    uint64_t t_ns = 0;
    double ox = 0, oy = 0;             // the first camera, odom
    double r = 0, var = 0;             // m, horizontal, to the middle of the person
    double lever = 0;                  // m: base across the line of sight; an error of 1 rad makes r^2 / lever
    float score = 0, second = 0;
    bool ok() const { return why == StereoWhy::good; }
};

// Whether the two ways to measure a distance agree over time. In rad of the angle between the cameras.
class PairWatch {
public:
    void add(double stereo_r, double stereo_var, double foot_r, double foot_var, double lever);
    double mean() const { return w_ > 0 ? m_ / w_ : 0; }
    double sigma() const;
    int count() const { return n_; }
    bool off(double limit);            // stays so until the disagreement is under half the limit
private:
    double w_ = 0, m_ = 0; int n_ = 0; bool off_ = false;
};

class StereoPair {
public:
    StereoPair(const Camera& a, const Camera& b, const StereoParams& p = {}) : a_(a), b_(b), p_(p) {}
    // who: the track, predicted to a.t_ns
    StereoRange measure(const chair::Track& who, const Picture& a, const Picture& b, const ground::PoseHistory& poses);
    // The nearest `most` tracks that both cameras can see: measured, put into the tracker, and compared with their foot
    // points. Returns how many the tracker took. A pair that has drifted is still measured but no longer used.
    int feed(Tracker& t, const Picture& a, const Picture& b, const ground::PoseHistory& poses, int most = 4);
    PairWatch watch;
private:
    static constexpr int kPatch = 32, kWide = 8, kTall = 16, kRows = 96, kSteps = 128, kBand = kPatch + kSteps + 8;
    Camera a_, b_; StereoParams p_;
    uint8_t left_[kRows * kBand], right_[kRows * kBand], hole_[2][kBand / 8 + 2][kRows / 8 + 2];
};

}  // namespace tracks
