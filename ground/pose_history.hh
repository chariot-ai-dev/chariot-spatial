// pose_history.hh: where the chair was at a past time, in the odometry frame. Pure: no clock, no allocation.
// Filled from PoseOdom (chair::from), asked by whoever has a picture with a capture time. One thread.
// "Not known" (false) is an answer: then the picture, track or plan that asked cannot be used.
#pragma once
#include <array>
#include <cstddef>
#include <cstdint>

#include "chair/chair.hh"
#include "chair/numbers.hh"

namespace ground {

class PoseHistory {
public:
    static constexpr size_t kSize = 128;                         // 2.5 s at 50 per second, 5 s at 25
    static constexpr uint64_t kGapNs = 250000000;                // further apart: nothing is known between two samples
    static constexpr uint64_t kAheadNs = uint64_t(chair::num::pose_age_max * 1e9);   // longest extrapolation

    enum class Added : uint8_t { taken, restarted, no_time, nonsense, old, jump };
    // taken: in the history. restarted: taken, and everything before it is gone (first sample, another epoch, a long
    // gap, or the samples kept disagreeing with what was held). All others: refused, the history is as it was.
    Added add(const chair::PoseAt& p);

    // The pose at t_ns. false: before the oldest sample, in a gap, or more than kAheadNs after the newest.
    // Behind the newest sample it goes on with that sample's speed and turn rate; sigma grows with it.
    bool at(uint64_t t_ns, chair::PoseAt& out) const;

    bool newest(chair::PoseAt& out) const;
    size_t size() const { return n_; }
    uint32_t epoch() const { return n_ ? back(0).epoch : 0; }    // means nothing while size() is 0
    void clear() { n_ = 0; doubts_ = 0; }

private:
    const chair::PoseAt& back(size_t i) const { return ring_[(head_ + kSize - 1 - i) % kSize]; }    // 0: the newest
    Added take(const chair::PoseAt& p, bool restart);
    std::array<chair::PoseAt, kSize> ring_{};
    size_t head_ = 0, n_ = 0;
    int doubts_ = 0;                                             // refused in a row for their time or place
};

}  // namespace ground
