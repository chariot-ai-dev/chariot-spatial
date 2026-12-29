// spr_map.hh — the way from a producer's packets to the terrain memory (HAND-OWNED): the documented integration. A node
// brings headers, chunks, poses and the time, and reads memory().
//
// Every frame is a TRANSACTION. What a frame may change, the map, its clock and its source, changes only if the memory
// took the frame. A new epoch and a relocation start a new map; it is built beside the accepted one and takes its place
// with its first accepted frame. Until then memory() is the last accepted map.
#pragma once

#include "spr/spr_frame.hh"
#include "terrain/spr_terrain.hh"

#include <functional>
#include <limits>
#include <memory>
#include <vector>

namespace ara::spr::terrain {

class Map {
public:
    // The chair's pose in the odometry frame at the capture stamp of this frame; false when localisation has none for it.
    using PoseAt = std::function<bool(const frame::Header&, Pose&)>;

    // params.cadence is the producer's period, for the pairer and the memory alike. The rest is the pairer's.
    // Throws std::invalid_argument as Memory does.
    Map(std::vector<Cam> rig, Params params, size_t n_streams, frame::Pairer::Release release,
        uint64_t stale_ns = 1000000000ull, uint32_t pool_bytes = 0);

    void on_header(const frame::Header& h) { pairer_.on_header(h); }
    bool on_chunk(size_t stream, const frame::ChunkRef& c) { return pairer_.on_chunk(stream, c); }
    // Take every complete frame that follows. now_ns is on the clock of pub_ns.
    void pump(uint64_t now_ns, const PoseAt& pose_at);
    // A new run, by the caller's word: the packets held go, and so does the map. memory() knows nothing until a frame is
    // taken: the old floor cannot be published at the same numbers in a new frame of coordinates.
    void clear();

    // The last accepted map. The reference holds until the next pump() or clear().
    const Memory& memory() const { return *map_; }
    // In which frame of coordinates memory() is: a new value with every new map (the first frame, a new epoch, a relocation)
    // and with clear(). A pose, or what was read from the map, belongs to the epoch it was made for.
    uint64_t epoch() const { return epoch_; }
    frame::PairStats& stats() { return pairer_.stats(); }
    uint64_t count(Update u) const { return counts_[size_t(u)]; }   // the memory's answers, over all maps
    uint64_t relocations() const { return relocations_; }
    // Frames taken without the layer POINTS. They can warn but clear nothing: a producer that sends no other leaves the
    // whole map unknown (SprTruth needs memory_layers = true and lift = scatter).
    uint64_t unproven() const { return unproven_; }
    // Frames taken with an obstacle or an unresolved view of POINTS 0. The convention (docs/SPR.md) gives POINTS 0 to
    // splats of ground only, so the producer is wrong. The cell still warns, and as every cell without a point clears nothing.
    uint64_t unsupported() const { return unsupported_; }

    // While frames are refused or do not come, memory() stays the last accepted map: it does not show what they saw. Its
    // evidence ages only by the `now` of publish(). A consumer needs these two beside the grid.
    // Packets and frames refused since the last frame taken, by whatever check. 0: the newest one counts.
    uint64_t refused() const { return pairer_.stats().refused() - refused_before_; }
    // The stamp of the last frame taken, s. NaN: none since the start or clear().
    double last_taken() const { return last_taken_; }

private:
    bool take(const frame::Header& h, const frame::Delivery& d, const PoseAt& pose_at);
    Update start_over(const Frame& f, const Pose& pose, double t, bool mono);

    std::vector<Cam> rig_;
    Params params_;
    std::unique_ptr<Memory> map_;
    frame::Pairer pairer_;
    uint64_t counts_[kUpdateResults] = {};
    uint64_t relocations_ = 0, unproven_ = 0, unsupported_ = 0, epoch_ = 0, refused_before_ = 0;
    double last_taken_ = std::numeric_limits<double>::quiet_NaN();
};

}  // namespace ara::spr::terrain
