// sector_watch.hh: may the chair move this way, as far as the age of the pictures goes? Pure. Limits: chair/numbers.hh.
// Give it every view the chair should have, whether it ever comes or not: a camera that never sent is as bad as a lost one.
#pragma once
#include <array>
#include <cstddef>
#include <cstdint>

#include "ground/net_view.hh"

namespace ground {

enum class Sight : uint8_t { fine, slow, stop };

class SectorWatch {
public:
    static constexpr size_t kViews = 12;
    struct View { uint32_t view = 0; uint8_t camera = 0; float yaw = 0, half_fov = 0; uint64_t t_ns = 0; bool lost = false; };

    bool expect(uint32_t view, uint8_t camera, float yaw, float half_fov);     // false: no room, there already, or nonsense
    // A view that is looked at in turn needs no entry of its own when others cover its direction; its age then is not watched.
    void seen(const NetView& v);                                 // only for views that are IN the map (GroundMap::add: taken)
    void lost(uint8_t camera, bool is);                          // from the camera's health: counts at once, not after its age

    // For a motion of v m/s and w rad/s, the one wished for. stop: no view of where it goes is young enough, or a number is
    // nonsense. slow: one is older than its limit, or any camera is missing. Standing still asks for nothing: fine.
    Sight motion(uint64_t now_ns, float v, float w) const;
    bool ok(size_t i, uint64_t now_ns) const;                    // ViewAge.ok: there, and within its own limit
    size_t size() const { return n_; }
    const View& view(size_t i) const { return v_[i]; }

private:
    float age(const View& v, uint64_t now_ns) const;             // s; infinite when lost, never seen or from the future
    std::array<View, kViews> v_{};
    size_t n_ = 0;
};

}  // namespace ground
