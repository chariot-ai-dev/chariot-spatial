// spr_range — the range-observation channel's checker (SPR.md 2.4b; percept docs/STEREO-RANGE.md, the layout agreed
// by percept + chariot, pascal's PASS 2026-11-22). HAND-OWNED, header-only, no RDS: a producer checks what it sends,
// a consumer what it receives, the tests both.
//
// check_range_set(set) -> "" when the set keeps the contract, else the first violation:
//   - ONE source per set, and never RANGE_UNSET (an unset field must not read as truth);
//   - enum values inside their ranges (a consumer reads an unknown sector as SECTOR_UNSET, but a producer never sends one);
//   - range_m = |point - origin| within 1 cm, range_m > 0, variances >= 0 and finite, confidence <= 255;
//   - GT: variances 0; STEREO: object_id 0 (the stereo producer does not read the frame: association is the consumer's);
//   - obs within the declared cap.
#pragma once

#include "system/spr/spr.pb.h"

#include <cmath>
#include <cstdio>
#include <string>

namespace ara::spr {

constexpr float kRangeTolM = 0.01f;   // | |p - o| - range_m | allowed

inline std::string check_range_obs(const system_spr_SprRangeObs& o, int i) {
    char b[160];
    auto bad = [&](const char* what) { std::snprintf(b, sizeof b, "obs %d: %s", i, what); return std::string(b); };
    if (o.source == system_spr_SprRangeSource_SprRangeSource_RANGE_UNSET) return bad("source RANGE_UNSET");
    if (o.source > system_spr_SprRangeSource_SprRangeSource_RANGE_STEREO) return bad("source out of range");
    if (o.sector > system_spr_SprRangeSector_SprRangeSector_SECTOR_OUTSIDE) return bad("sector out of range");
    if (o.confidence > 255) return bad("confidence > 255");
    const float v[] = {o.ox, o.oy, o.oz, o.px, o.py, o.pz, o.range_m, o.var_range, o.var_bearing};
    for (float x : v)
        if (!std::isfinite(x)) return bad("non-finite value");
    if (!(o.range_m > 0.0f)) return bad("range_m <= 0");
    if (o.var_range < 0.0f || o.var_bearing < 0.0f) return bad("negative variance");
    const float dx = o.px - o.ox, dy = o.py - o.oy, dz = o.pz - o.oz;
    const float d = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (std::fabs(d - o.range_m) > kRangeTolM) {
        std::snprintf(b, sizeof b, "obs %d: |p - o| = %.3f m but range_m = %.3f m", i, d, o.range_m);
        return b;
    }
    if (o.source == system_spr_SprRangeSource_SprRangeSource_RANGE_GT && (o.var_range != 0.0f || o.var_bearing != 0.0f))
        return bad("GT with a variance");
    if (o.source == system_spr_SprRangeSource_SprRangeSource_RANGE_STEREO && o.object_id != 0)
        return bad("STEREO with an object_id (association is the consumer's)");
    if (o.source != system_spr_SprRangeSource_SprRangeSource_RANGE_STEREO && o.pair_dt_us != 0)
        return bad("pair_dt_us on a non-stereo observation");
    return "";
}

inline std::string check_range_set(const system_spr_SprRangeSet& s) {
    const int cap = static_cast<int>(sizeof(s.obs) / sizeof(s.obs[0]));
    if (static_cast<int>(s.obs_count) > cap) return "obs_count above the cap";
    for (int i = 0; i < static_cast<int>(s.obs_count); ++i) {
        const std::string e = check_range_obs(s.obs[i], i);
        if (!e.empty()) return e;
        if (s.obs[i].source != s.obs[0].source) return "more than one source in a set";
    }
    return "";
}

}  // namespace ara::spr
