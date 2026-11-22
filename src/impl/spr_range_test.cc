// spr_range_test — the range channel's contract (SPR.md 2.4b) and its wire round trip (HAND-OWNED).
//   bazel test //src/impl:spr_range_test

#include "impl/spr_range.hh"

#include <pb_decode.h>
#include <pb_encode.h>

#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>

using namespace ara::spr;

static int fails = 0;
#define EXPECT(c, ...)                                         \
    do {                                                       \
        if (!(c)) {                                            \
            ++fails;                                           \
            std::printf("FAIL %s:%d: ", __FILE__, __LINE__);  \
            std::printf(__VA_ARGS__);                          \
            std::printf("\n");                                 \
        }                                                      \
    } while (0)

static system_spr_SprRangeObs obs(system_spr_SprRangeSource src, float x, float y, float z) {
    system_spr_SprRangeObs o = system_spr_SprRangeObs_init_zero;
    o.source = src;
    o.ox = 0.36f; o.oy = 0.28f; o.oz = 0.59f;       // the fl camera, base_link
    o.px = x; o.py = y; o.pz = z;
    o.range_m = std::sqrt((x - o.ox) * (x - o.ox) + (y - o.oy) * (y - o.oy) + (z - o.oz) * (z - o.oz));
    o.confidence = 200;
    o.sector = system_spr_SprRangeSector_SprRangeSector_SECTOR_INSIDE;
    if (src != system_spr_SprRangeSource_SprRangeSource_RANGE_GT) { o.var_range = 0.0004f; o.var_bearing = 1e-6f; }
    return o;
}

int main() {
    auto s = std::make_unique<system_spr_SprRangeSet>();
    *s = system_spr_SprRangeSet_init_zero;
    s->frame = 7; s->stamp_ns = 123456789; s->wall_ns = 987654321; s->spr_seq = 0;
    s->obs_count = 3;
    s->obs[0] = obs(system_spr_SprRangeSource_SprRangeSource_RANGE_STEREO, 2.0f, 0.1f, -0.1f);
    s->obs[1] = obs(system_spr_SprRangeSource_SprRangeSource_RANGE_STEREO, 1.2f, -0.3f, 0.2f);
    s->obs[2] = obs(system_spr_SprRangeSource_SprRangeSource_RANGE_STEREO, 6.0f, 1.0f, 0.4f);
    s->obs[2].flags = 4; s->obs[2].track_hint = 12; s->obs[2].filled = 1u << 2;
    EXPECT(check_range_set(*s).empty(), "a valid STEREO set refused: %s", check_range_set(*s).c_str());

    // the wire: encode + decode, every field back
    static uint8_t buf[system_spr_SprRangeSet_size];
    pb_ostream_t os = pb_ostream_from_buffer(buf, sizeof buf);
    EXPECT(pb_encode(&os, system_spr_SprRangeSet_fields, s.get()), "encode: %s", PB_GET_ERROR(&os));
    auto r = std::make_unique<system_spr_SprRangeSet>();
    *r = system_spr_SprRangeSet_init_zero;
    pb_istream_t is = pb_istream_from_buffer(buf, os.bytes_written);
    EXPECT(pb_decode(&is, system_spr_SprRangeSet_fields, r.get()), "decode: %s", PB_GET_ERROR(&is));
    EXPECT(r->obs_count == 3 && r->stamp_ns == s->stamp_ns && r->frame == 7, "header fields lost");
    EXPECT(std::memcmp(&r->obs[2], &s->obs[2], sizeof(r->obs[2])) == 0, "an obs did not round-trip");
    std::printf("SprRangeSet nanopb max %d B (cap %zu obs); a 3-obs set %zu B\n", system_spr_SprRangeSet_size,
                sizeof(s->obs) / sizeof(s->obs[0]), os.bytes_written);

    // what must be refused
    auto t = std::make_unique<system_spr_SprRangeSet>();
    auto refused = [&](const char* why, auto mutate) {
        *t = *s;
        mutate(*t);
        const std::string e = check_range_set(*t);
        EXPECT(!e.empty(), "accepted: %s", why);
    };
    refused("an unset source", [](system_spr_SprRangeSet& x) { x.obs[1].source = system_spr_SprRangeSource_SprRangeSource_RANGE_UNSET; });
    refused("two sources in one set", [](system_spr_SprRangeSet& x) { x.obs[1].source = system_spr_SprRangeSource_SprRangeSource_RANGE_MONO; });
    refused("range_m off |p - o|", [](system_spr_SprRangeSet& x) { x.obs[0].range_m += 0.05f; });
    refused("a negative variance", [](system_spr_SprRangeSet& x) { x.obs[0].var_range = -1.0f; });
    refused("a NaN point", [](system_spr_SprRangeSet& x) { x.obs[0].px = std::nanf(""); });
    refused("STEREO with an object id", [](system_spr_SprRangeSet& x) { x.obs[0].object_id = 3; });
    refused("confidence > 255", [](system_spr_SprRangeSet& x) { x.obs[0].confidence = 256; });
    refused("an unknown sector", [](system_spr_SprRangeSet& x) { x.obs[0].sector = static_cast<system_spr_SprRangeSector>(9); });

    // GT: variances 0, an object id allowed; a MONO pair_dt refused
    auto g = std::make_unique<system_spr_SprRangeSet>();
    *g = system_spr_SprRangeSet_init_zero;
    g->obs_count = 1;
    g->obs[0] = obs(system_spr_SprRangeSource_SprRangeSource_RANGE_GT, 3.0f, 0.0f, 0.0f);
    g->obs[0].object_id = 5;
    EXPECT(check_range_set(*g).empty(), "a valid GT set refused: %s", check_range_set(*g).c_str());
    g->obs[0].var_range = 0.01f;
    EXPECT(!check_range_set(*g).empty(), "GT with a variance accepted");
    g->obs[0] = obs(system_spr_SprRangeSource_SprRangeSource_RANGE_MONO, 3.0f, 0.0f, 0.0f);
    g->obs[0].pair_dt_us = 5000;
    EXPECT(!check_range_set(*g).empty(), "MONO with pair_dt_us accepted");

    // the empty set is valid (a producer publishes one per capture, even with nothing in range)
    auto e = std::make_unique<system_spr_SprRangeSet>();
    *e = system_spr_SprRangeSet_init_zero;
    EXPECT(check_range_set(*e).empty(), "the empty set refused");

    std::printf("%s (%d failure%s)\n", fails ? "FAIL" : "PASS", fails, fails == 1 ? "" : "s");
    return fails ? 1 : 0;
}
