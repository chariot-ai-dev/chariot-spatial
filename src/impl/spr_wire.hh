// spr_wire.hh — the RDS chunk layout of one SPR frame (HAND-OWNED).
//
// One chunk per frame on the stream "/Spr_producer/grid":
//
//   [SprChunkHeader][SprChunkLayer x n_layers][pad to 64][plane 0][plane 1]...
//
// Each plane is width*height cells, row-major (row = y index, col = x index),
// of the layer's dtype, starting at a 64-byte aligned offset from the chunk start.
// The chunk is SELF-DESCRIBING (a recorder can store it alone); the TIPC
// SprFrameHeader announces it and repeats the layer table with the scale/offset/
// unknown values. Header and chunk are tied by `seq` and carry the same stamp.

#pragma once

#include <cstddef>
#include <cstdint>

#include "system/spr/spr.pb.h"
#include <cstring>
#include <ctime>
#include <string>

namespace ara::spr::wire {

constexpr uint32_t kMagic = 0x30525053u;   // "SPR0" little-endian
// SPR.md §1.7, SPR-EXTENSIONS P1: version = major << 16 | minor (today's 0 = 0.0). A consumer accepts its own
// MAJOR and ANY minor: a minor only adds (layers, fields, enum values), never changes a meaning; a major is a new
// contract. The same encoding in the chunk header and SprFrameHeader.version.
constexpr uint32_t kMajor = 0;
constexpr uint32_t kMinor = 0;
constexpr uint32_t kVersion = (kMajor << 16) | kMinor;
constexpr uint32_t version_major(uint32_t v) { return v >> 16; }
constexpr uint32_t version_minor(uint32_t v) { return v & 0xffffu; }
constexpr uint32_t kMaxLayers = 16;
constexpr uint32_t kMaxLayerId = 255;     // P2: 1-127 core, 128-191 registered extension, 192-255 opaque feature
constexpr uint32_t kAlign = 64;

struct SprChunkLayer {
    uint16_t layer;        // SprLayer
    uint16_t dtype;        // SprDtype
    int32_t  unknown;      // raw "not seen" value
    uint32_t offset_bytes; // from the chunk start
    uint32_t size_bytes;
};

struct SprChunkHeader {
    uint32_t magic;
    uint32_t version;
    uint64_t seq;
    uint64_t stamp_ns;     // capture, CLOCK_REALTIME
    uint64_t pub_ns;       // publish, CLOCK_REALTIME
    uint32_t profile;      // SprProfile
    uint32_t width;
    uint32_t height;
    float    resolution_m;
    float    origin_x_m;
    float    origin_y_m;
    uint32_t n_layers;
    uint32_t total_bytes;  // the whole chunk payload
};
static_assert(sizeof(SprChunkHeader) == 64, "chunk header is one cache line");
static_assert(sizeof(SprChunkLayer) == 16, "layer entry is 16 bytes");

// A table entry's dtype (SPR-EXTENSIONS P3): the SprDtype in the LOW byte, channels - 1 in the HIGH byte (0 in every
// frame before P3: one channel). The header's SprLayerDesc.dtype carries the same encoded value.
inline uint32_t dtype_base(uint32_t code) { return code & 0xffu; }
inline uint32_t dtype_channels(uint32_t code) { return ((code >> 8) & 0xffu) + 1; }
inline uint32_t dtype_size(uint32_t dtype) {
    switch (dtype_base(dtype)) {
        case 1: return 1;   // DTYPE_U8
        case 2: return 1;   // DTYPE_I8
        case 3: return 2;   // DTYPE_I16
        case 4: return 2;   // DTYPE_U16 (P3)
        case 5: return 2;   // DTYPE_F16 (P3)
        default: return 0;  // a dtype this reader does not know (a later minor): sized by the table only
    }
}

inline uint32_t align_up(uint32_t v) { return (v + kAlign - 1) / kAlign * kAlign; }

inline uint32_t table_bytes(uint32_t n_layers) {
    return align_up(static_cast<uint32_t>(sizeof(SprChunkHeader) +
                                          n_layers * sizeof(SprChunkLayer)));
}

inline uint64_t now_ns() {
    timespec ts{};
    clock_gettime(CLOCK_REALTIME, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ull +
           static_cast<uint64_t>(ts.tv_nsec);
}

// ---- the header budget (SPR-EXTENSIONS P9, pascal's): every pg message spr sends must fit Theia's pg payload cap.
// The STATIC nanopb maximum (every repeated field at its max_count) is what counts, so the build checks it: a field
// added to the header that could overflow the cap fails HERE, not as a drop at run time. kPgCap mirrors theia's
// ::theia::runtime::kMaxPgPayload (PgClient.hh, 5474bf5); SprTruth's handlers (which link the runtime) assert the two
// are equal.
constexpr size_t kPgCap = 65000;
static_assert(system_spr_SprFrameHeader_size <= kPgCap, "SprFrameHeader's nanopb max exceeds the pg payload cap");
static_assert(system_spr_SprMoverSet_size <= kPgCap, "SprMoverSet's nanopb max exceeds the pg payload cap");

// ---- the layer catalogue (SPR.md §2.2) --------------------------------------

struct LayerDef {
    uint32_t    layer;     // SprLayer
    const char* name;
    uint32_t    dtype;     // SprDtype
    float       scale;
    float       offset;
    int32_t     unknown;
};

// Order = SprLayer ids 1..18.
inline const LayerDef kLayers[] = {
    {1,  "observed",       1, 1.0f,   0.0f, 255},
    {2,  "class",          1, 1.0f,   0.0f, 0},
    {3,  "class_conf",     1, 1.0f / 255.0f, 0.0f, 0},
    {4,  "height_band",    1, 1.0f,   0.0f, 0},
    {5,  "elevation",      3, 0.01f,  0.0f, -32768},   // cm -> m
    {6,  "elevation_conf", 1, 1.0f / 255.0f, 0.0f, 0},
    {7,  "slope_x",        2, 0.5f,   0.0f, -128},     // 0.5 deg
    {8,  "slope_y",        2, 0.5f,   0.0f, -128},
    {9,  "step",           2, 0.01f,  0.0f, -128},     // cm -> m
    {10, "surface",        1, 1.0f,   0.0f, 0},
    {11, "roughness",      1, 0.001f, 0.0f, 255},      // mm -> m
    {12, "ground_use",     1, 1.0f,   0.0f, 0},        // SprGroundUse: what the ground is FOR (M1)
    {13, "ground_use_conf", 1, 1.0f / 255.0f, 0.0f, 0}, // 129..255 image (majority share), 128 map, 0 unknown
    // the terrain memory's inputs (SprTruth memory_layers; design/TERRAIN-MEMORY.md §8), off by default:
    {14, "points",         1, 1.0f,   0.0f, 0},        // the cell's DIRECT points (saturating 255; 0 on an observed
                                                       //   cell = filled by the footprint splat only)
    {15, "sigma_z",        1, 0.01f,  0.0f, 255},      // cm: the direct points' z spread + the model's range sigma on z
    {16, "cams",           1, 1.0f,   0.0f, 0},        // bit set of the cameras that gave direct points (bit i = cam i)
    // the terrain memory's (SprTerrain):
    {17, "elev_sigma",     1, 0.01f,  0.0f, 255},      // cm: the fused elevation's sigma (with the mono bias floor)
    {18, "age",            1, 0.1f,   0.0f, 255},      // 0.1 s since last seen (255: 25.5 s or more / never)
};

inline const LayerDef* layer_def(uint32_t layer) {
    for (const auto& d : kLayers)
        if (d.layer == layer) return &d;
    return nullptr;
}

// The confidence layer that may excuse an unknown value on a seen cell
// (SPR.md §8: "unknown values only where observed says unseen or the
// confidence is zero"). 0 = the layer has no confidence layer. slope_x/y and
// step are DERIVED from the elevation, so they carry elevation_conf (proposed
// 2026-11-12, SPR.md §8): unknown where the elevation's confidence is 0.
inline uint32_t conf_layer_of(uint32_t layer) {
    switch (layer) {
        case 2: return 3;   // class      <- class_conf
        case 5: return 6;   // elevation  <- elevation_conf
        case 7: case 8: case 9: return 6;   // slope_x, slope_y, step <- elevation_conf
        default: return 0;
    }
}

}  // namespace ara::spr::wire
