// frame_fixture.hh — a sound WC frame built byte for byte, and packets for the pairer (HAND-OWNED).
#pragma once

#include "spr/spr_frame.hh"

#include <cstring>
#include <memory>
#include <vector>

namespace frame_fixture {

using namespace ara::spr;

constexpr uint32_t W = 160, CELLS = W * W;

struct Frame {
    std::unique_ptr<frame::Header> h = std::make_unique<frame::Header>();
    std::vector<uint64_t> words;            // the chunk, aligned, no spare byte
    uint32_t size = 0;
    uint8_t* data() { return reinterpret_cast<uint8_t*>(words.data()); }
    wire::SprChunkHeader& ch() { return *reinterpret_cast<wire::SprChunkHeader*>(data()); }
    wire::SprChunkLayer* tab() { return reinterpret_cast<wire::SprChunkLayer*>(data() + sizeof(wire::SprChunkHeader)); }
    uint8_t* plane(int j) { return data() + tab()[j].offset_bytes; }
    frame::ChunkRef ref() { return {data(), size, nullptr}; }
    std::vector<frame::Part> parts() { frame::Part p; p.c = ref(); p.n_layers = ch().n_layers; return {p}; }
};

// every layer of the catalogue that fits the header's 16; row 0 unseen, the rest seen floor. direct = false: without the
// layers 14 to 16, as a producer sends them by default (SprTruth memory_layers off)
inline Frame build(bool direct = true) {
    Frame f;
    auto& h = *f.h;
    h = system_spr_SprFrameHeader_init_zero;
    uint32_t ids[] = {1, 2, 3, 4, 5, 6, 9, 14, 15, 16, 17, 18};
    int fill[] = {0, 1, 200, 1, 0, 200, 0, 1, 3, 1, 3, 0};
    const uint32_t n = direct ? 12 : 9;
    if (!direct) { ids[7] = 17; ids[8] = 18; fill[7] = 3; fill[8] = 0; }
    uint32_t off = wire::table_bytes(n);
    wire::SprChunkLayer tab[12];
    for (uint32_t j = 0; j < n; ++j) {
        const auto* d = wire::layer_def(ids[j]);
        const uint32_t size = CELLS * wire::dtype_size(d->dtype);
        tab[j] = {uint16_t(ids[j]), uint16_t(d->dtype), d->unknown, off, size};
        auto& L = h.layers[h.layers_count++];
        L.layer = system_spr_SprLayer(ids[j]); L.dtype = system_spr_SprDtype(d->dtype); L.scale = d->scale; L.offset = d->offset;
        L.unknown = d->unknown; L.offset_bytes = off; L.size_bytes = size;
        off = wire::align_up(off + size);
    }
    f.size = off;
    f.words.assign(off / 8, 0);
    f.ch() = {wire::kMagic, wire::kVersion, 7, 1000, 1000, 1, W, W, 0.10f, -7.95f, -7.95f, n, off};
    std::memcpy(f.tab(), tab, n * sizeof tab[0]);
    for (uint32_t j = 0; j < n; ++j)
        for (uint32_t i = 0; i < CELLS; ++i) {
            const int v = i < W ? tab[j].unknown : fill[j];
            if (wire::dtype_size(tab[j].dtype) == 2) { const int16_t e = int16_t(v); std::memcpy(f.plane(int(j)) + 2 * i, &e, 2); }
            else f.plane(int(j))[i] = uint8_t(v);
        }
    h.version = wire::kVersion; h.seq = 7; h.stamp_ns = h.pub_ns = 1000;
    h.profile = system_spr_SprProfile_SprProfile_WC;
    h.has_grid = true; h.grid.width = h.grid.height = W; h.grid.resolution_m = 0.10f; h.grid.origin_x_m = h.grid.origin_y_m = -7.95f;
    h.chunk_bytes = off;
    h.n_movers = h.movers_count = 1; h.movers[0].cls = system_spr_SprClass_SprClass_PERSON;
    h.movers[0].half_x = h.movers[0].half_y = h.movers[0].half_z = 0.3f;
    h.n_objects = h.objects_count = 1; h.objects[0].half_x = h.objects[0].half_y = 0.3f; h.objects[0].height = 1;
    h.boundaries_count = 1; h.boundaries[0].line.xy_cm_count = 4; h.boundaries[0].height_m = 1;
    return f;
}

// the same frame at another place in its stream
inline void restamp(Frame& f, uint64_t seq, uint64_t stamp, uint64_t pub) {
    f.h->seq = f.ch().seq = seq; f.h->stamp_ns = f.ch().stamp_ns = stamp; f.h->pub_ns = f.ch().pub_ns = pub;
}

}  // namespace frame_fixture
