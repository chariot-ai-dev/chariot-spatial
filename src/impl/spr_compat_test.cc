// spr_compat_test — SPR-EXTENSIONS.md P9: a v0.x CONSUMER must accept what later producers add (opus, 2026-11-16).
//
// Written against the SPEC (docs/SPR-EXTENSIONS.md v0.2, agreed with bond002), not against the code: it is the
// gate for the consumer half (P1, P2, P6). It FAILS on spr day0 0930fe9 by design; the consumer change is done
// when it passes. bazel test //src/impl:spr_compat_test
//
// Cases, each on a synthetic road frame (200 x 200, the required observed / class / step, every cell seen):
//   T0  version 0.0, core layers only                     -> accepted (today's frame; must keep passing)
//   T1  version 0.1 (minor 1)                             -> accepted (P1)
//   T1b version 1.0 (major 1)                             -> REFUSED (P1: a major is a new contract)
//   T2  + core id 14 (a future core layer, U8)            -> accepted, own layers bit-identical (P2)
//       (was 12 until M1 defined 12 = ground_use, 13 = ground_use_conf)
//   T3  + extension id 130, U8 x 3 channels               -> accepted (P2 + P3: channels - 1 in dtype's high byte)
//   T4  + feature id 200, F16 x 16 channels, AUX part     -> accepted (P5: a second chunk paired by seq)
//   T5  class value 14 on some cells                      -> accepted; conservative_class(14) == OTHER_OBSTACLE (P6)
//   T6  extension 130 whose plane runs past its chunk     -> REFUSED (structural checks on EVERY entry)
//   T6b extension 130 at an offset that is not 64-aligned -> REFUSED
//   T7  a KNOWN id (class) with a wrong dtype             -> REFUSED (the dtype / unknown check stays for known ids)
//
// The API this needs beyond today's (proposed; bond002 may name it otherwise and adapt the test):
//   uint32_t ara::spr::frame::conservative_class(uint32_t raw);   // P6: SprClass value -> the value to act on
// declared WEAK below so this file links today and reports the missing API as a failure. Define it out of line
// (spr_frame.cc), not inline in the header, or drop the weak declaration here.
// The header's SprLayerDesc.dtype carries the same u16 as the chunk entry (channels - 1 in the high byte); if
// SprLayerDesc gains a `channels` field (P3), set it here too.

#include "impl/spr_frame.hh"
#include "impl/spr_wire.hh"

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace ara::spr::frame {
uint32_t conservative_class(uint32_t raw) __attribute__((weak));
}

using namespace ara::spr;

namespace {

int failures = 0;
#define EXPECT(c, ...)                                       \
    do {                                                     \
        if (!(c)) {                                          \
            std::printf("FAIL %s:%d: ", __FILE__, __LINE__); \
            std::printf(__VA_ARGS__);                        \
            std::printf("\n");                               \
            ++failures;                                      \
        }                                                    \
    } while (0)

constexpr uint32_t W = 200, H = 200, CELLS = W * H;
constexpr uint64_t SEQ = 7, STAMP = 1'000'000'000ull;
constexpr uint32_t OTHER_OBSTACLE = 13, FLOOR = 1;

struct LayerSpec {
    uint32_t id;
    uint32_t dtype_code;      // SprDtype in the low byte, channels - 1 in the high byte (P3)
    int32_t  unknown;
    uint8_t  fill;            // byte value written into the whole plane
    int      part = 0;        // which chunk (0 = the contract chunk, 1 = the aux chunk, P5)
    int      bad = 0;         // 1: plane runs past the chunk, 2: offset not 64-aligned
};

uint32_t bytes_of(uint32_t code) {
    const uint32_t ch = (code >> 8) + 1, base = code & 0xff;
    const uint32_t sz = base == 1 || base == 2 ? 1 : base == 3 || base == 4 || base == 5 ? 2 : 0;   // U8 I8 | I16 U16 F16
    return CELLS * ch * sz;
}

struct Frame {
    frame::Header h = system_spr_SprFrameHeader_init_zero;
    std::vector<std::vector<uint8_t>> chunks;
    std::vector<frame::Part> parts;
};

// The required core layers (observed 0 = seen now, class FLOOR, step 0) + `extra`.
Frame build(uint32_t version, const std::vector<LayerSpec>& extra, uint8_t class_fill = FLOOR) {
    std::vector<LayerSpec> L = {{1, 1, 255, 0}, {2, 1, 0, class_fill}, {9, 2, -128, 0}};
    L.insert(L.end(), extra.begin(), extra.end());
    Frame f;
    auto& h = f.h;
    h.version = version;
    h.seq = SEQ;
    h.stamp_ns = STAMP;
    h.source = system_spr_SprSource_SprSource_SIM_TRUTH;
    h.profile = system_spr_SprProfile_SprProfile_ROAD;
    h.has_grid = true;
    h.grid.resolution_m = 0.40f;
    h.grid.width = W;
    h.grid.height = H;
    h.grid.origin_x_m = -0.5f * W * 0.40f + 0.20f;
    h.grid.origin_y_m = -0.5f * H * 0.40f + 0.20f;
    uint32_t chunk_total = 0;
    for (int part = 0; part < 2; ++part) {
        std::vector<const LayerSpec*> mine;
        for (const auto& s : L)
            if (s.part == part) mine.push_back(&s);
        if (mine.empty()) continue;
        std::vector<uint32_t> off;
        uint32_t o = wire::table_bytes(static_cast<uint32_t>(mine.size()));
        for (const auto* s : mine) {
            off.push_back(s->bad == 2 ? o + 8 : o);
            o = wire::align_up(o + bytes_of(s->dtype_code) + (s->bad == 2 ? 8 : 0));
        }
        const uint32_t total = o;
        std::vector<uint8_t> buf(total + 64, 0);       // + slack so a bad entry never reads outside the vector
        auto* ch = reinterpret_cast<wire::SprChunkHeader*>(buf.data());
        ch->magic = wire::kMagic;
        ch->version = version;
        ch->seq = SEQ;
        ch->stamp_ns = STAMP;
        ch->profile = 2;
        ch->width = W;
        ch->height = H;
        ch->resolution_m = h.grid.resolution_m;
        ch->origin_x_m = h.grid.origin_x_m;
        ch->origin_y_m = h.grid.origin_y_m;
        ch->n_layers = static_cast<uint32_t>(mine.size());
        ch->total_bytes = total;
        auto* tab = reinterpret_cast<wire::SprChunkLayer*>(ch + 1);
        for (size_t j = 0; j < mine.size(); ++j) {
            const auto* s = mine[j];
            uint32_t sz = bytes_of(s->dtype_code);
            if (s->bad == 1) sz = total;                  // runs past the chunk's end
            tab[j] = {static_cast<uint16_t>(s->id), static_cast<uint16_t>(s->dtype_code), s->unknown, off[j], sz};
            if (s->bad == 0) std::memset(buf.data() + off[j], s->fill, sz);
            auto& d = h.layers[h.layers_count++];
            d.layer = static_cast<system_spr_SprLayer>(s->id);
            d.dtype = static_cast<system_spr_SprDtype>(s->dtype_code);
            d.scale = 1.0f;
            d.offset = 0.0f;
            d.unknown = s->unknown;
            d.offset_bytes = off[j];
            d.size_bytes = sz;
        }
        chunk_total += total;
        f.chunks.push_back(std::move(buf));
    }
    h.chunk_bytes = chunk_total;
    for (auto& c : f.chunks) {
        frame::Part p;
        p.c.data = c.data();
        p.c.size = static_cast<uint32_t>(c.size());
        p.n_layers = reinterpret_cast<const wire::SprChunkHeader*>(c.data())->n_layers;
        f.parts.push_back(p);
    }
    return f;
}

// "" = accepted; else the refusal.
std::string verdict(Frame& f, frame::View* v = nullptr) {
    frame::View tmp;
    return frame::check_frame(f.h, f.parts, v ? v : &tmp);
}

bool own_layers_identical(const frame::View& v, uint8_t class_fill = FLOOR) {
    if (!v.has(1) || !v.has(2) || !v.has(9)) return false;
    for (uint32_t i = 0; i < CELLS; i += 997)
        if (v.at(1, i) != 0 || v.at(2, i) != class_fill || v.at(9, i) != 0) return false;
    return true;
}

}  // namespace

int main() {
    const uint32_t V00 = 0, V01 = (0u << 16) | 1u, V10 = 1u << 16;
    {
        auto f = build(V00, {});
        frame::View v;
        const auto e = verdict(f, &v);
        EXPECT(e.empty(), "T0 version 0.0 refused: %s", e.c_str());
        EXPECT(e.empty() && own_layers_identical(v), "T0 own layers not read back");
    }
    {
        auto f = build(V01, {});
        const auto e = verdict(f);
        EXPECT(e.empty(), "T1 minor 1 refused (P1): %s", e.c_str());
    }
    {
        auto f = build(V10, {});
        EXPECT(!verdict(f).empty(), "T1b major 1 accepted (P1: a major is a new contract)");
    }
    {
        auto f = build(V01, {{20, 1, 255, 3}});   // 14-16: the terrain memory layers; 20 still unassigned
        frame::View v;
        const auto e = verdict(f, &v);
        EXPECT(e.empty(), "T2 unknown core id 20 refused (P2): %s", e.c_str());
        EXPECT(e.empty() && own_layers_identical(v), "T2 own layers changed by an unknown core layer");
    }
    {
        auto f = build(V01, {{130, (2u << 8) | 1u, 0, 5}});
        frame::View v;
        const auto e = verdict(f, &v);
        EXPECT(e.empty(), "T3 extension 130 x 3 channels refused (P2/P3): %s", e.c_str());
        EXPECT(e.empty() && own_layers_identical(v), "T3 own layers changed by an extension");
    }
    {
        auto f = build(V01, {{200, (15u << 8) | 5u, 0, 0, /*part=*/1}});
        frame::View v;
        const auto e = verdict(f, &v);
        EXPECT(f.parts.size() == 2, "T4 builder: expected two parts");
        EXPECT(e.empty(), "T4 feature 200 (F16 x 16) in an aux part refused (P5): %s", e.c_str());
        EXPECT(e.empty() && own_layers_identical(v), "T4 own layers changed by an aux feature layer");
    }
    {
        auto f = build(V01, {}, /*class_fill=*/14);
        const auto e = verdict(f);
        EXPECT(e.empty(), "T5 class value 14 refused: %s", e.c_str());
        if (!&frame::conservative_class) {
            EXPECT(false, "T5 P6 API absent: ara::spr::frame::conservative_class(uint32_t)");
        } else {
            EXPECT(frame::conservative_class(14) == OTHER_OBSTACLE, "T5 class 14 not read as OTHER_OBSTACLE (P6)");
            EXPECT(frame::conservative_class(255) == OTHER_OBSTACLE, "T5 class 255 not read as OTHER_OBSTACLE (P6)");
            EXPECT(frame::conservative_class(FLOOR) == FLOOR, "T5 a known class (FLOOR) changed by P6");
            EXPECT(frame::conservative_class(0) == 0, "T5 UNKNOWN (0) changed by P6");
        }
    }
    {
        auto f = build(V01, {{130, 1, 0, 0, 0, /*bad=*/1}});
        EXPECT(!verdict(f).empty(), "T6 extension plane past its chunk accepted (structural check on every entry)");
    }
    {
        auto f = build(V01, {{130, 1, 0, 0, 0, /*bad=*/2}});
        EXPECT(!verdict(f).empty(), "T6b extension at a non-64-aligned offset accepted");
    }
    {
        auto f = build(V00, {});
        f.h.layers[1].dtype = static_cast<system_spr_SprDtype>(3);     // class as I16: the spec says U8
        reinterpret_cast<wire::SprChunkLayer*>(reinterpret_cast<wire::SprChunkHeader*>(f.chunks[0].data()) + 1)[1].dtype = 3;
        EXPECT(!verdict(f).empty(), "T7 a known layer with the wrong dtype accepted");
    }
    std::printf("%s: %d failure(s)\n", failures ? "FAIL" : "PASS", failures);
    return failures ? 1 : 0;
}
