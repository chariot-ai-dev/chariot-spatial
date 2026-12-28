// spr_vt02_test — VT-02 (CH-VV-001) for the SPR consumer: a pinned producer fixture (a WC frame built here,
// byte for byte, from the schema in chariot-contracts) against the consuming library (//spr:spr_frame,
// //spr:spr_grid). One condition changes per case. Each case states what the consumer decides.
//
//   V   the valid frame: accepted; a known cell read back through the transform, both ways, off the origin;
//       unseen cells stay unknown in every layer the consumer reads
//   D   dimensions        header or chunk width/height                       -> refused
//   U   units             header resolution in cm; chunk resolution != header -> refused
//   F   frame             chunk origin != header origin                       -> refused
//   C   clock / identity  chunk stamp != header stamp; chunk seq != header seq -> refused
//   P   profile           unset; WC profile with the road grid                -> refused
//   K   unknown rule      a value on an unseen cell                           -> refused
//   S   source mode       SIM_TRUTH / REPLAY / a value past the enum          -> accepted, source passed on unchanged
//                         (the consuming decision belongs to the motion policy, CH-DES-001; recorded, not refused)
//
// GAP cases: the schema carries no field for the condition, so the consumer CANNOT tell the incompatible frame
// from a valid one. Each GAP asserts that the frame is accepted, and prints GAP. When the schema gains the
// field, the GAP case fails, and it becomes a refusal case.
//   G1  frame semantics   a grid whose origin numbers are ENU, not base_link (no frame id in the header)
//   G2  clock epoch       stamp_ns in simulation time instead of CLOCK_REALTIME (no epoch in the header)
//   G3  calibration       a frame made with another camera calibration (no calibration identity)
#include "spr/spr_frame.hh"
#include "spr/spr_grid.hh"
#include "spr/spr_wire.hh"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

using namespace ara::spr;

namespace {

int failures = 0, gaps = 0;
#define EXPECT(c, ...)                                       \
    do {                                                     \
        if (!(c)) {                                          \
            std::printf("FAIL %s:%d: ", __FILE__, __LINE__); \
            std::printf(__VA_ARGS__);                        \
            std::printf("\n");                               \
            ++failures;                                      \
        }                                                    \
    } while (0)

// The WC profile (SPR.md): 160 x 160 at 0.10 m, centred on base_link.
constexpr uint32_t W = 160, H = 160, CELLS = W * H;
constexpr float RES = 0.10f, OX = -7.95f, OY = -7.95f;
constexpr uint64_t SEQ = 41, STAMP = 1'798'000'000'000'000'000ull;   // CLOCK_REALTIME, late 2026
constexpr uint32_t L_OBSERVED = 1, L_CLASS = 2, L_STEP = 9;
constexpr uint8_t SEEN = 0, UNSEEN = 255, FLOOR = 1, PERSON = 5;
// The known cell, off the origin: base_link (2.35 m ahead, 1.15 m right) = cell (103, 68).
constexpr float KX = 2.35f, KY = -1.15f;
constexpr uint32_t KIX = 103, KIY = 68;

struct Frame {
    frame::Header h = system_spr_SprFrameHeader_init_zero;
    std::vector<uint8_t> chunk;
    std::vector<frame::Part> parts;
};

// The producer fixture: observed, class, step. Rows iy >= 150 are unseen (every layer at its unknown); the known
// cell is a PERSON; the rest is seen floor.
Frame build() {
    Frame f;
    auto& h = f.h;
    h.version = wire::kVersion;
    h.seq = SEQ;
    h.stamp_ns = STAMP;
    h.capture_wall_ns = STAMP;
    h.source = system_spr_SprSource_SprSource_PERCEPTION;
    h.profile = system_spr_SprProfile_SprProfile_WC;
    h.has_grid = true;
    h.grid.resolution_m = RES;
    h.grid.width = W;
    h.grid.height = H;
    h.grid.origin_x_m = OX;
    h.grid.origin_y_m = OY;
    struct L { uint32_t id, dtype; int32_t unknown; };
    const L layers[] = {{L_OBSERVED, 1, 255}, {L_CLASS, 1, 0}, {L_STEP, 2, -128}};
    uint32_t off[3], o = wire::table_bytes(3);
    for (int j = 0; j < 3; ++j) { off[j] = o; o = wire::align_up(o + CELLS); }
    f.chunk.assign(o, 0);
    auto* ch = reinterpret_cast<wire::SprChunkHeader*>(f.chunk.data());
    ch->magic = wire::kMagic;
    ch->version = h.version;
    ch->seq = SEQ;
    ch->stamp_ns = STAMP;
    ch->profile = (uint32_t)h.profile;
    ch->width = W;
    ch->height = H;
    ch->resolution_m = RES;
    ch->origin_x_m = OX;
    ch->origin_y_m = OY;
    ch->n_layers = 3;
    ch->total_bytes = o;
    auto* tab = reinterpret_cast<wire::SprChunkLayer*>(ch + 1);
    for (int j = 0; j < 3; ++j) {
        tab[j] = {static_cast<uint16_t>(layers[j].id), static_cast<uint16_t>(layers[j].dtype), layers[j].unknown,
                  off[j], CELLS};
        auto& d = h.layers[h.layers_count++];
        d.layer = static_cast<system_spr_SprLayer>(layers[j].id);
        d.dtype = static_cast<system_spr_SprDtype>(layers[j].dtype);
        d.scale = 1.0f;
        d.unknown = layers[j].unknown;
        d.offset_bytes = off[j];
        d.size_bytes = CELLS;
    }
    uint8_t* obs = f.chunk.data() + off[0];
    uint8_t* cls = f.chunk.data() + off[1];
    int8_t* step = reinterpret_cast<int8_t*>(f.chunk.data() + off[2]);
    for (uint32_t iy = 0; iy < H; ++iy)
        for (uint32_t ix = 0; ix < W; ++ix) {
            const uint32_t i = iy * W + ix;
            const bool unseen = iy >= 150;
            obs[i] = unseen ? UNSEEN : SEEN;
            cls[i] = unseen ? 0 : FLOOR;
            step[i] = unseen ? -128 : 0;
        }
    cls[KIY * W + KIX] = PERSON;
    h.chunk_bytes = o;
    frame::Part p;
    p.c.data = f.chunk.data();
    p.c.size = static_cast<uint32_t>(f.chunk.size());
    p.n_layers = 3;
    f.parts.push_back(p);
    return f;
}

wire::SprChunkHeader* chunk_of(Frame& f) { return reinterpret_cast<wire::SprChunkHeader*>(f.chunk.data()); }

std::string verdict(Frame& f, frame::View* v = nullptr) {
    frame::View tmp;
    return frame::check_frame(f.h, f.parts, v ? v : &tmp);
}

void refused(const char* id, const char* what, Frame f) {
    const auto e = verdict(f);
    EXPECT(!e.empty(), "%s %s: ACCEPTED, must be refused", id, what);
    std::printf("%-3s %-52s -> %s\n", id, what, e.empty() ? "ACCEPTED (wrong)" : ("refused: " + e).c_str());
}

void gap(const char* id, const char* what, Frame f) {
    const auto e = verdict(f);
    EXPECT(e.empty(), "%s %s: the schema carries no field for this, yet it was refused (%s): turn it into a "
                      "refusal case", id, what, e.c_str());
    std::printf("%-3s %-52s -> GAP: accepted, the schema cannot carry the difference\n", id, what);
    ++gaps;
}

}  // namespace

int main() {
    // ---- V: the valid frame
    {
        auto f = build();
        frame::View v;
        const auto e = verdict(f, &v);
        EXPECT(e.empty(), "V0 valid frame refused: %s", e.c_str());
        std::printf("%-3s %-52s -> %s\n", "V0", "valid WC frame", e.empty() ? "accepted" : e.c_str());
        // base_link -> cell
        uint32_t ix = 0, iy = 0;
        EXPECT(grid::cell_of(f.h.grid, KX, KY, ix, iy) && ix == KIX && iy == KIY,
               "V1 (%.2f, %.2f) -> cell (%u, %u), expected (%u, %u)", KX, KY, ix, iy, KIX, KIY);
        EXPECT(v.at(L_CLASS, grid::index(f.h.grid, ix, iy)) == PERSON, "V1 the known cell does not read PERSON");
        // cell -> base_link, within a thousandth of a cell
        float x = 0, y = 0;
        EXPECT(grid::cell_center(f.h.grid, KIX, KIY, x, y) && std::fabs(x - KX) < 1e-4f && std::fabs(y - KY) < 1e-4f,
               "V2 cell (%u, %u) -> (%.5f, %.5f), expected (%.2f, %.2f)", KIX, KIY, x, y, KX, KY);
        // a point a third of a cell off a centre stays in that cell; the grid's edge is outside
        EXPECT(grid::cell_of(f.h.grid, KX + 0.033f, KY - 0.033f, ix, iy) && ix == KIX && iy == KIY,
               "V3 a point inside the known cell moved to (%u, %u)", ix, iy);
        EXPECT(!grid::cell_of(f.h.grid, OX + W * RES, 0.f, ix, iy), "V4 a point past the grid was placed");
        std::printf("%-3s %-52s -> (%u, %u) and back to (%.3f, %.3f)\n", "V1", "known cell (2.35, -1.15) m", KIX,
                    KIY, x, y);
        // unknown stays unknown in the consuming library
        uint32_t unknown_ok = 0;
        for (uint32_t i = 150 * W; i < CELLS; ++i)
            unknown_ok += v.at(L_OBSERVED, i) == v.unknown[L_OBSERVED] && v.at(L_CLASS, i) == v.unknown[L_CLASS] &&
                          v.at(L_STEP, i) == v.unknown[L_STEP] && v.unknown[L_STEP] == -128;
        EXPECT(unknown_ok == 10 * W, "V5 %u of %u unseen cells read as unknown", unknown_ok, 10 * W);
        EXPECT(v.at(L_STEP, 0) == 0, "V5 a seen cell's step 0 must read 0, not unknown");
        std::printf("%-3s %-52s -> %u of %u unknown in every layer\n", "V5", "unseen rows stay unknown", unknown_ok,
                    10 * W);
    }
    // ---- D: dimensions
    { auto f = build(); f.h.grid.width = 159; chunk_of(f)->width = 159; refused("D1", "WC grid 159 wide (header and chunk)", f); }
    { auto f = build(); chunk_of(f)->height = 159; refused("D2", "chunk height != header height", f); }
    // ---- U: units
    { auto f = build(); f.h.grid.resolution_m = 10.0f; chunk_of(f)->resolution_m = 10.0f; refused("U1", "resolution 10 (cm written as m)", f); }
    { auto f = build(); chunk_of(f)->resolution_m = 0.40f; refused("U2", "chunk resolution 0.40 != header 0.10", f); }
    // ---- F: frame
    { auto f = build(); chunk_of(f)->origin_x_m = OX + RES; refused("F1", "chunk origin x one cell off the header", f); }
    { auto f = build(); chunk_of(f)->origin_y_m = -OY; refused("F2", "chunk origin y mirrored (y right, not left)", f); }
    // ---- C: clock and identity
    { auto f = build(); chunk_of(f)->stamp_ns = STAMP + 1; refused("C1", "chunk stamp 1 ns after the header's", f); }
    { auto f = build(); chunk_of(f)->seq = SEQ + 1; refused("C2", "chunk seq != header seq (another frame)", f); }
    { auto f = build(); chunk_of(f)->magic = 0; refused("C3", "chunk is not an SPR chunk (magic)", f); }
    { auto f = build(); f.h.version = 1u << 16; chunk_of(f)->version = 1u << 16; refused("C4", "major version 1", f); }
    // ---- P: profile
    { auto f = build(); f.h.profile = system_spr_SprProfile_SprProfile_PROFILE_UNSET; chunk_of(f)->profile = 0; refused("P1", "profile unset", f); }
    { auto f = build(); f.h.profile = system_spr_SprProfile_SprProfile_ROAD; chunk_of(f)->profile = 2; refused("P2", "ROAD profile on the WC grid", f); }
    // ---- K: the unknown rule
    {
        auto f = build();
        auto* tab = reinterpret_cast<wire::SprChunkLayer*>(chunk_of(f) + 1);
        f.chunk[tab[1].offset_bytes + 155 * W + 3] = FLOOR;   // a class on an unseen cell
        refused("K1", "class FLOOR on an unseen cell", f);
    }
    // ---- S: source mode, the consuming decision: accepted and passed on, never relabelled
    for (int s : {(int)system_spr_SprSource_SprSource_SIM_TRUTH, (int)system_spr_SprSource_SprSource_REPLAY, 9}) {
        auto f = build();
        f.h.source = static_cast<system_spr_SprSource>(s);
        const auto e = verdict(f);
        EXPECT(e.empty() && f.h.source == s, "S source %d: %s", s, e.c_str());
        std::printf("S   %-52s -> accepted, source %d passed on (motion policy decides)\n",
                    s == 9 ? "source past the enum (9)" : s == 1 ? "source SIM_TRUTH" : "source REPLAY", s);
    }
    // ---- GAP: conditions the schema cannot carry
    { auto f = build(); f.h.grid.origin_x_m = 412.7f; f.h.grid.origin_y_m = -88.3f; chunk_of(f)->origin_x_m = 412.7f; chunk_of(f)->origin_y_m = -88.3f; gap("G1", "origin in ENU metres, not base_link", f); }
    { auto f = build(); f.h.stamp_ns = 12'500'000'000ull; f.h.capture_wall_ns = 0; chunk_of(f)->stamp_ns = 12'500'000'000ull; gap("G2", "stamp in simulation time (12.5 s), not CLOCK_REALTIME", f); }
    { auto f = build(); gap("G3", "made with another camera calibration", f); }

    std::printf(failures ? "spr_vt02_test: %d FAIL, %d GAP\n" : "spr_vt02_test: PASS, %d GAP (see the record)\n",
                failures ? failures : gaps, gaps);
    return failures ? 1 : 0;
}
