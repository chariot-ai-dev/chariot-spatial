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
//   N   invalid grid      header and chunk AGREE on an infinite or NaN origin, or a zero, negative, NaN or
//                         infinite resolution                                 -> refused
//   T   the conversions   cell_center / cell_of on an invalid grid, a NaN point, an overflowing origin -> false
//   S   source mode       SIM_TRUTH / REPLAY / a value past the enum: the LIBRARY accepts the frame and passes
//                         the source on unchanged. That is not downstream admission: whether a consumer may act
//                         on such a frame is the motion policy's decision (CH-DES-001), not tested here.
//
// Open items (VT-02 is NOT complete for SPR; CH-VV-001):
//   INCOMPATIBLE ACCEPTED  an incompatible fixture exists and the library accepts it, because the schema has no
//                          field to carry the difference. Observed and printed, NOT asserted: accepting it is a
//                          gap, never a product invariant.
//     G1  frame semantics: origin numbers in ENU, not base_link (no frame id in the header)
//     G2  clock epoch: stamp_ns in simulation time, not CLOCK_REALTIME (no epoch in the header)
//   NOT EXERCISED          no fixture can express the condition yet.
//     G3  calibration identity (nothing in the schema to change)
// When the contract gains a field for one of these, add an explicit refusal case for it here. Nothing in this file
// fails by itself when the schema changes.
#include "spr/spr_frame.hh"
#include "spr/spr_grid.hh"
#include "spr/spr_wire.hh"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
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
constexpr uint32_t W = 160, H = 160;
constexpr float RES = 0.10f, OX = -7.95f, OY = -7.95f;
constexpr uint64_t SEQ = 41, STAMP = 1'798'000'000'000'000'000ull;   // CLOCK_REALTIME, late 2026
constexpr uint32_t L_OBSERVED = 1, L_CLASS = 2, L_STEP = 9;
constexpr uint8_t SEEN = 0, UNSEEN = 255, FLOOR = 1, PERSON = 9;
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
Frame build(uint32_t w = W, uint32_t hh = H) {
    const uint32_t CELLS = w * hh;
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
    h.grid.width = w;
    h.grid.height = hh;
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
    ch->width = w;
    ch->height = hh;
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
        d.scale = layers[j].id == L_STEP ? 0.01f : 1.0f;   // SPR.md: the step is in cm
        d.unknown = layers[j].unknown;
        d.offset_bytes = off[j];
        d.size_bytes = CELLS;
    }
    uint8_t* obs = f.chunk.data() + off[0];
    uint8_t* cls = f.chunk.data() + off[1];
    int8_t* step = reinterpret_cast<int8_t*>(f.chunk.data() + off[2]);
    for (uint32_t iy = 0; iy < hh; ++iy)
        for (uint32_t ix = 0; ix < w; ++ix) {
            const uint32_t i = iy * w + ix;
            const bool unseen = iy >= hh - 10;
            obs[i] = unseen ? UNSEEN : SEEN;
            cls[i] = unseen ? 0 : FLOOR;
            step[i] = unseen ? -128 : 0;
        }
    if (KIX < w && KIY < hh) cls[KIY * w + KIX] = PERSON;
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

// An open item: observed, printed, never asserted.
int incompatible_accepted = 0;
void observe(const char* id, const char* what, Frame f) {
    const auto e = verdict(f);
    if (e.empty()) ++incompatible_accepted;
    std::printf("%-3s %-52s -> %s\n", id, what,
                e.empty() ? "OPEN: incompatible frame ACCEPTED (the schema has no field for it)"
                          : ("refused: " + e + " (a check now covers it: make it a refusal case)").c_str());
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
        for (uint32_t i = 150 * W; i < W * H; ++i)
            unknown_ok += v.at(L_OBSERVED, i) == v.unknown[L_OBSERVED] && v.at(L_CLASS, i) == v.unknown[L_CLASS] &&
                          v.at(L_STEP, i) == v.unknown[L_STEP] && v.unknown[L_STEP] == -128;
        EXPECT(unknown_ok == 10 * W, "V5 %u of %u unseen cells read as unknown", unknown_ok, 10 * W);
        EXPECT(v.at(L_STEP, 0) == 0, "V5 a seen cell's step 0 must read 0, not unknown");
        std::printf("%-3s %-52s -> %u of %u unknown in every layer\n", "V5", "unseen rows stay unknown", unknown_ok,
                    10 * W);
    }
    // ---- D: dimensions
    {   // header, chunk and planes all consistently 159 wide: only the WC profile's dimension check can refuse it
        auto f = build(159, H);
        const auto e = verdict(f);
        EXPECT(e.find("wc grid is not 160x160") != std::string::npos, "D1 refused for another reason: %s", e.c_str());
        std::printf("%-3s %-52s -> %s\n", "D1", "WC grid 159 wide, self-consistent", e.empty() ? "ACCEPTED (wrong)" : ("refused: " + e).c_str());
    }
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
        std::printf("S   %-52s -> library accepts, source %d passed on; downstream admission not tested\n",
                    s == 9 ? "source past the enum (9)" : s == 1 ? "source SIM_TRUTH" : "source REPLAY", s);
    }
    // ---- N: an invalid grid that header and chunk agree on
    {
        const float inf = std::numeric_limits<float>::infinity(), nan = std::numeric_limits<float>::quiet_NaN();
        struct G { const char* id; const char* what; float ox, oy, res; };
        const G bad[] = {{"N1", "origin x +inf in header and chunk", inf, OY, RES},
                         {"N2", "origin x -inf in header and chunk", -inf, OY, RES},
                         {"N3", "origin y NaN in header and chunk", OX, nan, RES},
                         {"N4", "resolution 0 in header and chunk", OX, OY, 0.f},
                         {"N5", "resolution -0.10 in header and chunk", OX, OY, -RES},
                         {"N6", "resolution NaN in header and chunk", OX, OY, nan},
                         {"N7", "resolution +inf in header and chunk", OX, OY, inf}};
        for (const auto& b : bad) {
            auto f = build();
            f.h.grid.origin_x_m = chunk_of(f)->origin_x_m = b.ox;
            f.h.grid.origin_y_m = chunk_of(f)->origin_y_m = b.oy;
            f.h.grid.resolution_m = chunk_of(f)->resolution_m = b.res;
            refused(b.id, b.what, f);
            float x = 0, y = 0;
            uint32_t ix = 7, iy = 7;
            EXPECT(!grid::cell_center(f.h.grid, KIX, KIY, x, y) && x == 0 && y == 0, "%s cell_center accepted the grid", b.id);
            EXPECT(!grid::cell_of(f.h.grid, 0.f, 0.f, ix, iy) && ix == 7 && iy == 7, "%s cell_of accepted the grid", b.id);
        }
    }
    // ---- T: the conversions on their own
    {
        const int before = failures;
        auto g = build().h.grid;
        float x = 0, y = 0;
        uint32_t ix = 7, iy = 7;
        const float nan = std::numeric_limits<float>::quiet_NaN();
        EXPECT(!grid::cell_of(g, nan, 0.f, ix, iy) && ix == 7, "T1 cell_of placed a NaN point");
        EXPECT(!grid::cell_of(g, 1e30f, -1e30f, ix, iy) && ix == 7, "T2 cell_of placed a point 1e30 m away");
        auto big = g; big.origin_x_m = 3.4e38f; big.resolution_m = 1e37f;
        EXPECT(!grid::cell_center(big, W - 1, 0, x, y) && x == 0, "T3 cell_center returned an overflowed centre");
        auto empty = g; empty.width = 0;
        EXPECT(!grid::cell_center(empty, 0, 0, x, y) && !grid::cell_of(empty, OX, OY, ix, iy), "T4 an empty grid placed a cell");
        std::printf("%-3s %-52s -> %s\n", "T", "NaN point, far point, overflow, empty grid",
                    failures == before ? "refused, outputs untouched" : "FAILED (see the FAIL lines above)");
    }
    // ---- open items: observed, never asserted
    { auto f = build(); f.h.grid.origin_x_m = 412.7f; f.h.grid.origin_y_m = -88.3f; chunk_of(f)->origin_x_m = 412.7f; chunk_of(f)->origin_y_m = -88.3f; observe("G1", "origin in ENU metres, not base_link", f); }
    { auto f = build(); f.h.stamp_ns = 12'500'000'000ull; f.h.capture_wall_ns = 0; chunk_of(f)->stamp_ns = 12'500'000'000ull; observe("G2", "stamp in simulation time (12.5 s), not CLOCK_REALTIME", f); }
    std::printf("%-3s %-52s -> NOT EXERCISED: no field in the schema, no fixture\n", "G3", "calibration identity");

    std::printf("spr_vt02_test: %s for the covered cases. Open: %d incompatible fixture(s) accepted (G1, G2), "
                "1 not exercised (G3). VT-02 for SPR is not complete (CH-VV-001).\n",
                failures ? "FAIL" : "PASS", incompatible_accepted);
    if (failures) std::printf("spr_vt02_test: %d FAIL\n", failures);
    return failures ? 1 : 0;
}
