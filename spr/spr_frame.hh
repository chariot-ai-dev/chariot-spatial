// spr_frame.hh — the reusable side of an SPR frame (HAND-OWNED).
//
// Target //spr:spr_frame (a downstream workspace: @chariot_spatial//spr:spr_frame).
// Anything that READS SPR frames links this, not the consumer node:
//
//   View    — a frame's planes, found through the header + its chunk(s), with
//             every structural check (chunk tables == header, sizes, alignment)
//   check() — the contract (SPR.md §8, the parts carried so far) on a View
//   Pairer  — matches the TIPC header to its RDS chunk(s) by seq, counts gaps,
//             unpaired halves and stamp regressions, ages out stale halves
//
// The wire layout itself is spr_wire.hh.

#pragma once

#include "spr/spr_wire.hh"
#include "spr/spr_grid.hh"
#include "system/spr/spr.pb.h"

#include <cstdint>
#include <cstring>
#include <functional>
#include <map>
#include <string>
#include <vector>

namespace ara::spr::frame {

using Header = system_spr_SprFrameHeader;

// A chunk as the transport handed it over: its bytes and an opaque handle the transport needs to take it back.
// The library never touches the transport. A node maps its transport's chunk to this and back: for ara::rds,
// {c.data, c.size, c.handle}, and the Release callback rebuilds the ara::rds::Chunk from it. Keeping the
// transport out keeps this library pure (no RDS, no iceoryx in its build or its tests).
struct ChunkRef {
    void*    data = nullptr;
    uint32_t size = 0;           // bytes that may be read at data
    void*    handle = nullptr;   // the transport's, opaque here
    bool     valid() const { return data != nullptr; }
};

// One chunk of a frame, still held from its reader.
struct Part {
    ChunkRef c;
    size_t   stream = 0;     // which reader it came from (the caller's index)
    uint32_t n_layers = 0;
};

// The planes of one frame, by SprLayer id (SPR-EXTENSIONS P2: ids 0..255; a reader uses the ids it knows and
// ignores the rest). A multi-channel layer (P3) is `channels` planes of cells, each 64-byte aligned, channel-major.
struct View {
    uint32_t width = 0, height = 0;
    const uint8_t* plane[256] = {nullptr};
    uint32_t dtype[256] = {0};      // the base SprDtype (low byte)
    uint32_t channels[256] = {0};
    int32_t  unknown[256] = {0};

    uint32_t cells() const { return width * height; }
    bool has(uint32_t layer) const { return layer < 256 && plane[layer]; }
    // Channel 0 of a layer (every core layer is single-channel). An absent layer reads 0, a cell outside the grid the
    // layer's unknown value. A class is the raw value: read it through conservative_class().
    int32_t at(uint32_t layer, size_t i) const {
        if (!has(layer)) return 0;
        if (i >= cells()) return unknown[layer];
        const uint8_t* p = plane[layer];
        switch (dtype[layer]) {
            case 1: return p[i];
            case 2: return static_cast<int8_t>(p[i]);
            case 3: { int16_t v; std::memcpy(&v, p + 2 * i, 2); return v; }
            case 4: { uint16_t v; std::memcpy(&v, p + 2 * i, 2); return v; }
            default: return 0;
        }
    }
};

// SPR-EXTENSIONS P6: an enum value this reader does not know is read CONSERVATIVELY. A class value beyond the
// SprClass it was built with (a later minor's, e.g. TERRAIN = 14) is read as OTHER_OBSTACLE: an obstacle, never floor.
// A known value is returned as it is. (A mover of an unknown class is a moving obstacle: check() accepts it.)
constexpr uint32_t kMaxKnownClass = 13;   // SprClass OTHER_OBSTACLE: the last value of this build
uint32_t conservative_class(uint32_t raw);

// A grid side larger than this is refused (the largest profile has 200).
constexpr uint32_t kMaxSide = 4096;

// Every count of the header against the array it counts: a decoder bounds them, a header built in memory may not.
// Returns "" or the first violation. make_view and check ask it before they read a list.
std::string check_counts(const Header& h);

// Structural checks + the View. Returns "" or the first violation. Reads no byte beyond a part's ChunkRef::size.
std::string make_view(const Header& h, const std::vector<Part>& parts, View& out);

// The layers a frame must carry to be accepted (this slice: observed, class, step).
inline const std::vector<uint32_t>& default_required() {
    static const std::vector<uint32_t> r{1, 2, 9};
    return r;
}

// The contract on a made View: version, the profile's grid, the required
// layers, the unknown rule. Returns "" or the first violation.
std::string check(const Header& h, const View& v,
                  const std::vector<uint32_t>& required = default_required());

// make_view + check.
std::string check_frame(const Header& h, const std::vector<Part>& parts, View* out = nullptr);

// ---- pairing ----------------------------------------------------------------

struct PairStats {
    uint64_t headers = 0, chunks = 0, paired = 0, header_gaps = 0, chunk_gaps = 0,
             unpaired = 0, stamp_regress = 0, bad_chunks = 0;
    std::string last_error;
};

class Pairer {
public:
    using Release = std::function<void(Part&)>;            // give a chunk back to its reader
    using OnFrame = std::function<void(const Header&, const std::vector<Part>&)>;

    Pairer(size_t n_streams, Release release, uint64_t stale_ns = 1000000000ull)
        : release_(std::move(release)), stale_ns_(stale_ns), last_chunk_seq_(n_streams, 0) {}

    void on_header(const Header& h);
    // Takes ownership of the chunk (released after its frame, or when stale).
    // Returns false (and releases it) if it is not an SPR chunk.
    bool on_chunk(size_t stream, const ChunkRef& c);
    // Hand every complete frame to `f` (in seq order), then release its parts;
    // age out halves older than stale_ns.
    void pump(uint64_t now_ns, const OnFrame& f);
    // Release everything held (shutdown).
    void clear();

    PairStats& stats() { return st_; }

private:
    Release release_;
    uint64_t stale_ns_;
    std::vector<uint64_t> last_chunk_seq_;
    uint64_t last_hdr_seq_ = 0, last_stamp_ = 0;
    std::map<uint64_t, Header> headers_;
    std::map<uint64_t, std::vector<Part>> parts_;
    PairStats st_;
};

}  // namespace ara::spr::frame
