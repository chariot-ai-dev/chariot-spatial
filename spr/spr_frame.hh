// spr_frame.hh — the reusable side of an SPR frame (HAND-OWNED).
//
// Target //spr:spr_frame (a downstream workspace: @chariot_spatial//spr:spr_frame).
// Anything that READS SPR frames links this, not the consumer node:
//
//   View    — a frame's planes, found through the header + its chunk(s), with
//             every structural check (chunk tables == header, sizes, alignment)
//   check() — the contract (SPR.md §8, the parts carried so far) on a View
//   Pairer  — matches the TIPC header to its RDS chunk(s) by seq, counts gaps,
//             unpaired halves and stamp regressions, ages out stale halves,
//             checks every frame, and follows the producer's clock: one wrong
//             frame neither locks the stream nor starts a new one
//
// The wire layout itself is spr_wire.hh.

#pragma once

#include "spr/spr_cadence.hh"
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
// Returns "" or the first violation. on_header, make_view and check all ask it before they read a list.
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
             unpaired = 0, stamp_regress = 0, bad_chunks = 0,
             bad_headers = 0,        // refused on arrival: a count beyond its array, or no layers
             bad_frames = 0,         // complete, but refused by check_frame: not delivered
             stale = 0,              // complete, but published more than stale_ns ago, or ahead: not delivered
             stamp_jump = 0,         // more than 5 periods ahead of the last stamp, not confirmed yet: not delivered
             other_source = 0,       // another SprSource, not confirmed yet: not delivered
             not_taken = 0,          // delivered, and refused by the consumer
             resumed = 0, epochs = 0;   // confirmed: the clock went on after a gap; a new clock or source
    std::string last_error;

    // every packet or frame that came and was not taken; what never came is not in it
    uint64_t refused() const { return bad_headers + bad_chunks + bad_frames + stale + stamp_regress + stamp_jump + other_source + not_taken; }
};

// How a delivered frame follows the last one the consumer took.
enum class Step : uint8_t {
    NEXT,       // the same stream, at most 5 periods later
    RESUMED,    // the same stream and clock after a longer gap
    NEW_EPOCH,  // the first frame, another clock or another source: what was built from the old one no longer applies.
                //   Build the new beside it, and give the old up only when the frame is taken (terrain/spr_map.hh)
};

struct Delivery {
    const View& view;            // of the checked frame: valid during the call
    Step step;
};

// One Pairer serves one consumer. Every complete frame goes through check_frame, then its stamp is compared with the
// last one the consumer TOOK, on the stream's own clock (it may be simulated: never with now_ns). Same source and at
// most 5 periods later: delivered. At most 5 periods earlier, or equal: refused, the clock will pass it, unless it goes
// on from a frame that was not believed yet. Anything else, further ahead, further back or another source, is not
// believed until kConfirm frames in a row follow each other in that way; until then the old stream goes on. The
// confirming frame is delivered as RESUMED or NEW_EPOCH.
// So after one wrong frame the sound ones pass again:
//   - at once, when the wrong one was refused (broken, or its stamp more than 5 periods off, or another source);
//   - after at most 6, when its stamp could not be told from a sound one: the clock has to pass it.
// Three frames that agree with each other are believed even when they are wrong. A chair that must not be moved to
// another source or run this way needs an authorised source and an explicit epoch from outside.
class Pairer {
public:
    static constexpr uint32_t kConfirm = 3;  // frames in a row that make a gap, a clock or a source believable
    static constexpr size_t kMaxHeld = 64;   // halves held of each kind; the oldest is given up beyond it
    using Release = std::function<void(Part&)>;            // give a chunk back to its reader
    // true: the consumer took the frame. false: it did not, and the stream's last stamp and source stay as they were.
    using OnFrame = std::function<bool(const Header&, const std::vector<Part>&, const Delivery&)>;

    // pool_bytes: the size of the transport's allocation, for a transport that hands a chunk over without its size
    // (ara::rds: size 0). cadence: the producer's; std::invalid_argument when it is outside 0.01 to 1 s. Without a
    // pool such a chunk is refused: its own header is no proof of how long it is.
    Pairer(size_t n_streams, Release release, uint64_t stale_ns = 1000000000ull, uint32_t pool_bytes = 0,
           Cadence cadence = Cadence())
        : release_(std::move(release)), stale_ns_(stale_ns), pool_bytes_(pool_bytes), max_step_ns_(step_ns(cadence)),
          last_chunk_seq_(n_streams, 0) {}

    void on_header(const Header& h);
    // Takes ownership of the chunk (released after its frame, or when stale).
    // Returns false (and releases it) if it is not an SPR chunk, or is shorter than it says.
    bool on_chunk(size_t stream, const ChunkRef& c);
    // Hand every complete, sound, fresh frame that follows to `f` (in seq order), then release its parts;
    // age out what was published more than stale_ns ago. now_ns is on the clock of pub_ns.
    void pump(uint64_t now_ns, const OnFrame& f);
    // Release everything held and forget the last stamp, seq and source (shutdown, a new run). Keeps the counts.
    void clear();

    PairStats& stats() { return st_; }
    const PairStats& stats() const { return st_; }

private:
    // published too long ago, or ahead of now by as much: that is no publish time, and would never age
    bool old(uint64_t now_ns, uint64_t pub_ns) const {
        return (now_ns > pub_ns ? now_ns - pub_ns : pub_ns - now_ns) > stale_ns_;
    }
    bool follows(uint64_t stamp, uint64_t last) const { return stamp > last && stamp - last <= max_step_ns_; }
    static uint64_t step_ns(const Cadence& c);
    void take(const Header& h, const std::vector<Part>& parts, uint64_t now_ns, const OnFrame& f);
    void drop(uint64_t seq);

    Release release_;
    uint64_t stale_ns_;
    uint32_t pool_bytes_;
    uint64_t max_step_ns_;
    struct At { uint64_t stamp = 0; uint32_t source = 0; };
    bool started_ = false;
    At last_;                           // the last frame the consumer took
    At next_;                           // the last frame of a stream not confirmed yet, and how many were in a row
    uint32_t next_n_ = 0;
    std::vector<uint64_t> last_chunk_seq_;
    uint64_t last_hdr_seq_ = 0;
    std::map<uint64_t, Header> headers_;
    std::map<uint64_t, std::vector<Part>> parts_;
    PairStats st_;
};

}  // namespace ara::spr::frame
