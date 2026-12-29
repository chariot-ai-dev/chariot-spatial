// spr_frame_test — the reader's compatibility rules (SPR-EXTENSIONS v0.2, the consumer half: P1, P2, P6) on
// hand-built frames (HAND-OWNED).   bazel test //src/impl:spr_frame_test

#include "spr/spr_frame.hh"

#include <cstdio>
#include <memory>
#include <string>
#include <vector>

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

// a layer to put in a test frame
struct L {
    uint32_t id;
    uint32_t dtype;            // the low byte (1 u8, 2 i8, 3 i16, 4 u16, 5 f16)
    uint32_t channels = 1;
    int32_t unknown = 0;
    int fill = 0;              // the value of every cell (every channel)
};

// a wc frame (160 x 160) carrying `layers`, header version `hv`, chunk version `cv`
struct Frame {
    std::unique_ptr<system_spr_SprFrameHeader> h = std::make_unique<system_spr_SprFrameHeader>();
    std::vector<uint8_t> buf;
    std::vector<frame::Part> parts() {
        frame::Part p;
        p.c.data = buf.data();
        p.c.size = static_cast<uint32_t>(buf.size());
        return {p};
    }
};

static uint32_t dsize(uint32_t d) { return d == 3 || d == 4 || d == 5 ? 2 : 1; }

static Frame build(const std::vector<L>& layers, uint32_t hv = wire::kVersion, uint32_t cv = wire::kVersion) {
    Frame f;
    *f.h = system_spr_SprFrameHeader_init_zero;
    const uint32_t W = 160, H = 160, cells = W * H;
    uint32_t off = wire::table_bytes(static_cast<uint32_t>(layers.size()));
    std::vector<wire::SprChunkLayer> tab;
    for (const auto& l : layers) {
        const uint32_t plane = l.channels == 1 ? cells * dsize(l.dtype) : wire::align_up(cells * dsize(l.dtype));
        const uint32_t size = plane * l.channels;
        tab.push_back({static_cast<uint16_t>(l.id), static_cast<uint16_t>((l.dtype & 0xff) | ((l.channels - 1) << 8)),
                       l.unknown, off, size});
        off = wire::align_up(off + size);
    }
    f.buf.assign(off, 0);
    auto* ch = reinterpret_cast<wire::SprChunkHeader*>(f.buf.data());
    *ch = wire::SprChunkHeader{wire::kMagic, cv, 7, 1000, 0, (uint32_t)system_spr_SprProfile_SprProfile_WC, W, H,
                               0.10f, -8.0f, -8.0f, static_cast<uint32_t>(layers.size()), off};
    std::memcpy(ch + 1, tab.data(), tab.size() * sizeof(wire::SprChunkLayer));
    for (size_t i = 0; i < layers.size(); ++i) {
        uint8_t* p = f.buf.data() + tab[i].offset_bytes;
        for (uint32_t k = 0; k < tab[i].size_bytes / dsize(layers[i].dtype); ++k) {
            if (dsize(layers[i].dtype) == 1) p[k] = static_cast<uint8_t>(layers[i].fill);
            else { int16_t v = static_cast<int16_t>(layers[i].fill); std::memcpy(p + 2 * k, &v, 2); }
        }
    }
    auto& h = *f.h;
    h.version = hv;
    h.seq = 7;
    h.stamp_ns = 1000;
    h.profile = system_spr_SprProfile_SprProfile_WC;
    h.has_grid = true;
    h.grid.width = W;
    h.grid.height = H;
    h.grid.resolution_m = 0.10f;
    h.grid.origin_x_m = -8.0f;
    h.grid.origin_y_m = -8.0f;
    h.chunk_bytes = off;
    for (size_t i = 0; i < layers.size(); ++i) {
        auto& d = h.layers[h.layers_count++];
        d.layer = static_cast<system_spr_SprLayer>(layers[i].id);
        d.dtype = static_cast<system_spr_SprDtype>(layers[i].dtype & 0xff);
        d.unknown = layers[i].unknown;
        if (const auto* def = wire::layer_def(layers[i].id)) { d.scale = def->scale; d.offset = def->offset; }
        else d.scale = 1.0f;
        d.offset_bytes = tab[i].offset_bytes;
        d.size_bytes = tab[i].size_bytes;
        // d.channels: P2
    }
    return f;
}

// today's minimum: observed (all seen), class (floor), class_conf, step (0)
static std::vector<L> base() { return {{1, 1, 1, 255, 0}, {2, 1, 1, 0, 1}, {3, 1, 1, 0, 255}, {9, 2, 1, -128, 0}}; }

int main() {
    // ---- P1: version = major << 16 | minor; any minor of our major
    {
        auto f = build(base());
        frame::View v;
        EXPECT(frame::check_frame(*f.h, f.parts(), &v).empty(), "0.0 accepted: %s", frame::check_frame(*f.h, f.parts()).c_str());
    }
    {
        auto f = build(base(), (0u << 16) | 1u, (0u << 16) | 1u);
        const auto e = frame::check_frame(*f.h, f.parts());
        EXPECT(e.empty(), "minor 1 (header + chunk) accepted: %s", e.c_str());
    }
    {
        auto f = build(base(), 1u << 16, wire::kVersion);
        EXPECT(!frame::check_frame(*f.h, f.parts()).empty(), "header major 1 refused");
        auto g = build(base(), wire::kVersion, 1u << 16);
        EXPECT(!frame::check_frame(*g.h, g.parts()).empty(), "chunk major 1 refused");
    }
    // ---- P6: unknown class values read conservatively; an unknown mover class accepted as a moving obstacle
    EXPECT(frame::conservative_class(14) == 13 && frame::conservative_class(200) == 13, "unknown class -> OTHER_OBSTACLE");
    EXPECT(frame::conservative_class(1) == 1 && frame::conservative_class(0) == 0, "known classes unchanged");
    {
        auto f = build(base(), (0u << 16) | 1u, (0u << 16) | 1u);
        auto& m = f.h->movers[f.h->movers_count++];
        m = system_spr_SprMover_init_zero;
        m.id = 1; m.half_x = m.half_y = m.half_z = 1.0f;
        m.cls = static_cast<system_spr_SprClass>(14);            // a later minor's class
        f.h->n_movers = 1;
        EXPECT(frame::check_frame(*f.h, f.parts()).empty(), "a mover of an unknown class accepted (moving obstacle)");
        m.cls = system_spr_SprClass_SprClass_FLOOR;              // a KNOWN class that does not move
        EXPECT(!frame::check_frame(*f.h, f.parts()).empty(), "a FLOOR mover refused");
    }
    // ---- P9: the header budget (static nanopb max vs the pg cap): reported; the build itself asserts it
    std::printf("SprFrameHeader nanopb max %d B, SprMoverSet %d B, pg cap %zu B (%.0f %% / %.0f %%)\n",
                system_spr_SprFrameHeader_size, system_spr_SprMoverSet_size, wire::kPgCap,
                100.0 * system_spr_SprFrameHeader_size / wire::kPgCap, 100.0 * system_spr_SprMoverSet_size / wire::kPgCap);
    std::printf("%s (%d failures)\n", fails ? "FAILED" : "PASSED", fails);
    return fails ? 1 : 0;
}
