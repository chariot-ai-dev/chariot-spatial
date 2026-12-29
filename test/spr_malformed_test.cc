// spr_malformed_test — no header or chunk makes the reader abort or read beyond what it was given (HAND-OWNED). Named
// cases first, one broken thing each; then a seeded random mix. Run it with the address and undefined sanitizers and with
// -D_GLIBCXX_DEBUG: every chunk is its own allocation of the exact size (test/README.md).
#include "spr/spr_frame.hh"
#include "terrain/spr_terrain.hh"

#include <cstdio>
#include <cstdlib>
#include <functional>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <vector>

using namespace ara::spr;

namespace {

int fails = 0;
#define EXPECT(c, ...) do { if (!(c)) { ++fails; std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

constexpr uint32_t W = 160, CELLS = W * W;
const float NaN = std::numeric_limits<float>::quiet_NaN(), Inf = std::numeric_limits<float>::infinity();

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

// every layer of the catalogue that fits the header's 16; row 0 unseen, the rest seen floor
Frame build() {
    Frame f;
    auto& h = *f.h;
    h = system_spr_SprFrameHeader_init_zero;
    const uint32_t ids[] = {1, 2, 3, 4, 5, 6, 9, 14, 15, 16, 17, 18};
    const int fill[] = {0, 1, 200, 1, 0, 200, 0, 1, 3, 1, 3, 0};
    const uint32_t n = 12;
    uint32_t off = wire::table_bytes(n);
    wire::SprChunkLayer tab[n];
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
    std::memcpy(f.tab(), tab, sizeof tab);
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

void named() {
    { auto f = build(); const auto e = frame::check_frame(*f.h, f.parts()); EXPECT(e.empty(), "the sound frame: %s", e.c_str()); }
    struct Case { const char* what; std::function<void(Frame&)> f; const char* why = ""; };
    const Case cases[] = {
        {"layers_count 17", [](Frame& f) { f.h->layers_count = 17; }},
        {"movers_count 33", [](Frame& f) { f.h->movers_count = f.h->n_movers = 33; }},
        {"objects_count 33", [](Frame& f) { f.h->objects_count = f.h->n_objects = 33; }},
        {"boundaries_count 17", [](Frame& f) { f.h->boundaries_count = 17; }},
        {"class_probs_count 17", [](Frame& f) { f.h->objects[0].class_probs_count = 17; }},
        {"33 boundary numbers", [](Frame& f) { f.h->boundaries[0].line.xy_cm_count = 33; }},
        {"half a vertex", [](Frame& f) { f.h->boundaries[0].line.xy_cm_count = 3; }},
        {"no layers", [](Frame& f) { f.h->layers_count = 0; }},
        {"a grid whose cell count wraps", [](Frame& f) { f.h->grid.width = f.ch().width = 65536; f.h->grid.height = f.ch().height = 65536; }, "larger"},
        {"a chunk longer than its buffer", [](Frame& f) { f.size = 64; }, "holds"},
        {"a chunk of 10 bytes", [](Frame& f) { f.size = 10; }},
        {"a chunk of size 0", [](Frame& f) { f.size = 0; }},
        {"a total shorter than the table", [](Frame& f) { f.ch().total_bytes = 64; f.h->chunk_bytes = 64; }, "shorter"},
        {"n_layers 4 billion", [](Frame& f) { f.ch().n_layers = 0xffffffffu; }},
        {"two planes in one place", [](Frame& f) { f.tab()[6].offset_bytes = f.h->layers[6].offset_bytes = f.tab()[1].offset_bytes; }, "overlaps"},
        {"planes that overlap by 64 bytes", [](Frame& f) { f.tab()[2].offset_bytes = f.h->layers[2].offset_bytes = f.tab()[2].offset_bytes - 64; }, "overlaps"},
        {"a plane beyond the chunk", [](Frame& f) { f.tab()[11].offset_bytes = f.h->layers[11].offset_bytes = 0xffffffc0u; }, "outside"},
        {"NaN scale", [](Frame& f) { f.h->layers[6].scale = NaN; }},
        {"step scale 1", [](Frame& f) { f.h->layers[6].scale = 1; }, "spec"},
        {"infinite offset", [](Frame& f) { f.h->layers[4].offset = Inf; }},
        {"elevation offset 1 m", [](Frame& f) { f.h->layers[4].offset = 1; }, "spec"},
        {"NaN mover z", [](Frame& f) { f.h->movers[0].z = NaN; }},
        {"NaN mover var_x", [](Frame& f) { f.h->movers[0].var_x = NaN; }},
        {"NaN yaw rate", [](Frame& f) { f.h->movers[0].yaw_rate = NaN; }},
        {"infinite half_x", [](Frame& f) { f.h->movers[0].half_x = Inf; }},
        {"NaN object height", [](Frame& f) { f.h->objects[0].height = NaN; }},
        {"NaN covariance", [](Frame& f) { f.h->objects[0].cov_xy = NaN; }},
        {"negative variance", [](Frame& f) { f.h->objects[0].var_height = -1; }},
        {"class probability 256", [](Frame& f) { f.h->objects[0].class_probs_count = 1; f.h->objects[0].class_probs[0] = 256; }},
        {"NaN boundary height", [](Frame& f) { f.h->boundaries[0].height_m = NaN; }},
        {"points on an unseen cell", [](Frame& f) { f.plane(7)[3] = 1; }, "unseen"},
        {"sigma_z on an unseen cell", [](Frame& f) { f.plane(8)[3] = 1; }, "unseen"},
        {"cams on an unseen cell", [](Frame& f) { f.plane(9)[3] = 1; }, "unseen"},
        {"elev_sigma on an unseen cell", [](Frame& f) { f.plane(10)[3] = 1; }, "unseen"},
        {"age 0 on an unseen cell", [](Frame& f) { f.plane(11)[3] = 0; }},
    };
    for (const auto& k : cases) {
        auto f = build();
        k.f(f);
        frame::View v;
        const auto e = frame::check_frame(*f.h, f.parts(), &v);
        EXPECT(!e.empty() && e.find(k.why) != std::string::npos, "%s: %s", k.what, e.empty() ? "accepted" : e.c_str());
        std::printf("%-36s %s\n", k.what, e.c_str());
    }
    { auto f = build(); frame::View v; EXPECT(!frame::make_view(*f.h, {}, v).empty(), "no chunk: accepted"); }
    { auto f = build(); frame::Part p; frame::View v; EXPECT(!frame::make_view(*f.h, {p}, v).empty(), "no data: accepted"); }
    {   // a View read past its grid, and past the layer ids
        auto f = build(); frame::View v; (void)frame::check_frame(*f.h, f.parts(), &v);
        EXPECT(v.at(9, CELLS) == -128 && v.at(9, size_t(-1)) == -128 && v.at(300, 0) == 0 && v.at(7, 0) == 0, "at() out of range");
        f.h->grid.width = 80; EXPECT(!frame::check(*f.h, v).empty(), "a view of another grid: accepted");
    }
}

void pairing() {
    int released = 0, delivered = 0;
    auto rel = [&](frame::Part&) { ++released; };
    auto count = [&](const frame::Header&, const std::vector<frame::Part>& p) { delivered += !p.empty(); };
    auto restamp = [](Frame& f, uint64_t seq, uint64_t stamp, uint64_t pub) {
        f.h->seq = f.ch().seq = seq; f.h->stamp_ns = f.ch().stamp_ns = stamp; f.h->pub_ns = f.ch().pub_ns = pub;
    };
    {   // a header without layers, and nothing else
        frame::Pairer p(1, rel);
        const frame::Header zero = system_spr_SprFrameHeader_init_zero;
        p.on_header(zero); p.pump(1, count);
        EXPECT(delivered == 0 && p.stats().paired == 0 && p.stats().bad_headers == 1, "an empty header paired");
        auto f = build(); f.h->layers_count = 17; p.on_header(*f.h);
        EXPECT(p.stats().bad_headers == 2, "a count beyond the array taken");
    }
    {   // stamps go forward; stale frames and other sources stay out; clear() starts over
        frame::Pairer p(1, rel, 100);
        auto give = [&](uint64_t seq, uint64_t stamp, uint64_t pub, uint64_t now, int source = 0) {
            auto f = build(); restamp(f, seq, stamp, pub); f.h->source = system_spr_SprSource(source);
            delivered = released = 0;
            p.on_header(*f.h); p.on_chunk(0, f.ref()); p.pump(now, count);
            EXPECT(released == 1, "seq %d: released %d times", int(seq), released);
            return delivered;
        };
        EXPECT(give(7, 1000, 1000, 1050) == 1, "a sound frame");
        EXPECT(give(8, 900, 1060, 1070) == 0 && p.stats().stamp_regress == 1, "a backward stamp delivered");
        EXPECT(give(9, 1000, 1060, 1070) == 0 && p.stats().stamp_regress == 2, "a repeated stamp delivered");
        EXPECT(give(10, 1100, 1100, 1201) == 0 && p.stats().stale == 1, "a stale frame delivered");
        EXPECT(give(11, 1200, 1200, 1210, 1) == 0 && p.stats().other_source == 1, "truth after perception delivered");
        EXPECT(give(12, 1300, 1300, 1310) == 1, "the next sound frame");
        p.clear();
        EXPECT(give(1, 5, 5, 6, 1) == 1, "a new run after clear()");
        const uint64_t never = ~0ull;
        EXPECT(give(2, 10, never, 20, 1) == 1, "a publish time in the future");
    }
    {   // what a chunk's own header says is checked against its length; a transport without sizes needs the pool's
        auto f = build(); auto c = f.ref();
        frame::Pairer p(1, rel);
        c.size = f.size - 8; EXPECT(!p.on_chunk(0, c), "a short chunk taken");
        c.size = 8; EXPECT(!p.on_chunk(0, c), "8 bytes taken");
        c.size = 0; EXPECT(!p.on_chunk(0, c), "a chunk of unknown size taken");
        c.data = nullptr; EXPECT(!p.on_chunk(0, c), "no data taken");
        EXPECT(p.stats().bad_chunks == 4, "bad chunks %d", int(p.stats().bad_chunks));
        frame::Pairer q(1, rel, 1000, f.size);
        c = f.ref(); c.size = 0; EXPECT(q.on_chunk(0, c), "a chunk within the pool refused");
        q.clear();
    }
    {   // halves that never meet do not pile up
        frame::Pairer p(1, rel);
        std::vector<Frame> v(100);
        released = 0;
        for (int i = 0; i < 100; ++i) { v[size_t(i)] = build(); restamp(v[size_t(i)], 100 + uint64_t(i), 1, ~0ull); p.on_chunk(0, v[size_t(i)].ref()); }
        EXPECT(released == 100 - int(frame::Pairer::kMaxHeld), "released %d", released);
        p.clear();
        EXPECT(released == 100, "released %d after clear()", released);
    }
}

// Several random faults at once in header, table and planes, then the memory on whatever passes.
void random_mix() {
    std::mt19937 g(20261229);
    auto pick = [&](uint32_t n) { return g() % n; };
    const uint32_t nums[] = {0, 1, 15, 16, 17, 31, 32, 33, 63, 64, 65, 255, 256, 25600, 65535, 0x7fffffffu, 0x80000000u, 0xffffffc0u, 0xffffffffu};
    const float reals[] = {0, -1, 0.1f, 1, NaN, Inf, -Inf, 1e38f, 1e-40f};
    auto num = [&] { return pick(2) ? nums[pick(19)] : uint32_t(g()); };
    auto real = [&] { return reals[pick(9)]; };
    uint64_t taken = 0, refused = 0, fused = 0;
    Frame sound = build();
    uint32_t sound_offset[12];
    for (int j = 0; j < 12; ++j) sound_offset[j] = sound.tab()[j].offset_bytes;
    const std::vector<terrain::Cam> rig = {{0.4, 0.3, 0.7, 30, -15}, {0.4, -0.3, 0.7, -30, -15}};
    for (int k = 0; k < 3000; ++k) {
        Frame f; *f.h = *sound.h; f.words = sound.words; f.size = sound.size;
        auto& h = *f.h;
        for (uint32_t n = pick(4); n > 0; --n) {
            const uint32_t j = pick(12);
            switch (pick(24)) {
                case 0: h.layers_count = pb_size_t(num()); break;
                case 1: h.movers_count = pb_size_t(num()); h.n_movers = h.movers_count; break;
                case 2: h.objects_count = pb_size_t(num()); h.n_objects = h.objects_count; break;
                case 3: h.boundaries_count = pb_size_t(num()); break;
                case 4: h.boundaries[0].line.xy_cm_count = pb_size_t(num()); break;
                case 5: h.objects[0].class_probs_count = pb_size_t(num()); break;
                case 6: h.grid.width = f.ch().width = num(); break;
                case 7: h.grid.height = f.ch().height = num(); break;
                case 8: h.grid.resolution_m = f.ch().resolution_m = real(); break;
                case 9: h.grid.origin_x_m = f.ch().origin_x_m = real(); break;
                case 10: f.ch().n_layers = num(); break;
                case 11: f.ch().total_bytes = h.chunk_bytes = num(); break;
                case 12: f.tab()[j].offset_bytes = h.layers[j].offset_bytes = pick(2) ? num() : 64 * pick(6000); break;
                case 13: f.tab()[j].size_bytes = h.layers[j].size_bytes = num(); break;
                case 14: f.tab()[j].dtype = uint16_t(pick(2) ? pick(8) : g()); h.layers[j].dtype = system_spr_SprDtype(f.tab()[j].dtype & 7); break;
                case 15: f.tab()[j].layer = uint16_t(pick(2) ? pick(260) : g()); break;
                case 16: h.layers[j].scale = real(); break;
                case 17: h.movers[0].half_x = real(); h.movers[0].var_y = real(); break;
                case 18: h.objects[0].height = real(); h.objects[0].cov_xx = real(); break;
                case 19: f.words.resize(pick(uint32_t(f.words.size()) + 1)); f.words.shrink_to_fit(); f.size = uint32_t(f.words.size() * 8);
                         if (f.size < 1024) { n = 1; }             // too short to break further
                         break;
                default:                         // 200 bytes of one plane, where the sound frame has it
                    for (int b = 0; b < 200; ++b) {
                        const uint32_t at = sound_offset[j] + pick(CELLS);
                        if (at < f.size) f.data()[at] = uint8_t(g());
                    }
            }
        }
        frame::View v;
        const auto e = frame::check_frame(h, f.parts(), &v);
        (e.empty() ? taken : refused)++;
        frame::Pairer p(1, [](frame::Part&) {});
        p.on_header(h); p.on_chunk(0, f.ref());
        p.pump(1000, [&](const frame::Header& hh, const std::vector<frame::Part>& pp) { frame::View w; (void)frame::check_frame(hh, pp, &w); });
        p.clear();
        if (!e.empty() || k % 8) continue;
        terrain::Memory m(rig, [] { terrain::Params q; q.size = 40; return q; }());
        terrain::Frame t;
        t.width = v.width; t.height = v.height; t.res = h.grid.resolution_m; t.ox = h.grid.origin_x_m; t.oy = h.grid.origin_y_m;
        t.observed = v.plane[1]; t.cls = v.plane[2]; t.class_conf = v.plane[3]; t.height_band = v.plane[4];
        t.points = v.plane[14]; t.sigma_z = v.plane[15]; t.cams = v.plane[16]; t.elevation_conf = v.plane[6];
        fused += m.update(t, {}, 1e-9 * double(h.stamp_ns)) == terrain::Update::ACCEPTED;
        (void)m.publish({});
    }
    std::printf("random: %llu taken, %llu refused, %llu fused\n", (unsigned long long)taken, (unsigned long long)refused, (unsigned long long)fused);
    EXPECT(taken > 300 && refused > 1000 && fused > 30, "the mix is lopsided");
}

// The fused grid as an SPR frame of its own keeps the contract it is read by.
void fused_keeps_the_contract() {
    const std::vector<terrain::Cam> rig = {{0.4, 0.3, 0.7, 30, -15}, {0.4, -0.3, 0.7, -30, -15}};
    std::mt19937 g(5);
    terrain::Memory m(rig);
    for (int k = 0; k < 30; ++k) {
        std::vector<uint8_t> obs(CELLS), cls(CELLS), conf(CELLS), band(CELLS), pts(CELLS);
        std::vector<int16_t> el(CELLS);
        for (uint32_t i = 0; i < CELLS; ++i) {
            obs[i] = g() % 6 ? 255 : 0; cls[i] = g() % 3 ? 1 : uint8_t(g() % 15); conf[i] = uint8_t(g()); band[i] = uint8_t(g() % 16);
            pts[i] = uint8_t(g() % 3); el[i] = g() % 4 ? int16_t(g() % 20) : int16_t(-32768);
        }
        terrain::Frame t; t.width = t.height = W; t.ox = t.oy = -7.95;
        t.observed = obs.data(); t.cls = cls.data(); t.class_conf = conf.data(); t.height_band = band.data(); t.points = pts.data(); t.elevation = el.data();
        const terrain::Pose p{0.05 * k, 0, 0.04 * k};
        EXPECT(m.update(t, p, 0.1 * k) == terrain::Update::ACCEPTED, "frame %d", k);
        const auto o = m.publish(p);
        auto f = build();
        const uint8_t* planes[] = {o.observed.data(), o.cls.data(), o.class_conf.data(), o.height_band.data(), reinterpret_cast<const uint8_t*>(o.elevation.data()),
                                   o.elevation_conf.data(), reinterpret_cast<const uint8_t*>(o.step.data()), nullptr, nullptr, nullptr, o.sigma.data(), o.age.data()};
        for (int j = 0; j < 12; ++j)
            if (planes[j]) std::memcpy(f.plane(j), planes[j], f.tab()[j].size_bytes);
            else std::memset(f.plane(j), f.tab()[j].unknown, f.tab()[j].size_bytes);
        const auto e = frame::check_frame(*f.h, f.parts());
        EXPECT(e.empty(), "fused frame %d: %s", k, e.c_str());
    }
}

}  // namespace

int main() {
    named();
    pairing();
    random_mix();
    fused_keeps_the_contract();
    std::printf("%s (%d failures)\n", fails ? "FAILED" : "PASSED", fails);
    return fails ? 1 : 0;
}
