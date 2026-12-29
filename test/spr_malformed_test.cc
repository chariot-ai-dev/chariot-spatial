// spr_malformed_test — no header or chunk makes the reader abort or read beyond what it was given (HAND-OWNED). Named
// cases first, one broken thing each; then a seeded random mix. Run it with the address and undefined sanitizers and with
// -D_GLIBCXX_DEBUG: every chunk is its own allocation of the exact size (test/README.md).
#include "spr/spr_frame.hh"
#include "terrain/spr_terrain.hh"
#include "test/frame_fixture.hh"

#include <cstdio>
#include <cstdlib>
#include <functional>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <vector>

using namespace ara::spr;
using namespace frame_fixture;

namespace {

int fails = 0;
#define EXPECT(c, ...) do { if (!(c)) { ++fails; std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

const float NaN = std::numeric_limits<float>::quiet_NaN(), Inf = std::numeric_limits<float>::infinity();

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
        {"a wall without a direct point", [](Frame& f) { f.plane(7)[W] = 0; f.plane(1)[W] = 5; }, "without a direct point"},
        {"a person without a direct point", [](Frame& f) { f.plane(7)[W] = 0; f.plane(1)[W] = 9; }, "without a direct point"},
        {"a later class without a direct point", [](Frame& f) { f.plane(7)[W] = 0; f.plane(1)[W] = 14; }, "without a direct point"},
        {"class unknown without a direct point", [](Frame& f) { f.plane(7)[W] = 0; f.plane(1)[W] = 0; f.plane(2)[W] = 0; }, "without a direct point"},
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
    for (int cls : {1, 2, 3, 4}) {                  // the footprint splat shows ground, and the steps in it
        auto f = build(); f.plane(7)[W] = 0; f.plane(1)[W] = uint8_t(cls);
        const auto e = frame::check_frame(*f.h, f.parts()); EXPECT(e.empty(), "class %d from the splat: %s", cls, e.c_str());
    }
    { auto f = build(false); const auto e = frame::check_frame(*f.h, f.parts()); EXPECT(e.empty(), "without the layers 14 to 16: %s", e.c_str()); }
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
    auto count = [&](const frame::Header&, const std::vector<frame::Part>& p, const frame::Delivery& d) {
        delivered += !p.empty() && d.view.has(1); return true;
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
        EXPECT(give(2, 10, never, 20, 1) == 0 && p.stats().stale == 2, "a publish time without end is no fresh one");
        EXPECT(give(3, 10, 60, 20, 1) == 1, "a publish time a little ahead");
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

// One wrong frame neither locks the stream nor starts a new one; three that agree do. 10 Hz, stamps on a clock of their
// own; the pairer's now is another clock.
void one_wrong_frame() {
    constexpr uint64_t MS = 1000000, NEVER = ~0ull, T0 = 50000 * MS;
    struct Stream {
        frame::Pairer p{1, [this](frame::Part&) { ++released; }};
        int released = 0, given = 0;
        bool take = true;
        uint64_t seq = 0, now = 900000 * MS;
        frame::Step last = frame::Step::NEXT;
        // '.': not delivered, or how it was
        char give(uint64_t stamp, int source = 0, const std::function<void(Frame&)>& f = nullptr) {
            Frame x = build();
            now += 100 * MS;
            restamp(x, ++seq, stamp, now - 20 * MS); x.h->source = system_spr_SprSource(source);
            if (f) f(x);
            char got = '.';
            p.on_header(*x.h);
            if (p.on_chunk(0, x.ref())) ++given;
            p.pump(now, [&](const frame::Header&, const std::vector<frame::Part>&, const frame::Delivery& d) {
                got = d.step == frame::Step::NEXT ? 'n' : d.step == frame::Step::RESUMED ? 'r' : 'E';
                return take;
            });
            return got;
        }
        std::string sound(uint64_t from, int n, int source = 0) {
            std::string s; for (int k = 0; k < n; ++k) s += give(from + uint64_t(k) * 100 * MS, source); return s;
        }
    };
    struct Case { const char* what; uint64_t stamp; int source; std::function<void(Frame&)> f; const char* first; const char* after; };
    const Case cases[] = {
        // what follows it: sound frames from T0 + 0.9 s when it was the very first, from T0 + 0.6 s in a running stream
        {"header UINT64_MAX, chunk sound", 0, 0, [=](Frame& f) { f.h->stamp_ns = NEVER; }, "Ennn", "nnnn"},
        {"both UINT64_MAX", NEVER, 0, nullptr, "..En", "nnnn"},
        {"an hour ahead", T0 + 3600000 * MS, 0, nullptr, "..En", "nnnn"},
        {"0.6 s ahead of the last", T0 + 1000 * MS, 0, nullptr, "..nn", "nnnn"},
        {"0.4 s ahead of the last", T0 + 800 * MS, 0, nullptr, "nnnn", "...n"},
        {"stamp 0", 0, 0, nullptr, "..rn", "nnnn"},
        {"truth", T0 + 500 * MS, 1, nullptr, "..En", "nnnn"},
        {"broken truth", T0 + 500 * MS, 1, [](Frame& f) { f.h->layers[6].scale = 1; }, "Ennn", "nnnn"},
        {"resolution 0.20", NEVER, 0, [](Frame& f) { f.h->grid.resolution_m = f.ch().resolution_m = 0.2f; }, "Ennn", "nnnn"},
        {"published at the end of time", NEVER, 0, [=](Frame& f) { f.h->pub_ns = f.ch().pub_ns = NEVER; }, "Ennn", "nnnn"},
        {"a seq without end", T0 + 500 * MS, 0, [=](Frame& f) { f.h->seq = f.ch().seq = NEVER; }, "nnnn", "nnnn"},
    };
    for (const auto& k : cases) {
        {   // as the first frame of all; sound frames from T0 + 0.9 s
            Stream s; s.give(k.stamp, k.source, k.f);
            const auto got = s.sound(T0 + 900 * MS, 4);
            EXPECT(got == k.first, "%s, first: %s for %s", k.what, got.c_str(), k.first);
            EXPECT(s.sound(T0 + 1300 * MS, 50) == std::string(50, 'n'), "%s, first: later frames lost", k.what);
            EXPECT(s.released == s.given, "%s: %d released of %d", k.what, s.released, s.given);
        }
        {   // after five sound ones, 0 to 0.4 s; the wrong one takes the place of the sixth
            Stream s;
            EXPECT(s.sound(T0, 5) == "Ennnn", "the stream itself");
            s.give(k.stamp, k.source, k.f);
            const auto got = s.sound(T0 + 600 * MS, 4);
            EXPECT(got == k.after, "%s, in the stream: %s for %s", k.what, got.c_str(), k.after);
            EXPECT(s.sound(T0 + 1000 * MS, 50) == std::string(50, 'n') && s.p.stats().epochs == 1 && s.p.stats().resumed == 0,
                   "%s, in the stream: later frames lost, or a new epoch", k.what);
        }
        {   // every second frame wrong
            Stream s; s.sound(T0, 5);
            int lost = 0;
            for (int j = 0; j < 40; ++j) {
                if (j % 2) lost += s.give(T0 + uint64_t(500 + 100 * j) * MS) != 'n';
                else if (k.stamp != T0 + 800 * MS && k.stamp != T0 + 1000 * MS) s.give(k.stamp, k.source, k.f);
            }
            EXPECT(lost == 0 && s.p.stats().epochs == 1, "%s, every second frame: %d lost", k.what, lost);
        }
    }
    {   // the first stamp may be 0
        Stream s; EXPECT(s.sound(0, 4) == "Ennn", "a stream from 0");
        EXPECT(s.give(300 * MS) == '.' && s.p.stats().stamp_regress == 1, "a repeated stamp");
    }
    {   // a gap, a clock that starts again, another producer: the third frame that agrees
        Stream s; s.sound(T0, 5);
        EXPECT(s.sound(T0 + 5000 * MS, 5) == "..rnn", "a gap of 5 s");
        EXPECT(s.sound(100 * MS, 5) == "..Enn", "a clock from 0");
        EXPECT(s.sound(500 * MS, 5, 1) == "..Enn", "another source");
        const auto& st = s.p.stats();
        EXPECT(st.stamp_jump == 2 && st.stamp_regress == 2 && st.other_source == 2 && st.epochs == 3 && st.resumed == 1, "the counts");
        // two producers at once: the one that was there stays
        std::string both;
        for (int k = 0; k < 10; ++k) { both += s.give(uint64_t(1000 + 100 * k) * MS, 1); both += s.give(uint64_t(1000 + 100 * k) * MS, 0); }
        EXPECT(both == "n.n.n.n.n.n.n.n.n.n.", "%s", both.c_str());
        // wild stamps agree with nothing
        std::string wild; for (uint64_t k = 1; k <= 20; ++k) wild += s.give((k * 7919 % 97) * 1000000 * MS, 1);
        EXPECT(wild == std::string(20, '.'), "%s", wild.c_str());
        EXPECT(s.sound(2000 * MS, 5, 1) == "nnnnn", "after them");
    }
    {   // three in a row are of one source, with nothing of the old stream between them, taken or not
        Stream s; s.sound(T0, 5);
        std::string got; for (uint64_t k = 0; k < 9; ++k) got += s.give(T0 + (5000 + 100 * k) * MS, 1 + int(k % 2));
        EXPECT(got == ".........", "two new sources in turn: %s", got.c_str());
        s.take = false; got.clear();
        for (uint64_t k = 0; k < 6; ++k) { got += s.give(T0 + (450 + k) * MS); got += s.give(T0 + (9000 + 100 * k) * MS, 1); }
        EXPECT(got == "n.n.n.n.n.n.", "%s", got.c_str());
    }
    {   // a frame that the consumer does not take commits nothing
        Stream s; s.take = false;
        EXPECT(s.sound(T0, 3) == "EEE", "nothing taken: each is the first");
        s.take = true; EXPECT(s.sound(T0 + 300 * MS, 2, 1) == "En", "the source was not kept either");
        s.take = false; EXPECT(s.sound(T0 + 500 * MS, 3, 1) == "nnn", "still the next");
        s.take = true; EXPECT(s.give(T0 + 600 * MS, 1) == 'n' && s.p.stats().not_taken == 6, "an earlier stamp than the refused ones");
        s.p.clear(); EXPECT(s.give(5) == 'E', "after clear()");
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
        int passed = 0;
        frame::Pairer p(1, [](frame::Part&) {});
        p.on_header(h); p.on_chunk(0, f.ref());
        p.pump(1000, [&](const frame::Header&, const std::vector<frame::Part>&, const frame::Delivery& d) { passed += d.view.has(1); return true; });
        p.clear();
        EXPECT(passed == e.empty(), "mix %d: checked '%s', delivered %d", k, e.c_str(), passed);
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
        auto f = build(false);
        const uint8_t* planes[] = {o.observed.data(), o.cls.data(), o.class_conf.data(), o.height_band.data(), reinterpret_cast<const uint8_t*>(o.elevation.data()),
                                   o.elevation_conf.data(), reinterpret_cast<const uint8_t*>(o.step.data()), o.sigma.data(), o.age.data()};
        for (int j = 0; j < 9; ++j) std::memcpy(f.plane(j), planes[j], f.tab()[j].size_bytes);
        const auto e = frame::check_frame(*f.h, f.parts());
        EXPECT(e.empty(), "fused frame %d: %s", k, e.c_str());
    }
}

}  // namespace

int main() {
    named();
    pairing();
    one_wrong_frame();
    random_mix();
    fused_keeps_the_contract();
    std::printf("%s (%d failures)\n", fails ? "FAILED" : "PASSED", fails);
    return fails ? 1 : 0;
}
