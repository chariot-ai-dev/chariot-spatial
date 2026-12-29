// map_fixture.hh — a Scene as the packets of a producer, and the integration (terrain/spr_map.hh) fed with them
// (HAND-OWNED).
#pragma once

#include "terrain/spr_map.hh"
#include "test/frame_fixture.hh"
#include "test/terrain_fixture.hh"

#include <cstring>

namespace ara::spr::terrain {
struct MapInspect { static const Memory& memory(const Map& m) { return *m.map_; } };     // the evidence itself, for tests only
}

namespace map_fixture {

using namespace terrain_fixture;
namespace ff = ::frame_fixture;
constexpr uint64_t MS = 1000000;

// The planes of a scene in a sound frame. stamp and pub in ns. direct: with the layers 14 to 16.
inline ff::Frame packet(const Scene& s, uint64_t seq, uint64_t stamp, uint64_t pub, int source = 0, bool direct = true) {
    static const ff::Frame with = ff::build(), without = ff::build(false);
    const ff::Frame& base = direct ? with : without;
    ff::Frame f;
    *f.h = *base.h; f.words = base.words; f.size = base.size;
    f.h->source = system_spr_SprSource(source);
    for (int j = 0; j < int(f.ch().n_layers); ++j) {
        const auto& T = f.tab()[j];
        for (size_t i = 0; i < ff::CELLS; ++i) {
            int v = T.unknown;
            if (!s.obs[i]) switch (T.layer) {
                case 1: v = 0; break;
                case 2: v = s.cls[i]; break;
                case 3: v = s.conf[i]; break;
                case 4: v = s.band[i]; break;
                case 5: v = s.elev[i]; break;
                case 6: v = s.elev[i] == NOEL ? 0 : 200; break;
                case 9: if (s.elev[i] != NOEL) v = 0; break;         // SPR.md §8: a known height has a step
                case 14: v = s.pts[i]; break;
                case 15: v = s.elev[i] == NOEL ? 255 : s.sz[i]; break;
                case 16: v = s.cams[i]; break;
                default: break;
            }
            if (T.layer == 5) { const int16_t e = int16_t(v); std::memcpy(f.plane(j) + 2 * i, &e, 2); }
            else f.plane(j)[i] = uint8_t(v);
        }
    }
    ff::restamp(f, seq, stamp, pub);
    return f;
}

// A producer, a localisation and the integration. Times in s from an arbitrary start.
struct Chain {
    explicit Chain(const std::vector<t::Cam>& rig = kRig, t::Params p = {}) : map(rig, p, 1, [](::ara::spr::frame::Part&) {}) {}
    t::Map map;
    uint64_t seq = 0, now = 5000000 * MS;
    static uint64_t ns(double time) { return uint64_t(std::llround((time + 1.0) * 1e9)); }
    static double on_map_clock(double time) { return 1e-9 * double(ns(time)); }
    const t::Memory& memory() const { return t::MapInspect::memory(map); }
    // true: the map took it
    bool send(const Scene& s, const t::Pose& pose, double time, int source = 0, bool direct = true) {
        now += 10 * MS;
        const uint64_t before = map.count(t::Update::ACCEPTED);
        const ff::Frame f = packet(s, ++seq, ns(time), now, source, direct);
        map.on_header(*f.h);
        ff::Frame& g = const_cast<ff::Frame&>(f);
        map.on_chunk(0, g.ref());
        map.pump(now, [&](const ::ara::spr::frame::Header&, t::Pose& p) {
            if (!std::isfinite(pose.x)) return false;       // the localisation has none
            p = pose;
            return true;
        });
        return map.count(t::Update::ACCEPTED) > before;
    }
};

}  // namespace map_fixture
