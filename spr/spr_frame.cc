// spr_frame.cc — View, contract check and pairing for SPR frames (HAND-OWNED).

#include "spr/spr_frame.hh"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <initializer_list>
#include <stdexcept>

namespace ara::spr::frame {

using namespace ::ara::spr::wire;

namespace {

template <class T, size_t N> constexpr size_t cap(const T (&)[N]) { return N; }

bool finite(std::initializer_list<float> v) {
    for (float x : v) if (!std::isfinite(x)) return false;
    return true;
}
bool variances(std::initializer_list<float> v) {
    for (float x : v) if (!(std::isfinite(x) && x >= 0)) return false;
    return true;
}
bool extents(std::initializer_list<float> v) {
    for (float x : v) if (!(std::isfinite(x) && x > 0)) return false;
    return true;
}

std::string build_view(const Header& h, const std::vector<Part>& parts, View& v);

}  // namespace

std::string check_counts(const Header& h) {
    if (h.layers_count > cap(h.layers)) return "layers_count " + std::to_string(h.layers_count) + " beyond the array";
    if (h.movers_count > cap(h.movers)) return "movers_count " + std::to_string(h.movers_count) + " beyond the array";
    if (h.objects_count > cap(h.objects)) return "objects_count " + std::to_string(h.objects_count) + " beyond the array";
    if (h.boundaries_count > cap(h.boundaries))
        return "boundaries_count " + std::to_string(h.boundaries_count) + " beyond the array";
    for (pb_size_t i = 0; i < h.objects_count; ++i)
        if (h.objects[i].class_probs_count > cap(h.objects[i].class_probs))
            return "object " + std::to_string(h.objects[i].id) + " class_probs_count beyond the array";
    for (pb_size_t i = 0; i < h.boundaries_count; ++i)
        if (h.boundaries[i].line.xy_cm_count > cap(h.boundaries[i].line.xy_cm) || h.boundaries[i].line.xy_cm_count % 2)
            return "boundary " + std::to_string(h.boundaries[i].id) + " vertex count odd or beyond the array";
    return "";
}

std::string make_view(const Header& h, const std::vector<Part>& parts, View& v) {
    v = View{};
    std::string err = build_view(h, parts, v);
    if (!err.empty()) v = View{};           // a refused frame leaves no plane to read
    return err;
}

namespace {
std::string build_view(const Header& h, const std::vector<Part>& parts, View& v) {
    if (const auto e = check_counts(h); !e.empty()) return e;
    if (!h.has_grid) return "header without grid";
    if (!grid::valid(h.grid)) return "header grid not finite (resolution > 0, finite origin, size > 0)";
    const auto& g = h.grid;
    if (g.width > kMaxSide || g.height > kMaxSide) return "header grid larger than any profile's";
    if (h.layers_count == 0) return "header without layers";
    if (parts.empty()) return "frame without a chunk";
    v.width = g.width;
    v.height = g.height;
    const uint32_t cells = g.width * g.height;
    uint64_t n_layers = 0, total = 0;
    for (const auto& part : parts) {
        const auto* base = static_cast<const uint8_t*>(part.c.data);
        if (!base) return "chunk without data";
        if (reinterpret_cast<uintptr_t>(base) % alignof(SprChunkHeader)) return "chunk not aligned";
        if (part.c.size < sizeof(SprChunkHeader)) return "chunk shorter than its header";
        const auto* ch = reinterpret_cast<const SprChunkHeader*>(base);
        if (ch->magic != kMagic) return "chunk magic";
        if (version_major(ch->version) != kMajor)                       // P1: any minor of our major
            return "chunk version major " + std::to_string(version_major(ch->version));
        if (ch->seq != h.seq || ch->stamp_ns != h.stamp_ns) return "chunk seq/stamp != header";
        if (ch->width != g.width || ch->height != g.height || ch->profile != (uint32_t)h.profile)
            return "chunk grid != header grid";
        // SPR.md: the chunk's table and the header's agree field by field. Resolution and origin are the grid's
        // units and frame: a chunk that disagrees would place every cell elsewhere (VT-02).
        if (ch->resolution_m != g.resolution_m || ch->origin_x_m != g.origin_x_m || ch->origin_y_m != g.origin_y_m)
            return "chunk resolution/origin != header grid";
        if (ch->n_layers > kMaxLayers) return "chunk layer table too long";
        if (ch->total_bytes > part.c.size)
            return "chunk says " + std::to_string(ch->total_bytes) + " bytes, holds " + std::to_string(part.c.size);
        if (table_bytes(ch->n_layers) > ch->total_bytes) return "chunk shorter than its layer table";
        n_layers += ch->n_layers;
        total += ch->total_bytes;
        const auto* tab = reinterpret_cast<const SprChunkLayer*>(ch + 1);
        for (uint32_t j = 0; j < ch->n_layers; ++j) {
            const auto& T = tab[j];
            const std::string lid = "layer " + std::to_string(T.layer);
            // ---- STRUCTURE: every entry, known or not (the table describes itself; SPR-EXTENSIONS P2)
            const system_spr_SprLayerDesc* L = nullptr;
            for (pb_size_t k = 0; k < h.layers_count; ++k)
                if ((uint32_t)h.layers[k].layer == T.layer) L = &h.layers[k];
            if (!L) return "chunk carries " + lid + " the header lacks";
            if (T.dtype != (uint32_t)L->dtype || T.offset_bytes != L->offset_bytes ||
                T.size_bytes != L->size_bytes || T.unknown != L->unknown)
                return lid + " table entry != header";
            if (T.layer == 0 || T.layer > kMaxLayerId) return lid + " id outside 1..255";
            if (T.offset_bytes % kAlign) return lid + " offset not aligned";
            if (T.offset_bytes < table_bytes(ch->n_layers) || T.size_bytes > ch->total_bytes ||
                T.offset_bytes > ch->total_bytes - T.size_bytes)
                return lid + " outside its chunk";
            const uint32_t chans = dtype_channels(T.dtype), es = dtype_size(T.dtype);
            if (es && T.size_bytes != (chans == 1 ? cells * es : chans * align_up(cells * es)))
                return lid + " size";
            if (v.plane[T.layer]) return lid + " twice";
            for (uint32_t k = 0; k < j; ++k)
                if (T.offset_bytes < uint64_t(tab[k].offset_bytes) + tab[k].size_bytes &&
                    tab[k].offset_bytes < uint64_t(T.offset_bytes) + T.size_bytes)
                    return lid + " overlaps layer " + std::to_string(tab[k].layer);
            if (!std::isfinite(L->scale) || !std::isfinite(L->offset)) return lid + " scale/offset not finite";
            // ---- the SPEC: only for ids this reader knows; an unknown id is skipped (kept in the View, unread)
            if (const auto* d = layer_def(T.layer)) {
                if (chans != 1 || d->dtype != dtype_base(T.dtype) || d->unknown != T.unknown)
                    return lid + " dtype/unknown not the spec's";
                if (std::fabs(L->scale - d->scale) > 1e-6f * d->scale || L->offset != d->offset)
                    return lid + " scale/offset not the spec's";
            }
            v.plane[T.layer] = base + T.offset_bytes;
            v.dtype[T.layer] = dtype_base(T.dtype);
            v.channels[T.layer] = chans;
            v.unknown[T.layer] = T.unknown;
        }
    }
    if (n_layers != h.layers_count)
        return "chunks carry " + std::to_string(n_layers) + " layers, header " +
               std::to_string(h.layers_count);
    if (total != h.chunk_bytes)
        return "chunk bytes " + std::to_string(total) + " vs header " + std::to_string(h.chunk_bytes);
    return "";
}

}  // namespace

uint32_t conservative_class(uint32_t raw) {
    return raw <= kMaxKnownClass ? raw : static_cast<uint32_t>(system_spr_SprClass_SprClass_OTHER_OBSTACLE);
}

std::string check(const Header& h, const View& v, const std::vector<uint32_t>& required) {
    if (const auto e = check_counts(h); !e.empty()) return e;
    if (!h.has_grid || !grid::valid(h.grid)) return "header grid not finite (resolution > 0, finite origin, size > 0)";
    if (version_major(h.version) != kMajor)                             // P1: any minor of our major
        return "header version major " + std::to_string(version_major(h.version)) + " (minor " +
               std::to_string(version_minor(h.version)) + ")";
    const auto& g = h.grid;
    if (h.profile == system_spr_SprProfile_SprProfile_WC) {
        if (g.width != 160 || g.height != 160 || std::fabs(g.resolution_m - 0.10f) > 1e-6f)
            return "wc grid is not 160x160 at 0.10 m";
    } else if (h.profile == system_spr_SprProfile_SprProfile_ROAD) {
        if (g.width != 200 || g.height != 200 || std::fabs(g.resolution_m - 0.40f) > 1e-6f)
            return "road grid is not 200x200 at 0.40 m";
    } else {
        return "unknown profile " + std::to_string(h.profile);
    }
    if (v.width != g.width || v.height != g.height) return "the view is not of this header";
    for (uint32_t req : required)
        if (!v.has(req)) return "required layer " + std::to_string(req) + " absent";
    if (!v.has(1)) return "no observed layer";
    // movers and objects (SPR.md 2.3, 2.4): counted, finite, real boxes, classes that move
    if (h.n_movers != h.movers_count || h.n_objects != h.objects_count) return "n_movers/n_objects != the lists";
    for (pb_size_t i = 0; i < h.movers_count; ++i) {
        const auto& m = h.movers[i];
        if (!finite({m.x, m.y, m.z, m.yaw, m.vx, m.vy, m.yaw_rate}) || !extents({m.half_x, m.half_y, m.half_z}) ||
            !variances({m.var_x, m.var_y, m.var_yaw}))
            return "mover " + std::to_string(m.id) + " not a finite box with variances >= 0";
        // a mover's class: a KNOWN class that does not move is refused; an unknown value (a later minor's) is a
        // moving obstacle (P6), accepted
        if ((uint32_t)m.cls <= kMaxKnownClass && m.cls != system_spr_SprClass_SprClass_PERSON &&
            m.cls != system_spr_SprClass_SprClass_VEHICLE && m.cls != system_spr_SprClass_SprClass_MOBILITY)
            return "mover " + std::to_string(m.id) + " of class " + std::to_string(m.cls);
    }
    for (pb_size_t i = 0; i < h.objects_count; ++i) {
        const auto& o = h.objects[i];
        if (!finite({o.x, o.y, o.yaw, o.height}) || !extents({o.half_x, o.half_y}) || o.height < 0 ||
            o.class_conf > 255 || o.exist_conf > 255)
            return "object " + std::to_string(o.id) + " not a finite box";
        if (!finite({o.cov_xy, o.cov_xyaw, o.cov_yyaw}) ||
            !variances({o.cov_xx, o.cov_yy, o.cov_yawyaw, o.var_half_x, o.var_half_y, o.var_height, o.var_z_bottom}))
            return "object " + std::to_string(o.id) + " covariance not finite, or a variance < 0";
        for (pb_size_t k = 0; k < o.class_probs_count; ++k)
            if (o.class_probs[k] > 255) return "object " + std::to_string(o.id) + " class_probs > 255";
    }
    for (pb_size_t i = 0; i < h.boundaries_count; ++i)
        if (!std::isfinite(h.boundaries[i].height_m) || h.boundaries[i].height_m < 0)
            return "boundary " + std::to_string(h.boundaries[i].id) + " height not finite";
    // unknown: an unseen cell (observed == 255) carries every layer's unknown;
    // a seen cell carries unknown only where its confidence is 0 (SPR.md §8). The layers above ROUGHNESS state
    // nothing on some seen cells (no ground point, no direct point), so only the first half holds for them.
    const uint8_t* obs = v.plane[1];
    const uint32_t cells = v.cells();
    for (const auto& d : kLayers) {
        const uint32_t id = d.layer;
        if (id == 1) continue;
        if (!v.has(id)) continue;
        // a confidence layer's 0 IS its statement ("no confidence"), on any cell
        const bool is_conf = id == 3 || id == 6;
        const uint32_t cid = conf_layer_of(id);
        const uint8_t* conf = cid && v.has(cid) ? v.plane[cid] : nullptr;
        for (uint32_t i = 0; i < cells; ++i) {
            const bool unseen = obs[i] == 255;
            const bool unk = v.at(id, i) == v.unknown[id];
            if (unseen && !unk)
                return "layer " + std::to_string(id) + " has a value on unseen cell " +
                       std::to_string(i);
            if (id <= 11 && !unseen && unk && !is_conf && !(conf && conf[i] == 0))
                return "layer " + std::to_string(id) + " unknown on seen cell " +
                       std::to_string(i) + " without zero confidence";
        }
    }
    // POINTS 0 on a seen cell means: filled by the footprint splat, which shows ground only (and the steps in it)
    if (v.has(14) && v.has(2))
        for (uint32_t i = 0; i < cells; ++i)
            if (obs[i] == 0 && v.plane[14][i] == 0 && (v.plane[2][i] < 1 || v.plane[2][i] > 4))
                return "cell " + std::to_string(i) + " of class " + std::to_string(v.plane[2][i]) + " without a direct point";
    return "";
}

std::string check_frame(const Header& h, const std::vector<Part>& parts, View* out) {
    View v;
    std::string err = make_view(h, parts, v);
    if (err.empty()) err = check(h, v);
    if (out) *out = v;
    return err;
}

// ---- Pairer -------------------------------------------------------------------

uint64_t Pairer::step_ns(const Cadence& c) {
    if (!c.valid()) throw std::invalid_argument("frame::Pairer: a frame period outside 0.01 to 1 s");
    return uint64_t(std::llround(c.step_s() * 1e9));
}

void Pairer::drop(uint64_t seq) {
    headers_.erase(seq);
    auto pt = parts_.find(seq);
    if (pt == parts_.end()) return;
    for (auto& p : pt->second) release_(p);
    parts_.erase(pt);
}

void Pairer::on_header(const Header& h) {
    ++st_.headers;
    std::string e = check_counts(h);
    if (e.empty() && h.layers_count == 0) e = "header without layers";
    if (!e.empty()) {
        ++st_.bad_headers;
        st_.last_error = "header seq " + std::to_string(h.seq) + ": " + e;
        return;
    }
    if (last_hdr_seq_ && h.seq != last_hdr_seq_ + 1)
        st_.header_gaps += h.seq > last_hdr_seq_ ? h.seq - last_hdr_seq_ - 1 : 1;
    last_hdr_seq_ = h.seq;
    headers_[h.seq] = h;
    if (headers_.size() > kMaxHeld) {
        ++st_.unpaired;
        st_.last_error = "too many headers wait for their chunks";
        drop(headers_.begin()->first);
    }
}

bool Pairer::on_chunk(size_t stream, const ChunkRef& c) {
    Part p{c, stream, 0};
    if (p.c.size == 0) p.c.size = pool_bytes_;   // the transport gave none: its pool's bound, or a refusal
    const auto* ch = static_cast<const SprChunkHeader*>(c.data);
    const char* bad = !ch ? "a chunk without data"
                      : p.c.size < sizeof(SprChunkHeader) ? "a chunk shorter than its header, or of unknown size"
                      : reinterpret_cast<uintptr_t>(ch) % alignof(SprChunkHeader) ? "a chunk that is not aligned"
                      : ch->magic != kMagic ? "a chunk without the SPR magic"
                      : ch->n_layers == 0 || ch->n_layers > kMaxLayers ? "a chunk with no layers or too many"
                      : ch->total_bytes > p.c.size ? "a chunk that says more bytes than it holds" : nullptr;
    if (bad) {
        ++st_.bad_chunks;
        st_.last_error = bad;
        release_(p);
        return false;
    }
    p.n_layers = ch->n_layers;
    ++st_.chunks;
    if (stream >= last_chunk_seq_.size()) last_chunk_seq_.resize(stream + 1, 0);
    uint64_t& last = last_chunk_seq_[stream];
    if (last && ch->seq != last + 1) st_.chunk_gaps += ch->seq > last ? ch->seq - last - 1 : 1;
    last = ch->seq;
    parts_[ch->seq].push_back(p);
    if (parts_.size() > kMaxHeld) {
        ++st_.unpaired;
        st_.last_error = "too many chunks wait for their headers";
        drop(parts_.begin()->first);
    }
    return true;
}

void Pairer::take(const Header& h, const std::vector<Part>& parts, uint64_t now, const OnFrame& f) {
    auto refuse = [&](uint64_t& count, const std::string& why) {
        ++count;
        st_.last_error = "header seq " + std::to_string(h.seq) + ": " + why;
    };
    View view;
    if (const auto e = check_frame(h, parts, &view); !e.empty()) return refuse(st_.bad_frames, e);
    if (old(now, h.pub_ns)) return refuse(st_.stale, "stale, or published in the future");
    const At at{h.stamp_ns, uint32_t(h.source)};
    Step step = Step::NEW_EPOCH;                // the first frame has nothing to follow
    if (started_) {
        const bool same = at.source == last_.source;
        if (same && follows(at.stamp, last_.stamp)) {
            step = Step::NEXT;
            next_n_ = 0;                        // the old stream lives: whatever else was seen is not confirmed
        } else if (const bool goes_on = next_n_ > 0 && at.source == next_.source && follows(at.stamp, next_.stamp);
                   same && !goes_on && at.stamp <= last_.stamp && last_.stamp - at.stamp <= max_step_ns_) {
            next_n_ = 0;                        // alone it confirms nothing: the clock will pass it
            return refuse(st_.stamp_regress, "a stamp not after the last one");
        } else {
            next_n_ = goes_on ? next_n_ + 1 : 1;
            next_ = at;
            const bool ahead = same && at.stamp > last_.stamp;
            if (next_n_ < kConfirm) {
                if (!same) return refuse(st_.other_source, "another source");
                if (ahead) return refuse(st_.stamp_jump, "a stamp far after the last one");
                return refuse(st_.stamp_regress, "a stamp far before the last one");
            }
            if (ahead) step = Step::RESUMED;
        }
    }
    if (!f(h, parts, Delivery{view, step})) return refuse(st_.not_taken, "not taken by the consumer");
    if (step == Step::RESUMED) ++st_.resumed;
    if (step == Step::NEW_EPOCH) ++st_.epochs;
    started_ = true;
    last_ = at;
    next_n_ = 0;
}

void Pairer::pump(uint64_t now, const OnFrame& f) {
    for (auto it = headers_.begin(); it != headers_.end();) {
        const Header& h = it->second;
        auto pt = parts_.find(it->first);
        uint32_t have = 0;
        if (pt != parts_.end())
            for (const auto& p : pt->second) have += p.n_layers;
        if (have < h.layers_count) {
            if (old(now, h.pub_ns)) {
                ++st_.unpaired;
                st_.last_error = "header seq " + std::to_string(it->first) + " lost its chunk(s)";
                if (pt != parts_.end()) {
                    for (auto& p : pt->second) release_(p);
                    parts_.erase(pt);
                }
                it = headers_.erase(it);
            } else {
                ++it;
            }
            continue;
        }
        ++st_.paired;
        take(h, pt->second, now, f);
        for (auto& p : pt->second) release_(p);
        parts_.erase(pt);
        it = headers_.erase(it);
    }
    for (auto pt = parts_.begin(); pt != parts_.end();) {
        const auto* ch = static_cast<const SprChunkHeader*>(pt->second.front().c.data);
        if (old(now, ch->pub_ns)) {
            ++st_.unpaired;
            st_.last_error = "chunk seq " + std::to_string(pt->first) + " lost its header";
            for (auto& p : pt->second) release_(p);
            pt = parts_.erase(pt);
        } else {
            ++pt;
        }
    }
}

void Pairer::clear() {
    for (auto& [seq, v] : parts_)
        for (auto& p : v) release_(p);
    parts_.clear();
    headers_.clear();
    last_hdr_seq_ = 0;
    std::fill(last_chunk_seq_.begin(), last_chunk_seq_.end(), 0);
    started_ = false;
    next_n_ = 0;
}

}  // namespace ara::spr::frame
