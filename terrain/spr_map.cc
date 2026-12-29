// spr_map.cc — see spr_map.hh (HAND-OWNED).
#include "terrain/spr_map.hh"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace ara::spr::terrain {

namespace {
constexpr uint8_t FLOOR = 1, RAMP = 4;

// The number that a float of the wire stands for: the shortest decimal that rounds to it. 0.1f and -7.95f are up to
// 0.2 um off, and the memory counts any overlap.
double decimal(float f) {
    double unit = 1;
    for (int digits = 0; digits <= 7; ++digits, unit *= 10)
        if (const double d = std::round(double(f) * unit) / unit; float(d) == f) return d;
    return double(f);
}

bool obstacle_without_point(const Frame& f) {
    if (!f.points) return false;
    for (size_t i = 0; i < size_t(f.width) * f.height; ++i)
        if (f.observed[i] == 0 && f.points[i] == 0 && (f.cls[i] < 1 || f.cls[i] > 4)) return true;
    return false;
}
}  // namespace

Map::Map(std::vector<Cam> rig, Params params, size_t n_streams, frame::Pairer::Release release, uint64_t stale_ns, uint32_t pool_bytes)
    : rig_(std::move(rig)), params_(params), map_(std::make_unique<Memory>(rig_, params_)),
      pairer_(n_streams, std::move(release), stale_ns, pool_bytes, params_.cadence) {
    if (!(params_.blind_s > 0 && params_.blind_s <= 2)) throw std::invalid_argument("terrain::Map: blind_s outside 0 to 2 s");
}

Grid Map::publish(const Pose& pose, double now, double res, int size) const {
    Grid g;
    g.last_taken = last_taken_; g.refused = refused(); g.epoch = epoch_;
    const bool timed = std::isfinite(now) && !(now < last_taken_);
    g.out = map_->publish(pose, res, size, timed ? now : std::numeric_limits<double>::quiet_NaN());
    if (std::isnan(last_taken_)) g.sight = Sight::NEVER;
    else if (!timed) g.sight = Sight::NO_TIME;
    else if (now - last_taken_ <= params_.blind_s + 1e-6) g.sight = Sight::LIVE;
    else g.sight = g.refused ? Sight::REFUSED : Sight::STALE;
    if (g.valid()) return g;
    Out& o = g.out;                                 // somebody may stand there now: what was clear is unknown
    for (size_t i = 0; i < o.cls.size(); ++i) {
        if (o.cls[i] != FLOOR && o.cls[i] != RAMP) continue;
        o.cls[i] = o.class_conf[i] = o.elevation_conf[i] = 0;
        o.height_band[i] &= uint8_t(~1u);
        o.elevation[i] = -32768; o.step[i] = -128; o.sigma[i] = 255;
    }
    return g;
}

void Map::pump(uint64_t now_ns, const PoseAt& pose_at) {
    pairer_.pump(now_ns, [&](const frame::Header& h, const std::vector<frame::Part>&, const frame::Delivery& d) { return take(h, d, pose_at); });
}

// A new map beside the accepted one, which it replaces only with a frame it took.
Update Map::start_over(const Frame& f, const Pose& pose, double t, bool mono) {
    auto next = std::make_unique<Memory>(rig_, params_);
    const Update u = next->update(f, pose, t, mono);
    if (u == Update::ACCEPTED) { map_ = std::move(next); ++epoch_; }
    return u;
}

void Map::clear() {
    pairer_.clear();
    map_ = std::make_unique<Memory>(rig_, params_);
    ++epoch_;
    refused_before_ = pairer_.stats().refused();
    last_taken_ = std::numeric_limits<double>::quiet_NaN();
}

bool Map::take(const frame::Header& h, const frame::Delivery& d, const PoseAt& pose_at) {
    const auto& v = d.view;
    Frame f;
    f.width = v.width; f.height = v.height;
    f.res = decimal(h.grid.resolution_m); f.ox = decimal(h.grid.origin_x_m); f.oy = decimal(h.grid.origin_y_m);
    f.observed = v.plane[1]; f.cls = v.plane[2]; f.class_conf = v.plane[3]; f.height_band = v.plane[4];
    f.elevation = reinterpret_cast<const int16_t*>(v.plane[5]); f.elevation_conf = v.plane[6];
    f.step = reinterpret_cast<const int8_t*>(v.plane[9]);
    f.points = v.plane[14]; f.sigma_z = v.plane[15]; f.cams = v.plane[16];
    f.stream = uint64_t(h.source);
    const double t = 1e-9 * double(h.stamp_ns);
    const bool mono = h.source != system_spr_SprSource_SprSource_SIM_TRUTH;
    Pose pose;
    if (!pose_at(h, pose)) pose.x = std::numeric_limits<double>::quiet_NaN();   // no pose: refused as BAD_POSE

    Update u;
    if (d.step == frame::Step::NEW_EPOCH) {
        u = start_over(f, pose, t, mono);
        if (u != Update::ACCEPTED) map_->interrupt();           // [D7] a refusal between two jumps, though this map never saw it
    } else {
        if (d.step == frame::Step::RESUMED) map_->resume();     // holds for this one update, taken or not
        u = map_->update(f, pose, t, mono);
        if (u == Update::POSE_JUMP && map_->relocated()) {
            u = start_over(f, pose, t, mono);
            relocations_ += u == Update::ACCEPTED;
        }
    }
    ++counts_[size_t(u)];
    if (u != Update::ACCEPTED) return false;
    unproven_ += !f.points;
    unsupported_ += obstacle_without_point(f);
    refused_before_ = pairer_.stats().refused();
    last_taken_ = t;
    return true;
}

}  // namespace ara::spr::terrain
