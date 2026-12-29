// spr_cadence.hh — how often a producer sends frames (HAND-OWNED). The one setting from which the pairer (spr_frame.hh)
// and the terrain memory (spr_terrain.hh) both derive what a plausible step of the stream's clock is, so that the two
// limits cannot contradict each other.
#pragma once

#include <cmath>

namespace ara::spr {

struct Cadence {
    double period_s = 0.1;          // between two frames, as the producer is configured
    // Slower than 1 Hz is refused: a mover's evidence lives 2 s, and one lost frame must not outlive it.
    static constexpr double kMin = 0.01, kMax = 1.0;
    bool valid() const { return std::isfinite(period_s) && period_s >= kMin && period_s <= kMax; }
    double step_s() const { return 5 * period_s; }      // the pairer believes one frame this far from the last one
    double gap_s() const { return 20 * period_s; }      // the memory takes no longer step unless resume() says so
};

}  // namespace ara::spr
