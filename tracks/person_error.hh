// person_error.hh: how wrong the network's distance of a person is. That belongs to one trained network, so it is not in
// this repository: it is read from a small file that lies beside the network's model. Without it: round, wide values.
//
// The file, text, '#' begins a comment:
//   person_error 1             first line: what it is, and the version
//   sigma D S                  2 to 8 lines, D rising: at D metres one sigma is the part S of the distance (0.03 to 1);
//                              between two lines straight, before the first and after the last the same as there
//   likeness C                 once: how alike the error is from one picture to the next, 0 (new each time) to 0.98
//   drawn D MEDIAN HALF        any number: for the drawn world of the tests only. Up to D metres the distance is wrong by
//                              MEDIAN in the middle and half of the errors lie within HALF of that, both as a part
#pragma once
#include <algorithm>
#include <string>

namespace tracks {

struct PersonError {
    // NOT measured: round, and meant to be wider than any network that is of use
    int n = 3;
    float at[8] = {1, 2, 4}, sigma[8] = {0.5f, 0.3f, 0.2f};
    // Not higher: the part that stays wrong for good is kept by the tracker apart from this (0.7 of sigma). Counted here once
    // more, the distance says next to nothing, and the chair comes too near to people more often, not less.
    double likeness = 0.6;
    // m that a person is told wider while nobody has measured the network: a reserve that is meant to be seen. 0 with a file.
    float reserve = 0.10f;

    float sigma_rel(float d) const {
        if (!(d > at[0])) return sigma[0];
        for (int i = 1; i < n; ++i) if (d < at[i]) return sigma[i - 1] + (d - at[i - 1]) / (at[i] - at[i - 1]) * (sigma[i] - sigma[i - 1]);
        return sigma[n - 1];
    }
    // so many pictures in a row count as one
    // What belongs to the person (stays, of sigma) makes pictures alike, too, and the tracker keeps it apart: only the rest counts here.
    static constexpr double stays = 0.7;
    double repeat() const {
        const double rest = 1 - stays * stays, c = std::max(0.0, (likeness - stays * stays) / rest);
        return rest * (1 + c) / (1 - c);
    }
};

// The file's values. Missing, or anything in it that is not as above: the values of PersonError{}, never a part of the
// file, and the reason in `why` for the log. why is empty when the file was taken. Call it once at the start: it reads a file.
PersonError read_person_error(const char* path, std::string& why);

}  // namespace tracks
