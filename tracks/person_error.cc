#include "tracks/person_error.hh"

#include <cmath>
#include <cstdio>
#include <cstring>

namespace tracks {

PersonError read_person_error(const char* path, std::string& why) {
    why.clear();
    std::FILE* f = path && *path ? std::fopen(path, "r") : nullptr;
    if (!f) { why = std::string("no file of the network's error of persons (") + (path ? path : "") + "): wide values are used, and people are told wider than they are"; return {}; }
    PersonError e; e.n = 0; e.reserve = 0;
    int line = 0; bool head = false, like = false; const char* bad = nullptr;
    char s[256];
    while (!bad && std::fgets(s, sizeof s, f)) {
        ++line;
        if (!std::strchr(s, '\n') && !std::feof(f)) { bad = "line too long"; break; }
        if (char* c = std::strchr(s, '#')) *c = 0;
        char word[32], more[2]; double a = 0, b = 0, c = 0;
        if (std::sscanf(s, "%31s", word) != 1) continue;
        if (!head) {
            if (std::sscanf(s, "%31s %lf %1s", word, &a, more) != 2 || std::strcmp(word, "person_error") || a != 1) bad = "does not begin with person_error 1";
            head = true;
        } else if (!std::strcmp(word, "sigma")) {
            if (std::sscanf(s, "%31s %lf %lf %1s", word, &a, &b, more) != 3) bad = "sigma wants two numbers";
            else if (e.n == 8) bad = "more than 8 sigma lines";
            else if (!(a > 0 && a <= 50) || (e.n && !(a > double(e.at[e.n - 1]) + 1e-3))) bad = "distances must rise";
            else if (!(b >= 0.03 && b <= 1)) bad = "sigma outside 0.03 to 1";
            else { e.at[e.n] = float(a); e.sigma[e.n++] = float(b); }
        } else if (!std::strcmp(word, "likeness")) {
            if (like || std::sscanf(s, "%31s %lf %1s", word, &a, more) != 2 || !(a >= 0 && a <= 0.98)) bad = "likeness wants one number, 0 to 0.98, once";
            else { e.likeness = a; like = true; }
        } else if (!std::strcmp(word, "drawn")) {
            if (std::sscanf(s, "%31s %lf %lf %lf %1s", word, &a, &b, &c, more) != 4 || !std::isfinite(a + b + c)) bad = "drawn wants three numbers";
        } else bad = "unknown word";
    }
    if (!bad && std::ferror(f)) bad = "cannot be read";
    std::fclose(f);
    if (!bad && !head) bad = "empty";
    if (!bad && e.n < 2) bad = "fewer than 2 sigma lines";
    if (!bad && !like) bad = "no likeness";
    if (!bad) return e;
    why = std::string(path) + ", line " + std::to_string(line) + ": " + bad + "; wide values are used, and people are told wider than they are";
    return {};
}

}  // namespace tracks
