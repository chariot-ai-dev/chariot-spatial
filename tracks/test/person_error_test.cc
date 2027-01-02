// The file of the network's error: taken whole or not at all, and what is missing or nonsense gives the wide values and says why.
#include <limits>
#include "world.hh"

using tracks::PersonError;

int main() {
    const PersonError wide; std::string why;
    auto same = [](const PersonError& a, const PersonError& b) { bool s = a.n == b.n && a.likeness == b.likeness && a.reserve == b.reserve; for (int i = 0; i < a.n && s; ++i) s = a.at[i] == b.at[i] && a.sigma[i] == b.sigma[i]; return s; };
    const char* dir = std::getenv("TEST_TMPDIR"); const std::string path = std::string(dir ? dir : ".") + "/person_error_test.txt";
    auto read = [&](const std::string& text) { std::FILE* f = std::fopen(path.c_str(), "w"); CHECK(f); if (f) { std::fwrite(text.data(), 1, text.size(), f); std::fclose(f); } return tracks::read_person_error(path.c_str(), why); };

    // all numbers here are invented
    const std::string good = "# a comment\nperson_error 1\nsigma 1 0.4   # near\nsigma 3 0.2\n\nlikeness 0.5\ndrawn 99 0 0.1\n";
    const PersonError e = read(good);
    CHECK(e.reserve == 0 && PersonError{}.reserve > 0);      // only an unmeasured network is given a reserve
    CHECK(why.empty() && e.n == 2 && e.likeness == 0.5 && e.repeat() > 0.51 && e.repeat() < 0.55);      // what stays with the person is not counted here
    PersonError much = e; much.likeness = 0.8; PersonError most = e; most.likeness = 0.98;
    CHECK(much.repeat() > 2 && much.repeat() < 2.3 && most.repeat() > 20);
    CHECK(std::fabs(e.sigma_rel(2) - 0.3f) < 1e-6f && e.sigma_rel(0.2f) == 0.4f && e.sigma_rel(50) == 0.2f && e.sigma_rel(std::numeric_limits<float>::quiet_NaN()) == 0.4f);

    CHECK(same(tracks::read_person_error(nullptr, why), wide) && !why.empty());
    CHECK(same(tracks::read_person_error("", why), wide) && !why.empty());
    CHECK(same(tracks::read_person_error("/no/such/file", why), wide) && !why.empty());
    CHECK(same(tracks::read_person_error(".", why), wide) && !why.empty());      // a folder
    const std::string h = "person_error 1\n", s2 = "sigma 1 0.4\nsigma 3 0.2\n", l = "likeness 0.5\n";
    for (const std::string& bad : {std::string(), std::string("# only a comment\n"), s2 + l, "person_error 2\n" + s2 + l, h + l, h + "sigma 1 0.4\n" + l, h + s2, h + s2 + l + l, h + s2 + "likeness 1\n", h + s2 + "likeness -0.1\n", h + s2 + "likeness nan\n",
                                   h + "sigma 3 0.2\nsigma 1 0.4\n" + l, h + "sigma 1 0.4\nsigma 1 0.2\n" + l, h + "sigma 1 0\nsigma 3 0.2\n" + l, h + "sigma 1 0.001\nsigma 3 0.2\n" + l, h + "sigma 1 5\nsigma 3 0.2\n" + l, h + "sigma nan 0.4\nsigma 3 0.2\n" + l,
                                   h + "sigma 1 nan\nsigma 3 0.2\n" + l, h + "sigma 1 0.4 7\nsigma 3 0.2\n" + l, h + "sigma 1\nsigma 3 0.2\n" + l, h + s2 + l + "sgima 4 0.1\n", h + s2 + l + "drawn 1\n", h + s2 + l + std::string(400, 'x') + "\n",
                                   h + "sigma 1 .4\nsigma 2 .4\nsigma 3 .4\nsigma 4 .4\nsigma 5 .4\nsigma 6 .4\nsigma 7 .4\nsigma 8 .4\nsigma 9 .4\n" + l}) {
        const PersonError b = read(bad);
        if (!same(b, wide) || why.empty()) std::printf("taken: %s\n", bad.c_str());
        CHECK(same(b, wide)); CHECK(!why.empty());
    }
    read(h + s2 + "likeness 2\n"); std::printf("for the log: %s\n", why.c_str() + why.rfind('/') + 1); CHECK(why.find("line 4") != std::string::npos);
    std::remove(path.c_str());
    return world::result("person_error_test");
}
