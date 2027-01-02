// Course against the Python it was taken from (course_reference.txt, made by course_reference.py). Argument: that file.
#include <cstring>
#include "tracks/course.hh"
#include "world.hh"
int main(int argc, char** argv) {
    FILE* f = std::fopen(argc > 1 ? argv[1] : "tracks/test/course_reference.txt", "r");
    CHECK(f); if (!f) return 1;
    char line[400]; tracks::Course c{}; double seen = 0, worst = 0; int n = 0;
    while (std::fgets(line, sizeof line, f)) {
        double v[11];
        if (line[0] == 'w') { int w; CHECK(std::sscanf(line, "w %d %lf %lf %lf", &w, &seen, v, v + 1) == 4); c.start(v[0], v[1], 0, 0, w, seen); continue; }
        CHECK(std::sscanf(line, "%lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf", v, v + 1, v + 2, v + 3, v + 4, v + 5, v + 6, v + 7, v + 8, v + 9, v + 10) == 11);
        c.see(v[0], v[1], v[2], seen * seen, 0, seen * seen);
        double a[4]; c.at(a); ++n;
        for (int i = 0; i < 4; ++i) { worst = std::max(worst, std::fabs(c.mu[i] - v[3 + i])); worst = std::max(worst, std::fabs(a[i] - v[7 + i])); }
    }
    std::fclose(f);
    std::printf("%d measurements, largest difference %.2g\n", n, worst);
    CHECK(n > 300); CHECK(worst < 1e-6);
    return world::result("course_test");
}
