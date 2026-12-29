// spr_terrain_geometry_test — nothing is compared across the window's border (HAND-OWNED).
#include "test/terrain_fixture.hh"

using namespace terrain_fixture;

namespace {

// Floors at the window's two edges, 0 cm and 30 cm, are 16 m apart: no kerb and no step between them.
void the_border_is_the_end() {
    for (bool along_y : {false, true}) {
        Scene s;
        auto P = [&](int i) { return along_y ? size_t(i) * N + 80 : size_t(80) * N + size_t(i); };
        for (int i : {0, 1, 2, 3, 4, 155, 156, 157, 158, 159}) { Obs o; o.sigma = 1; o.elev = i > 100 ? 30 : 0; s.set(P(i), o); }
        t::Memory m(kRig);
        for (int k = 0; k < 8; ++k) m.update(s.frame(), {}, 0.1 * k);
        const auto o = m.publish({});
        for (int i : {0, 159}) CHECKF(o.cls[P(i)] == 1 && o.step[P(i)] == 0, "edge %d: class %d step %d", i, o.cls[P(i)], o.step[P(i)]);
    }
}

}  // namespace

int main() {
    the_border_is_the_end();
    return finish("spr_terrain_geometry_test");
}
