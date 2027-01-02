# chariot-spatial

Spatial representation: SPR libraries, terrain, stereo.

| | |
|---|---|
| Boundary | L2 spatial |
| Governing docs | [CH-DES-003-spatial-representation](https://github.com/chariot-ai-dev/chariot-docs/blob/main/design/CH-DES-003-spatial-representation.md) |
| Layout decision | [ADR-005](https://github.com/chariot-ai-dev/chariot-docs/blob/main/adr/ADR-005-repository-layout-and-locks.md), [CH-ARC-002](https://github.com/chariot-ai-dev/chariot-docs/blob/main/architecture/CH-ARC-002-platform-and-repositories.md) |
| Prototype provenance | spr@5dd0c62 (SPR core, terrain; history kept); still to come: SprStereo, the consumer nodes, road/core/odom_history.hh, planner RangeTracker |
| Status | SPR core and terrain migrated; see [MIGRATION.md](MIGRATION.md). Stereo is deferred (host OpenCV). |

## Layout

| Path | Purpose |
|---|---|
| `spr/` | pure SPR library (allowlisted for perception, motion, hmi): `spr_wire` the chunk layout; `spr_frame` the frame view, its structural and contract checks, the header/chunk pairer; `spr_cadence` the producer's period; `spr_grid` cells and base_link metres both ways; `spr_range` the range-set checker |
| `terrain/` | `spr_terrain`: the terrain memory library; `spr_map`: from packets to that memory, with the pairer (the SprTerrain node and odometry history come later). **Interface change (2026-12-29):** there is no default rig. `Memory` takes the camera poses from its caller and throws `std::invalid_argument` on an empty rig or a pose that is not finite. `update` can refuse a frame and says why; `Map` handles a relocalisation, a new run or another source. What a published cell means: [terrain/README.md](terrain/README.md) |
| `ground/` | `PoseHistory`: where the chair was at a past time. `GroundMap`: the network's views as cells on the ground, in the odometry frame. `SectorWatch`: may the chair go this way, by the age of the pictures. [ground/README.md](ground/README.md) |
| `tracks/` | `Tracker`: persons and other moving things of all cameras as one list in the odometry frame, each look put in at its own capture time; `Tracker::modes`: goes on, left, right, stops. `StereoPair`: the distance of one followed person from two full-lens pictures. Tests with g++ alone: `tracks/test/build.sh` |
| `stereo/` | SprStereo and range tracking: not migrated yet (it builds against the host's OpenCV) |
| `objects3d/` | reference implementation (Python, not built): static side objects from masks and odometry |
| `test/` | unit and contract tests; `spr_vt02_test` is VT-02 for the SPR consumer |
| `docs/` | `SPR.md` (the representation), `SPR-EXTENSIONS.md` (how it grows compatibly) |

## Rules

- Depends only on `chariot-contracts`, the pinned platform (Theia/Artheia), and libraries approved in `chariot/manifests/dependencies.yaml`. No production dependency on chariot-workbench, chariot-testing or chariot-learning.
- System compositions live in the `chariot` master, not here.
- No binaries, model weights, datasets or key material in Git: artefacts are referenced by id and hash.

## Build and test

Through the chariot master (profile `spatial-scope`; guide `build` of the chariot skill). A developer build
here needs an untracked `.bazelrc.user` from `chariot/scripts/lock.py dev-flags` that overrides `pero_theia` and
`chariot_contracts`; then `bazel test //...`.

## Licence

Apache-2.0 ([LICENSE](LICENSE)). `terrain/spr_terrain.{cc,hh}` is a C++ port of `semantic_world/terrain.py` from
[metis-worlds](https://github.com/metis-lang-dev/metis-worlds), Apache-2.0.
