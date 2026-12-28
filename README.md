# chariot-spatial

Spatial representation: SPR libraries, terrain, stereo.

| | |
|---|---|
| Boundary | L2 spatial |
| Governing docs | [CH-DES-003-spatial-representation](https://github.com/chariot-ai-dev/chariot-docs/blob/main/design/CH-DES-003-spatial-representation.md) |
| Layout decision | [ADR-005](https://github.com/chariot-ai-dev/chariot-docs/blob/main/adr/ADR-005-repository-layout-and-locks.md), [CH-ARC-002](https://github.com/chariot-ai-dev/chariot-docs/blob/main/architecture/CH-ARC-002-platform-and-repositories.md) |
| Prototype provenance | spr; road/core/odom_history.hh; planner RangeTracker |
| Status | Skeleton. No code migrated yet; each move is its own PR with a [migration record](https://github.com/chariot-ai-dev/chariot-docs/blob/main/migration/README.md). |

## Layout

| Path | Purpose |
|---|---|
| `spr/` | pure SPR library: grid, layers, unknown/stale semantics (allowlisted for perception, motion, hmi) |
| `terrain/` | SprTerrain and odometry history |
| `stereo/` | SprStereo and range tracking |
| `test/` | unit and contract tests |

## Rules

- Depends only on `chariot-contracts`, the pinned platform (Theia/Artheia), and libraries approved in `chariot/manifests/dependencies.yaml`. No production dependency on chariot-workbench, chariot-testing or chariot-learning.
- System compositions live in the `chariot` master, not here.
- No binaries, model weights, datasets or key material in Git: artefacts are referenced by id and hash.
