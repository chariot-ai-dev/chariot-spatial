# Migration record: spr (SPR core, terrain) → chariot-spatial

Format: [chariot-docs migration](https://github.com/chariot-ai-dev/chariot-docs/blob/main/migration/README.md). Verification: VT-01 (G0) and VT-02 (G1) in CH-VV-001.

| Field | Content |
|---|---|
| Source | perotheia-packages/spr, branch `main`, `5dd0c623b344a5aa6eb852258687f4e20025b27f` (2026-11-23). `main` contains every branch except `perception-ext` (3 commits: SprObject probabilities and covariance, P10), which is not taken; that is an owner decision. |
| Destination | chariot-ai-dev/chariot-spatial: `spr/`, `terrain/`, `test/`, `docs/` |
| Split method | `git filter-repo --paths-from-file` on a fresh clone, keeping 12 paths: `src/impl/{spr_wire.hh, spr_frame.hh, spr_frame.cc, spr_range.hh, spr_terrain.hh, spr_terrain.cc, spr_frame_test.cc, spr_compat_test.cc, spr_range_test.cc, spr_terrain_test.cc}`, `docs/SPR.md`, `docs/SPR-EXTENSIONS.md`. 38 commits, merged with `--allow-unrelated-histories`. filter-repo rewrites SHAs. Its commit map stays in the chariot root's dev scratch until review. The restructure is its own commit (moves and include paths only). |
| Where the rest goes | The schema (`system/spr/package.art` without nodes) is in chariot-contracts (its MIGRATION.md, "the SPR schema"). Truth, recording, replay, the rig, lanes and relations go to chariot-workbench, with the nodes SprTruth, SprLaneTruth, SprRecorder, SprReplayer, SprRigRecorder, SprRigReplayer and SprProducer. SprPerceptFront goes to chariot-perception. SprConsumer and SprTerrain (the nodes) come here in a later step. |
| Not migrated | `spr_stereo` (host OpenCV: `/usr/include/opencv4`, `-lopencv_*`; see `stereo/README.md`), its test and `spr_stereo_rig`. |
| Licence | No licence file in the source; the code is project-owned. `license_review: pending` until the owner picks the licence. |
| Secrets | Full-history scan of the filtered history (private keys, GitHub, Hugging Face, AWS and Slack tokens, password literals, key files, IPv4 addresses): **none**. |
| Cut | Module `spr` → `chariot_spatial`. The `local_path_override`s (`../../theia`, `../contracts`) are gone: the master lock resolves Theia and chariot-contracts (ADR-006). The range test's host nanopb link (`-l:libprotobuf-nanopb.a`) is gone: the runtime comes through the schema's `nanopb_codec`. Includes are `spr/…` and `terrain/…` instead of `impl/…`. `.bazelversion` 9.1.1. |
| Changed behaviour | **One consumer fix**, found by VT-02. `make_view` compared the chunk's seq, stamp, width, height and profile with the header's, but not its `resolution_m` and origin. SPR.md says "the consumer checks that the chunk's table and the header's agree, field by field". A chunk with another resolution or origin was accepted, and every cell would have been placed elsewhere. It is now refused. **New API:** `spr/spr_grid.hh` converts between cells and base_link metres. |
| Compatibility | Wire unchanged: the schema is byte-identical (chariot-contracts). Namespaces (`ara::spr::frame`, `ara::spr::wire`, `ara::spr::range`) unchanged. A producer whose chunk grid disagrees with its header was already out of contract; it is now refused. |
| Archive pointer | perotheia-packages/spr stays as is until migration acceptance. |

## VT-02 (`test/spr_vt02_test.cc`)

- **Fixture.** A pinned producer fixture (a WC frame built byte for byte from the schema) runs against the consuming library. One condition changes per case.
- **Refused:**
  - dimensions (header and chunk);
  - units (resolution in cm; chunk resolution differs from the header's);
  - frame (chunk origin one cell off; mirrored y);
  - clock and identity (stamp 1 ns off, another seq, not an SPR chunk, major version 1);
  - profile (unset; ROAD on the WC grid);
  - the unknown rule (a value on an unseen cell).
- **Accepted:**
  - the valid frame, with a known cell off the origin read both ways: (2.35, -1.15) m ↔ cell (103, 68);
  - unseen cells stay unknown in every layer the consumer reads.
- **Recorded decision.** Source mode (SIM_TRUTH, REPLAY, a value past the enum) is accepted, and the source is passed on unchanged. Whether to act on it belongs to the motion policy (CH-DES-001).
- **Negative control.** Without the fix, U2, F1 and F2 are ACCEPTED and the test fails.
- **GAPs.** The schema carries no field for these, so no consumer can refuse them. They are open contract questions for chariot-docs (CH-DES-003):
  - **G1:** the frame's semantics. There is no frame id, so ENU numbers in the origin pass as base_link.
  - **G2:** the clock epoch. There is no epoch field. SPR.md says CLOCK_REALTIME, but its own SIL and replay sections stamp frames with sim time and the replay's clock.
  - **G3:** calibration identity.

## Evidence
- Run record (chariot-tester, fresh clones of master `99e1d04`): [chariot-testing runs/2026-12-28-chariot-99e1d04-spatial-scope.md](https://github.com/chariot-ai-dev/chariot-testing/blob/9b05e5dad367c9bf915f3243dd9ec870e94a1181/runs/2026-12-28-chariot-99e1d04-spatial-scope.md).
  - VT-01 PASS for spatial-scope (59 nodes, 71 edges) and contracts-scope (79/89).
  - Hermetic cold check (no home or system rc, no caches): `@chariot_spatial//test:all` 5/5 PASS.
  - VT-02 PASS, with 3 GAPs open.
  - The negative control, repeated on an overlay build, fails exactly U2, F1 and F2.
