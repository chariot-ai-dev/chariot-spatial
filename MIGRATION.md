# Migration record: spr (SPR core, terrain) → chariot-spatial

Format: [chariot-docs migration](https://github.com/chariot-ai-dev/chariot-docs/blob/main/migration/README.md). Verification: VT-01 (G0) and VT-02 (G1) in CH-VV-001.

| Field | Content |
|---|---|
| Source | perotheia-packages/spr, branch `main`, `5dd0c623b344a5aa6eb852258687f4e20025b27f` (2026-11-23). `main` contains every branch except `perception-ext` (3 commits: SprObject probabilities and covariance, P10), which is not taken; that is an owner decision. |
| Destination | chariot-ai-dev/chariot-spatial: `spr/`, `terrain/`, `test/`, `docs/` |
| Split method | `git filter-repo --paths-from-file` on a fresh clone, keeping 12 paths: `src/impl/{spr_wire.hh, spr_frame.hh, spr_frame.cc, spr_range.hh, spr_terrain.hh, spr_terrain.cc, spr_frame_test.cc, spr_compat_test.cc, spr_range_test.cc, spr_terrain_test.cc}`, `docs/SPR.md`, `docs/SPR-EXTENSIONS.md`. 38 commits, merged with `--allow-unrelated-histories`. filter-repo rewrites SHAs. The path list and the old-to-new commit map are kept in this repository: [`docs/migration/spr-5dd0c62.paths`](docs/migration/spr-5dd0c62.paths) and [`docs/migration/spr-5dd0c62.commit-map`](docs/migration/spr-5dd0c62.commit-map) (38 kept commits). The restructure is its own commit (moves and include paths only). |
| Where the rest goes | The schema (`system/spr/package.art` without nodes) is in chariot-contracts (its MIGRATION.md, "the SPR schema"). Truth, recording, replay, the rig, lanes and relations go to chariot-workbench, with the nodes SprTruth, SprLaneTruth, SprRecorder, SprReplayer, SprRigRecorder, SprRigReplayer and SprProducer. SprPerceptFront goes to chariot-perception. SprConsumer and SprTerrain (the nodes) come here in a later step. |
| Not migrated | `spr_stereo` (host OpenCV: `/usr/include/opencv4`, `-lopencv_*`; see `stereo/README.md`), its test and `spr_stereo_rig`. |
| Licence | No licence file in the source; the code is project-owned. `license_review: pending` until the owner picks the licence. |
| Secrets | Full-history scan of the filtered history (private keys, GitHub, Hugging Face, AWS and Slack tokens, password literals, key files, IPv4 addresses): **none**. |
| Cut | Module `spr` → `chariot_spatial`. The `local_path_override`s (`../../theia`, `../contracts`) are gone: the master lock resolves chariot-contracts and, through it, Theia (ADR-006). **The RDS transport is gone from the library** (step 3 r2): `spr_frame` used only `ara::rds::Chunk`'s fields, so `Part` now holds the library's own `ChunkRef {data, size, handle}` and `Pairer::on_chunk` takes one. A node maps its transport's chunk to it and back. Without this, the build compiled and linked against the host's iceoryx through `@pero_theia//services/rds/transport:rds` (chariot-testing `ce840ea`). Theia is no longer a direct dependency. The range test's host nanopb link (`-l:libprotobuf-nanopb.a`) is gone: the runtime comes through the schema's `nanopb_codec`. Includes are `spr/…` and `terrain/…` instead of `impl/…`. `.bazelversion` 9.1.1. |
| Changed behaviour | **Grid validity** (step 3 r2, Codex): the header's grid must have a finite, positive resolution, finite origins and a non-empty size, in `make_view` and `check`. `grid::cell_center` and `grid::cell_of` refuse an invalid grid, a non-finite point or a non-finite result, and range-check before any cast. Before, header and chunk agreeing on an infinite origin passed, and `cell_of` converted a NaN to `unsigned` (UBSan float-cast-overflow). **Consumer fix**, found by VT-02. `make_view` compared the chunk's seq, stamp, width, height and profile with the header's, but not its `resolution_m` and origin. SPR.md says "the consumer checks that the chunk's table and the header's agree, field by field". A chunk with another resolution or origin was accepted, and every cell would have been placed elsewhere. It is now refused. **New API:** `spr/spr_grid.hh` converts between cells and base_link metres. |
| Compatibility | Wire unchanged: the schema is byte-identical (chariot-contracts). Namespaces (`ara::spr::frame`, `ara::spr::wire`, `ara::spr::range`) unchanged. **API change:** `Part::c` is a `ChunkRef`, not an `ara::rds::Chunk`, and `Pairer::on_chunk` takes a `ChunkRef`; the nodes (not migrated yet) convert at their edge. A producer whose chunk grid disagrees with its header was already out of contract; it is now refused. |
| Archive pointer | perotheia-packages/spr stays as is until migration acceptance. |

## VT-02 (`test/spr_vt02_test.cc`)

- **Fixture.** A pinned producer fixture (a WC frame built byte for byte from the schema) runs against the consuming library. One condition changes per case.
- **Refused:**
  - dimensions: D1, a self-consistent 159-wide grid, is refused by the profile's dimension check; D2, a chunk that disagrees with its header;
  - units (resolution in cm; chunk resolution differs from the header's);
  - frame (chunk origin one cell off; mirrored y);
  - clock and identity (stamp 1 ns off, another seq, not an SPR chunk, major version 1);
  - profile (unset; ROAD on the WC grid);
  - the unknown rule (a value on an unseen cell);
  - **an invalid grid that header and chunk agree on** (N1-N7: ±inf or NaN origin; zero, negative, NaN or infinite resolution);
  - **the conversions on their own** (T: an invalid grid, a NaN point, a point 1e30 m away, an overflowing centre, an empty grid). Each returns false and leaves its outputs untouched.
- **Accepted:**
  - the valid frame, with a known cell off the origin read both ways: (2.35, -1.15) m ↔ cell (103, 68);
  - unseen cells stay unknown in every layer the consumer reads.
- **Source mode** (SIM_TRUTH, REPLAY, a value past the enum): the library accepts the frame and passes the source on unchanged. That does **not** establish downstream admission. Whether a consumer may act on such a frame is the motion policy's decision (CH-DES-001), and it is not tested here.
- **Negative controls:**
  - without the chunk resolution/origin check, U2, F1 and F2 are ACCEPTED;
  - with the old grid code (`17066f4`/`4bed853`), N1 and N2 are accepted, the N1/N2/N3/N7 conversions and T3 succeed, and UBSan reports the NaN-to-unsigned cast at `spr_grid.hh:29`.
- **Sanitizers.** All five tests pass under `-fsanitize=undefined,float-cast-overflow` with `-fno-sanitize=enum`.
- **VT-02 for SPR is not complete** (CH-VV-001). These items are open:
  - **Incompatible fixture accepted** (observed and printed, not asserted; accepting them is a gap, not a product invariant): **G1**, the frame's semantics (no frame id: ENU numbers in the origin pass as base_link), and **G2**, the clock epoch (no epoch field: sim-time stamps pass as CLOCK_REALTIME, against SPR.md's own SIL and replay sections).
  - **Not exercised:** **G3**, calibration identity (nothing in the schema to change, so no fixture).
  - When the contract gains a field for one of these, an explicit refusal case must be added. Nothing fails by itself.
- **Open finding (enum values).**
  - SPR-EXTENSIONS P6 lets a reader accept enum values it does not know: a future class, a source past the enum.
  - nanopb decodes those values into C++ enum-typed fields. Holding a value outside the enum's range there is undefined behaviour in C++, and UBSan's enum check (`-fsanitize=enum`) reports it in these tests.
  - The conservative reading should read the raw integer. That belongs to the schema and the codegen (chariot-contracts, artheia), not to this step.

## 2026-12-29: P10 from spr perception-ext 39436fe

The branch's three commits were rebased on 5dd0c62. Its two `docs/SPR-EXTENSIONS.md` §6 commits and the test part of the P10 commit are here: `test/spr_compat_test.cc` T8 (an old reader accepts an object carrying every P10 field) and T9 (every P10 value round-trips). The schema is in chariot-contracts 78eeec1. The original author is kept. All 7 tests pass with both repos overlaid on master 2f76334. The P10 encoded header is 245 B, against a static max of 14,197 B.

## Follow-ups owned here

- **Node migration (SprConsumer, SprTerrain):** the RDS adapter converts `ara::rds::Chunk` ↔ `ChunkRef`. It must
  keep RDS's `taken_ns` for release tracing (`THEIA_RDS_TRACE`), which `ChunkRef` does not carry (Codex, step 3).
  It also needs RDS, which builds against the host's iceoryx today (an owner question).
- **Out-of-range enum values** (above): open. The excluded enum sanitizer means defined behaviour for an unknown
  source or class is not claimed.
- Stereo: after a pinned OpenCV.

## Evidence
- **Current (step 3 r2, Codex PASS):** [chariot-testing runs/2026-12-28-chariot-276a534-spatial-scope.md](https://github.com/chariot-ai-dev/chariot-testing/blob/b9308b9bd3b98b873a764310f7b977fdc5aea6c0/runs/2026-12-28-chariot-276a534-spatial-scope.md), fresh clones of master `276a534` (this repository at `912e5e3`).
  - VT-01 PASS: spatial-scope 47 nodes and 58 edges, no spatial→theia edge; contracts-scope 79/89.
  - G0 cold, no rc: `@chariot_spatial//test:all` 5/5 PASS (776 actions). The exceptions are the host C/C++ toolchain, libc and the nanopb plugin's first-stage python3. No iceoryx or RDS anywhere (aquery, `.d` files, ldd, cquery).
  - VT-02: 27 covered cases PASS; G1/G2 OPEN, G3 NOT EXERCISED.
  - The negative control fails exactly N1/N2, the N1/N2/N3/N7 conversions and T3.
  - UBSan 7/7 clean.
- For step 3 it replaces the records below, which stay true for their own master `99e1d04`. One of them, the spatial G0 row of 9b05e5d, was withdrawn as FAIL in [ce840ea](https://github.com/chariot-ai-dev/chariot-testing/commit/ce840ea): it compiled and linked the host's iceoryx through RDS.
- Earlier run record (chariot-tester, fresh clones of master `99e1d04`): [chariot-testing runs/2026-12-28-chariot-99e1d04-spatial-scope.md](https://github.com/chariot-ai-dev/chariot-testing/blob/9b05e5dad367c9bf915f3243dd9ec870e94a1181/runs/2026-12-28-chariot-99e1d04-spatial-scope.md).
  - VT-01 PASS for spatial-scope (59 nodes, 71 edges) and contracts-scope (79/89).
  - Hermetic cold check (no home or system rc, no caches): `@chariot_spatial//test:all` 5/5 PASS.
  - VT-02 PASS, with 3 GAPs open.
  - The negative control, repeated on an overlay build, fails exactly U2, F1 and F2.
