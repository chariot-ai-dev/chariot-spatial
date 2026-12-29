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

## 2026-12-29: behaviour changed after the migration

After an independent review of this code. The wire and the schema are unchanged.

- **Terrain memory.** It is no longer cell for cell the numpy reference. The rules that differ, the reason and the test of each: [`terrain/README.md`](terrain/README.md). For the SprTerrain node when it moves here:
  - `update` returns a result. Every result but `ACCEPTED` left the memory untouched. A relocalisation, a new clock epoch or another source needs a new map, a long pause `resume()`. The node does neither itself: it uses `terrain::Map` (`terrain/spr_map.hh`), which holds the pairer and swaps maps only with an accepted frame.
  - Inferred floor is no longer class FLOOR: it is class 0 with `observed` 254. Unknown is class 0, whatever `observed` says.
  - `objects(min_cells, now)` takes the time, as `publish` does. `Params::max_gap_s` is gone; `Params::cadence` replaces it.
  - Set `Frame::stream` from the producer, run, clock and calibration. Pass `Frame::elevation_conf` and `Frame::step` when the frame has them.
  - Publish with the time (`now`), on the clock of the stamps, so that a stopped stream ages.
  - Fill the header's origin from `Out::origin`. `elevation_conf` comes from `Out` too.
- **Frame checks.** `make_view` and `check` now refuse what they used to accept or read out of bounds: any count beyond its array, a frame without layers or chunks, a chunk longer than its buffer, planes that overlap, a scale or offset that is not the catalogue's, any mover, object or boundary value that is not finite, and a value of layers 12 to 18 on an unseen cell.
- **Pairer.** **API change:** the callback takes a third argument, `Delivery` (the checked view, and how the frame follows the last one), and returns whether the consumer took the frame. `pump` runs `check_frame` itself. A complete frame that is broken, stale, published in the future, or whose stamp does not follow is counted and **not delivered**; before, it was delivered. Stamp and source are committed only for a frame the consumer took. The constructor takes the producer's `Cadence` (`spr/spr_cadence.hh`, 0.01 to 1 s a frame). A stamp more than 5 periods off or another source is believed only when three frames in a row agree. `clear()` starts a new run. A transport that gives no chunk size (`ara::rds` gives 0) must pass the size of its pool, `pool_bytes`; otherwise its chunks are refused.
- **Fixtures.** `spr_vt02_test` called class 5 a person; 5 is a wall, 9 a person. Its STEP scale was 1, not the catalogue's 0.01.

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

| Field | Content |
|---|---|
| Source | perotheia-packages/spr, branch `perception-ext`, `39436fef68c5b8039607dd363cde55bd8c0fa1f0`: three commits on `0d7cbdfa35b854b0c3f0887c3ecb742e6e4b7ad5` (`b6f397101b80483a65799a5202cf55b80cd0351d`, `1740c2afce911189b411cd57077fee29975d0a23`, `39436fef68c5b8039607dd363cde55bd8c0fa1f0`). Paths: `docs/SPR-EXTENSIONS.md`, `src/impl/spr_compat_test.cc`, `system/spr/package.art`. Replaces "not taken" in the Source row above. |
| Destination | `docs/SPR-EXTENSIONS.md` and `test/spr_compat_test.cc` here (46ac402, 8239bed, 01ca8b1). The schema is in chariot-contracts 78eeec1 (commit map below). |
| Split method | Rebased on 5dd0c62 without conflicts, then each part applied to the repository that owns its path. No squash. 39436fe is split one-to-two: its test hunk is 01ca8b1 here (path `src/impl/` → `test/`, as in the restructure), its `package.art` hunk is chariot-contracts 78eeec1. Author and author date kept. The intermediate rebased SHAs are not kept; the map uses the original branch SHAs. |
| Removed / generated | None here. The regenerated `spr.proto`/`spr.options` are in chariot-contracts 78eeec1. |
| Licence | No licence file in the source (`39436fe`, `5dd0c62`); the org licence is an open owner decision. `license_review: pending` in the master lock. |
| Secrets | The three source commits (messages and diffs), the full content of every file they touch at those commits, and the diffs of the four destination commits (46ac402, 8239bed, 01ca8b1; chariot-contracts 78eeec1): **none** (scan below). |
| Compatibility | Master [`08d7b8c`](https://github.com/chariot-ai-dev/chariot/commit/08d7b8c7f19bef788ed95256652229b190cedd3a) pins this repository at `23213e0` and chariot-contracts at `ca8e8bd`; the pins are the same at `3c4e107` and `74aa5b3`. Current run record: [chariot-testing 8971afb runs/2026-12-29-chariot-3c4e107-cold-g0.md](https://github.com/chariot-ai-dev/chariot-testing/blob/8971afb7e3659933039ecf70353461a0d8cb3f6a/runs/2026-12-29-chariot-3c4e107-cold-g0.md): cold G0 PASS at master 3c4e107, `@chariot_spatial//test:all` 5/5 (spr_compat_test carries T8/T9), `@chariot_contracts//test:all` 2/2. Earlier: the master lock bump [`74aa5b3`](https://github.com/chariot-ai-dev/chariot/commit/74aa5b3520131a95d23994a83da5666614373189), 7/7 uncached. |
| Archive pointer | perotheia-packages/spr (`https://github.com/perotheia-packages/spr.git`), branch `perception-ext` at `39436fe`, kept read-only until migration acceptance. This is policy only: the GitHub archive flag is not set. |

Commit map, both destinations:

| spr `perception-ext` | chariot-contracts | chariot-spatial | Relation | Content check |
|---|---|---|---|---|
| `b6f397101b80483a65799a5202cf55b80cd0351d` (§6 worked example) | none | `46ac402481501fac2c3febeea416a2802c1b8db7` | one-to-one | patch-id `3e095d7c…` and `docs/SPR-EXTENSIONS.md` blob `f686a3fa…` on both sides |
| `1740c2afce911189b411cd57077fee29975d0a23` (§6 P10 revision) | none | `8239bed71f8241189395c0a57e65a53ff0d8f149` | one-to-one | patch-id `5d0c50f4…` and blob `efa7c7e2…` on both sides |
| `39436fef68c5b8039607dd363cde55bd8c0fa1f0` (P10 schema, T8/T9) | `78eeec18b15e40995308bfeb8d126c87b804dc56` (`system/spr/package.art`) | `01ca8b19511897c5be2a6145b77b3d78c4a05fd6` (`src/impl/spr_compat_test.cc` → `test/spr_compat_test.cc`) | one-to-two split | `package.art` patch-id `4a8bc89b…` on both sides. Test: the 52 non-blank added lines hash to sha256 `ab00881e…` on both sides; the context differs only by the restructure's include paths (`impl/` → `spr/`) |
| none | `ca8e8bd117322c8ade4c3a0632878dd786086aea` | `23213e0aa6d5f16c124d1effe46c38fb7fde2a19` | record only | `MIGRATION.md` |

The codegen check (the regenerated `spr.proto`/`spr.options` are byte-identical to the rebased source's) is in chariot-contracts MIGRATION.md, P10 section.

Method (pascal, 2026-12-29; `$SPR` a clone of perotheia-packages/spr, `$S` this repository, `$C` chariot-contracts):

```sh
# messages, author and author date
git -C $SPR log --format='%H %an %ad %s' --date=iso-strict 0d7cbdf..origin/perception-ext
git -C $S   log --format='%H %an %ad %s' --date=iso-strict 1be624b..23213e0
git -C $C   log --format='%H %an %ad %s' --date=iso-strict 7d55e6b..ca8e8bd
# per-file patch-id and blob hash
pid() { git -C $1 show $2 -- $3 | git patch-id --stable; }
pid $SPR b6f3971 docs/SPR-EXTENSIONS.md;  pid $S 46ac402 docs/SPR-EXTENSIONS.md   # 3e095d7c…
pid $SPR 1740c2a docs/SPR-EXTENSIONS.md;  pid $S 8239bed docs/SPR-EXTENSIONS.md   # 5d0c50f4…
pid $SPR 39436fe system/spr/package.art;  pid $C 78eeec1 system/spr/package.art   # 4a8bc89b…
git -C $SPR rev-parse b6f3971:docs/SPR-EXTENSIONS.md; git -C $S rev-parse 46ac402:docs/SPR-EXTENSIONS.md   # f686a3fa…
git -C $SPR rev-parse 1740c2a:docs/SPR-EXTENSIONS.md; git -C $S rev-parse 8239bed:docs/SPR-EXTENSIONS.md   # efa7c7e2…
git -C $SPR show 39436fe -- src/impl/spr_compat_test.cc | grep '^+[^+]' | sha256sum   # ab00881e…
git -C $S   show 01ca8b1 -- test/spr_compat_test.cc     | grep '^+[^+]' | sha256sum   # ab00881e…
```

Secret scan: `git -C $SPR show b6f3971 1740c2a 39436fe`, `git show <commit>:<file>` for every file those commits touch, `git -C $S show 46ac402 8239bed 01ca8b1` and `git -C $C show 78eeec1`, each searched with `grep -cE` for PEM private keys; GitHub, Hugging Face, AWS, Slack, OpenAI-style and Google API keys; password, secret, token and API-key assignments; signed-URL parameters (`X-Amz-Signature`, `X-Amz-Credential`, `sig=`, `token=`, `Signature=`); private IPv4 ranges (10/8, 172.16/12, 192.168/16); home-directory paths; `claude.ai`; `.pem`, `.key`, `.p12` names. Result: 0 hits. Also 0 IPv4 addresses of any range and 0 URLs. A planted positive control hit 5/5. gitleaks and trufflehog are not installed on pascal.

## Follow-ups owned here

- **Node migration (SprConsumer, SprTerrain):** the RDS adapter converts `ara::rds::Chunk` ↔ `ChunkRef`. It must
  keep RDS's `taken_ns` for release tracing (`THEIA_RDS_TRACE`), which `ChunkRef` does not carry (Codex, step 3).
  It also needs RDS, which builds against the host's iceoryx today (an owner question).
- **SprTerrain's rig: do not migrate its defaults.** The prototype node uses the library's `default_rig()` when its
  `rig` parameter is empty or unreadable, and the parameter's own default in `system/spr/package.art` holds the same
  old camera poses. Both hide a wrong rig. `default_rig()` is removed here, and so is the default argument of
  `terrain::Memory` (interface change, 2026-12-29). The migrated node gets the rig from its configuration, without a
  default, and does not start when the rig is missing, unreadable or incomplete. The chair's poses are generated by
  the master (`config/geometry/cameras/rig_poses.json`); a replay uses the rig of its recording.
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
