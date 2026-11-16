# SPR extensibility: a review against SpatialBEV, and a proposal (opus, s-8d6f1fb4 track 1, v0.1, 2026-11-16)

**Status: a PROPOSAL for bond002 (owner of SPR.md, subject s-483d474c) and pascal. Nothing here is built.** It
reviews SPR.md and the `.art` as built (spr day0 0930fe9) against AirLab's SpatialBEV and against what camera
perception (percept, track 2) will emit, and proposes how SPR grows by extra channels without breaking a consumer.
The contract part, once agreed, lands in `perotheia-packages/contracts` through bond001 as usual.

## 1. SpatialBEV, read for its representation (2026-11-16)

Nye et al., "Structured Perception Representations for Off-road Dynamics Learning", CoRL 2026, arXiv 2610.22900
(project page + HTML; items marked (sum.) were read from a summary of the appendix, not verbatim).

| | SpatialBEV | SPR (road profile) |
|---|---|---|
| extent, cell | 100 m x 100 m at 0.40 m, ego-centred scrolling grid (sum.) | 80 m x 80 m at 0.40 m, base_link |
| geometry | elevation + surface normals ("4 terrain" channels, sum.), elevation clipped ±10 m | `elevation`, `slope_x/y` (= the normal, as a gradient), `step`, `height_band` |
| semantics | 32 VFM feature channels (c-RADIOv3 + SigLIP2 adaptor, domain PCA, sum.) | `class` (enum) + `class_conf` |
| unknown | not stated | per layer, by value; `observed` |
| memory | accumulated over time (LiDAR + odometry voxel map) | none (principle 3): memory is the semantic map's |
| consumer | LSTM dynamics; the map is sampled BILINEARLY at a tyre-track footprint (2 tracks 1 m apart, 4 x 0.42 m, 10 x 2 points) and encoded to a 32-d context per step | the planner's terrain variant samples under the wheels (SPR.md §6) |
| code | "coming soon", no licence | ours |

What this says for SPR:
- **The geometry side already matches** (elevation + normals ~ elevation + slopes; same cell size). No core
  layer is missing for a SpatialBEV-style consumer except, optionally, per-cell elevation spread.
- **Its strength is the learned feature channels.** SPR's principle 2 forbids opaque features in the CONTRACT,
  and should keep doing so; but a learned consumer (a dynamics model, a learned cost) needs a sanctioned place
  to receive them. That place is what is missing (§3, P5).
- **Its map is the fused one.** A SpatialBEV-like model belongs downstream of the semantic map (or reads the
  frame's terrain for "now", as SPR §6 already plans), so the frame stays memoryless.

## 2. What breaks today when SPR grows (found in the code, spr day0 0930fe9)

| # | where | what happens |
|---|---|---|
| B1 | `spr_frame.cc check()`, `tools/spr_rec.py` | `version != 0` refuses the frame: ANY version bump refuses every frame in every old consumer, against SPR.md §1.7 ("a layer is added by a minor version") |
| B2 | `make_view()` | a layer id not in `kLayers` fails ("dtype/unknown not the spec's"): a new layer in a producer stops old consumers |
| B3 | `frame::View` | `plane[12]` indexed by layer id: ids above 11 cannot be represented; the replayer refuses unknown names |
| B4 | `SprDtype` | U8 / I8 / I16 only, one value per cell: no vector-valued cells, no F16 |
| B5 | caps | 16 layers (11 used, 5 left); `road` with all 11 = 94 % of the 512 KiB pool: one more I16 layer needs the next pool |
| B6 | `SprClass` in the `class` plane | a value beyond 13 (e.g. the TERRAIN percept needs, sent as FLOOR today) has no defined reading for an old consumer |
| B7 | `SprObject`, `SprMover` | one `cls` + `class_conf`, not the class distribution SPR.md §2.3 promises (the semantic map's SuperMap rule 2 needs it); movers carry no existence / class confidence |
| B8 | the header | ~3 KB used of the pg broadcast's 8 KiB; movers 32 + objects 32 + boundaries 16 at their caps decide the headroom, not measured at the caps |

New nanopb fields are already safe (old decoders skip them, SPR.md §2): the header side extends; the CHUNK side
and the checker do not.

## 3. Proposal

**P1 Version = major.minor.** `version = major << 16 | minor` (today's 0 is 0.0, so nothing re-encodes). A
consumer accepts its own major and ANY minor; a minor adds, never changes meaning; a major is a new contract.
Same in the chunk header and `spr_rec.py`.

**P2 Layer id space.**
| ids | what | rule |
|---|---|---|
| 1-127 | CORE: SPR.md §2.2's catalogue | added by a minor bump, never re-meant; a profile may require them |
| 128-191 | EXTENSION: physical, named, with a unit and an unknown value, registered in `docs/spr-layers.yaml` | never required by a profile; may graduate to core under a new id |
| 192-255 | FEATURE: opaque per-cell vectors (P5) | never required, no physical meaning promised, keyed |

**The consumer's rule: a layer it does not know is SKIPPED, never refused.** It refuses only a malformed table
(alignment, overlap, size, outside the chunk: checked for every layer, known or not, because the table is
self-describing) or a missing REQUIRED layer. `View` keys planes by id in a small map (or a 256-entry table)
instead of `plane[12]`.

**P3 Vector cells, without breaking the 16-byte table entry.** `SprChunkLayer.dtype` is a u16 holding 1..3: its
high byte becomes `channels - 1` (0 in every frame so far = one channel). New dtypes U16 = 4, F16 = 5. A
layer's region is `channels` planes of H x W, channel-major, each plane 64-byte aligned. The header's
`SprLayerDesc` gets `channels` (new field, absent = 1) and `key` (uint64, P5).

**P4 New core layers proposed now** (each justified by a producer or consumer that exists):
| id | layer | type | why |
|---|---|---|---|
| 12 | `elevation_spread` | U8, cm | max - min height of the cell's support points: SpatialBEV-style roughness at 0.4 m, and what tells a kerb cell from a ramp cell; SprTruth has the points |
| 13 | `instance` | U16 | the SprObject / SprMover id occupying the cell (0 = none): ties the grid to the lists for the semantic map's association and for the objects head (PERCEPTION.md §3a hull) |
and one `SprClass` value: `TERRAIN = 14` (percept's class 11: not drivable for the car, cautious for the chair).

**P5 Features: allowed, outside the contract.** A FEATURE layer (192-255) is a `channels` x H x W block (F16, or
U8 with scale / offset), with `key` = a hash of (producer model, projection basis, e.g. the PCA-64 of
`teacher_cache.py`). The contract checks it structurally only. It travels in a **second, optional RDS chunk**
(`/<producer>/aux`, paired by `seq` like the main one: `make_view` already takes several parts), so the contract
chunk's pool and latency are untouched and a consumer that does not open the aux stream pays nothing. A consumer
that reads features must check `key` and refuse a key it was not trained on.

**P6 Unknown enum values read conservatively.** A `class` value a consumer does not know is read as
OTHER_OBSTACLE (an obstacle: never floor); an unknown `surface` as the lowest friction class (SPR.md §4 already
says this for an absent layer); an unknown mover class as a moving obstacle. Stated in SPR.md §4 and enforced in
the checker's tests.

**P7 Lists grow by fields plus a bitmask.** New attributes are new proto fields only; each list item gets
`uint32 filled`, a bitmask of the optional attributes the producer actually set (proto3 cannot tell "0" from
"absent"). Proposed now: `SprObject.class_probs` (repeated uint32 [max_count:16], 0..255 per SprClass, the §2.3
distribution), `SprMover.exist_conf`, `SprMover.class_conf`, `SprMover.age_frames`.

**P8 Budget** (planes padded to 64 B; chunk table included):
| profile | layers | chunk | pool |
|---|---|---|---|
| road | today's truth (9) | 400,256 B | 512 KiB |
| road | all 11 | 480,256 B | 512 KiB (94 %) |
| road | all 11 + `elevation_spread` + `instance` | 600,320 B | **1 MiB** (a new pool, 16 chunks) |
| wc | all 11 + the two | 384,320 B | 512 KiB |
| road aux | 8 feature ch U8 / 16 ch F16 | 320 KB / 1.28 MB | 512 KiB / 2 MiB |
| wc aux | 16 ch F16 | 819 KB | 1 MiB |
The header: measured at the caps (B8) before any field is added; the budget is 7 KiB of the 8 KiB.

**Order of landing (the catch).** Today's consumers refuse everything new (B1, B2), so the bits above are only
forward-compatible from the release that has P1 + P2's skip rule. So: (1) consumers first (checker, View,
`spr_rec.py`, the replayer) as 0.0-compatible code that already skips and accepts minors; (2) every consumer in
carla_ws / planner / semantic rebuilt on it; (3) only then does a producer emit minor 1 or a new id.

**P9 Tests that hold it.** A v0.0 consumer given (a) a frame of minor 1, (b) an unknown core id 12, (c) an
extension id 130 with 3 channels, (d) a feature id 200 in an aux chunk, (e) class value 14: accepts all five,
reads its own layers bit-identically, maps (e) to OTHER_OBSTACLE. The same five in `spr_rec.py`. A frame with a
table entry outside the chunk is still refused.

## 4. What it changes elsewhere

- SPR.md: §1.7 (major.minor), §2 (`channels`, `key`, dtypes, aux chunk), §2.2 (two layers, id ranges), §4 (P6),
  §2.6 (the 1 MiB pool).
- contracts: SprLayerDesc, SprObject, SprMover fields; SprClass TERRAIN; SprLayer 12, 13 (verbatim via bond001).
- percept: the network's class 11 goes out as TERRAIN; the teacher's PCA-64 features may be published as an aux
  feature layer for experiments, never required.

## 5. Open for bond002 / pascal

1. P1's encoding (major << 16 | minor) vs a second field `minor` (cleaner in proto, but the chunk header has no
   spare word).
2. Whether `instance` belongs in core (P4) or extension: it is only meaningful with the lists.
3. Who owns `docs/spr-layers.yaml` (the extension registry): spr, with bond002 as the registrar.
