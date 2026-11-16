# SPR extensibility: a review against SpatialBEV, and a proposal (opus, s-8d6f1fb4 track 1, v0.2, 2026-11-16)

**Status: AGREED in substance with bond002 (owner of SPR.md; review on s-483d474c, 2026-11-16); v0.2 folds in
his three corrections and his answers to §5. **The CONSUMER half is BUILT and merged (bond002, spr day0 23b5a71:
P1 b2dda98, P2 f89e3f2, P6 d0a26af, P9 23b5a71; the P9 suite passes in full, lap replays byte-identical). The
PRODUCER half (P4 layers, TERRAIN, P5 aux) is opus's, for camera perception; carla_ws / viz / road take the new spr
at next session's pin.** It
reviews SPR.md and the `.art` as built (spr day0 0930fe9) against AirLab's SpatialBEV and against what camera
perception (percept, track 2) will emit, and proposes how SPR grows by extra channels without breaking a consumer.
The frame's messages (SprFrameHeader, SprLayerDesc, SprObject, SprMover, SprClass) live in `system.spr`, so the
changes land in spr (bond002's repo), not via contracts (only SprLaneSet / SprLaneFeed moved there, 2026-11-14).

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
| B8 | the header | (corrected by bond002) the pg cap is `kMaxPgPayload` = 65,000 B since theia 5474bf5, and a pg type whose nanopb MAX size exceeds it fails the build (static_assert): the header's budget is SprFrameHeader's static nanopb max, already checked at build time; ample room |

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
and as the first EXTENSION (bond002: meaningful only with the lists, and U16 cannot promise to hold every
producer's track id):
| id | layer | type | why |
|---|---|---|---|
| 128 | `instance` | U16 | the SprObject / SprMover id occupying the cell (0 = none): ties the grid to the lists for the semantic map's association and for the objects head (PERCEPTION.md §3a hull) |
and one `SprClass` value: `TERRAIN = 14` (percept's class 11: not drivable for the car, cautious for the chair).
TERRAIN is a PRODUCER change: SprTruth maps CARLA's Terrain tag (10) to FLOOR today and would emit 14, so it waits
for step (3) of the landing order (P6 in every consumer first).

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
| road | all 11 + `elevation_spread` (core 12) | 520,256 B | 512 KiB at 99.2 % before iceoryx's own header: take **1 MiB** (a new pool, 16 chunks) |
| road | + `instance` (ext 128) | 600,320 B | 1 MiB |
| wc | all 11 + the two | 384,320 B | 512 KiB |
| road aux | 8 feature ch U8 / 16 ch F16 | 320 KB / 1.28 MB | 512 KiB / 2 MiB |
| wc aux | 16 ch F16 | 819 KB | 1 MiB |
The header: its static nanopb max, checked by the build against 65,000 B (B8); P7's `class_probs` (16 x 32
objects) fits easily.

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
- spr `system/spr/package.art`: SprLayerDesc, SprObject, SprMover fields; SprClass TERRAIN; SprLayer 12; the id
  ranges; announced on s-483d474c (contracts only if pascal moves the frame there).
- percept: the network's class 11 goes out as TERRAIN; the teacher's PCA-64 features may be published as an aux
  feature layer for experiments, never required.

## 5. Decided with bond002 (2026-11-16)

1. P1: `major << 16 | minor` in the existing u32, the same encoding in the chunk header and in
   SprFrameHeader.version; no second field. Today's 0 = 0.0.
2. `instance` = EXTENSION 128; `elevation_spread` = CORE 12.
3. `docs/spr-layers.yaml` lives in spr, bond002 the registrar; additions are posted on s-483d474c and reviewed like
   a contract change.
4. Also agreed as written: P2 (structural checks on every entry, the dtype / unknown check only for KNOWN ids),
   P5, P6 (enforced in the checker's tests), P7, P9; landing order consumers first.
5. Order: bond002 builds the consumer half (P1, P2, P6, P9 in spr_frame / View / spr_rec.py / the replayer) when
   pascal sets it; the producer half (P4 layers, TERRAIN, P5 aux) after every consumer is rebuilt.

## 6. Worked example of the producer half: hull boxes (opus; P10 approved by pascal as owner, REVISED by the user, 2026-11-16)

The first producer of the extension points is the camera perception's object layer: static 3D boxes by SHAPE FROM
SILHOUETTE (PERCEPTION.md §3a; percept `teacher/hull.py`): a world-frame voxel grid carved per view with SuperMap's
rule 1 (log-odds: confirmed / seen through / occluded, from the network's depth DISTRIBUTION at the voxel's pixel) and
labelled by rule 2 (class fusion through the network's confusion matrix measured on a training town). Movers stay
movers. `SprObject` already has `source = OBJ_HULL`.

**The user's rule (2026-11-16): SPR keeps boxes GEOMETRIC, with COVARIANCE; it does not put them on the grid.** The
semantic world tracks them into its grid, the planner into its motion model: each consumer does its own fusion, so the
source states the box and its uncertainty only. Hence no `instance` layer (no cell -> box ids in the frame) and no
footprint-occupancy `fill` (a grid notion; the box's uncertainty carries what it said).

**P10 SprObject, new fields only (P7: absent = not filled; old decoders skip them):**

| field | type | meaning |
|---|---|---|
| `filled` | uint32 | bitmask of the optional fields below that the producer set (proto3 cannot tell 0 from absent): bit 0 `class_probs`, 1 `n_views`, 2 `exist_logodds_c`, 3 `z_bottom_cm`, 4 pose covariance, 5 extent variances, 6 `var_z_bottom` |
| `class_probs` | repeated uint32 [max_count:16] | 0..255 per SprClass id: rule 2's posterior (P7) |
| `n_views` | uint32 | distinct confirming views of the box: the hull's support (1 = a single silhouette, unbounded along the ray) |
| `exist_logodds_c` | sint32 | rule 1's existence state x 100 (a consumer can continue it); `exist_conf` stays its logistic, 0..255 |
| `z_bottom_cm` | sint32 | box bottom above the grid plane: 0 = standing, > 0 = an overhang (a table top, a barrier) |
| `cov_xx`, `cov_xy`, `cov_xyaw`, `cov_yy`, `cov_yyaw`, `cov_yawyaw` | float | the pose covariance of (x, y, yaw) in base_link, the 3 x 3's upper triangle (m^2, m rad, rad^2); SprMover's three diagonal variances are its special case |
| `var_half_x`, `var_half_y`, `var_height` | float | the extents' variances (m^2) |
| `var_z_bottom` | float | the bottom's variance (m^2), when `z_bottom_cm` is filled |

**How the hull derives the covariance** (`hull.py`): per box, from the voxel size, the pixel footprint at the box's
range, and the view geometry: with two or more well-separated views the position is triangulated (sigma ~ the voxel
plus the footprint); with a single silhouette (`n_views` = 1, or views within a few degrees of each other) the
uncertainty along the viewing ray is large (bounded by the depth bin's width at that range), small across it, so the
2 x 2 position block is elongated along the ray and rotated into base_link; yaw's variance from the extents'
aspect (a near-square box has a poorly defined yaw). **Checked, not assumed:** the eval reports whether the stated
covariance is CALIBRATED: the normalised error squared (NEES) of the matched boxes' (x, y, yaw) error against the
chi-square distribution with 3 degrees of freedom, on Town02 and Town05.

**Budget:** 32 objects x (16 class probs ~2 B + 4 ints ~3 B + 10 floats 5 B with tags) ~ 3.2 KB more in the header's
static nanopb max (today 8,341 B of 65,000: checked at build time, P9). No grid budget change.

**Conservative reads (P6, pascal's wording):** a consumer that does not read the new fields keeps today's meaning (box,
class, exist_conf). A box with `n_views` = 1 is never FREE space: the consumer keeps its footprint as an obstacle whose
SHAPE is unknown (its class posterior still stands), and reads its covariance, not its extents, as the support.

**Tests (P9 style, landed with the fields):** (a) an old consumer given a frame whose objects carry every P10 field:
unchanged meaning (the checker accepts it, the box / class / exist_conf read back bit-identical); (b) the new reader:
every P10 value round-trips through nanopb; (c) the header's static max stays under 65,000 at build time.

**Measured first** (percept step 3 report on s-8d6f1fb4): the boxes against CARLA's static box truth on held-out
Town02 / Town05, labels-as-input ceiling vs teacher vs student; the next round adds the covariance calibration.
