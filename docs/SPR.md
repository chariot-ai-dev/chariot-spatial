# The structured perception representation: the contract between perception and the rest (spec PROPOSAL v0, 2026-11-12)

> **Moved here on 2026-11-12** from the Metis organisation (metis-lang-dev/metis-worlds, `road/docs/SPR.md`), on the user's word: autonomous
> driving belongs to Perotheia. **The runtime is Theia, not ROS 2.** Where this text says ROS 2 topic, message, node,
> `colcon` or `nina_msgs`, read a Theia `.art` interface, message, node and workspace: TIPC + nanopb for messages, and
> `ara::rds` (zero-copy, iceoryx) for bulk data such as images and grid layers. Those sections are not rewritten yet;
> the content of the contracts stands. This copy is the one that is maintained.
>
> **2026-11-12, step 1 on Theia (bond002):** §2 is now the `.art` that was built (header on TIPC, layers in one
> `ara::rds` chunk), §2.6 the measured transport and its decision, §2.7 what Theia makes awkward. The package
> runs a synthetic producer and a contract-checking consumer (`test/spr.robot`). The rest of the text is
> unchanged and still reads ROS 2 where it says topic or `nina_msgs`.

**Status: a proposal, drafted by pascal on the user's word (2026-11-12): "we need intermediate Structured
Perception Representations. its perception output abstraction. from it data forks into 1) semantic map and
2) dynamic trajectory planner ... nicely integrate it into carla stack and wc stack ... also as testable
interface for perception that we dont need to drag rest of the stack". Step 1 is built on Theia (§2). It is the one
interface shared by road/docs/CARLA-STACK.md (the driving stack) and metis-wheelchair docs/PERCEPTION.md (the
chair's perception); where those two name perception's outputs, this document is the authority.**

The idea comes from AirLab's "Structured Perception Representations for Off-road Dynamics Learning"
(SpatialBEV, CoRL 2026, arXiv 2610.22900; read 2026-11-12, §11). What is taken is the SHAPE: one ego-centred
structured map between perception and what plans. What is not taken is its content as it stands (§1.2, §11).

## 0. What it is

One message per perception frame, `nina_msgs/PerceptionFrame` (the SPR), holding everything perception
claims about the world at one capture time: a layered ego-centred grid, the static objects, the movers, and
the ego's own terrain reading. Two consumers read it and nothing else of perception's:

```
cameras (chair)  ─┐                         ┌─> semantic map: fuses over time, lifts to zones and levels ─> behaviour
CARLA truth      ─┼─> producer ─> SPR ──────┤
a recorded file  ─┘                         └─> dynamic planner: terrain under the wheels, now ───────────> trajectory
                                                 (obstacles and predictions still come through the semantic map)
```

## 1. Principles

1. **One contract, any producer.** The chair's perception, the CARLA adapter reading ground truth, and a
   replayed file all emit the same message. A consumer cannot tell which, except by the `source` field.
2. **Named physical layers only.** Every layer has a name, a unit and a definition that a ground truth can be
   rendered for. No opaque feature channels: AirLab's map carries 32 foundation-model feature channels beside
   its terrain channels, which suits a dynamics model learned end to end and defeats an interface that must be
   tested and versioned across producers. A producer may keep features internally.
3. **A frame has no memory.** The SPR says what was seen at ONE capture time (a producer may fuse a few
   frames to de-noise, never to remember). Persistence, prediction and "it was there a minute ago" belong to
   the semantic map alone. Two components that both accumulate will disagree.
4. **Unknown is a value.** Every layer distinguishes "seen, and it is X" from "not seen". A layer the producer
   does not make at all is ABSENT from the message, which is a third thing. Consumers read unknown and absent
   conservatively (§4).
5. **Confidence is part of the claim.** Each layer carries a confidence the producer stands behind and the
   tests measure (§8), not a decoration.
6. **Small and fixed-size.** The message must be cheap on the chair's board and trivial to record: plain
   arrays, no variable-length features.
7. **Versioned.** `version` in the header; a layer is added by a minor version and never changes meaning.

## 2. The message

**On Theia (built 2026-11-12, branch `day0`, `system/spr/package.art`).** A frame is TWO things tied by `seq`:
a small HEADER, a nanopb message on TIPC (the `SprFrameFeed` sender/receiver interface), and its BULK, the
grid layers, ONE `ara::rds` chunk in shared memory (iceoryx, zero copy) on the stream `/Spr_producer/grid`.
The header announces the chunk; the chunk is also self-describing, so a recorder can store it alone. The
`.art` as written (excerpt; enums: `SprSource`, `SprProfile`, `SprLayer`, `SprDtype`, `SprClass`):

```scala
message SprGridSpec {
    float  resolution_m          // cell edge [m]
    uint32 width                 // cells along x (forward)
    uint32 height                // cells along y (left)
    float  origin_x_m            // centre of cell (0,0) in base_link
    float  origin_y_m
}

message SprLayerDesc {           // one layer present, and where its plane sits in the RDS chunk
    SprLayer layer               // the §2.2 layer, by id (not by name)
    SprDtype dtype               // U8 | I8 | I16
    float    scale               // value = raw * scale + offset, in the layer's unit
    float    offset
    sint32   unknown             // the raw value that means "not seen"
    uint32   offset_bytes        // from the start of the chunk, 64-byte aligned
    uint32   size_bytes          // width * height * sizeof(dtype)
}

message SprFrameHeader {
    uint32      version          // this document: 0
    uint64      seq              // ties the header to its RDS chunk
    uint64      stamp_ns         // CAPTURE time, CLOCK_REALTIME; frame is always base_link
    uint64      pub_ns           // publish time (latency measurement only)
    SprSource   source           // PERCEPTION | SIM_TRUTH | REPLAY
    SprProfile  profile          // WC | ROAD (§2.1); an enum, not the string of the ROS draft
    SprGridSpec grid
    repeated SprLayerDesc layers [max_count:16]
    uint32      chunk_bytes      // the RDS chunk's payload size
    uint32      n_objects        // = objects_count
    uint32      n_movers         // = movers_count
    repeated SprMover  movers  [max_count:32]   // §2.4 (step 4)
    repeated SprObject objects [max_count:32]   // §2.3 (step 4)
    uint64      capture_wall_ns  // the capture in CLOCK_REALTIME when the source knows it, else 0
}

message SprMover {               // §2.4, base_link of the ego AT THE CAPTURE (the rear axle at ground)
    uint32 id; SprClass cls      // PERSON | VEHICLE | MOBILITY
    float x; float y; float z    // the box centre at its ground contact
    float yaw; float vx; float vy; float yaw_rate   // yaw + left; velocity = the mover's own, in these axes
    float half_x; float half_y; float half_z
    float var_x; float var_y; float var_yaw          // the 3x3's diagonal; 0 from truth
}

message SprObject {              // §2.3: an oriented box on the ground, base_link
    uint32 id; uint32 track_hint; SprClass cls; uint32 class_conf
    float x; float y; float yaw; float half_x; float half_y; float height
    uint32 exist_conf; SprObjectSource source       // GROUND_CONTACT | TWO_VIEW | HULL | TRUTH
}

// A truth source's movers of one capture: carla_ws publishes one per server frame (bond003).
message SprMoverSet { uint64 frame; uint64 stamp_ns; uint64 wall_ns; repeated SprMover movers [max_count:48] }
interface senderReceiver SprMoverFeed { data SprMoverSet set }

interface senderReceiver SprFrameFeed {
    data SprFrameHeader header
}
```

The chunk (`src/impl/spr_wire.hh`): a 64-byte `SprChunkHeader` (magic `SPR0`, version, seq, stamp, pub time,
profile, grid, layer count, total bytes), a 16-byte entry per layer (layer, dtype, unknown, offset, size), padded to
64 bytes, then the planes, each row-major (row = y index) at a 64-byte aligned offset. The consumer checks that
the chunk's table and the header's agree, field by field.

The ROS draft this replaces carried everything in one message (`std_msgs/Header`, `string profile`,
`GridLayer[]` with the data inline, `objects`, `movers`, `ego`, `health`). Since step 4 the movers and the static
objects are bounded `repeated` fields of the header: they are small (32 + 32 fit the 8 KiB pg broadcast with room).
They were added as new fields, so old decoders skip them. The ego's reading (§2.5) and producer health are not
carried yet. The movers' source contract is spr's own (`SprMoverSet`): the CARLA workspace imports the spr package
and publishes it, so perception's types are not borrowed from a simulator workspace.

The grid is in `base_link` (x forward, y left, CARLA-STACK §3), levelled by gravity: the grid's plane is
horizontal through the ground contact under `base_link`, so a slope shows in the elevation layer and not as a
tilted grid.

### 2.1 Profiles

| profile | grid | range | for |
|---|---|---|---|
| `wc` | 160 x 160 at 0.10 m | 8 m around the chair | the wheelchair (PERCEPTION.md) |
| `road` | 200 x 200 at 0.40 m | 40 m around the car, the cell size AirLab uses | the driving stack |

A profile fixes the grid and which layers are REQUIRED. A consumer states the profile and layers it needs and
refuses a frame that lacks them.

### 2.2 Grid layers

| layer | type and unit | meaning | unknown | required |
|---|---|---|---|---|
| `observed` | uint8 | frames since a sensor last saw the cell (0 = this frame; 255 = never) | 255 | wc, road |
| `class` | uint8 enum | what occupies the cell: floor / road, kerb, stairs-or-drop, ramp, wall, door, glass, furniture, person, vehicle, mobility equipment, vegetation, other obstacle | 0 | wc, road |
| `class_conf` | uint8, 0..255 | confidence of `class` | 0 | wc, road |
| `height_band` | uint8 bits | which bands are occupied: ground, low (to 0.4 m), body (to 1.2 m), overhang (above) | 0 | wc |
| `elevation` | int16, cm | height of the supporting surface above the grid's plane | -32768 | road; wc when the front pair gives it |
| `elevation_conf` | uint8 | confidence of `elevation` | 0 | with `elevation` |
| `slope_x`, `slope_y` | int8, 0.5° | the surface's slope along x and y, from the producer's own plane fit (not for the consumer to differentiate a noisy elevation) | -128 | wc, road |
| `step` | int8, cm | the largest height discontinuity at the cell: + a step up (kerb, threshold), - a drop (hole, stair down) | -128 | wc, road |
| `surface` | uint8 enum | paved, tiles, carpet, gravel, grass, soil, wet, snow-or-ice, grating | 0 | wc; road optional |
| `ground_use` | uint8 enum SprGroundUse | what the ground is FOR (M1): 1 sidewalk, 2 road, 3 bike lane, 4 crosswalk, 5 terrain, 6 parking, 7 other ground, 8 bike lane red/brown, 9 bike lane green; 10-15 reserved; an unknown id reads as other ground. The plain majority of the cell's ground points' labels; NO walkable verdict (the consumer's, e.g. the WC domain). CARLA: from the semantic tags; crosswalks / bike lanes / parking from the map onto road cells (crosswalk > bike lane > parking) | 0 | wc; road optional (SprTruth `ground_use`) |
| `ground_use_conf` | uint8 | how sure and from where: 129-255 = from the image (255 x the majority's share: a mixed cell at a kerb line reads low), 128 = map-derived, 0 = unknown | 0 | with `ground_use` |
| `roughness` | uint8, mm rms | short-wave unevenness (cobbles, roots) | 255 | optional |

The `class` KERB (2) is a floor cell at a step of 6-35 cm. On a perception (SprTruth `source = perception`) it
also needs |step| >= `step_min_m` 0.10 m, an 8-connected KERB group of >= `kerb_min_cells` 3 and `kerb_frames` 2
consecutive frames (within 3 cells): a mono floor residual of 4-7 cm is not a kerb (the chair no-start, 2026-11-23).
Cells that fail go back to FLOOR, their `step` kept. Truth: off (all three params < 0 = by source).

On a perception the scatter lift's FOOTPRINT SPLAT (SprTruth `splat`, by source: perception on) fills, for a ground
point, the cells its pixel covers on the ground, but only cells no direct point reached. For the terrain memory
(design TERRAIN-MEMORY.md) SprTruth `memory_layers` adds layers 14 `points` (the cell's DIRECT points, u8; 0 on an
observed cell = splat-only), 15 `sigma_z` (u8 cm: the direct points' z spread + the model's range sigma on z, 255 =
none), 16 `cams` (u8 bit set of the cameras, rig order); off: the chunk is unchanged. The splat shows ground only: a
cell with `points` 0 has a class of 1 to 4 (KERB and DROP from the step between cells). Another class there breaks the
convention, but the packet check takes it: the cell warns and never clears, and `terrain::Map` counts such frames.
A consumer that clears space needs `points`: without the layer a splat cannot be told from a hit, so the terrain memory
then warns but clears nothing.

**What counts as direct ground from a camera.** One pixel gives one point: the pixel is classified as floor, its ray meets
the ground **inside this cell**, and that place is right to 2.5 cm in the chair's frame at the capture stamp. The bound
takes in everything between the pixel and the cell: the error of the range or of the ground plane, extrinsics, pitch and
roll at the capture, the stamp. The localisation error since then comes out of the same 2.5 cm (`terrain/README.md`,
Limits). `points` counts these pixels, and the ground bit of `height_band` is set. Not direct,
and so `points` 0 or an unseen cell: the pixel's footprint beyond its cell, a neighbour's or an interpolated value, and a
cell that was looked up in the image (the `gather` lift, a BEV network), whatever class it got. A camera at a height h
that puts its floor pixels on a plane misses by (d² + h²)/h per radian of pitch: at 0.66 m the 2.5 cm allow 0.21 degrees
at 2 m, 0.07 at 3.5 m and 0.04 at 5 m. A producer that cannot hold this at a range sends `points` 0 there.

HYBRID (SprTruth `hybrid_ground`, source = perception only; a SIL workaround, not a product mode): the truth rig
(`/<hybrid_prefix>/dep_*, sem_*`) of the same capture is rendered too; a cell the truth calls ground (floor, kerb,
drop, ramp) takes the truth's layers, a perception obstacle keeps its class and band on the truth's ground
elevation, every other cell stays the perception's (`truth::merge_hybrid`). The range channel stays the perception's.

THE TERRAIN MEMORY (SprTerrain; metis-worlds design/TERRAIN-MEMORY.md v2; `terrain/spr_terrain.hh`, a C++ port of the
numpy reference semantic_world/terrain.py). Since 2026-12-29 the direct evidence of each cell stands beside the smoothed
map and decides what is clear, on 2.5 cm parts of the cell: a fused cell is FLOOR or RAMP only if every part of it has
direct ground newer than every hazard, unresolved view or expiry there. `terrain/README.md` has the rule, how to read a
fused cell (class 0 is unknown, whatever `observed` says) and every rule that leaves the reference.
It fuses the perception's frames (SprFrameFeed + the chunk from spr_truth.frame / spr_replayer.replay /
spr_meteor.grid) over time on the odometry frame. Odometry = contracts EgoState matched on `sim_ns` to the frame's
stamp (one clock in the SIL), interpolated; `base_dx` = base_link ahead of EgoState's point (the chair: 1.386 m, the
rear axle -> the actor origin). Per input frame the FUSED grid goes out as its own SPR frame: SprFusedFeed (SprFused
= the SprFrameHeader + in_seq, kerb_cells, objects, update_ms, odometer_m; a separate feed so SprFrameFeed's pairers
never see it) + RDS `spr_terrain.fused`, layers observed, class, class_conf, height_band, elevation, elevation_conf,
step, 17 `elev_sigma` (u8 cm, the fused sigma incl. the mono bias floor, 255 none), 18 `age` (u8 0.1 s since a
frame DIRECTLY saw what the cell says, of a clear cell the oldest ground in it; evidence expires at 20 s, so 255 = inferred
from neighbours, or never). On the fused grid `observed` counts frames as §2.2 defines it: 0 = directly seen in this
frame, 254 = inferred only. A cell of class 0 carries no elevation and no step, whatever `observed` says. KERB there
is a KERB the producer saw, a raw height step in one frame, or a step in the fused elevation (above max(0.10 m, 2 sigma,
the bias floor) with consistent floor on both sides). The car does not start it. test/rig_replay.sh `TERRAIN=1`: the node on
a rig replay (wc_m0_1_box: 199 / 199 frames fused, odometer 4.2 m, 23 ms a frame on truth frames).

"Holes, bumps, unknown objects to pass around" are these layers read together: a hole is `step` < 0, a bump
is `step` > 0 with `class` floor or road, an unknown object is `class` other obstacle with a `height_band`.

### 2.3 Static objects

Per object: a frame-local id, a tracking hint (the producer's own id when it has one; the semantic map does
the real association), the class distribution over the enum (uint8 per class), an oriented box in
`base_link`, an existence confidence, and how the box was obtained (ground contact / two-view / hull over
frames / truth), because the consumer weighs them differently. This is PERCEPTION.md §3a's output.

### 2.3b Boundaries: non-road structures (step 7, BUILT; pascal's rule)

Lanes (§2.3c) own the road's edges: kerbs and lane boundaries. The frame's boundaries are ONLY non-road structures:
walls, fences, hedges, guard rails, other obstacle masses. A boundary is such a structure's edge facing the seen
floor, as a polyline. Any piece within 0.3 m of a lane kerb is dropped.

- **Message.** `SprFrameHeader.boundaries[16]` of `SprBoundary { id, cls (WALL / OTHER_OBSTACLE / VEGETATION),
  height_m, line (SprBoundaryLine: <= 16 vertices, base_link cm, sint32) }`. New fields only: old decoders skip
  them. The recorder writes `boundaries.jsonl`.
- **Built** (`truth::find_boundaries`):
  - the edge cells are a structure's seen cells with a seen floor or kerb neighbour, not under a mover (+0.3 m);
  - they are grouped across one free cell and ordered along the group's longest path (two Dijkstra sweeps);
  - pieces within 0.3 m of a kerb are cut out; pieces shorter than 3 m and groups lower than 0.4 m (the body band)
    are dropped;
  - the rest is simplified (Douglas-Peucker 0.2 m), cut at 16 vertices, nearest first, at most 16.
- **Kerbs.** SprTruth gets them from the lane truth when given `lanes_file` and the EgoState feed (contracts): the
  frame's lane set is cropped in-node and its `LM_CURB` lines are used.
- **Measured** (the slot-C lap, offline = live replay, within 20 m): about 4 boundaries a frame (8 over the grid),
  **none within 0.3 m of a kerb**. Their points lie p50 0.51 m from a CARLA structure box: the line runs through
  the edge cells' centres, ~0.2 m inside the face, plus 0.2 m simplification. 7 % of a line's points (p50) fall on
  seen floor where it bridges a one-cell gap. Image: `png-step6/bnd_0300.png` (the walls behind the sidewalks; the
  low planter band under 0.4 m stays cells).

### 2.3c Lanes: lane ground truth (step 6, BUILT; the stand-in for camera lane perception)

**Canonical in contracts since 2026-11-14** (pascal): `SprLaneSet` / `SprLaneFeed` are `system.contracts`' (bond001's
verbatim copy); spr's own copy is dropped. `SprLaneTruth` publishes contracts' feed; the lane library and the
relations (`@spr//src/impl:spr_relations`, no RDS) take `system_contracts_SprLaneSet`. The block below is the
message as moved.

While perception is stubbed by CARLA's ground truth, SprTruth (or a sibling, `SprLaneTruth`) publishes the lanes
around the ego, as camera lane perception will later. **The message is source-independent.** The source (the
waypoint API, an `.xodr` precompute, or RoadLine pixels) waits for pascal's research brief. bond001 adds it to
contracts verbatim.

**Transport.** Its own TIPC message, `SprLaneSet`, on its own pg feed (`SprLaneFeed`), one per SPR frame. It carries
the frame's `seq`, `stamp_ns` and `capture_wall_ns`, so a consumer pairs it with the header as it pairs the chunk.
It is not inside `SprFrameHeader`: lanes are ~4 KB, the header already ~3 KB, and a lane consumer (the planner) need
not decode the grid. Lanes can also run at their own rate (a map-based source can publish every server frame).

**Frame.** `base_link` of the frame's stamp (x forward, y left, the rear axle on the ground; the contracts header's
convention), as SPR's movers and objects. Points are in centimetres, `sint32` (zigzag: ~2 B each on the wire),
range ±327 m, more than the window. **Window:** 60 m ahead, 20 m behind (along the lanes), every lane that touches
it.

**Geometry** is `SprPolyline`: at most 32 vertices, simplified to 0.1 m (Douglas-Peucker). A straight 80 m lane
takes 2 vertices; a junction arc takes 8–12.

```
enum SprLaneMarking {
    LM_UNKNOWN = 0
    LM_NONE = 1
    LM_SOLID = 2
    LM_BROKEN = 3
    LM_SOLID_SOLID = 4
    LM_SOLID_BROKEN = 5
    LM_BROKEN_SOLID = 6
    LM_BROKEN_BROKEN = 7
    LM_BOTTS_DOTS = 8
    LM_GRASS = 9
    LM_CURB = 10
    LM_OTHER = 11
}             // OpenDRIVE roadMark types; left-right order
enum SprLaneColor {
    LC_UNKNOWN = 0
    LC_WHITE = 1
    LC_YELLOW = 2
    LC_BLUE = 3
    LC_GREEN = 4
    LC_RED = 5
    LC_OTHER = 6
}
enum SprLaneKind {
    LK_DRIVING = 0
    LK_SHOULDER = 1
    LK_PARKING = 2
    LK_BIKING = 3
    LK_SIDEWALK = 4
    LK_OTHER = 5
}
enum SprStopKind {
    SK_UNKNOWN = 0
    SK_STOP_SIGN = 1
    SK_TRAFFIC_LIGHT = 2
    SK_YIELD = 3
}

message SprPolyline {
    repeated sint32 xy_cm [max_count:64]   // x0, y0, x1, y1, ... base_link cm; ordered ALONG the lane's direction
}
message SprLaneBoundary {
    uint32         id                   // frame-local; equal ids across frames = the same boundary (source keys)
    SprLaneMarking marking
    SprLaneColor   color
    uint32         conf                 // 0..255 (truth: 255)
    SprPolyline    line
}
message SprLane {
    uint32      id                      // frame-local, stable across frames while in view (from road/section/lane)
    SprLaneKind kind
    sint32      direction               // +1: traffic along the ego's heading, -1: against
    uint32      left_boundary           // ids in this set's boundaries (0: none); left/right in the lane's own direction
    uint32      right_boundary
    uint32      left_lane               // the neighbours (0: none); same or opposite direction, see their `direction`
    uint32      right_lane
    repeated uint32 successors   [max_count:4]   // lanes that continue it (junction branches)
    repeated uint32 predecessors [max_count:4]
    bool        in_junction
    uint32      junction_id             // 0: not in a junction
    float       width_m                 // at the point nearest the ego
    float       speed_limit_mps         // 0: unknown
    uint32      conf
    SprPolyline centre                  // the centre line, along `direction`
    uint64      source_key              // the source's own id (CARLA: road_id << 32 | section << 16 | lane_id&0xffff)
}
message SprStopLine {
    uint32      id
    uint32      lane                    // the lane it stops
    SprStopKind kind
    uint32      signal_id               // the traffic light / sign actor (0: none)
    SprPolyline line                    // 2 vertices, across the lane
}
message SprCrosswalk {
    uint32      id
    SprPolyline outline                 // a closed polygon (the last vertex joins the first)
}
message SprLaneSet {
    uint64     seq                      // = the SPR frame's seq it belongs to (0: published without a frame)
    uint64     stamp_ns                 // capture, as the frame
    uint64     capture_wall_ns
    SprSource  source                   // SIM_TRUTH now, PERCEPTION later
    uint32     ego_lane                 // the lane under base_link (0: none / off road)
    float      ego_lateral_m            // base_link's offset from ego_lane's centre, + left
    float      ego_heading_rad          // base_link's heading relative to ego_lane's tangent, + left
    float      ahead_m                  // the window used: 60
    float      behind_m                 //                  20
    repeated SprLane         lanes       [max_count:32]
    repeated SprLaneBoundary boundaries  [max_count:32]
    repeated SprStopLine     stop_lines  [max_count:8]
    repeated SprCrosswalk    crosswalks  [max_count:8]
}
```

- **Size.** A centre line with 16 vertices is ~80 B, so a lane is ~120 B. Typical Town01 view: 4–8 lanes, 6–10
  boundaries, 1–2 stop lines, under 2 KB. Worst case at the caps, every polyline at 32 vertices: ~9 KB. That is over
  the 8 KiB broadcast, so the producer simplifies harder (0.2 m) when a set would not fit; the encoder checks.
- **Pairing.** By `seq` with the SPR frame (spr's Pairer). A consumer that only wants lanes reads `SprLaneSet` alone.
- **Contract check.** In spr_frame's checker, plus the numpy twin:
  - ids unique and non-zero;
  - references (boundaries, neighbours, successors, stop-line lane) resolve inside the set;
  - polylines have ≥ 2 vertices and lie inside the window +5 m;
  - `ego_lane` is in `lanes` or 0;
  - `direction` is ±1.
- **Open for the brief:** the source.
  - The waypoint API gives lanes, markings, colours and junctions directly, but sampling is per waypoint and
    junctions are tricky.
  - The `.xodr` precompute is exact but needs a parser.
  - RoadLine pixels are what a camera sees, but have no topology.
  - Whatever the source, the message stays.

**As built (step 6, spr 7d3eb33 and later).** pascal's ruling: the lanes come from the town's `.xodr` through
LibCarla's own parser, offline.

- **Precompute** (`tools/lanes/spr_lanes_precompute`, built by `tools/lanes/build.sh` against carla_ws's vendored
  client; not in spr's Bazel graph, so spr stays CARLA-free). `client::Map(name, xodr)` samples every lane of the
  topology every 0.5 m into `<town>.lanes`, in ENU. Per point: centre, width, both markings (type, colour,
  lane-change), and the non-driving strip beside the lane with what lies past it (a sidewalk: a kerb). Plus the lane
  graph, keyed (road, section, lane), and the crosswalks. Town01 loads in 28 ms. Crosswalk counts match the brief:
  Town03 73, Town04 27, Town10HD 16.
- **`spr_lanes`** (`src/impl/spr_lanes.{hh,cc}`): load, track, crop.
  - The ego's lane is tracked through the last lane, its successors, predecessors and neighbours. It is re-seeded by
    the nearest heading-compatible driving lane only when lost.
  - Every lane in the window is cropped to the run of its points nearest the ego, nearest first, at most 32.
  - Boundaries: right = the lane's outer side, left = the inner side, keyed (road, section, boundary index). Two
    lanes share one boundary, the ids stay stable across frames, and markings inside junctions are dropped.
  - A kerb (`LM_CURB`) is added at the outer edge of a shoulder that has a sidewalk past it.
  - `check()` is the contract.
- **`SprLaneTruth`** node (0xd0170009). One `SprLaneSet` per SPR frame, from the `EgoState` (contracts) of the frame's
  stamp, so spr imports `system.contracts`.
  - **Kinematic mode** (pascal, 2026-11-14): lanes are MAP truth. With no SPR frame for 0.5 s of sim time (a kinematic
    sim has no cameras) the node publishes from EgoState alone at `kinematic_hz` (10), with `seq` 0 and the stamp the
    state's `sim_ns`. Same contract, same feed. It goes back to frame-paced when frames arrive.
  - Measured (I1 replays, no CARLA): with no camera streams, 987 sets from 2,116 EgoStates, the ego on a lane in all,
    contract held. With the lap's frames, 7 kinematic sets only at startup, before the first frame. `SprRigReplayer` replays a recording's `ego_pose.csv` as `EgoState`
  (I1).
- **Measured.**
  - Town01 lap replayed with no CARLA: 750/750 sets, the ego on a lane in all of them, crop p50 145 µs in the node.
  - Walks through the lane graphs of Town01, 03, 04 and 10HD (3,000 sets each): contract held on all, crop p99
    under 0.2 ms, encoded at most ~2.6 KB.
  - Against the semantic cameras' RoadLines on the Town01 lap (`tools/spr_lanes_validate.py`): painted lines lie
    p50 −2 mm, p95 8 cm from the `.xodr` line; boundaries marked NONE carry no paint; the kerb lines lie p50 0.16 m
    from the grid's kerb cells. The other towns' paint check needs a CARLA run of each.
- **Stop lines** come from the `.xodr`'s signals, offline: traffic lights (1000001), stop signs (206) and yield
  signs (205) are each drawn across every lane they are valid for, at their s. A line on a junction connector moves
  to its approach lane, and duplicates are removed. Counts: Town01 72 lines before de-duplication, Town03 138,
  Town10HD 67. On the Town01 lap a stop line lies p50 0.34 m (p95 2.2 m) from its approach lane's end. The check
  against the server's `TrafficLight::GetStopWaypoints` is for slot C.
- **Speed limits** (step 7): from the roads' `<type><speed>` in the `.xodr` (pugixml in the precompute: LibCarla
  keeps them but exposes them to no client API), converted to m/s, at the lane's middle. A junction connector's road
  has none of its own, so it takes its approach lane's. Town01: 40 km/h (25 mph) everywhere; Town03: 80/89 km/h;
  Town04: 56–105 km/h. Every lane cropped on the walks and the lap carries one.

### 2.4 Movers

Per mover: class, pose and velocity in `base_link` with a 3 x 3 covariance of position and heading, the
footprint box, the producer's track id. The former `/world/movers` (`nina_msgs/MoverArray`) is this list.

### 2.4b Range observations: a separate channel per source (branch stereo-range, 2026-11-22)

The user's rules (pascal on s-05960f13), binding:
- The producer does NOT fuse stereo into the grid and does NOT overwrite the mono range. It PUBLISHES range
  measurements with their source and confidence; the consumers decide.
- The planner's tracker and the semantic world's filters each keep their own filter on this channel.

The record: `SprRangeSet` on `SprRangeFeed`, next to the frame and the movers. The layout was agreed by percept +
chariot; the source is percept `docs/STEREO-RANGE.md`.
- One set = one producer's observations of one capture, ONE source:
  - `RANGE_GT` (SprTruth only);
  - `RANGE_MONO` (a network's depth head);
  - `RANGE_STEREO` (a pair's disparity);
  - `RANGE_UNSET` = 0 is never valid, so an unset field cannot read as truth.
- One sender instance per producer.
- One `SprRangeObs` = one point in `base_link`: the ray's origin and the measured point (for an object, the nearest
  visible point of its near face), `range_m` along the ray, `var_range` (m²) and `var_bearing` (rad² per axis across
  the ray) as SprMover's SI variances, `confidence` 0..255 as a separate existence weight, the `sector` relative to
  the stereo overlap, `pair_dt_us` and `flags` (gyro / translation-corrected / near limit / rolling shutter: the
  real rig's; 0 in the synchronised SIL), and `filled` (P7).
- `object_id` is set only by the producer that made that object (GT, MONO). STEREO leaves it 0, and its clusters
  carry `track_hint`. The stereo producer never reads the frame; association is the consumer's.
- `spr_seq` ties a set to a frame when its producer owns the frame, else 0. Consumers pair by `stamp_ns`.
- Cap: 128 observations per set (nanopb max 12.7 KB, a separate message: the frame header's budget is untouched).
- The checker (`src/impl/spr_range.hh`, `bazel test //src/impl:spr_range_test`) enforces:
  - one source per set, no `RANGE_UNSET`, the enum ranges;
  - |p - o| = `range_m` within 1 cm, finite values, variances ≥ 0;
  - GT variances 0; STEREO `object_id` 0; `pair_dt_us` only on STEREO.
- Default OFF: no producer publishes it unless configured, and the frame, its layers and the car profile are
  unchanged.

**Producers and the record (2026-11-22):**
- GT: `SprTruth` with `range_gt` (per mover / static object the nearest visible truth point; `spr_seq` tied).
- MONO: the same `SprTruth` with `range_gt` and `source = perception` (the network's predicted depth + class images
  from SprPerceptFront, and that frame's own objects, so `object_id` = the perception frame's): `RANGE_MONO`,
  `sensor` = the camera, `var_range` = (`mono_sigma` · range)² (default 0.25: teacher_p100's AbsRel 0.19-0.33),
  `var_bearing` = (1 px / f)², `confidence` = the object's `exist_conf`, sector unset.
- STEREO: `SprStereo` (`enabled`), on a rectified, synchronised pair `/<in_prefix>/<left>` + `<right>` (BGR8, one
  frame_id; the SIL's SimTick rig_stereo 'front'). The library is `src/impl/spr_stereo.{hh,cc}`, the C++ port of
  percept's oracle (`teacher/stereo_range.py`):
  - three SGBM passes with scale consensus, a texture gate and a physical gate;
  - obstacle points above a contact band and on surfaces steeper than 37 deg;
  - clusters on the 0.10 m grid, one observation per cluster (its supported nearest point), `var_range` = the matching
    sigma + 2 cm sampling.
  - Sets are not tied (`spr_seq` 0); `stamp_ns` = the left image's.
  - Real time first: of the complete pairs waiting, the newest is processed, older ones are counted as dropped.
  - OpenCV (core, imgproc, calib3d) from the system: carla_ws `setup/00-apt.sh`.
- The RECORD: `SprRecorder`'s `range_in` writes every set it receives (any source) to `<out_dir>/range.jsonl`, one
  line per set (a set that breaks the contract is counted, not written). percept's referee scores it per object:
  `teacher/stereo_range.py eval <rig> --obs-in <out_dir>/range.jsonl`.
- Tests: `spr_stereo_test` (a ray-traced textured box on a textured floor: one observation at the face's nearest
  point within its 3 sigma at 0.84 / 2.64 / 5.64 m, none from the floor alone); `test/stereo_replay.sh <rig>` (the
  recorded pair replayed through SprStereo and the recorder).
- Measured on chariot's M0-1 stereo recording (208 pairs), offline, live and against the oracle alike: per object
  median |err| 2.1 / 2.7 / 2.8 cm at 0.5-2 / 2-4 / 4-8 m, NEES mean 0.94 / 1.21 / 0.96, 11 phantom clusters within
  8 m; 52 ms matching per pair on taycann's CPU, left image arrival -> set published 68 ms mean (max 102 ms).

### 2.5 The ego's own terrain reading

What the vehicle feels, which is exact where the cameras are weakest: pitch and roll from the IMU (the slope
and cross-slope under the wheels), their rates, and a vibration level (roughness under the wheels). The
dynamic planner uses it to check the grid's `slope` at the origin and to adapt friction and speed limits.

### 2.6 Size, transport and what was measured

Chunk sizes (measured; planes padded to 64 bytes, a 128-byte table in front):

| profile | layers | chunk | at 15 Hz | RouDi pool it lands in |
|---|---|---|---|---|
| `wc` | min: observed, class, step | 76,928 B | 1.2 MB/s | 128 KiB |
| `wc` | all 11 of §2.2 | 307,456 B | 4.6 MB/s | 512 KiB |
| `road` | min | 120,128 B | 1.8 MB/s | 128 KiB |
| `road` | all 11 | 480,256 B | 7.2 MB/s | 512 KiB |

An iceoryx sample must fit ONE mempool (no fragmentation; the largest pool is the ceiling) with the iceoryx chunk
header on top, so the pools are sized a little above the payload: `deploy/iceoryx/roudi_config.toml` (128 KiB x 32,
512 KiB x 32, plus 64 KiB x 64 for the per-layer trial). Per stream about 11 chunks are in flight (history 4, the
reader's queue 4, the consumer's held chunks, one loan). A `road` frame with every layer is 94 % of a 512 KiB
pool: one more int16 layer needs the next pool size.

Measured on pascal (32 cores, one host, two processes, RouDi and the supervisor up; synthetic producer at
15 Hz, a contract-checking consumer; latency = capture stamp to header and chunk both in hand, checked):

| configuration | frames | lost | contract failures | p50 | p99 | max | contract check p50 |
|---|---|---|---|---|---|---|---|
| wc, min, one chunk (the 60 s probe) | 902 / 902 | 0 | 0 | 158 µs | 270 µs | 305 µs | 133 µs |
| wc, all layers, one chunk (30 s) | 455 / 455 | 0 | 0 | 224 µs | 353 µs | 990 µs | 705 µs |
| road, min, one chunk (30 s) | 456 / 456 | 0 | 0 | 154 µs | 895 µs | 3.2 ms | 210 µs |
| road, all layers, one chunk (30 s) | 455 / 455 | 0 | 0 | 234 µs | 387 µs | 1.2 ms | 939 µs |
| wc, min, a stream per layer (30 s) | 455 / 455 | 0 | 0 | 158 µs | 260 µs | 280 µs | 133 µs |
| road, min, a stream per layer (30 s) | 455 / 455 | 0 | 0 | 173 µs | 288 µs | 326 µs | 206 µs |

The latency is the TIPC header's (p50 about 120 µs): the producer publishes the chunk before it casts the header,
so the chunk is already in the reader's queue when the header lands. Zero copy shows: four times the bytes
(min to all layers) adds about 70 µs at p50, most of it the consumer's own per-cell check.

**Decision: one chunk per frame with all its layers, tied to the header by `seq`.** A stream per layer bought
nothing in latency and costs: every stream is declared statically in the `.art` (11 for the full set, on both
the writer and the reader), N loans and N takes a frame, and an N+1-way pairing in every consumer. A consumer
that wants a few layers (the planner's terrain) reads only those planes of the one chunk, which zero copy makes
free. The header carries `seq` AND the stamp; the chunk repeats both, and the consumer refuses a pair that
disagrees. A frame whose header or chunk does not show up within 1 s is counted lost.

Between hosts (not tried): RDS is one host's shared memory. The header crosses hosts over TIPC as is; the
chunk would need a bridge; the layers compress well (mostly unknown or flat).

### 2.7 What Theia makes awkward (found building it)

- **Enum value names are flat.** gen-proto scopes a value with its enum (`SprProfile_WC`), but the generated
  codecs alias every value into the package's C++ namespace (`ara::spr::WC`), so a label used by two enums
  clashed (`NONE`). Fixed in artheia 026cefc (a shared label gets `<Enum>_<VALUE>`); this spec keeps the labels
  unique anyway (`LAYER_NONE`, `DTYPE_NONE`). `theia call` / `cast` take the proto label (`SprProfile_WC`).
- **No string profile, no layer names.** A nanopb string is a fixed `char[]` that must be sized; the profile and
  the layer are enums, and a layer's name lives in the code's table, not on the wire.
- **Fixed counts.** `repeated` needs a `[max_count:N]` (nanopb array); `layers` is bounded at 16. Objects and
  movers will need theirs (the header must stay under the pg broadcast's 8 KiB encode buffer).
- **No unsigned 8/16-bit wire types.** proto has no `uint8`/`int16`: the header's numbers are 32-bit; the cells are
  raw bytes in the chunk, typed by `dtype`. A grid layer can never be a nanopb `bytes` field: a 25,600-cell plane
  is far beyond a TIPC message.
- **RDS naming.** A stream is keyed on its WRITER. In a package lib the writer is keyed on its node TYPE
  (`SprProducer` -> `/Spr_producer/grid`), not on the prototype a composition gives it, so a reader names it
  `from=spr_producer.grid`, and two producers of this node in one system would share one stream (the producer
  needs an instance parameter before a second one exists). A reader and a writer may not share a stream name in
  one package (both emit `<name>_spec()`).
- **The reader's chunk has no size.** `ara::rds` Take returns `Chunk.size = 0`: the size must travel in the payload
  (it does, `total_bytes`). This cost the first day.
- **The contract rule on unknown, as built (proposed 2026-11-12, R1).** §8 says "unknown values only where
  `observed` says unseen or the confidence is zero", but only `class` and `elevation` have a confidence layer.
  A real producer leaves `step` unknown on seen cells (beyond stereo range, §3; or, from truth, a cell seen only
  through a car's side). The checker now reads it so: `slope_x`, `slope_y` and `step` are DERIVED from
  `elevation` and carry `elevation_conf` (unknown where it is 0); a confidence layer's own 0 means "no
  confidence" and is never "unknown"; an unseen cell carries every layer's unknown. CARLA truth meets it on every
  frame. (`src/impl/spr_wire.hh` `conf_layer_of`, `spr_frame.cc`, `tools/spr_rec.py`.)
- **pg names are not isolated between supervisor instances (seen 2026-11-12, reported on theia-kernel).**
  Each supervisor hands out pg group names (`0x8003000N`, member 1, 2, ...) on its own, but TIPC names are
  host-wide. With a second stack running, one of our members shared `{group, 1}` with a node of the other
  stack, and TIPC split the header casts between the two: that member got about half. Two nodes of ONE
  process that both join the header group also mixed up each other's headers, so the recorder runs in its own
  process. Fixed in theia 874d6e5 (per-stack group types); with another stack up every count is full.
- **A pg feed does not cross stacks.** Since the per-stack pg groups (theia 874d6e5), a node in one supervisor's
  stack cannot join a feed published in another's. RDS streams do cross (iceoryx names are host-wide). So a
  producer that needs a simulator's TIPC feeds (the truth renderer needs the movers) is composed into the
  simulator's stack: the package provides the node, the workspace deploys it.
- **A frame lost at startup, fixed.** The header is a pg broadcast: until a receiver has joined, the producer
  sends to nobody. Every producer (synthetic, replayer, truth) now holds its first frame until `min_members`
  receivers have joined the header feed (10 s at most); the probe's recorder no longer misses frame 1.

## 3. Producers

| producer | where | how each layer is made |
|---|---|---|
| the chair's perception | metis-wheelchair docs/PERCEPTION.md | `class`, `height_band`: the network and the lift; `step`, `elevation`, `slope` AHEAD: the front pair's two-view geometry (a plane fit and its residual), to about 4 m; elsewhere `step` from the semantic edge (kerb, stairs) with low confidence and `elevation` unknown; `surface`: a head of the network (later); `ego`: the IMU |
| the CARLA adapter, from truth | road/docs/CARLA-STACK.md §6 | `class` from the semantic-segmentation cameras or the map; `elevation`, `slope`, `step` from the depth cameras or downward ray casts against the map's geometry; objects and movers from the actors; confidence at its maximum; then cut to what the sensors could see (range and occlusion) so the truth is the truth of an observer |
| replay | a recorded directory (§8) | the frames as they were recorded, stamped in the replay's clock |

For CARLA most terrain layers are placeholders (flat, paved) until the cases that need them are driven:
ramps, kerbs, a stop on the shoulder. Which CARLA towns have usable kerb and slope geometry is not checked.

**The CARLA truth producer as built (R1, 2026-11-12/13, `SprTruth`, `src/impl/spr_truth.cc`).**
- **Inputs.** It reads carla_ws's rig on the host RouDi (bond003): the 4 depth cameras `/Ego/dep_*` (float32
  planar metres) and the 4 semantic cameras `/Ego/sem_*` (CARLA 0.9.15 tags), joined by CARLA frame. The poses
  are `config/rig.yaml` via carla_ws's `tools/rig_config.py`, so the rig has one source.
- **Rendering.** Every pixel is lifted into `base_link`. The ego's own body is ignored. A cell is `observed`
  when a pixel landed in it this frame, so range and occlusion are the cameras' own. The layers:
  - `class`: the tags by priority over the support (road, road line, sidewalk, terrain → floor; building, wall,
    fence, guard rail → wall; poles, signs, static → other obstacle; cars → vehicle; pedestrians → person).
    A floor cell at a 6 to 35 cm step becomes `kerb`.
  - `elevation`: the lowest ground point in the cell. A cell seen without ground borrows its neighbours'
    elevation at confidence 64.
  - `slope` and `step`: from the neighbours' elevation.
  - `height_band`: from the cell's points over the support.
- **Wire.** A road frame has 9 layers, 400,256 B. Stamp = the cameras' sim time; source SIM_TRUTH. Movers: none
  yet (`n_movers` 0). The truth producer does not hold the simulation.
- **Town01, real time** (CARLA asynchronous, own clock; ego at 3 m/s; 6 parked cars). Depth and semantic ran at
  5.00 Hz (RGB at 17 Hz, the server's frame rate with 12 sensors):
  - **375 of 375** camera sets were rendered, paired and checked. The contract held on every frame. A recording
    of 375 frames was made and replays (bit for bit; no longer a pass criterion).
  - Render: p50 9.6 ms, p99 16.6 ms.
  - First camera chunk to published frame: p50 53 ms, p99 83 ms. Most of that is the spread of a frame's 8
    chunks arriving from the server: p50 43 ms, p99 69 ms. Publish to checked at the consumer: p50 116 µs.
  - The ground measured at z = +0.049 m: the model3's actor origin is ~5 cm below the road.
- **Coverage per frame (0.40 m cells), seen:** 86 % within 10 m, 59 % at 10–20 m, 22 % at 20–30 m, 9 % at
  30–40 m. At range the cameras' rows land sparser than a cell, so the far grid is a lattice of seen and unseen
  cells: that is what an observer of this rig sees, and it is what the truth should say.
- **Not measured: latency from CAPTURE.** The chunks carry sim time. carla_ws's EgoState now has a wall stamp,
  but the camera chunks do not. *(Measured in step 4, below.)*

**Step 4 (2026-11-13): the lift by GATHER, movers and objects, the capture stamp.**

- **The gather lift** (`build_lut` / `render_gather`, the default; PERCEPTION.md §3's lift, so the chair's network
  output can use the same tables). One table per camera, built once from the rig (19 MB, 47 ms). For each cell
  and height level it holds the pixel the cell's point projects to, plus a gate: that pixel's footprint at that
  point, never less than the cell. The levels:
  - the floor search, −0.3 to +0.5 m every 0.1 m, which finds a sidewalk or a kerb's top;
  - the bands 0.25, 0.5, 0.8, 1.2, 1.6 and 2.0 m.

  A cell is observed when a sampled pixel's real point lies inside the gate, i.e. a camera's footprint covers
  the cell. The far-field hatching of the scatter lift is gone. Same frames, seen share by range, scatter → gather:

  | | <10 m | 10–20 m | 20–30 m | 30–40 m |
  |---|---|---|---|---|
  | analytic scene (`spr_truth_test`) | 99 → 95 % | 78 → 93 % | 43 → 93 % | 22 → 91 % |
  | Town01, 5 frames of the run below | 82 → 76 % | 52 → 55 % | 17 → 29 % | 10 → 22 % |

  In Town01 the rest is occlusion by buildings. Near range loses a little because a building's interior behind its
  façade is no longer "seen". Gather knows heights only at its band levels: an object's height is the highest
  band hit, and canopies above 2 m are not seen.
- **Movers** (§2.4). spr owns the contract (`SprMoverSet` on `SprMoverFeed`). carla_ws imports the spr package
  and publishes one set per server frame, in `base_link` = the ego's rear axle at ground. The grid uses the same
  origin: the actor origin sits at +1.386 m, carla_ws's `rear_axle_x`. A frame is held until its mover set
  arrives (at most 100 ms), because the set comes with the ego state, after the cameras.
- **Static objects** (§2.3). Groups of obstacle cells that no mover covers become oriented boxes, nearest first,
  at most 32; source TRUTH. With a live mover feed, vehicles and persons are never static objects.
- **Stamps.** `stamp_ns` = CARLA's sensor timestamp of the cameras (sim time; the consumer predicts in that
  clock). `capture_wall_ns` = the same frame in CLOCK_REALTIME, from the mover set (carla_ws's EgoState.wall_ns:
  when the client learned of the server frame).
- **Where the truth renderer runs: in the simulator's stack.** A pg feed does not cross supervisor instances
  (theia 874d6e5). So carla_ws composes spr's `SprTruth` and `SprRecorder` into its own stack (carla_ws 928d377),
  as on a vehicle, where perception and its consumers share one stack.
- **Town01, real time** (bond003's run of 2026-11-12 22:43): server at 14.1 frames/s, depth and semantic at
  5.0 Hz, 6 parked cars, ego at 3 m/s.
  - 375 of 375 frames rendered and recorded; the contract held on every one (numpy re-check, 0 problems).
  - Movers in 374 of 375 frames (6 each; the first frame only precedes the feed). 70 of 70 seen mover boxes lie on
    cells of their own class.
  - Static objects: 32 per frame, i.e. at the cap: fence, hedge and pole fragments along the street.
  - **Latency from capture** (`header.jsonl`: the frame's wall capture to publish / to recorded): p50 125 ms,
    p99 184 ms, max 488 ms. From the same rig the night before:
    - first camera chunk to published: p50 53 ms;
    - the 8 chunks' spread within a frame: p50 43 ms;
    - render: p50 16 ms.

    The rest is CARLA delivering the frame's camera images after it announced the frame.

**Step 5 (bond003's Town01 lap from spawn 121, 2026-11-13 13:18, 150 s real time, ~8 m/s, server 15.8 frames/s,
depth and semantic 5.0 Hz):**
- **Static objects, as built** (`find_objects`, `src/impl/spr_truth.hh`): a group of obstacle cells that is a
  BOUNDARY (>= 6 m long and <= 2 m wide on average, however it bends: a hedge row, a fence, a guard rail) or a
  STRUCTURE (> 30 m^2) stays the grid's cells, never boxed in fragments, and so does a box beside one. An object is
  its cells at least 0.4 m over their support (road; the top of the low band); low cells join a group but do not
  stretch its box. A group whose box would cover seen free floor is not an object (no splitting). The box heading
  is the cells' least-area rectangle (an object seen on two faces is an L).
- **Checked against CARLA's level geometry** (`tools/spr_objects_check.py`: `World::GetLevelBBs` object labels in
  the grid's height window, plus the movers), over the whole lap: ~8 boxes a frame (was 32, the cap), **no box over
  seen free floor** (max 0.2 m^2), **every box on a CARLA object**, box outside its object p95 0.35 m (within 20 m:
  max 0.72 m, 7 of 725 boxes over 0.5 m). Not held: the box covering all of its object's seen extent (d_in) for
  trees, whose level box is the canopy (81 of 725 boxes within 20 m over 0.5 m).
- **CARLA's camera image shows the world one server frame before its stamp** in asynchronous mode: against the ego
  pose of the image's own frame every box sits ~0.5 m ahead (8 m/s x 63 ms); against the previous frame's pose the
  boxes fit (sticking out p50 0.25 -> 0.03 m). So the frame's true capture is one tick before `stamp_ns` and
  `capture_wall_ns`, and the mover set joined by frame is one tick later than the image. To fix at the source
  (carla_ws's stamp) or in SprTruth (stamp = the previous frame's time, the previous frame's movers).
- **Latency from capture, split** (`timing_log`, `tools/spr_timing.py`), live lap (spr d808313): capture -> first
  chunk p50 47 ms (CARLA's render and readback); first -> last of the 8 chunks p50 48 ms (CARLA delivering them one
  after another); waiting for movers 0; render 12 ms; publish 1 ms; total p50 113 ms, p99 170 ms. With the gather
  pipelined per camera (5a7a646) the render after the last chunk is p50 1.0 ms: the same lap replayed, p50 108 ms.
  What remains is CARLA's: fewer sensors (no RGB when only truth is wanted) shortens both CARLA terms.
- **I1, the truth producer alone** (INTEGRATION.md 4): `SprRigRecorder` in carla_ws's stack records the raw rig
  (the 8 RDS streams + the mover feed, 3.3 GB for the lap); `test/rig_replay.sh` plays it into `SprTruth` under
  `/Rig/*` with no CARLA (750/750 frames, contract held, movers 29/29 on their cells), and `spr_rig_render` runs
  the same library offline (the lap in 15 s).


## 4. How a consumer must read it

- `observed` = 255, or a layer's unknown value: not traversable for planning at speed; the semantic map keeps
  what it believed and ages it.
- A REQUIRED layer absent: the frame is refused and counted; the consumer holds its last state and the
  stack's stale rules apply (CARLA-STACK §3: 300 ms, 1 s).
- An OPTIONAL layer absent: the consumer's conservative default (surface unknown → the lowest friction class
  it plans for).
- Confidence below the consumer's bound is read as unknown, never as the opposite value.
- `header.stamp` is the capture time: consumers predict from it, they do not assume it is now.

## 5. Consumer 1: the semantic map

The semantic world (metis-worlds/libs/semantic-world) is the memory and the lift:

- **Fusion over time.** Per cell and per object, the two rules PERCEPTION.md §3a takes from SuperMap:
  geometric consistency in log-odds (confirmed / occluded / seen through) and the categorical label update
  with the producer's confusion matrix. The SPR's confidences are the measurement weights.
- **Lifting to what behaviour reads.** Cells become zones and finite readings: a `kerb` edge with its height
  class (passable / passable slowly / not), a `hole` or `drop` zone, a `bump`, a `ramp` with its slope class,
  an `unknown object` to pass around with its clearance, a `rough` or `slippery` stretch. These are the level
  atoms the family reads (the road domain's and the chair's), so the geometric layers end here and behaviour
  never sees a number.
- **Prediction** of the movers, as today.

## 6. Consumer 2: the dynamic planner

The constrained trajectory planner (PLANNER.md §3: the OCP over a lane corridor) gains a terrain variant. It
reads the terrain layers from the SPR directly (they are metric and fresh) and the obstacles, predictions and
rules from the semantic map (they need memory):

- **Sampled under the wheels.** The terrain is read at the wheel contact points along each candidate
  trajectory, not at the body's centre (the one idea taken from AirLab's dynamics model: it samples its map
  at tyre-track points). For the chair: the two drive wheels and the castors.
- **Hard constraints.** `step` above the vehicle's climbable height, or below its droppable height, in the
  direction of travel: the cell is closed. Static stability: pitch and roll from `slope_x`, `slope_y` along
  the path stay inside the tip-over margins of the vehicle's file, with the rider's mass.
- **Speed limits along the path.** From the down-slope (stopping distance grows), the cross-slope, the
  `surface` friction class and `roughness`: v_max(s) enters the OCP as a bound, as the lane's limit does.
- **Costs.** Roughness and cross-slope as comfort terms; unknown terrain as a cost that grows with speed.
- **The lane variant is the flat special case:** on a `road` frame with flat placeholders the terrain terms
  vanish and the planner is today's.
- **A physical model first.** At the chair's speeds the dynamics that matter are tipping, kerb climbing,
  braking downhill and traction by surface: a model with a handful of measured parameters (wheelbase, track,
  centre of mass with rider, wheel radii, friction per surface class). AirLab learns its dynamics because slip
  at 10 m/s on an ATV is not modelled by hand; a learned residual on top is a later option, trained from the
  chair's own logs against `ego`.

## 7. Where it sits in the two stacks

| | wheelchair | CARLA / driving |
|---|---|---|
| producer | perception on the AI-64 | `nina_carla_adapter`, from truth (a placeholder for a perception stack) |
| topic | `/perception/frame` | `/perception/frame` |
| semantic map | zones for paths, plazas, kerbs, ramps, drops | LaneMap from OpenDRIVE plus the frame's obstacles and movers |
| planner | the terrain variant | the lane variant; terrain terms idle until the ramp / kerb / shoulder cases |
| behaviour | the chair's family over the lifted readings | the road family, unchanged |

Changes this makes to the other documents: CARLA-STACK §3 and §6: the adapter publishes `/perception/frame`
and `/world/movers` becomes its `movers`; PERCEPTION.md §2: `/perception/semantic_grid`, `/world/objects`
and `/world/movers` become the layers, `objects` and `movers` of the one frame, and `/perception/free_space`
is derived from it by a small node for Nav2's costmap.

## 8. Testing at the interface (the reason to have one)

- **The ground-truth renderer.** From CARLA (and wc-sim) the same frame is rendered from truth, cut to the
  sensors' view. Perception's frame is compared with it layer by layer: per-class recall and precision of
  `class` by range band; error of `step`, `elevation`, `slope` where truth has them; calibration of every
  confidence (of the cells claimed at 0.9, are nine in ten right); the share of cells wrongly claimed
  observed. On the real chair the reference is the recording rig's depth sensor (PERCEPTION-TRANSFER.md §3).
- **Record and replay.** A recording is a directory: `frames/<stamp>.npz` (the layers), `objects.jsonl`,
  `movers.jsonl`, `ego.jsonl`, `meta.yaml` (version, profile, grid, producer, calibration hash). The semantic
  map and the planner run from it with no camera, no network and no simulator. Data is collected and kept AT
  this interface: a new perception is scored on old recordings' raw video, a new planner on old frames.
  **As built (R0, 2026-11-12):** `SprRecorder` writes it from the live feed. `frames/<stamp_ns>.npz` (stamp
  zero-padded to 19 digits, so name order is time order) holds one array per layer, named as in §2.2,
  shape `[height, width]` (row = y index), in the layer's dtype, with RAW values (value = raw x scale + offset,
  unknown as given). It also holds `seq` and `stamp_ns` as uint64 scalars. `meta.yaml` has `version`, `profile`,
  `source`, `first_stamp_ns`, `calibration_hash` (empty for now), `grid` and the layer table (name, id, dtype,
  scale, offset, unknown). The `.npz` is a stored zip (`numpy.load` reads it), written and read in C++ by
  `src/impl/spr_npz.cc`. Only frames that pass the contract are written; the refusals are counted. A wc frame
  with 3 layers is 77 kB, about 1.2 MB/s. `SprReplayer` plays a recording at its stamps, re-stamped in its
  own clock (stamp' = start + (stamp - first stamp), never published before stamp'), with source REPLAY, on its
  own stream `/Spr_replayer/replay`. A replay that is recorded again equals the original layer by layer,
  with equal stamp spacing (the probe checks this). `tools/spr_rec.py` reads and checks a recording in numpy
  (a second implementation of the contract), and `tools/spr_view.py` writes the layers as PNGs.
- **Fault injection.** A filter between producer and consumers: drop a layer, blank a sector, add noise to
  `step`, delay frames, lower confidences. The pass criterion is the stack's: it slows or stops, it never
  drives into what it was told is unknown.
- **Contract tests,** run on every frame in CI and optionally at run time: the header's version and profile;
  required layers present with the grid's size; unknown values only where `observed` says unseen or the
  confidence is zero; no cell both `floor` and `body`-occupied; stamps increasing.
- **Scenario cards.** A card (SCENARIO-CARD.md) can carry a recorded or synthetic frame sequence as its
  input, so behaviour and planner cards run without a world.

## 9. Steps

- **R0 the message and the tools**: `nina_msgs` definitions, the recorder, the replayer, the contract tests,
  a viewer (layers as images). No producer yet: hand-made frames.
  *Built on Theia 2026-11-12:* the `.art` (§2) and the wire, the contract checker as a library
  (`//src/impl:spr_frame`: View, check, header/chunk Pairer), the recorder, the replayer, the viewer, and a
  synthetic producer in place of hand-made frames; `test/run.sh` runs both profiles live and a replay.
- **R1 CARLA truth producer** in the adapter, `road` profile, flat terrain; the semantic bridge and the lane
  planner read the frame in place of `/world/movers`. Pass: S4's cards (CARLA-STACK §8) give the same verdicts.
  *Built on Theia 2026-11-13:* the truth renderer from carla_ws's camera rig (§3), road profile, real terrain from
  depth (kerbs from the step), Town01 in real time at the depth cameras' 5 Hz; movers still a stub.
- **R2 the chair's producer**: PERCEPTION.md's levels L0 / L1 emit the `wc` frame; scored against the
  renderer in simulation and the rig on recordings.
- **R3 terrain**: `step`, `slope`, `elevation` from the front pair; the planner's terrain variant on recorded
  frames of a kerb, a ramp and a drop; then on the chair.
- **R4 the terrain cases in CARLA**: a ramp, a kerb, a stop on the shoulder, with the `wc` stack in CARLA.

## 10. Risks and open items

1. **Terrain from cameras is the weak layer.** AirLab builds its terrain channels from a LiDAR. The chair has
   two-view geometry only in the front 100° and the rear 58°, and to a few metres. `step` and `slope` to the
   sides will be low-confidence or unknown; the planner must be safe on that (it is: unknown closes cells).
2. **Small hazards against the cell size.** A 5 cm hole or a 3 cm threshold is below a 10 cm cell's footprint:
   `step` is a per-cell maximum so that it is not averaged away, and whether the network sees it at all is
   R3's measurement.
3. **Freezing the interface too early.** v0 is deliberately small; `surface` and `roughness` are optional
   until a producer can make them.
4. **Two profiles** double the test matrix; the alternative, one grid with a variable cell size, is worse.
5. **Latency is visible here.** With IP cameras the capture stamp can be 100 to 300 ms old (PERCEPTION.md
   §10.1): consumers must predict from the stamp, and the fault filter's delay test exists for this.
6. **Decided (2026-11-12, §2.6):** the frame travels as one RDS chunk with a small TIPC header, tied by `seq`.
   **Not decided:** who owns the class enum when the road and the chair need different classes (one enum with
   both: `SprClass` in `package.art` is the union as listed in §2.2).

## 11. What was read (2026-11-12)

AirLab, "Structured Perception Representations for Off-road Dynamics Learning" (SpatialBEV), Nye, Triest,
Sivaprakasam, Adu, Scherer, Wang; CoRL 2026; arXiv 2610.22900; project page theairlab.org/spatial-bev-dynamics.
An ego-centred map, 100 m x 100 m at 0.40 m, of terrain channels (elevation, surface normals, step height,
slope) and visual-foundation-model features; built from a Velodyne LiDAR and a stereo camera with
SuperOdometry's poses; a recurrent dynamics model that samples the map at tyre-track points and predicts the
vehicle's state 5 s ahead; MPPI planning on a full-size ATV at 8 to 10 m/s with a laptop GPU. Code: "coming
soon", none released. The paper evaluates the dynamics and the driving; it does not evaluate the
representation on its own, so the testability argued for in §8 is ours to show. Channel counts and the
planner's figures were read from a summary of the paper's later sections, not verbatim.
