# terrain

The terrain memory: camera frames fused over time into a grid around the chair, on the odometry frame. `spr_terrain.hh` is the API. The map reports evidence: what was seen where, how long ago and how surely. It gives no verdict of free space (CH-DES-003).

## The rule

**A published cell is FLOOR or RAMP only if every part of its area has direct ground that is newer than every hazard, unresolved observation or expiry that ever touched that part.** Otherwise it shows the warning, or it is unknown.

The memory divides each cell into 4 x 4 parts of 2.5 cm, on the odometry frame. The rest follows from the rule:

- **Touching and covering.** An observation is somewhere in its input cell. A hazard or an unresolved view touches every part that this cell reaches. Ground counts for a part only when input cells that show nothing but ground cover it whole.
- **The edge.** Any overlap touches, and any gap is uncovered. Only a shared edge is neither: an overlap or a gap of less than 1 nm counts as one, which is the rounding of the coordinates and nothing physical. The float numbers of the wire's grid are read as the decimals they stand for (0.1, -7.95), so that an aligned grid has shared edges.
- **Direct ground** is a cell of the frame with POINTS above 0, a resolved ground class and the ground band occupied. A frame without the layer POINTS proves no ground, nor does a footprint splat (POINTS 0), nor points that lie overhead only (that is an unresolved view). Such frames and cells still **warn**: their hazards and unresolved views count like any other.
- **Hazards** (kerb, drop, still obstacle, mover) stay on a part until ground has covered it 3 times, or 5 times when the hazard was seen again before it was cleared. Any hazard renews the warning, whatever its kind; the worst kind still valid is shown.
- **An unresolved view** makes the parts it touches unknown. One covering ground observation clears it.
- **Expiry** (2 s for a mover, 20 s or 10 m for the rest, ground too) leaves the parts unknown, never the floor of before. It holds in `update` and, through `now`, in every `publish` and `objects` of a stream that stopped.
- **Publishing** asks all parts that the area of the output cell reaches, at any pose and resolution. Class, height bands and age are those of the parts reached.
- **Inferred ground is no ground.** A cell that only its neighbours' kernels fill can be a warning, or unknown, never FLOOR. What a hazard gave its neighbours expires with it.
- **The window.** The memory keeps 5 cells more than it publishes on each side. What leaves that border is forgotten and comes back as unknown. So a hazard stays known while it is within 8 m of the chair **along the odometry axes**. The corners of a turned output grid lie beyond that and are unknown.

Beside this *direct evidence* stands the **smoothed map**, a port of the numpy reference (metis-worlds `semantic_world/terrain.py` b9f4688): heights, occupancy per height band and class votes, spread over each point's footprint and forgotten with time and distance. It gives heights, kerbs between heights, FLOOR or RAMP for a clear cell, and warnings where nothing direct is known. It never clears anything, and a kerb between heights turns a clear cell into KERB.

## How to read a published cell

Existing SPR layers carry all of it.

| The cell | OBSERVED | AGE | CLASS, CLASS_CONF |
|---|---|---|---|
| a hazard stands on a part of it | frames since it was last seen under this cell, 0 to 253 | 0.1 s since then, at most 200 (20 s) | the hazard and its own confidence |
| clear: the rule holds | frames since the **oldest** ground in the memory's cells under it | 0.1 s since then | FLOOR or RAMP, the votes' confidence |
| seen, but not all of it, or not resolved: **unknown** | frames since the last look at one of the parts it reaches, 0 to 253 | 0.1 s since then | 0, 0 |
| a warning **inferred** from its neighbours only | 254 | 255 | the smoothed map's |
| only its height is inferred: **unknown** | 254 | 255 | 0, 0 |
| never seen, or expired: **unknown** | 255 | 255 | 0, 0 |

- **Read CLASS for whether something is known, not OBSERVED.** OBSERVED 0 with class 0 is a cell just looked at, at least in part, and not known.
- An unknown cell has no height, no sigma and no step, and ELEVATION_CONF 0. A height belongs to a memory cell and says nothing for an area that was not seen whole. Its neighbours' STEP has counted it.
- **Read STEP beside CLASS.** A cell can be FLOOR and carry a STEP of any size: SPR.md 2.2 shows a hole as STEP below 0, whatever the class. A step that one frame measured between two ground cells is a KERB or STAIRS_OR_DROP here (D5). One between two frames, or one that only the producer's STEP names, stays a number.
- ELEVATION_CONF is 255 for a height measured now, halves every 10 s and every 5 m, and is 0 when the height is only inferred or no step is known.
- STEP is the larger of the raw step between neighbouring heights of one frame and the step in the smoothed heights. The most severe step at a cell names both its class and its STEP.
- Read CLASS and HEIGHT_BAND together: floor under an overhang is class FLOOR with the overhang bit.
- "Unknown after a hazard" and "unknown, never floor" look the same. A flag that tells them apart would need a new layer.

## How fast things appear and disappear

| | Frames |
|---|---|
| a hazard or an unresolved view appears over any floor history | **1** |
| a single false detection is gone after | **3** frames whose ground covers it |
| a hazard seen again before it was cleared is gone after | **5** such frames |
| an unresolved view, or an expired hazard, is floor again after | **1** such frame |
| a hazard seen in one frame out of three | stays |

Floor beside a hazard, frames that do not see it, and rays that pass over it clear nothing. Such a cell keeps its hazard until it expires, then it is unknown. Far away direct points are sparse, so a false detection there can stay for those 20 s.

A false class stays as long: a wall reported once where there is a kerb is shown as a wall for 20 s, however often the kerb is seen, unless ground clears both.

## Where it leaves the reference

Each rule is marked in `spr_terrain.cc`. The tests are in `test/`: *rule*, *evidence*, *geometry* and *admission* are `spr_terrain_<name>_test.cc`.

| | Rule | Reason | Test |
|---|---|---|---|
| D1 | The rule above. A static band occupied over a ground class is an obstacle. An obstacle without a band occupies the low one. A height or step older than the hazard or the unresolved view is not shown with it. | After 8 floor frames a person read as floor for 2 frames, a wall for 3; an expired hazard left the floor of before | rule; evidence: `appears`, `objects_appear`, `unresolved_over_floor`, `clearing`, `mixed_hazards`; sequence |
| D2 | OBSERVED, AGE and ELEVATION_CONF come from direct observations. A neighbour's kernel refreshes none of them, and gives no ground. | A cell never seen came out as fresh floor | evidence: `inferred`; sequence |
| D3 | One frame is one piece of evidence: per cell and band it adds at most 0.85 and takes at most 0.4, however many points and rays meet there. Nothing is taken from a cell that directly shows a hazard. A cell that directly shows ground takes no occupancy from its neighbours. An unresolved point clears nothing on its ray. | Every 5 cm of every ray counted, so one frame could undo many | evidence: `one_vote_a_frame` |
| D4 | Evidence not seen again expires after 20 s or 10 m, a mover after 2 s. Each kind of hazard expires on its own, and takes the smoothed map of its cell with it, and what it gave its neighbours. A height expires on its own. | Old heights came back with age 0; a stopped stream never aged | rule: `expiry`; evidence: `expires`, `mixed_hazards`; sequence |
| D5 | Heights more than 6 cm (and 2 sigma) apart are not averaged. A direct height that contradicts the mean replaces it. The raw step is kept. A step of 10 cm (and 3 sigma, and the bias) between two ground cells of one frame is a KERB, above 35 cm STAIRS_OR_DROP. Of two steps at a cell the greater names it. | A 15 cm kerb at 5 m became 6 cm, and its cells floor | evidence: `kerbs`; rule: `scores_and_steps` |
| D6 | Nothing is compared across the window's border. The reference wraps (`np.roll`). | Floors 16 m apart made a kerb | geometry: `the_border_is_the_end` |
| D7 | `update` refuses, and leaves the map untouched: a stamp or pose that is not finite, a repeated or earlier stamp, one more than 20 periods ahead (unless `resume()` was called just before), a pose further than 4 m/s and 6 rad/s explain, another stream, or a frame without its required planes. It says which, and counts them. `relocated()` is true after three `POSE_JUMP` in a row that agree with each other; any other refusal between them breaks the run, also that of a frame which would have started a new epoch. `publish` shows nothing for a pose that far from the last frame's, or a `now` before it. | Any of these could refresh or move old evidence, or lock out every later frame | admission; sequence |
| D8 | A class this build does not know is OTHER_OBSTACLE. | It indexed past the class votes | evidence: `appears`; admission: `random_frames` |
| D9 | The confidence is that of the published class: the observation's own for a direct hazard, how surely the heights differ for a kerb from heights, the votes' share else. The bias is forgotten with its evidence. | A person carried the floor's 223; an old bias diluted a new one | evidence: `confidence`, `numbers` |
| D10 | Evidence, bands and age belong to the parts, on the way in and out. An object's box holds the parts where a still obstacle was seen in the low or body band, and whole cells where only the smoothed map is occupied. | Turning lost an occupied cell; after a move of 8 cm the floor beside a hazard cleared it | geometry; rule; sequence |
| D11 | Only direct ground clears: POINTS above 0 and the ground band occupied. A hazard counts without a direct point. The smoothed map takes no splat, and a frame without POINTS as the reference does. | A producer that splats and leaves POINTS out cleared walls with ground no camera had seen | rule: `provenance`; sequence |

**Everything else is still the reference.** `test/spr_terrain_reference_test.cc` compares with `test/reference/`, a frozen copy of the port from before these rules. It compares the state of a drive through walls, people and kerb labels, the occupancy where no cap acts, and the published grid where floor was seen. There is no compatibility switch: one would put a mode into the product in which a person can come out as floor. The rules that act everywhere are turned off by parameters (D4) or left out of the comparison by name (D3's occupancy). The copy was compared cell for cell with the numpy reference on chair replays before the migration; that comparison was not repeated here.

## The integration

`terrain::Map` (`spr_map.hh`) is the way from a producer's packets to this memory. A node brings headers, chunks, the time and a pose for each frame, and reads `publish()`:

```cpp
Map map(rig, params, n_streams, release);           // params.cadence.period_s: the producer's period
map.on_header(h); map.on_chunk(stream, chunk);
map.pump(now_ns, [&](const Header& h, Pose& pose) { return odometry_at(h.stamp_ns, pose); });   // false: no pose, refused
Grid g = map.publish(pose_now, now);                // now: the present time, s, on the clock of the stamps
```

- **The producer must send POINTS.** Without that layer nothing can become clear: the map only warns, and `unproven()` counts such frames. The prototype producer SprTruth leaves it out unless `memory_layers = true`, and fills it only with `lift = scatter`. With the other lift every POINTS is 0. What counts as a direct point of a camera: `docs/SPR.md`, "What counts as direct ground from a camera".
- **A warning is not refused for its form.** An obstacle or an unresolved view with POINTS 0 breaks the convention. It warns like any other and clears nothing, the rest of its frame counts, and `unsupported()` counts the frame.
- **Without a frame there is no clear floor.** A map that no frame reaches does not know who walked in. `publish` needs the present time, and when the last frame taken is more than `Params::blind_s` old, 0.5 s, the grid is not `valid()`: no cell is clear, what was clear is unknown, and the warnings stay until they expire (a person 2 s, the rest 20 s). It holds for frames refused, missing or late alike. `sight` gives the reason, `last_taken` and `refused` go with it. The first frame taken makes the grid valid again; after a gap of more than 5 periods that is the third that comes. There is no other way to a grid from `Map`. With no sound `now`, nothing is shown.
  - 0.5 s is 5 periods at 10 Hz, as far as the pairer follows a stream without a new confirmation. In that time a chair at 1 m/s and a person walking towards it at 1.5 m/s come 1.25 m closer. The delay from capture to publication is part of it. A producer slower than 2 Hz is therefore blind between its frames. The limit is a choice, not a measurement; `blind_s` takes 0 to 2 s.
  - It covers a whole stream that stops. Floor that the cameras no longer look at, behind the chair for instance, stays clear for up to 20 s, and a camera that fails while others go on is not noticed here: read `AGE`, and watch the cameras at the producer.
- **Every frame is a transaction.** A new epoch and a relocation start a new map. It is built beside the accepted one and takes its place only with a frame it accepted. Until then the accepted map, its clock and its source stay.
- **A reset that the caller declares** is `clear()`: the map goes, and nothing is published until a frame is taken. `epoch()` changes with it, with every new epoch and with every relocation. What was read under one value does not belong to the coordinates of another, so a node that keeps a grid or publishes on a timer compares it.
- **One setting for time.** `Cadence::period_s` (0.01 to 1 s, else `std::invalid_argument`) gives both limits: the pairer believes a stamp at most 5 periods ahead, the memory takes a step of at most 20.
- **Recovery after a wrong frame.** Refused frames cost nothing. A wrong stamp less than 5 periods ahead cannot be told from a sound one: the next sound frames are refused until the clock has passed it, at most 6. That holds for a wrong first frame too, however far ahead its stamp is: one more than 5 periods ahead is given up with the third sound frame that follows another.
- **Three frames of another source, clock or place that agree with each other are believed.** A chair that must not follow them needs an authorised source and an explicit epoch from outside; the contract has neither yet.

`test/spr_terrain_rule_test.cc` and `test/spr_sequence_test.cc` run this class.

## Limits

- **This release is for exact scenes only**: a simulated or drawn scene whose ground points and poses are right to 2.5 cm (below). No real camera on this chair holds that. An error of 0.5 degrees in pitch puts a floor point 6 cm wrong at 2 m and 34 cm at 5 m, so this map must not decide on clear floor for one. The error must first enter the geometry; it does not yet. Proposal: [docs/GROUND-ERROR.md](../docs/GROUND-ERROR.md).
- **A coherent wrong pose cannot be detected here.** Nothing in this memory contradicts a pose that is within the speed limits. After a jump of 0.4 m, or a drift, old hazards stand beside the truth and ground clears the wrong place. A chair that stands still while its reported pose creeps by 2 cm a frame has a true wall shown as FLOOR after ten frames, 1 s, and the wall 20 cm beside it (`registration` in the rule test).
- **What localisation must deliver** is a bound for **each observation the map still holds** (up to 20 s and 10 m old), relative to the pose it is published at: its place is right to **2.5 cm**, one part. That counts all of the drift since the capture, heading error times distance, stamp error times speed, and the cameras' extrinsics, and it holds for a publication on a timer too. Heading alone uses it up with 0.29 degrees at 5 m or 0.18 degrees at 8 m.
  - With each observation right to e, a hazard and the ground beside it can disagree by 2 e. The hazard loses that much of its width: 5 cm at the bound. The consumer adds it to its margin, the map does not. A hazard one input cell wide is gone when the disagreement reaches its 10 cm, so at e = 5 cm. The bound is half of that.
  - Two independent sources that agree on the motion since the last frame are a useful check and no bound: small disagreements add up, and an error common to both passes. When the bound is unknown or larger, `pose_at` must return false, or the caller must `clear()`.
  - It must be **one** odometry frame, with an epoch that changes at every relocalisation or correction. The contract carries neither the bound nor the epoch today.
- **A doorway is not to be judged on this map.** It makes openings narrower: a cell of 10 cm that holds a bit of the frame is frame, and a turned grid of 10 cm costs again. For a doorway of 0.85 m, drawn frames gave a published free width of 0.80 m on a straight, aligned approach and 0.60 m at other fixed headings. The median was 0.42 m over one family of approaches that drive and turn. That is a figure of this family, not a limit. A doorway mode must start from the checked, fresh native frame.
- D10 makes things larger at an odd heading or position: an object 0.4 m wide is shown about 0.6 m wide. At an aligned pose it keeps its size.
- **Rows between sparse points stay unknown.** Far from the camera a pixel's rows are more than 10 cm apart on the floor. A chair that stands still never sees the cells between them directly, so they are not clear. Driving fills them only when the rows fall on new places. Far ahead that depends on the sampling, the heading in the odometry grid and the distance driven per frame. A drawn flat plane, two front cameras (100 degrees, 0.66 m high, pitched down 15), direct hits only, 10 Hz, strip 0.8 m wide, share of clear cells at **3.5 to 5 m**:

  | samples across the image | heading | standing | 0.1 m/s | 0.3 m/s | 0.5 m/s | 0.8 m/s | 1 m/s |
  |---|---:|---:|---:|---:|---:|---:|---:|
  | 48 | 0 | 17 % | 37 % | 87 % | 100 % | 100 % | 100 % |
  | 48 | 17, 45 | 0 | 0 | 0 | 0 | 0 | 0 |
  | 96 | 0 | 42 % | 95 % | 100 % | 100 % | 100 % | 100 % |
  | 96 | 17 | 0 | 61 % | 100 % | 100 % | 96 % | 0 |
  | 96 | 45 | 0 | 60 % | 100 % | 100 % | 92 % | 0 |
  | 192 | 0 | 75 % | 100 % | 100 % | 100 % | 100 % | 100 % |
  | 192 | 17, 45 | 5 % | 100 % | 100 % | 100 % | 100 % | 90 % |
  | 384 | 0, 17, 45 | 100 % | 100 % | 100 % | 100 % | 100 % | 100 % |

  The heading of the odometry frame is arbitrary, so plan with the turned rows. A producer that is to clear floor at 5 m at walking speed needs about 192 samples across 100 degrees. Clear cells there can be up to 6 s old at 0.1 m/s: read `AGE`.
- `update` cannot check how long the planes are: pass those of a checked `frame::View`.
- The numbers are choices, not measurements: none was tuned on recordings of real cameras.
