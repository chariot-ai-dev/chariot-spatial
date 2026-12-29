# terrain

The terrain memory: camera frames fused over time into a grid around the chair, on the odometry frame. `spr_terrain.hh` is the API. The map reports evidence: what was seen where, how long ago and how surely. It gives no verdict of free space (CH-DES-003).

It keeps two things for each cell:

- **The smoothed map**, a port of the numpy reference (metis-worlds `semantic_world/terrain.py` b9f4688): heights, occupancy per height band and class votes, spread over each point's footprint and forgotten with time and distance.
- **The direct evidence**: the last hazard, ground or unresolved observation *in that cell*, and the last direct height. It wins over the smoothed map. Hazards are kept apart by kind (kerb, drop, still obstacle, mover), each with its own time, confidence and expiry. Each cell is divided into 4 x 4 parts of 2.5 cm, and a hazard stands on the parts where it was seen.

## How to read a published cell

Existing SPR layers carry all of it.

| The cell | OBSERVED | AGE | CLASS, CLASS_CONF |
|---|---|---|---|
| seen directly in the last frame | 0 | 0 | the class and its own confidence |
| remembered | frames since then, 1 to 253 | 0.1 s since then, at most 200 (20 s) | the same |
| **inferred** from its neighbours only | 254 | 255 | the smoothed map's |
| seen, but not resolved: unknown, or unknown where there was floor before | 0 to 253 | as above | 0, 0 |
| never seen, or expired | 255 | 255 | 0, 0 |

- OBSERVED and AGE belong to the evidence of the **published class**. Floor seen now does not make a remembered wall look new.
- ELEVATION_CONF is 255 for a height measured now, halves every 10 s and every 5 m, and is 0 when the height is only inferred or no step is known.
- STEP is the larger of the raw step between neighbouring heights of one frame and the step in the smoothed heights.
- "Unknown with floor before it" and "unknown, never floor" look the same. A flag that tells them apart would need a new layer.
- A cell with a hazard in one part of it: an output cell that reaches that part shows the hazard. One that does not shows the ground seen beside it, if ground was seen there no longer ago than the hazard.
- Read CLASS and HEIGHT_BAND together: floor under an overhang is class FLOOR with the overhang bit.

## How fast things appear and disappear

| | Frames |
|---|---|
| a hazard (obstacle, mover, drop, stairs, kerb) or an unresolved view appears over any floor history | **1** |
| a single false detection is gone after | **3** frames that directly see floor there |
| a hazard seen in two or more frames, of one class or of several, is gone after | at least 5 such frames; the smoothed map can hold it longer (7 for an object seen 10 times) |
| an unresolved view is gone after | 1 frame that directly sees floor |
| a hazard seen in one frame out of three | stays |

Only ground seen **on the hazard's own parts** counts: input cells that show nothing but ground must cover the whole part. Floor beside it, frames that do not see it, and rays that pass over it clear nothing. Such a cell keeps its hazard until it expires: 2 s for a mover, 20 s or 10 m for the rest. It then becomes **unknown**, not floor, or shows the next hazard that is still valid. Far away direct points are sparse, so a false detection there can stay for those 20 s.

A false class stays as long: a wall reported once where there is a kerb is shown as a wall for 20 s, however often the kerb is seen, unless ground clears both.

## Where it leaves the reference

Each rule is marked in `spr_terrain.cc`. The tests are in `test/`: *evidence*, *geometry* and *admission* are `spr_terrain_<name>_test.cc`.

| | Rule | Reason | Test |
|---|---|---|---|
| D1 | What a frame directly sees in a cell is published in that frame: a hazard, else "unresolved", else ground. A static band occupied over a ground class is an obstacle. An obstacle without a band occupies the low one. A height older than the hazard is not shown with it. **Any** hazard renews the warning, whatever its class; only ground counts it down. The worst kind still valid is shown. | After 8 floor frames a person read as floor for 2 frames, a wall for 3 | evidence: `appears`, `objects_appear`, `unresolved_over_floor`, `clearing`, `mixed_hazards`; sequence |
| D2 | OBSERVED, AGE and ELEVATION_CONF come from direct observations of the published kind of evidence. A neighbour's kernel refreshes none of them. | A cell never seen came out as fresh floor | evidence: `inferred` |
| D3 | One frame is one piece of evidence: per cell and band it adds at most 0.85 and takes at most 0.4, however many points and rays meet there. Nothing is taken from a cell that directly shows a hazard. A cell that directly shows ground takes no occupancy from its neighbours. An unresolved point clears nothing on its ray. | Every 5 cm of every ray counted, so one frame could undo many | evidence: `one_vote_a_frame` |
| D4 | Evidence not seen again becomes unknown after 20 s or 10 m, a mover after 2 s. Each kind of hazard expires on its own: the others in the cell stand, the ground and the smoothed map from before are dropped. A height expires on its own. `publish(…, now)` applies this when the stream has stopped. | Old heights came back with age 0; a stopped stream never aged | evidence: `expires`, `mixed_hazards`; sequence |
| D5 | Heights more than 6 cm (and 2 sigma) apart are not averaged. A direct height that contradicts the mean replaces it. The raw step is kept. A step of 10 cm (and 3 sigma, and the bias) between two ground cells of one frame is a KERB, above 35 cm STAIRS_OR_DROP. KERB by votes stays KERB. | A 15 cm kerb at 5 m became 6 cm, and its cells floor | evidence: `kerbs` |
| D6 | Nothing is compared across the window's border. The reference wraps (`np.roll`). | Floors 16 m apart made a kerb | geometry: `the_border_is_the_end` |
| D7 | `update` refuses, and leaves the memory untouched: a stamp or pose that is not finite, a repeated or earlier stamp, one more than 2 s ahead (unless `resume()` was called), a pose further than 4 m/s and 6 rad/s explain, another stream, or a frame without its required planes. It says which, and counts them. `reset()` starts over. `relocated()` is true after three refused poses in a row that agree with each other. `publish` shows nothing for a pose that far from the last frame's, or a `now` before it. | Any of these could refresh or move old evidence, or lock out every later frame | admission; sequence |
| D8 | A class this build does not know is OTHER_OBSTACLE. | It indexed past the class votes | evidence: `appears`; admission: `random_frames` |
| D9 | The confidence is that of the published class: the observation's own for a direct hazard, how surely the heights differ for a kerb from heights. The bias is forgotten with its evidence. | A person carried the floor's 223; an old bias diluted a new one | evidence: `confidence`, `numbers` |
| D10 | On the way in, a hazard takes every part of a cell that its input cell reaches. Ground clears a part only when it covers it whole. An output cell shows the worst hazard with a part that reaches it, or an unresolved cell that touches it. An object's box holds all its parts, and whole cells where only the smoothed map is occupied. | Turning lost an occupied cell; after a move of 8 cm the floor beside a hazard cleared it | geometry; sequence |

**Everything else is still the reference.** `test/spr_terrain_reference_test.cc` compares with `test/reference/`, a frozen copy of the port from before these rules. It compares the state of a drive through walls, people and kerb labels, the occupancy where no cap acts, and the published grid on floor. There is no compatibility switch: one would put a mode into the product in which a person can come out as floor. The rules that act everywhere are turned off by parameters (D4) or left out of the comparison by name (D3's occupancy). The copy was compared cell for cell with the numpy reference on chair replays before the migration; that comparison was not repeated here.

## With the pairer

The pairer (`spr/spr_frame.hh`) holds back a frame whose stamp or source does not follow, until three in a row agree. It says how the delivered frame follows, and the memory must hear of it. It commits only what the consumer took:

```cpp
pairer.pump(now_ns, [&](const Header& h, const std::vector<Part>&, const Delivery& d) {
    if (d.step == Step::NEW_EPOCH) memory.reset();      // another clock or source, or the first frame
    if (d.step == Step::RESUMED) memory.resume();       // the same clock after a gap: the evidence ages
    Update u = memory.update(planes_of(h, d.view), pose, stamp);
    if (u == Update::POSE_JUMP && memory.relocated()) { memory.reset(); u = memory.update(planes_of(h, d.view), pose, stamp); }
    return u == Update::ACCEPTED;
});
```

`test/spr_sequence_test.cc` runs this glue. After a wrong frame a sound one is taken again: at once when the wrong one was refused; after at most 0.5 s (5 frames at 10 Hz) when its stamp was ahead by less than that; with the third sound one when the wrong one was the very first.

## Limits

- **A doorway of 0.85 m does not come out wide enough for a chair of 0.64 m.** The published free width is 0.42 m in the median over headings and offsets, 0.29 m at worst. The input frame alone leaves 0.69 m: a cell of 10 cm that holds a bit of the wall is wall. Showing it on a turned grid of 10 cm costs the rest. Measured on drawn frames, six per case, on a chair that drives and turns. A planner that asks for a chair-wide strip of cells that show only floor will not pass a door on this grid.

- D10 makes things larger at an odd heading or position: an object 0.4 m wide is shown about 0.6 m wide. At an aligned pose it keeps its size.
- A small jump of the pose within the speed limits is not noticed. Neither is a jump after a long gap.
- A single unseen cell inside floor can fall between two output cells after a turn. Hazards and unresolved cells cannot.
- `update` cannot check how long the planes are: pass those of a checked `frame::View`.
- A cell with POINTS = 0 is skipped whatever its class. The contract uses that for ground only.
- The numbers are choices, not measurements: none was tuned on recordings of real cameras.
