# terrain

The terrain memory: camera frames fused over time into a grid around the chair, on the odometry frame. `spr_terrain.hh` is the API. The map reports evidence: what was seen where, how long ago and how surely. It gives no verdict of free space (CH-DES-003).

It keeps two things for each cell:

- **The smoothed map**, a port of the numpy reference (metis-worlds `semantic_world/terrain.py` b9f4688): heights, occupancy per height band and class votes, spread over each point's footprint and forgotten with time and distance.
- **The direct evidence**: the last hazard, ground or unresolved observation *in that cell*, and the last direct height. It wins over the smoothed map.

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
- Read CLASS and HEIGHT_BAND together: floor under an overhang is class FLOOR with the overhang bit.

## How fast things appear and disappear

| | Frames |
|---|---|
| a hazard (obstacle, mover, drop, stairs, kerb) or an unresolved view appears over any floor history | **1** |
| a single false detection is gone after | **3** frames that directly see floor there |
| a hazard seen in two or more frames is gone after | at least 5 such frames; the smoothed map can hold it longer (7 for an object seen 10 times) |
| an unresolved view is gone after | 1 frame that directly sees floor |
| a hazard seen in one frame out of three | stays |

Only direct observations of the cell count. Frames that do not see it, and rays that pass over it, clear nothing. Such a cell keeps its hazard until it expires: 2 s for a mover, 20 s or 10 m for the rest. It then becomes **unknown**, not floor. Far away direct points are sparse, so a false detection there can stay for those 20 s.

## Where it leaves the reference

Each rule is marked in `spr_terrain.cc`. The tests are in `test/`: *evidence*, *geometry* and *admission* are `spr_terrain_<name>_test.cc`.

| | Rule | Reason | Test |
|---|---|---|---|
| D1 | What a frame directly sees in a cell is published in that frame: a hazard, else "unresolved", else ground. A static band occupied over a ground class is an obstacle. An obstacle without a band occupies the low one. A height older than the hazard is not shown with it. A lesser hazard counts a greater one down, it does not replace it. | After 8 floor frames a person read as floor for 2 frames, a wall for 3 | evidence: `appears`, `objects_appear`, `unresolved_over_floor`, `clearing` |
| D2 | OBSERVED, AGE and ELEVATION_CONF come from direct observations of the published kind of evidence. A neighbour's kernel refreshes none of them. | A cell never seen came out as fresh floor | evidence: `inferred` |
| D3 | One frame is one piece of evidence: per cell and band it adds at most 0.85 and takes at most 0.4, however many points and rays meet there. Nothing is taken from a cell that directly shows a hazard. A cell that directly shows ground takes no occupancy from its neighbours. An unresolved point clears nothing on its ray. | Every 5 cm of every ray counted, so one frame could undo many | evidence: `one_vote_a_frame` |
| D4 | Evidence not seen again becomes unknown after 20 s or 10 m, a mover after 2 s. A height expires on its own. `publish(…, now)` applies this when the stream has stopped. | Old heights came back with age 0; a stopped stream never aged | evidence: `expires` |
| D5 | Heights more than 6 cm (and 2 sigma) apart are not averaged. A direct height that contradicts the mean replaces it. The raw step is kept. A step of 10 cm (and 3 sigma, and the bias) between two ground cells of one frame is a KERB, above 35 cm STAIRS_OR_DROP. KERB by votes stays KERB. | A 15 cm kerb at 5 m became 6 cm, and its cells floor | evidence: `kerbs` |
| D6 | Nothing is compared across the window's border. The reference wraps (`np.roll`). | Floors 16 m apart made a kerb | geometry: `the_border_is_the_end` |
| D7 | `update` refuses, and leaves the memory untouched: a stamp or pose that is not finite, a repeated or earlier stamp, a pose further than 4 m/s and 6 rad/s explain, another stream, or a frame without its required planes. It says which, and counts them. `reset()` starts over. `publish` shows nothing for a pose that far from the last frame's, or a `now` before it. | Any of these could refresh or move old evidence | admission |
| D8 | A class this build does not know is OTHER_OBSTACLE. | It indexed past the class votes | evidence: `appears`; admission: `random_frames` |
| D9 | The confidence is that of the published class: the observation's own for a direct hazard, how surely the heights differ for a kerb from heights. The bias is forgotten with its evidence. | A person carried the floor's 223; an old bias diluted a new one | evidence: `confidence`, `numbers` |
| D10 | An output cell shows the worst hazard or unresolved cell that touches it, not only the cell under its centre. On the way in, a hazard takes every memory cell that the middle of its own cell (half its side wide) reaches. An object's box reaches its cells' outer edges. | Turning lost an occupied cell | geometry |

**Everything else is still the reference.** `test/spr_terrain_reference_test.cc` compares with `test/reference/`, a frozen copy of the port from before these rules. It compares the state of a drive through walls, people and kerb labels, the occupancy where no cap acts, and the published grid on floor. There is no compatibility switch: one would put a mode into the product in which a person can come out as floor. The rules that act everywhere are turned off by parameters (D4) or left out of the comparison by name (D3's occupancy). The copy was compared cell for cell with the numpy reference on chair replays before the migration; that comparison was not repeated here.

## Limits

- D10 makes things larger at an odd heading or position: an object 0.4 m wide is shown 0.6 to 0.7 m wide. At an aligned pose it keeps its size.
- A small jump of the pose within the speed limits is not noticed. Neither is a jump after a long gap.
- A single unseen cell inside floor can fall between two output cells after a turn. Hazards and unresolved cells cannot.
- `update` cannot check how long the planes are: pass those of a checked `frame::View`.
- A cell with POINTS = 0 is skipped whatever its class. The contract uses that for ground only.
- The numbers are choices, not measurements: none was tuned on recordings of real cameras.
