# ground

Pure C++ on `chair/chair.hh` of chariot-contracts: no clock, no transport, no allocation after the constructor, one
thread. Only `map_shelf` touches the system.

| | |
|---|---|
| `pose_history` | 128 poses of the odometry frame. Between two samples it follows one arc; after the newest one it goes on for 0.2 s at most. Another epoch empties it. `at()` = false is an answer: not known |
| `ground_map` | 160 x 160 cells of 0.10 m round the chair, from views of the network that each bring their own geometry and capture time. What a cell says: top of `ground_map.hh` |
| `sector_watch` | fine, slow or stop for a wished motion, from the age of each view and lost cameras |
| `map_shelf` | the cells from the map's process to its readers' through shared memory, without a broker process. The header goes as a message |
| `net_view` | the network's output type (owner: chariot-perception `meteor/net_out.hh`) |

## From a picture to cells

1. The pose at the **capture** time is asked from the history. None: the picture is not used, and its view grows old.
2. **Ground.** Every map cell within reach looks itself up in the picture. So there are no gaps between far network cells, and
   what an obstacle hides is not written. Not written either: where the network is unsure; where one network cell covers more than 3 m
   of ground; from a thing's own distance on, below it in the picture (the foot of a wall, the
   floor under a table). In a network cell deeper than 0.15 m (from about 1.5 m on) the half next to a cell of another use is
   ground of *unknown* use: a far sidewalk cell does not spread over the road.
3. **Things** stand at the distance along the ray, from the cell's left edge to its right edge, joined with the neighbour's when they are
   of one class and no more than 0.6 m apart (no opening for the chair). Without a distance: where they meet the ground. Higher
   than 1.6 m: the chair passes under it. A kerb or a drop is a line at its distance; the rest of its network cell is not seen.
4. A thing gives way only to ground seen 0.15 s later. A person is written for 0.3 s and then is unknown, unless ground was seen.

The memory lies on the odometry frame's axes (25.6 m, scrolling); `view()` turns it into base_link of the reference pose. A single
cell with a thing in it is never lost by the turning.

**Known limits.** The ground is taken as flat: a slope or a kerb under the wheels shifts far cells. A kerb or a drop is as good as the
network's class, and its distance only for things: floor is placed by the ray alone. Cells the lenses never see (beside and under the chair) are not seen, and read so.

What ground is for (`use`) changes at the second look that says so within 0.2 s, if two or more fresh looks said something else before; a cell that was seen only
once or not lately takes the newest look at once. Obstacles, people, kerbs and drops count at the first look.

## Ground nobody saw

No lens sees the ground under the chair or right beside it, and not seen is never free. Two things make it known:

- **The chair stands on it.** Every cell under the measured outline, at every pose up to the newest pose sample (not at poses that are only
  expected), is ground. It keeps the use it was seen to have.
- **A person's word:** `vouch(pose, t_ns, tracks, left)`, called once when a person wishes to go or while one drives. Every cell up to 0.65 m beyond the
  outline that `view()` shows as unseen becomes floor, sidewalk; ground there that no lens can look at is renewed, so the ring ages as one.
  `left` says what was held against it: a thing or a kerb, however old, a person or a track, a lens that could see the cell and shows no ground. The
  first look that shows something at such a cell takes the word back; a lens that is unsure does not.

Where somebody stood, the ground is unseen once the person is no longer on the map, until a look or a word, or until `passed(tracks)` has
seen that who walked there is elsewhere now: then it is what it was before. The same where the network took a part of him for an obstacle
(`other_obstacle`), but only if a walking person's track covered the cell at every look that marked it, and no more than one look showed it while he was
going away. Where he stopped, a word is needed: he may have put something down. A person's mark never takes the place of a thing's.
**What remains:** a thing that somebody leaves in the blind ring and that no picture ever shows is not known, and the ground there reads free.
The tracks hold who is still there.

Both age like a look: a chair that stood for 13 s needs a new word. While it drives, what gets into the blind ring was seen ahead before.
The word is a stopgap until near-field sensors say what is there; it knows no hole and no step.

## Sidewalk only where it is joined

The network sees sidewalks on roads, sure of itself, in large patches, and again from every place. More looks do not help, so `use` says sidewalk only

- at the **second straight look**, 0.3 s or 0.2 m after the first. A view to the side (`view` >= `straight`) opens none; it may close. Where a person gave his word, the
  first look that says the same is enough;
- where it is **joined to the chair's own ground**: what it stands on, what it has driven over while that is in the map. A way of sidewalk cells leads there, as wide
  as the driving box everywhere, with no kerb, drop, road, grass or unseen ground across it. Anything else that looks like a sidewalk is `unknown`; the contract has no
  word for it.

A marked drop with a gap of up to 0.5 m is one edge. Sidewalk beside a road needs no mark between them: readers keep the distance to road cells as to an edge.
Standing at the start, the ring that no lens sees is unseen: nothing is joined until a person's word. A single unseen cell among sidewalk does not count as a break.

**What remains:** a wrong patch that touches the true sidewalk, with no kerb or road seen between them, is joined and reads sidewalk.

## Where a thing stands

The ground is placed by its ray alone. A thing or a person is placed by the **nearer** of two: the network's distance, and where the lowest cell under it meets the
floor. What hangs (a table edge, a branch, a barrier) has no foot: its lowest cell meets the floor behind it, so the distance counts. What runs off the picture's lower
rim is no farther than the floor at the rim; of a person there (`dist_conf` 1) the distance says nothing.

- A patch of `other_obstacle` that touches a person and reaches no lower than his feet is a part of him and stands where he stands. Lower, or apart from him: a thing.
- A thing that by its distance would stand where no lens sees the floor, although its lowest cell lies above the rim, contradicts itself. One look holds 0.5 s and then
  leaves the ground as it was; a second one 0.2 s later at the same place makes it a thing like any other.
- The floor seen **under** something that hangs does not take it away when the thing itself is over the picture's upper rim.

**What remains:** legs that read as an obstacle while the rest of the person does not are a thing; a bag at somebody's feet that reads no lower than they do is his until he
has gone on.
