# Design: a map that knows how wrong a floor point can be

Status: proposal for the release after v0.1.0-sim. Nothing of it is built. Today's rule takes each point as right to 2.5 cm ([terrain/README.md](../terrain/README.md), Limits); real cameras are not. The calibration target is 0.5 degrees.

**The error.** A camera at height h = 0.66 m puts a floor pixel at distance d. An angle error a moves the point by a (d² + h²)/h along the view and by about a·d across it. A height error δ moves it by δ·d/h: 1 cm is 3 cm at 2 m and 8 cm at 5 m. A slope of the floor acts like pitch.

| along / across the view, cm | 1 m | 2 m | 3.5 m | 5 m |
|---|---:|---:|---:|---:|
| 0.1 degrees | 0.4 / 0.2 | 1.2 / 0.4 | 3.4 / 0.6 | 6.7 / 0.9 |
| 0.25 degrees | 0.9 / 0.5 | 2.9 / 0.9 | 8.4 / 1.6 | 17 / 2.2 |
| 0.5 degrees | 1.9 / 1.0 | 5.9 / 1.8 | 17 / 3.1 | 34 / 4.4 |

**What the producer states.** Per frame, in the header: a bound (not a sigma) on angle, camera height and stamp. The map computes the error of each cell from the camera poses and adds the bound of localisation since the capture. A producer that measures range itself (learned depth, stereo) needs a bound per cell instead: a new layer with the error along the view, cm. Both are additive to the contract. No statement means: warns, clears nothing.

**What the map does with it**, before a frame reaches the memory:

- A hazard or unresolved view counts in every part that it can touch under any admissible error.
- A part is ground only if every place where it can lie was seen as ground in this frame. A hazard there would have been reported at one of those places. So a wide floor keeps its inside and loses a rim. The simpler test, "each point stays inside its own cell", clears nothing once twice the error exceeds 10 cm.
- The rest of the rule stays. A warning spread wide from afar shrinks when the chair comes closer: nearer ground has a smaller error and clears the surplus.

**What clear floor remains.** Drawn plane, two front cameras (100 degrees, pitched down 15), one frame, aligned grid, whole cells of 10 cm, share of the strip 0.8 m wide within 0.25 m of the distance. 384 and 96 are the pixels across the image that each give a point.

| | 1 m | 2 m | 3.5 m | 5 m |
|---|---:|---:|---:|---:|
| 384: no error | 75 % | 100 % | 100 % | 100 % |
| 384: 0.1 / 0.25 / 0.5 degrees | 50 / 50 / 50 % | 100 / 100 / 100 % | 100 / 100 / 100 % | 21 / 12 / 4 % |
| 384, simpler test: 0.1 / 0.25 / 0.5 | 71 / 67 / 67 % | 100 / 100 / 83 % | 100 / 0 / 0 % | 0 / 0 / 0 % |
| 96: no error | 71 % | 100 % | 62 % | 25 % |
| 96: 0.1 / 0.25 / 0.5 degrees | 46 / 46 / 46 % | 100 / 100 / 100 % | 0 / 0 / 0 % | 0 / 0 / 0 % |
| 384: floor lost before a wall, 0.1 / 0.25 / 0.5 | none clear | 0.1 / 0.1 / 0.1 m | 0.1 / 0.1 / 0.2 m | 0.6 / 0.7 / 0.7 m |

At 1 m the lower edge of the image cuts the strip; at rest nothing fills it, driving does. At 5 m the holes between the rays decide, more than the angle: one unseen cell within reach of the error blocks its neighbours. Turned grids and more frames are not in the table, and turned grids will cost more. Expect a map that is useful to about 3.5 m with a point from every pixel, and to about 2 m with one point in four.

**What shrinks the error.**

- *Known camera height*: it fixes the scale, and removes none of the angle error.
- *Two cameras side by side*: triangulation over a baseline b has the error a·d²/b for a relative angle a. The front pair has b = 0.58 m, about the camera height, so it gains nothing by itself. It is a second, partly independent bound: count only ground that both allow, and withhold clearing when they disagree by more than their bounds.
- *Two views while driving*: this helps. With 0.5 degrees of pitch error a floor point seen at 5 m and again after 1 m of travel appears to move 12 cm too much or too little. If the motion and the point are known to 2.5 cm, that shows a constant angle error to about 0.1 degrees. It does not show the pitch of a single frame (bumps, braking); that needs the IMU, and stays in the bound.

**Cost.** Per frame a window of up to 9 x 3 cells around each cell at 5 m, a few ms by estimate, not measured. The memory and its parts do not change.

**Tests.** The drawn plane and walls with a drawn angle, height and pose error up to the bound: no cell that a wall touches may be clear. A frame just beyond the bound shows that the test can fail.

**Open.** Whether a pitch bound holds while driving (measure with the IMU); unseen cells within reach: block, as above, or allow single ones; the bound of localisation, which adds to all of this.
