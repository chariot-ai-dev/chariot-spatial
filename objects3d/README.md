# objects3d

Static objects beside the chair as upright 3D boxes with covariance, from object masks and odometry. **A reference implementation in Python (numpy only),
not built by Bazel and not used by any node.** A C++ version follows only after it has passed on recordings.

- An object is a track of masks: each mask goes to the track whose box predicts its outline, before that by its foot on the ground.
- One upright box is fitted to the outlines of a track. It stands on the ground, so one view already gives a range.
- Edges cut by the image border or by a nearer mask only say "at least this far".
- The box's own covariance holds the noise of masks and of each frame's pose. Errors that stay the same through a pass (heading drift, camera mounts and roll, pitch
  and yaw common to all cameras, late images) come from an **error budget, which is an input**: `constant_errors()` turns it into the part of the covariance that more frames do not shrink.
  Whoever calibrates the chair states the budget. A budget smaller than the true errors makes the output unsafe, and nothing here can notice it reliably.
- `near_surface()` gives the distance to use: the nearer of the ground contact and of the fit less one standard deviation of the constant errors.
  **This `near` is the default for every consumer.** The fit alone stays beside it as `fit_not_for_clearance` with `fit_sd`: for the map and for tracking, never for
  deciding whether the chair fits through. The same holds for the boxes of `finish()`.
- `contact_range` (option, off): the ground contact is taken only from masks up to this many times the track's nearest range. Far foot points are the least exact.
- `near` is a distance from the chair's axle middle, **not a clearance**: whether the chair fits through is decided with its outline swept along its way.
- `l_seen`, `w_seen`, `yaw_seen` say what was observable: an extent that was not seen is a guess and must not be read as free space.
- `poor`: one box does not explain the masks (several things under one mask, or a wrong track). Such a box is widened to its ground contacts.

Test: `python3 -m unittest discover -s objects3d`. Evaluation: chariot-testing `v1/objects3d`.
