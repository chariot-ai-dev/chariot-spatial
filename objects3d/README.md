# objects3d

Static objects beside the chair as upright 3D boxes with covariance, from object masks and odometry. **A reference implementation in Python (numpy only),
not built by Bazel and not used by any node.** A C++ version follows only after it has passed on recordings.

- An object is a track of masks: each mask goes to the track whose box predicts its outline, before that by its foot on the ground.
- One upright box is fitted to the outlines of a track. It stands on the ground, so one view already gives a range.
- Edges cut by the image border or by a nearer mask only say "at least this far".
- The covariance holds the noise of masks and of each frame's pose. **It does not hold constant errors** (mounting, heading drift, late images).
- `l_seen`, `w_seen`, `yaw_seen` say what was observable: an extent that was not seen is a guess and must not be read as free space.
- `poor`: one box does not explain the masks (several things under one mask, or a wrong track). Such a box is widened to its ground contacts.

Test: `python3 -m unittest discover -s objects3d`. Evaluation: chariot-testing `v1/objects3d`.
