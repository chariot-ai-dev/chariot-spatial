# stereo

SprStereo (SGBM range from a stereo pair) and range tracking. **Not migrated yet.** In spr@5dd0c62 `spr_stereo`
compiles against the host's OpenCV (`-isystem /usr/include/opencv4`, `-lopencv_calib3d -lopencv_imgproc
-lopencv_core`), which a pinned, hermetic build cannot use. It moves when OpenCV has a pinned Bazel source
approved in `chariot/manifests/dependencies.yaml`. CH-DES-003: stereo was demonstrated on an ideal simulated
pair only.
