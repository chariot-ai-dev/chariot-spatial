# test

Unit and contract tests. All but `spr_compat_test`, `spr_range_test`, `spr_frame_test` and `spr_vt02_test` cover the terrain memory (`terrain/README.md`); `spr_malformed_test` covers both.

`spr_malformed_test` and `spr_terrain_admission_test` are there for the sanitizers. A plain run proves little about reads out of bounds:

```sh
bazel test //test:all --copt=-fsanitize=address,undefined,float-cast-overflow --copt=-fno-sanitize-recover=all \
  --copt=-fno-sanitize=enum --copt=-D_GLIBCXX_DEBUG --linkopt=-fsanitize=address,undefined
```

`-fno-sanitize=enum`: SPR keeps enum values it does not know (MIGRATION.md, "Open finding").

`reference/` is the terrain memory from before its rules D1 to D10, frozen. It is an oracle with known defects.
