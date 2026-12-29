# test

Unit and contract tests. All but `spr_compat_test`, `spr_range_test`, `spr_frame_test` and `spr_vt02_test` cover the terrain memory (`terrain/README.md`); `spr_malformed_test` and `spr_sequence_test` cover the pairer too.

`spr_terrain_rule_test` holds the traces that once showed floor where a warning or "unknown" was owed. Each runs on the memory and on the integration.

`spr_sequence_test` runs random drives through the integration, against an oracle of its own: exact polygons of what each input cell said, cut and replayed for the cells that are checked. A second oracle replays the same frames for each part of 2.5 cm and expects the exact class, confidence, bands, `OBSERVED` and `AGE`. Its header states the world and what must hold. The default is 24 sequences from seed 1. More by hand, for example 5000 from seed 1000:

```sh
bazel run -c opt //test:spr_sequence_test -- 5000 1000
```

`spr_malformed_test`, `spr_sequence_test` and `spr_terrain_admission_test` are there for the sanitizers. A plain run proves little about reads out of bounds:

```sh
bazel test //test:all --copt=-fsanitize=address,undefined,float-cast-overflow --copt=-fno-sanitize-recover=all \
  --copt=-fno-sanitize=enum --copt=-D_GLIBCXX_DEBUG --linkopt=-fsanitize=address,undefined
```

`-fno-sanitize=enum`: SPR keeps enum values it does not know (MIGRATION.md, "Open finding").

`reference/` is the terrain memory from before its rules D1 to D10, frozen. It is an oracle with known defects.
