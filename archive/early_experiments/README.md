# First tests (archive)

These files are a record only. We do not build them or maintain them. They are from the time before the
`marshal_patches` and `marshal_ros` repositories. Their comments are not in Simplified Technical English.

- `patches/`, `patch*.py`, `apply_patch.py`, `tools/make_patch_series.py`: the first method to apply patches
  P1 to P10. The `marshal_patches` repository now has one file for each patch.
- `probe/`, `parse_probe.c`, `schemas/`: small schemas that we used to find parser errors.
- `*.c`, `*.h`, `*.sh`: the first versions of the tests and benchmarks. The current versions are in
  the `tests` directory of the patched library and in `marshal_ros_bench`. The results are in `marshal_ros_bench/results`.
