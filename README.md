# marshal_ros

This repository contains tests of [Marshal](https://unravel.org) as a ROS 2 message format for shared memory.
It contains schemas that are compatible with rosidl, correctness tests with real shared memory, and
benchmarks. The benchmarks compare Marshal with CDR (same method as rmw_zenoh) through Zenoh SHM.

This repository does not contain the Marshal library. Get the library from <https://unravel.org/unravel.zip> and
apply the patches from [marshal_patches](https://github.com/MShields1986/marshal_patches).

## Packages

| package | content |
|---|---|
| `marshal_msg_schemas` | Headers only. C structs with the same layout as the output of rosidl_generator_c, and the Marshal schema text. The messages are `geometry_msgs/PoseStamped`, `sensor_msgs/Image` and `sensor_msgs/PointCloud2`. |
| `marshal_ros_bench` | `step1_roundtrip` and `step2_shm` (CTest), `pubprof`, `split_inbuf`, `zbench`, scripts and recorded results. |
| `marshal_ros_compare` | A comparison with 11 real ROS 2 Humble message types and many sizes. The schemas come from rosidl introspection data. Refer to its README and to `results/RESULTS.md`. |

`marshal_msg_schemas` and `marshal_ros_bench` are CMake packages that do not use ROS. For
`marshal_ros_compare`, source a ROS 2 environment before the build.

The `archive/` directory contains old files from the first tests. colcon does not build them.

## Build

```sh
mkdir -p ws/src && cd ws
git clone https://github.com/MShields1986/marshal_ros.git src/marshal_ros
vcs import src < src/marshal_ros/marshal_ros.repos            # gets marshal_patches
curl -fLO https://unravel.org/unravel.zip
src/marshal_patches/apply_patches.sh unravel.zip src/marshal   # makes the patched library
colcon build --cmake-args -DCMAKE_PREFIX_PATH=/path/to/zenoh-c
colcon test && colcon test-result --verbose
```

zenoh-c is optional, but `zbench` and `e2e_bench` use it. The zenoh-c build must have shared memory and the
unstable API (`Z_FEATURE_SHARED_MEMORY`, `Z_FEATURE_UNSTABLE_API`). An example is the release archive
`zenoh-c-<version>-x86_64-unknown-linux-gnu-standalone.zip`. We used version 1.10.2 for the recorded results.

## Run the Zenoh benchmark

```sh
B=install/marshal_ros_bench/lib/marshal_ros_bench
$B/run_zbench.sh marshal_inbuf image 300 30 17447        # codec msg count rate_hz port
$B/run_zbench_multi.sh 3 cdr image 300 30 17448          # 3 subscribers
python3 -I $B/summarize_zbench.py results.txt            # makes a table from the output files
```

The codecs are:

- `cdr`: serialize into SHM, then deserialize into a ROS C struct (same method as rmw_zenoh).
- `marshal`: the standard Marshal method, with a dynamic handle and a serialize step.
- `marshal_inbuf`: build the message directly in the SHM block. The payload has a 64-byte alignment.

Refer to `marshal_ros_bench/results/README.md` for the recorded results.

## Status

These functions operate correctly:

- Zero-copy reads in the subscriber. For a 6 MB image, the decode time is approximately 3 µs. The CDR decode
  time is approximately 330 µs.
- In-buffer publish at the speed of memcpy.
- Zero-copy loaned messages (refer to `tests/loan_test.c` in the patched library).
- 64-byte alignment of the payload.

These functions are not available:

- An RMW or a typesupport implementation.
- A rosidl generator for the schemas.
