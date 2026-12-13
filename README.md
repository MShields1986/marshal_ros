# marshal_ros

Evaluation of [Marshal](https://unravel.org) as the message format for ROS 2 shared-memory transport:
rosidl-compatible schemas, correctness tests over real shared memory, and benchmarks against
rmw_zenoh-style CDR over Zenoh SHM. The Marshal library itself (patched fork) lives in its own
repository and is pulled into the workspace with vcstool.

## Packages

| package | content |
|---|---|
| `marshal_msg_schemas` | header-only: C structs laid out like rosidl_generator_c output plus Marshal schema text for `geometry_msgs/PoseStamped`, `sensor_msgs/Image`, `sensor_msgs/PointCloud2` |
| `marshal_ros_bench` | `step1_roundtrip`, `step2_shm` (CTest), `pubprof`, `split_inbuf`, `zbench` + scripts, recorded results |
| `marshal_ros_compare` | broad comparison on real ROS 2 Humble messages (11 types, size sweeps): Marshal schemas generated from rosidl introspection, in-process codec benchmark, Zenoh SHM end-to-end benchmark; see its README and `results/RESULTS.md` |

`marshal_msg_schemas` and `marshal_ros_bench` are plain CMake packages with no ROS build dependency.
`marshal_ros_compare` needs a sourced ROS 2 environment. colcon builds them in dependency order.

## Build

```sh
mkdir -p ws/src && cd ws
git clone <this repo> src/marshal_ros
vcs import src < src/marshal_ros/marshal_ros.repos
colcon build --cmake-args -DCMAKE_PREFIX_PATH=/path/to/zenoh-c   # zenoh-c optional, needed for zbench
colcon test && colcon test-result --verbose
```

zbench needs zenoh-c built with shared memory and the unstable API (`Z_FEATURE_SHARED_MEMORY`,
`Z_FEATURE_UNSTABLE_API`), e.g. the `zenoh-c-<version>-x86_64-unknown-linux-gnu-standalone.zip`
release archive (the recorded results used 1.10.2).

## Running the Zenoh benchmark

```sh
B=install/marshal_ros_bench/lib/marshal_ros_bench
$B/run_zbench.sh marshal_inbuf image 300 30 17447        # codec msg count rate_hz port
$B/run_zbench_multi.sh 3 cdr image 300 30 17448          # 3 subscribers
python3 -I $B/summarize_zbench.py results.txt            # table from concatenated runner output
```

Codecs: `cdr` (rmw_zenoh style: serialize into SHM, deserialize into a ROS C struct), `marshal`
(classic: dynamic handle + serialize), `marshal_inbuf` (message built directly in the SHM chunk; payload
64-byte aligned for subscribers). See `marshal_ros_bench/results/README.md` for recorded numbers.

## Status

Works: zero-copy reads on the subscriber side (decode ~3 us vs ~330 us CDR for a 6 MB image), in-place
publishing at memcpy speed, zero-copy loaned publishing (in the marshal repo's `loan_test`), 64-byte
payload alignment. Not done yet: an rmw / typesupport integration, a rosidl generator for schemas.
