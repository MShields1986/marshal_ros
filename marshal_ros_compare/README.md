# marshal_ros_compare

This package compares CDR (same method as rmw_zenoh) with Marshal. It uses real ROS 2 message types and many
sizes.

There are no manually written messages in this package. It uses the `rosidl` C structs and the Fast-CDR
typesupport of ROS 2 Humble. It generates the Marshal schema for each type from
`rosidl_typesupport_introspection_c`. Thus `src/rosmarshal.c` is a prototype of a rosidl generator for Marshal.

## Contents

| file | content |
|---|---|
| `src/rosmarshal.c` | Schema generator and checksum functions. The functions read a C message, or a Marshal buffer. For a buffer, they use the access API or offsets calculated one time for each type ("direct"). Generated access functions can use the "direct" method. |
| `src/cdr_glue.cpp` | Fast-CDR serialize and deserialize functions, with the same method as rmw_zenoh: `4 + get_serialized_size`, DDS_CDR encapsulation. |
| `src/catalog.c` | 11 message types with realistic data and many sizes. |
| `src/codec_bench.c` | Benchmark in one process: message size, encode time, and the time to decode and read each field. It compares the checksum of each path with the checksum of the initial message. |
| `src/e2e_bench.c` | Benchmark with two processes through Zenoh SHM (512 B threshold, the same as rmw_zenoh): latency, CPU time and checksum for each message. |
| `src/gen_schema.c` | Prints a generated schema (`gen_schema LaserScan`, `gen_schema all`, `gen_schema --list`). |
| `scripts/run_e2e.py` | Runs `e2e_bench` for each type, size and codec. |
| `scripts/summarize.py` | Makes markdown tables from the results. |
| `results/` | Raw results and `RESULTS.md`. |

`ros_latency_tests` contains identical copies of `src/rosmarshal.c` and `src/rosmarshal.h`. If you change these
files, copy them to that repository.

## Schema conversion

- **Strings and sequences:** these become members of the parent struct:
  `T *[n_size]n; uint64 n_size; uint64 n_capacity;`. The Marshal text length includes the NUL. Thus strings use
  `char *[n_size + 1]n`.
- **Nested messages:** these are struct members. Marshal puts each one in a different allocation.
- **Sequences of strings:** these become sequences of `rosidl_runtime_c__String` structs.
- **Fixed arrays:** these become in-line arrays. A Marshal struct member contains a maximum of 256 in-line bytes
  (refer to P12). Thus the generator divides larger arrays into consecutive parts that have the same C layout.
  For example, `double covariance[36]` becomes `covariance[32]` and `covariance__1[4]`.
- **Not supported:** long double, wchar and wstring.

## Run

```sh
colcon build --packages-up-to marshal_ros_compare --cmake-args -DCMAKE_PREFIX_PATH=<zenoh-c install>
B=install/marshal_ros_compare/lib/marshal_ros_compare
taskset -c 2 $B/codec_bench --min-time 0.4 --csv codec.csv          # optional type filter, for example LaserScan
python3 $B/run_e2e.py $B codec.csv e2e.txt --reps 2
python3 $B/summarize.py --codec codec.csv --e2e e2e.txt
```

`colcon test` does a round trip of each type and size with CDR, Marshal copy, Marshal in-place and Marshal
direct. It also makes sure that Marshal accepts each generated schema.
