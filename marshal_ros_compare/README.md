# marshal_ros_compare

CDR (as rmw_zenoh does it) vs Marshal across real ROS 2 message types and sizes.

The package uses no hand-written messages. It takes the real Humble `rosidl` C structs and the real
Fast-CDR typesupport, and generates the Marshal schema for each type from
`rosidl_typesupport_introspection_c`. That makes `src/rosmarshal.c` a prototype of a rosidl
generator for Marshal.

## Contents

| file | what |
|---|---|
| `src/rosmarshal.c` | schema generator from introspection; checksum walks over a C message, over a Marshal buffer via the access API, and over a Marshal buffer at offsets resolved once per type ("direct", what generated accessors would do) |
| `src/cdr_glue.cpp` | Fast-CDR serialize/deserialize exactly as rmw_zenoh: `4 + get_serialized_size`, DDS_CDR encapsulation |
| `src/catalog.c` | 11 message types with realistic fill functions and size sweeps |
| `src/codec_bench.c` | in-process: wire size, publish encode, subscribe decode + read every field; checks every path against the original message's checksum |
| `src/e2e_bench.c` | two processes over Zenoh SHM (512 B threshold, like rmw_zenoh): latency, CPU per message, checksum per message |
| `src/gen_schema.c` | prints a generated schema (`gen_schema LaserScan`, `gen_schema all`, `gen_schema --list`) |
| `scripts/run_e2e.py` | runs e2e_bench for every type, size and codec |
| `scripts/summarize.py` | turns the results into markdown tables |
| `results/` | raw results and `RESULTS.md` |

## Schema mapping

- **Strings and sequences:** rosidl strings and sequences are flattened into the parent struct as `T *[n_size]n; uint64 n_size; uint64 n_capacity;`. Marshal text lengths count the NUL, so strings use `char *[n_size + 1]n`.
- **Nested messages:** stored by value; Marshal stores them behind an allocation.
- **Sequences of strings:** become sequences of `rosidl_runtime_c__String` structs.
- **Fixed arrays:** become in-line arrays. A Marshal struct member holds at most 256 bytes in line (see P12), so larger fixed arrays are split into consecutive chunks with the same C layout. For example, `double covariance[36]` becomes `covariance[32]` + `covariance__1[4]`.
- **Unsupported:** long double, wchar and wstring.

## Run

```sh
colcon build --packages-up-to marshal_ros_compare --cmake-args -DCMAKE_PREFIX_PATH=<zenoh-c install>
B=install/marshal_ros_compare/lib/marshal_ros_compare
taskset -c 2 $B/codec_bench --min-time 0.4 --csv codec.csv          # optional type filter, e.g. LaserScan
python3 $B/run_e2e.py $B codec.csv e2e.txt --reps 2
python3 $B/summarize.py --codec codec.csv --e2e e2e.txt
```

`colcon test` runs the round trip of every type and size through CDR, Marshal copy-out, Marshal
in-place and Marshal direct, and checks that every generated schema parses.
