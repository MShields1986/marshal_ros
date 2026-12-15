# Recorded results

We recorded all results on one computer: i7-12800H, 64 GB, Ubuntu 22.04, zenoh-c 1.10.2. Each test used two
processes, or one publisher and three subscribers. Use `summarize_zbench.py` to make a table from the files.
In the tables, "a / b" shows the values of repetition 1 and repetition 2.

| file | content |
|---|---|
| `results_release.txt` | `step2_shm`, release build: POSIX shared memory, attach cost, alignment and growth tests. |
| `results_zbench.txt` | First `zbench` run. Do not use it. An error in the publisher rate loop increased the publisher CPU time. |
| `results_zbench_rep{1,2}.txt`, `results_zbench_multi.txt` | CDR and standard Marshal, before the publish improvements. |
| `results_zbench_v2_*.txt` | Includes `marshal_inbuf` (in-buffer publish, patches P1 to P8). |
| `results_zbench_v3_*.txt` | `marshal_inbuf` with P9 and P10 (hash index, 64-byte payload alignment). The subscribers report the payload alignment. |

The oldest results used an incorrect string declaration, before the change to `char *[x_size + 1]`. This
changes only the value of `String.size` after a copy. It does not change the times.
