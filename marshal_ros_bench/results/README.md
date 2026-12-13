# Recorded results

All on an i7-12800H, 64 GB, Ubuntu 22.04, zenoh-c 1.10.2, two (or 1+3) processes on one machine.
Runner output files; summarize with `summarize_zbench.py`. "a / b" in summaries = repetition 1 / 2.

| file | what |
|---|---|
| `results_release.txt` | step2_shm release run (POSIX shm, attach cost, alignment, growth experiments) |
| `results_zbench.txt` | first zbench run; publisher pacing loop was flawed (inflated publisher CPU), superseded |
| `results_zbench_rep{1,2}.txt`, `results_zbench_multi.txt` | CDR vs classic Marshal (before publish-side work) |
| `results_zbench_v2_*.txt` | adds `marshal_inbuf` (in-buffer publishing, patches P1-P8) |
| `results_zbench_v3_*.txt` | `marshal_inbuf` with P9/P10 (hash index, 64-byte payload alignment); subscribers report payload alignment |

Results before the `char *[x_size + 1]` string schema fix still used the old string declaration; it only
affects the value of `String.size` after copy-out, not timings.
