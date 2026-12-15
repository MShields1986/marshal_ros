#!/usr/bin/env python3
"""Run e2e_bench for each catalog type, size and codec. It uses two processes and Zenoh SHM.

usage: run_e2e.py <bin dir> <codec csv from codec_bench> <output .txt> [--reps N] [--port P] [--filter S]

All codecs use the same publish rate for each type and size. The message size gives the initial rate. The
script decreases the rate until the cost of the slowest codec (from codec_bench) is less than 1/3 of the
period. Thus the latency includes the transport and the codec, but not the time in a queue. The publisher and
the subscriber use different cores.
"""
import argparse, csv, subprocess, sys, time

CODECS = ["cdr", "marshal_copy", "marshal_inplace", "marshal_direct"]
COST_COLUMNS = {"cdr": ["pub_cdr_us", "sub_cdr_us"], "marshal_copy": ["pub_marshal_us", "sub_marshal_copy_us"],
                "marshal_inplace": ["pub_marshal_us", "sub_marshal_inplace_us"], "marshal_direct": ["pub_marshal_us", "sub_marshal_direct_us"]}


def plan(wire_bytes, worst_us):
    if wire_bytes < 100_000: rate, count = 200.0, 300
    elif wire_bytes < 2_000_000: rate, count = 100.0, 300
    elif wire_bytes < 10_000_000: rate, count = 30.0, 150
    else: rate, count = 10.0, 100
    if worst_us > 0:
        rate = min(rate, 1e6 / (3 * worst_us))
    count = max(30, min(count, int(rate * 10)))  # approximately 10 s maximum for each run
    return rate, count


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bindir"); ap.add_argument("codec_csv"); ap.add_argument("out")
    ap.add_argument("--reps", type=int, default=1); ap.add_argument("--port", type=int, default=7600)
    ap.add_argument("--filter", default="")
    ap.add_argument("--pub-cpu", default="4"); ap.add_argument("--sub-cpu", default="6")
    a = ap.parse_args()
    costs = {}
    with open(a.codec_csv) as f:
        for r in csv.DictReader(f):
            short = r["type"].split("/")[1]
            costs[(short, r["size"])] = {c: max(float(r[k]) for k in COST_COLUMNS[c]) for c in CODECS}
    entries = [l.split() for l in subprocess.run([f"{a.bindir}/gen_schema", "--list"], capture_output=True, text=True, check=True).stdout.splitlines()]
    port = a.port
    with open(a.out, "w") as out:
        for rep in range(1, a.reps + 1):
            for short, size, wire, _label in entries:
                if a.filter and a.filter not in short:
                    continue
                rate, count = plan(int(wire), max(costs.get((short, size), {"x": 0}).values()))
                for codec in CODECS:
                    port += 1
                    sub = subprocess.Popen(["taskset", "-c", a.sub_cpu, f"{a.bindir}/e2e_bench", "sub", codec, short, size, str(count), str(rate), str(port)],
                                           stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
                    time.sleep(0.3)
                    try:
                        pub = subprocess.run(["taskset", "-c", a.pub_cpu, f"{a.bindir}/e2e_bench", "pub", codec, short, size, str(count), str(rate), str(port)],
                                             capture_output=True, text=True, timeout=240)
                        sub_out, _ = sub.communicate(timeout=60)
                    except subprocess.TimeoutExpired:
                        sub.kill(); sub_out = "SUB timeout\n"; pub = None
                    pub_out = (pub.stdout + pub.stderr) if pub else "PUB timeout\n"
                    lines = [l for l in (pub_out + sub_out).splitlines() if l.startswith(("PUB", "SUB")) or "fail" in l.lower()]
                    out.write(f"RUN rep={rep} type={short} size={size} codec={codec} rate={rate:.1f} count={count}\n" + "\n".join(lines) + "\n")
                    out.flush()
                    ok = "bad=0" in sub_out and f"received={count}" in sub_out
                    print(f"rep {rep} {short:14s} {size:>8s} {codec:16s} rate {rate:6.1f} {'ok' if ok else 'PROBLEM'}", flush=True)


if __name__ == "__main__":
    sys.exit(main())
