#!/usr/bin/env python3
"""Make markdown tables from codec_bench CSV files and run_e2e.py logs. The values are the mean of the repetitions.

usage: summarize.py --codec codec_rep1.csv codec_rep2.csv [--e2e e2e_rep.txt ...]
"""
import argparse, csv, re, statistics
from collections import defaultdict


def fmt_bytes(n):
    n = float(n)
    for unit in ["B", "KB", "MB"]:
        if n < 1000 or unit == "MB":
            return f"{n:.0f} {unit}" if unit == "B" else f"{n:.1f} {unit}"
        n /= 1000


def fmt_us(v):
    if v >= 10000: return f"{v / 1000:.1f} ms"
    if v >= 100: return f"{v:.0f}"
    if v >= 10: return f"{v:.1f}"
    return f"{v:.2f}"


def ratio(a, b):
    return f"{a / b:.2f}×" if b > 0 else "-"


def codec_tables(paths):
    rows = defaultdict(list); order = []
    for p in paths:
        with open(p) as f:
            for r in csv.DictReader(f):
                key = (r["type"], r["size"])
                if key not in rows: order.append(key)
                rows[key].append(r)
    spread = 0.0
    def m(rs, k):
        nonlocal spread
        vals = [float(r[k]) for r in rs]
        mean = statistics.mean(vals)
        if len(vals) > 1 and mean > 1.0:  # ignore times of less than 1 us, because they are not stable
            spread = max(spread, (max(vals) - min(vals)) / mean)
        return mean
    out = []
    out.append("### Wire size\n")
    out.append("| type | size | CDR | Marshal | Marshal − CDR | of which schema header |")
    out.append("|---|---|---:|---:|---:|---:|")
    for key in order:
        r = rows[key][0]
        c, mb, hb = int(r["cdr_bytes"]), int(r["marshal_bytes"]), int(r["marshal_header_bytes"])
        out.append(f"| {key[0].split('/')[1]} | {r['size_label']} | {fmt_bytes(c)} | {fmt_bytes(mb)} | +{fmt_bytes(mb - c)} ({mb / c:.2f}×) | {hb} B |")
    out.append("\n### Publish: encode into a preallocated buffer (µs, median)\n")
    out.append("| type | size | CDR | Marshal in-buffer | Marshal / CDR |")
    out.append("|---|---|---:|---:|---:|")
    for key in order:
        rs = rows[key]; a, b = m(rs, "pub_cdr_us"), m(rs, "pub_marshal_us")
        out.append(f"| {key[0].split('/')[1]} | {rs[0]['size_label']} | {fmt_us(a)} | {fmt_us(b)} | {ratio(b, a)} |")
    out.append("\n### Subscribe: decode + read every field (µs, median)\n")
    out.append("| type | size | CDR deserialize | Marshal copy-out | Marshal in-place (API) | Marshal direct | direct / CDR | field walk alone |")
    out.append("|---|---|---:|---:|---:|---:|---:|---:|")
    for key in order:
        rs = rows[key]
        cdr, cp, ip, di, wk = (m(rs, k) for k in ["sub_cdr_us", "sub_marshal_copy_us", "sub_marshal_inplace_us", "sub_marshal_direct_us", "walk_us"])
        out.append(f"| {key[0].split('/')[1]} | {rs[0]['size_label']} | {fmt_us(cdr)} | {fmt_us(cp)} | {fmt_us(ip)} | {fmt_us(di)} | {ratio(di, cdr)} | {fmt_us(wk)} |")
    fails = [k for k in order if any(r["ok"] != "1" for r in rows[k])]
    out.append(f"\nCorrectness: {len(order) - len(fails)}/{len(order)} type/size combinations reproduce the original checksum on every path"
               + (f"; FAILED: {fails}" if fails else "") + f". Largest rep-to-rep spread of a timing above 1 µs: {spread * 100:.0f}%.")
    return "\n".join(out)


def parse_kv(line):
    return dict(re.findall(r"(\w+)=([^\s]+)", line))


def e2e_tables(paths):
    runs = defaultdict(list); order = []; problems = []
    for p in paths:
        cur = None
        for line in open(p):
            if line.startswith("RUN"):
                cur = parse_kv(line); cur["pub"] = cur["sub"] = None
                key = (cur["type"], cur["size"])
                if key not in order: order.append(key)
                runs[(key, cur["codec"])].append(cur)
            elif line.startswith("PUB") and cur is not None: cur["pub"] = parse_kv(line)
            elif line.startswith("SUB") and cur is not None: cur["sub"] = parse_kv(line)
    codecs = ["cdr", "marshal_copy", "marshal_inplace", "marshal_direct"]
    names = {"cdr": "CDR", "marshal_copy": "M copy", "marshal_inplace": "M in-place", "marshal_direct": "M direct"}
    def mean(key, codec, side, field):
        vals = [float(r[side][field]) for r in runs[(key, codec)] if r[side] and field in r[side]]
        return statistics.mean(vals) if vals else float("nan")
    for (key, codec), rs in runs.items():
        for r in rs:
            s = r["sub"]
            if not s or s.get("bad") != "0" or s.get("received") != r["count"]:
                problems.append(f"{key[0]} {key[1]} {codec} rep {r['rep']}: {s}")
    out = ["### End-to-end over Zenoh SHM: latency p50 / p99 (µs, send → callback done)\n"]
    out.append("| type | n | rate Hz | " + " | ".join(names[c] for c in codecs) + " |")
    out.append("|---|---|---:|" + "---:|" * len(codecs))
    for key in order:
        rate = runs[(key, "cdr")][0]["rate"]
        cells = [f"{fmt_us(mean(key, c, 'sub', 'lat_us_p50'))} / {fmt_us(mean(key, c, 'sub', 'lat_us_p99'))}" for c in codecs]
        out.append(f"| {key[0]} | {key[1]} | {float(rate):.0f} | " + " | ".join(cells) + " |")
    out.append("\n### End-to-end: CPU per message, publisher / subscriber process (µs, includes Zenoh)\n")
    out.append("| type | n | " + " | ".join(names[c] for c in codecs) + " |")
    out.append("|---|---|" + "---:|" * len(codecs))
    for key in order:
        cells = [f"{fmt_us(mean(key, c, 'pub', 'cpu_us_per_msg'))} / {fmt_us(mean(key, c, 'sub', 'cpu_us_per_msg'))}" for c in codecs]
        out.append(f"| {key[0]} | {key[1]} | " + " | ".join(cells) + " |")
    out.append("\nDelivery: " + ("every message received with a correct checksum in every run." if not problems else "PROBLEMS:\n- " + "\n- ".join(problems)))
    return "\n".join(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--codec", nargs="*", default=[]); ap.add_argument("--e2e", nargs="*", default=[])
    a = ap.parse_args()
    if a.codec: print(codec_tables(a.codec)); print()
    if a.e2e: print(e2e_tables(a.e2e))


if __name__ == "__main__":
    main()
