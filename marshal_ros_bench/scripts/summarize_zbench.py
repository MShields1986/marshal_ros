"""Make a table from zbench result files. Each run has one row. A '/' divides the values of the repetitions.
usage: python3 -I summarize_zbench.py results_zbench_rep1.txt [results_zbench_rep2.txt ...]"""
import re
import sys
from collections import OrderedDict

def parse(path):
    runs = OrderedDict()
    cur = None
    for line in open(path):
        line = line.strip()
        if line.startswith('###'):
            cur = line[4:]
            runs[cur] = {}
            continue
        if cur is None:
            continue
        kv = dict(re.findall(r'(\w+)=([\d.]+)', line))
        if line.startswith('PUB'):
            runs[cur]['pub_encode'] = float(kv['encode_us'])
            runs[cur]['pub_cpu'] = float(kv['cpu_us_per_msg'])
        elif line.startswith('SUB codec'):
            m = re.search(r'decode_us p50=([\d.]+)', line)
            runs[cur]['sub_decode_p50'] = float(m.group(1)) if m else float('nan')
            for name in ('lat_ready', 'lat_consumed'):
                m = re.search(name + r'_us p50=([\d.]+) p90=([\d.]+) p99=([\d.]+) max=([\d.]+)', line)
                if m:
                    runs[cur][name + '_p50'] = float(m.group(1))
                    runs[cur][name + '_p99'] = float(m.group(3))
            runs[cur]['sub_cpu'] = float(kv['cpu_us_per_msg'])
            runs[cur]['received'] = int(kv['received'])
        elif line.startswith('MEM pub'):
            runs[cur]['pub_anon_mib'] = int(kv['anon']) / 1024
            runs[cur]['pub_pss_mib'] = int(kv['PSS']) / 1024
        elif line.startswith('MEM sub'):
            runs[cur]['sub_anon_mib'] = int(kv['anon']) / 1024
            runs[cur]['sub_pss_mib'] = int(kv['PSS']) / 1024
            runs[cur]['sub_peak_mib'] = int(kv['peakRSS']) / 1024
    return runs

files = [parse(p) for p in sys.argv[1:]]
cols = [('pub_encode', 'pub encode µs', 0), ('pub_cpu', 'pub CPU µs/msg', 0), ('sub_decode_p50', 'sub decode p50 µs', 1),
        ('sub_cpu', 'sub CPU µs/msg', 0), ('lat_ready_p50', 'lat ready p50', 0), ('lat_ready_p99', 'lat ready p99', 0),
        ('lat_consumed_p50', 'lat consumed p50', 0), ('pub_anon_mib', 'pub heap MiB', 1), ('sub_anon_mib', 'sub heap MiB', 1),
        ('sub_pss_mib', 'sub PSS MiB', 1)]
print('| run | ' + ' | '.join(c[1] for c in cols) + ' |')
print('|---|' + '---|' * len(cols))
for run in files[0]:
    cells = []
    for key, _, dec in cols:
        vals = [f[run].get(key) for f in files if run in f and f[run].get(key) is not None]
        cells.append('/'.join(('%.' + str(dec) + 'f') % v for v in vals) if vals else '-')
    print('| ' + run + ' | ' + ' | '.join(cells) + ' |')
