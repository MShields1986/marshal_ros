# usage: python3 -I apply_patch.py <file> <old_file> <new_file>  -- exact single replacement, preserving CRLF
import sys
p, o, n = sys.argv[1:4]
s = open(p, newline='').read()
crlf = '\r\n' in s
old = open(o).read(); new = open(n).read()
if crlf: old = old.replace('\n', '\r\n'); new = new.replace('\n', '\r\n')
assert s.count(old) == 1, "pattern count %d" % s.count(old)
open(p, 'w', newline='').write(s.replace(old, new))
print("patched", p)
