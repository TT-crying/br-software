#!/usr/bin/env python3
"""Per-step time table from a trace.csv made by tools/trace.py.   python3 trace_report.py trace.csv"""
import csv
import sys
from collections import OrderedDict

rows = list(csv.DictReader(open(sys.argv[1])))
st = OrderedDict()
for r in rows:
    s, t = int(r["step"]), float(r["t"])
    st.setdefault(s, [t, t, r])
    st[s][1] = t
print("step   dur(s)   x_true     H     loaded")
for s, (a, b, r) in st.items():
    print("%3d   %6.2f   %.3f   %.3f   %s" % (s, b - a, float(r["x_true"]), float(r["H"]), r["loaded"]))
last = rows[-1]
active = [float(v[1]) - float(v[0]) for k, v in st.items() if k > 0]
print("steps total %.1f s | final x=%s H=%s loaded=%s legs F=%s R=%s" %
      (sum(active), last["x_true"], last["H"], last["loaded"], last["legF"], last["legR"]))
