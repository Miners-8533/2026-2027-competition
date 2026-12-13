import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sys, math, statistics as st
from pplib import *
# inventory: per log duration, start mode, faults, volt, hz
print("log|opmode|dur_s|start|faults|notready|upd|hz_med|hz_min|hz_max|vmin|vstart")
for f in logs():
    L=Log(f)
    if not L.rows: continue
    t=L.col("t"); dur=t[-1]-t[0]
    start="-"
    for (te,e) in L.events:
        if e.startswith("PINPOINT START mode"): start=e.split("mode ")[1].split(",")[0]
    faults=sum(1 for (te,e) in L.events if e.startswith("PINPOINT fault"))
    nr=L.col("pp_notready"); up=L.col("pp_updates"); hz=L.col("pp_hz"); v=L.col("volt")
    def s(a,fn):
        a=[x for x in (a or []) if not math.isnan(x)]
        return fn(a) if a else float('nan')
    print("%s|%s|%.0f|%s|%d|%.0f|%.0f|%.0f|%.0f|%.0f|%.2f|%.2f"%(short(f),L.opmode[:28],dur,start,faults,s(nr,sum),s(up,sum),s(hz,st.median),s(hz,min),s(hz,max),s(v,min),s(v[:5],max)))
