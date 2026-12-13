import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import math, collections, statistics as st
from pplib import *
import freeze as F
stat=collections.Counter(); hzday=collections.defaultdict(list)
fz=[]
for f in logs(("auto","teleop")):
    L=Log(f)
    if not L.rows or not L.has("pp_status"): continue
    s=L.col("pp_status",str); stat.update(s)
    hz=[x for x in L.col("pp_hz") if x>100]
    if hz: hzday[short(f)[:5]].append(st.median(hz))
    eps,ms=F.episodes(L)
    eps=[e for e in eps if e["ups"]>=2]
    t=L.col("t"); v=L.col("volt"); lm=L.col("loop_max_ms"); am=[L.col(a) for a in ("a_lb","a_rb","a_rf")]
    fa=L.col("fly_amps"); ia=L.col("intake_amps"); lu=L.col("pp_loop_us_max")
    bad=[te for te,e in L.events if e.startswith("PINPOINT fault")]
    slow=[te for te,e in L.events if e.startswith("SLOW LOOP")]
    for e in eps:
        i0=e["i0"]; i1=e["i1"]
        fz.append(dict(log=short(f),t=e["t0"],volt=min(v[max(0,i0-2):i1+1]),loopmax=max(lm[max(0,i0-1):i1+2]),
            bad=any(abs(b-e["t0"])<1.0 for b in bad), slow=any(-0.3<s_-e["t0"]<0.5 for s_ in slow), speed=e["jump"]/max(0.05,(e["t1"]-e["t0"])),
            lus=max(lu[max(0,i0-1):min(len(lu),i1+2)])))
print("status counts:",dict(stat))
print("pp_hz median by day:",{d:round(st.median(v)) for d,v in hzday.items()})
print("freezes n=%d; with bad read within 1 s: %d; with SLOW LOOP event near: %d"%(len(fz),sum(f["bad"] for f in fz),sum(f["slow"] for f in fz)))
print("volt at freeze: median %.2f min %.2f; loop_max median %.0f ms max %.0f; speed median %.0f in/s; pp_loop_us_max median %.0f max %.0f"%(st.median(f["volt"] for f in fz),min(f["volt"] for f in fz),st.median(f["loopmax"] for f in fz),max(f["loopmax"] for f in fz),st.median(f["speed"] for f in fz),st.median(f["lus"] for f in fz),max(f["lus"] for f in fz)))
for f in fz[-25:]: print(f)
