import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import math, collections, statistics as st
from pplib import *
ses=collections.OrderedDict()
for f in logs(("auto","teleop")):
    L=Log(f)
    if not L.rows or not L.has("pp_hz"): continue
    hz=L.col("pp_hz"); s=L.col("pp_status",str); t=L.col("t"); x=L.col("x"); y=L.col("y"); v=L.col("volt"); lm=L.col("loop_ms")
    key=short(f)[:8]+"h"
    b=ses.setdefault(key,([],[],[],[]))
    for i in range(1,len(t)):
        if s[i]!="READY" or not (300<hz[i]<3000): continue
        dt=t[i]-t[i-1]
        if dt<=0 or dt>0.5: continue
        sp=math.hypot(x[i]-x[i-1],y[i]-y[i-1])/dt
        (b[0] if sp<1 else b[1] if sp>=30 else b[2]).append(hz[i])
        b[3].append(v[i])
print("session | hz still: median p05 | hz fast (>=30 in/s): median p05 | volt median")
for k,b in ses.items():
    if len(b[0])<200: continue
    q=lambda a,p: sorted(a)[int(p*(len(a)-1))] if a else float('nan')
    print("%s | %.0f %.0f | %.0f %.0f (n %d) | %.1f"%(k,q(b[0],.5),q(b[0],.05),q(b[1],.5),q(b[1],.05),len(b[1]),q(b[3],.5)))
