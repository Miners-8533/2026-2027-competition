import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import math, collections, statistics as st
from pplib import *
# Heading creep while the robot is still (pods not moving): the Pinpoint gyro bias as the device applies it.
rows=[]
for f in logs(("auto","teleop")):
    L=Log(f)
    if not L.rows or not L.has("hdg_deg"): continue
    t=L.col("t"); x=L.col("x"); y=L.col("y"); h=L.col("hdg_deg"); ex=L.col("pp_enc_x"); ey=L.col("pp_enc_y")
    n=len(t); tot_t=0.0; tot_d=0.0; segs=[]
    k0=0
    def still(a,b):
        if ex: return ex[a]==ex[b] and ey[a]==ey[b]
        return x[a]==x[b] and y[a]==y[b]
    for k in range(1,n+1):
        if k==n or not still(k,k0) or t[k]-t[k-1]>0.5:
            if t[k-1]-t[k0]>=1.5:
                d=wrap(h[k-1]-h[k0]); dt=t[k-1]-t[k0]
                if abs(d)/dt<3:   # not a hand turn
                    tot_t+=dt; tot_d+=d; segs.append((t[k0],dt,d))
            k0=k if k<n else k0
    start="-"; rs=None
    for (te,e) in L.events:
        if e.startswith("PINPOINT START mode"): start=e.split("mode ")[1].split(",")[0]
        if e.startswith("RUN STARTED") and rs is None: rs=te
    if tot_t>=5:
        rows.append((short(f),L.opmode[:18],start[:5],rs if rs is not None else float('nan'),tot_t,tot_d/tot_t,segs))
print("logs with >=5 s still:",len(rows))
day=collections.defaultdict(list)
for r in rows: day[r[0][:5]].append(abs(r[5]))
print("day | logs | median |creep| deg/s | max | logs >=0.03 deg/s (1.8 deg/min)")
for d,v in day.items(): print("%s | %d | %.3f | %.3f | %d"%(d,len(v),st.median(v),max(v),sum(1 for a in v if a>=0.03)))
print("\nlogs with |creep| >= 0.03 deg/s: log | opmode | start | INIT s | still s | creep deg/s | segments (t, dur, ddeg)")
for r in rows:
    if abs(r[5])>=0.03:
        print("%s | %s | %s | %.1f | %.0f | %+.3f | %s"%(r[0],r[1],r[2],r[3],r[4],r[5]," ".join("%.0f:%.0fs:%+.1f"%s for s in r[6][:6])))
