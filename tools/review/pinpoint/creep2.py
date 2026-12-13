import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import math, collections, statistics as st
from pplib import *
W=("DRIVER pose reseeded","WALL SNAP:","CORNER SQUARE:","PINPOINT INIT manual reset","POSE reseeded","RESEED","PINPOINT INIT WATCH")
rows=[]
for f in logs(("auto","teleop")):
    L=Log(f)
    if not L.rows or not L.has("hdg_deg"): continue
    t=L.col("t"); x=L.col("x"); y=L.col("y"); h=L.col("hdg_deg"); ex=L.col("pp_enc_x"); ey=L.col("pp_enc_y")
    wt=[te for te,e in L.events if e.startswith(W) and " at Start" not in e]
    n=len(t); segs=[]; k0=0
    def still(a,b):
        if ex: return abs(ex[a]-ex[b])<=60 and abs(ey[a]-ey[b])<=60
        return abs(x[a]-x[b])<=0.25 and abs(y[a]-y[b])<=0.25
    for k in range(1,n+1):
        if k==n or not still(k,k0) or t[k]-t[k-1]>0.5:
            dt=t[k-1]-t[k0]
            if dt>=4.0 and not any(t[k0]-0.3<=w_<=t[k-1]+0.3 for w_ in wt):
                d=wrap(h[k-1]-h[k0])
                # reject a hand turn / jump: largest single row change
                mj=max(abs(wrap(h[i]-h[i-1])) for i in range(k0+1,k))
                if mj<=0.3: segs.append((t[k0],dt,d))
            k0=k if k<n else k0
    tot=sum(s[1] for s in segs)
    if tot<8: continue
    rate=sum(s[2] for s in segs)/tot
    start="-"; rs=float('nan')
    for (te,e) in L.events:
        if e.startswith("PINPOINT START mode"): start=e.split("mode ")[1].split(",")[0][:5]
        if e.startswith("RUN STARTED") and math.isnan(rs): rs=te
    rows.append((short(f),L.opmode[:14],start,rs,tot,rate,segs))
day=collections.defaultdict(list)
for r in rows: day[r[0][:5]].append(abs(r[5]))
print("day | logs with >=8 s still | median |creep| deg/s | max | n >=0.03 deg/s")
for d,v in day.items(): print("%s | %d | %.3f | %.3f | %d"%(d,len(v),st.median(v),max(v),sum(1 for a in v if a>=0.03)))
print("\n|creep| >= 0.03 deg/s (1.8 deg/min): log | opmode | start | INIT s | still s | deg/s | segments t:dur:ddeg")
for r in rows:
    if abs(r[5])>=0.03: print("%s | %s | %s | %.1f | %.0f | %+.3f | %s"%(r[0],r[1],r[2],r[3],r[4],r[5]," ".join("%.0f:%.0fs:%+.1f"%s for s in r[6][:5])))
