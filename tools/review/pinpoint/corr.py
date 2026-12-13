import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import math, collections, statistics as st
from pplib import *
import freeze as F
# what goes with freezes: command change, drive amps, voltage drop, speed, mechanisms
fzv=[]; allv=[]
for f in logs(("auto","teleop")):
    L=Log(f)
    if not L.rows or not L.has("pp_updates") : continue
    if short(f)[:5] not in ("12-08","12-11","12-12"): continue
    eps,ms=F.episodes(L); eps=[e for e in eps if e["ups"]>=2]
    t=L.col("t"); v=L.col("volt"); cf=L.col("cmd_fwd"); cl=L.col("cmd_left"); ct=L.col("cmd_turn")
    vx=L.col("pp_vx"); vy=L.col("pp_vy")
    amps=[L.col(a) for a in ("a_lb","a_rb","a_rf")]
    fa=L.col("fly_amps"); pa=L.col("pusher_amps"); ia=L.col("intake_amps")
    n=len(t)
    def feat(i):
        a=max(0,i-3); b=min(n-1,i+1)
        dcmd=max(math.hypot(cf[k]-cf[k-1],cl[k]-cl[k-1])+abs(ct[k]-ct[k-1]) for k in range(a+1,b+1)) if b>a else 0
        dv=max(v[a:b+1])-min(v[a:b+1])
        am=max(max(x[k] for k in range(a,b+1)) for x in amps) if amps[0] else float('nan')
        sp=math.hypot(vx[i],vy[i])
        acc=max(math.hypot(vx[k]-vx[k-1],vy[k]-vy[k-1])/max(0.02,t[k]-t[k-1]) for k in range(a+1,b+1)) if b>a else 0
        return (dcmd,dv,am,sp,acc,fa[i] if fa else 0,pa[i] if pa else 0, ia[i] if ia else 0, min(v[a:b+1]))
    fi=set()
    for e in eps:
        fzv.append(feat(e["i0"])); fi.add(e["i0"])
    for i in range(3,n-1,7):
        sp=math.hypot(vx[i],vy[i])
        if sp>6: allv.append(feat(i))
names=("max cmd change/row","volt swing","max drive amps","speed in/s","accel in/s2","fly amps","pusher amps","intake amps","volt min")
print("n freezes",len(fzv),"n baseline moving rows",len(allv))
for k,nm in enumerate(names):
    a=sorted(x[k] for x in fzv if not math.isnan(x[k])); b=sorted(x[k] for x in allv if not math.isnan(x[k]))
    q=lambda s,p: s[int(p*(len(s)-1))]
    print("%-20s freeze: q25 %.2f med %.2f q75 %.2f | baseline moving: q25 %.2f med %.2f q75 %.2f q90 %.2f"%(nm,q(a,.25),q(a,.5),q(a,.75),q(b,.25),q(b,.5),q(b,.75),q(b,.9)))
