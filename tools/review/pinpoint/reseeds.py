import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import math, re, collections, statistics as st
from pplib import *
import freeze as F
print("log | t | since last truth s | start | pose error at the start wall (x in, y in, h deg) | dist driven in | turn deg | freezes | bad reads")
day=collections.defaultdict(list)
for f in logs(("teleop",)):
    L=Log(f)
    ev=[(te,e) for te,e in L.events if e.startswith("DRIVER pose reseeded to the default start") or e.startswith(("WALL SNAP:","CORNER SQUARE:","PINPOINT INIT manual reset"))]
    if not any(e.startswith("DRIVER pose") for te,e in ev): continue
    t=L.col("t"); x=L.col("x"); y=L.col("y"); h=L.col("hdg_deg")
    start="-"
    for (te,e) in L.events:
        if e.startswith("PINPOINT START mode"): start=e.split("mode ")[1].split(",")[0][:5]
    r=F.episodes(L); eps=r[0] if r else []
    eps=[e for e in eps if (math.isnan(e["ups"]) or e["ups"]>=2)]
    bad=[te for te,e in L.events if e.startswith("PINPOINT fault")]
    last=0.0; lastkind=start
    for te,e in ev:
        if e.startswith("DRIVER pose"):
            m=re.search(r"\(was (-?[\d.]+), (-?[\d.]+), (-?[\d.]+) deg\)",e)
            ox,oy,oh=[float(v) for v in m.groups()]
            ii=[i for i in range(1,len(t)) if last<t[i]<te and t[i]-t[i-1]<0.5]
            dist=sum(math.hypot(x[i]-x[i-1],y[i]-y[i-1]) for i in ii if math.hypot(x[i]-x[i-1],y[i]-y[i-1])<15)
            turn=sum(abs(wrap(h[i]-h[i-1])) for i in ii if abs(wrap(h[i]-h[i-1]))<60)
            nf=sum(1 for q in eps if last<q["t0"]<te); nb=sum(1 for b in bad if last<b<te)
            ex_,ey_,eh_=ox+63.4,oy-16.0,oh
            print("%s | %.0f | %.0f | %s | %+.1f %+.1f %+.1f | %.0f | %.0f | %d | %d"%(short(f),te,te-last,lastkind,ex_,ey_,eh_,dist,turn,nf,nb))
            day[short(f)[:5]].append((abs(ex_),abs(eh_),te-last,nf,dist))
        last=te; lastkind="truth"
print("\nday | reseeds | median |x err| in | median |h err| deg | max |h| | median s between | |h| per min (median)")
for d,v in day.items():
    print("%s | %d | %.1f | %.1f | %.1f | %.0f | %.1f"%(d,len(v),st.median(a[0] for a in v),st.median(a[1] for a in v),max(a[1] for a in v),st.median(a[2] for a in v),st.median(a[1]/max(5,a[2])*60 for a in v)))
