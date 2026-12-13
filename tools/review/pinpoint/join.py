import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import math, collections
from pplib import *
import steps as S, freeze as F
tot=collections.Counter(); rows=[]
print("log | step t0-t1 | step deg | freeze in gap? | hdg glitch in gap (deg) | bad read in gap | volt min | max speed")
agg=collections.defaultdict(float)
for f in logs(("auto","teleop")):
    r=S.analyse(f)
    if not r: continue
    L=r["L"]; eps,ms=F.episodes(L)
    eps=[e for e in eps if (math.isnan(e["ups"]) or e["ups"]>=2)]
    t=L.col("t"); h=L.col("hdg_deg"); w=L.col("pp_w_dps"); v=L.col("volt"); vx=L.col("pp_vx"); vy=L.col("pp_vy"); st=L.col("pp_status",str)
    gl=[]
    for i in range(1,len(t)):
        dt=t[i]-t[i-1]
        if dt<=0 or dt>0.4: continue
        g=wrap(h[i]-h[i-1])-0.5*(w[i]+w[i-1])*dt
        if abs(g)>12: gl.append((t[i],g))
    wt=[te for te,e in L.events if e.startswith(S.POSEW)]
    gl=[(tg,g) for tg,g in gl if not any(abs(tg-x)<0.5 for x in wt)]
    bad=[te for te,e in L.events if e.startswith("PINPOINT fault")]
    d=short(f)[:5]
    agg[(d,"turn")]+=r["turn"]; agg[(d,"dur")]+=r["dur"]; agg[(d,"slow")]+=abs(r["slow"]); agg[(d,"n")]+=1
    for s in r["steps"]:
        t0,t1,dd=s[0],s[1],s[2]
        fz=[e for e in eps if e["t1"]>=t0-0.2 and e["t0"]<=t1+0.2]
        gg=[g for tg,g in gl if t0-0.2<=tg<=t1+0.2]
        bb=[b for b in bad if t0-0.3<=b<=t1+0.3]
        ii=[i for i in range(len(t)) if t0<=t[i]<=t1]
        vmin=min(v[i] for i in ii); sp=max(math.hypot(vx[i],vy[i]) for i in ii)
        cat="freeze" if fz else ("glitch" if gg else ("badread" if bb else "none"))
        agg[(d,"steps_"+cat)]+=abs(dd); agg[(d,"nsteps_"+cat)]+=1
        if abs(dd)>=3: print("%s | %.1f-%.1f | %+.1f | %s | %s | %d | %.1f | %.0f"%(short(f),t0,t1,dd,"YES" if fz else "-",",".join("%+.0f"%g for g in gg) or "-",len(bb),vmin,sp))
print("\nday | logs | minutes | turning deg | slow part sum|abs| | steps with freeze: n, sum | with heading glitch only: n, sum | with bad read only | unexplained: n, sum")
days=sorted(set(k[0] for k in agg))
for d in days:
    print("%s | %d | %.1f | %.0f | %.1f | %d, %.1f | %d, %.1f | %d, %.1f | %d, %.1f"%(d,agg[(d,"n")],agg[(d,"dur")]/60,agg[(d,"turn")],agg[(d,"slow")],agg[(d,"nsteps_freeze")],agg[(d,"steps_freeze")],agg[(d,"nsteps_glitch")],agg[(d,"steps_glitch")],agg[(d,"nsteps_badread")],agg[(d,"steps_badread")],agg[(d,"nsteps_none")],agg[(d,"steps_none")]))
