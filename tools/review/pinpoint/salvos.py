import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from launches import DES, at
from sim import *
PS=[P for P in imu_logs() if not P["isauto"]]
rows=[]
for P in PS:
    ev=P["L"].events
    R={n:simulate(P,**kw) for n,kw in DES.items()}
    last=None
    for te,e in ev:
        if e.startswith("LAUNCH requested"): last=(te,e)
        if e.startswith("SALVO started") and last and te-last[0]<3 and P["trun"]<=te<=P["tend"]:
            m=re.search(r"target (\w+) \([-\d., ]+\) ([\d.]+) in",last[1]); n=re.search(r"lock (\w+) err ([-+\d.]+) deg nudge ([-+\d.]+) deg",last[1])
            e0=at(R["A"]["Eraw"],P,last[0])
            if e0 is None or not m: last=None; continue
            rows.append(dict(P=P,t=last[0],dist=float(m.group(2)),cell=m.group(1),raw=e0,lock=n.group(1) if n else "?",nudge=float(n.group(3)) if n else float('nan'),**{k:at(R[k]["E"],P,last[0]) for k in DES}))
            last=None
print("TeleOp salvos with hub data:",len(rows))
def summ(sel,label):
    r=[x for x in rows if sel(x)]
    if not r: return
    print("%s: %d salvos"%(label,len(r)))
    for key in ["raw"]+list(DES):
        v=sorted(abs(x[key]) for x in r if x[key] is not None); lat=sorted(abs(x["dist"]*math.sin(math.radians(x[key]))) for x in r if x[key] is not None)
        print("   %-4s heading error at the salvo: median %.1f, p90 %.1f, worst %.1f deg | over 3 deg: %d, over 5: %d, over 8: %d | sideways at the cell: median %.1f, p90 %.1f, worst %.1f in"%(key,st.median(v),v[int(.9*(len(v)-1))],v[-1],sum(1 for a in v if a>3),sum(1 for a in v if a>5),sum(1 for a in v if a>8),st.median(lat),lat[int(.9*(len(lat)-1))],lat[-1]))
summ(lambda x:"clean" in session(x["P"]),"clean sessions")
summ(lambda x:"12-11 pm" in session(x["P"]),"12-11 evening (bad)")
summ(lambda x:"12-12 09h" in session(x["P"]),"12-12 morning (bad)")
summ(lambda x:"BAD" in session(x["P"]),"both bad sessions")
# does the driver's nudge follow the heading error?
bad=[x for x in rows if "BAD" in session(x["P"]) and not math.isnan(x["nudge"])]
xs=[x["raw"] for x in bad]; ys=[x["nudge"] for x in bad]
mx=st.mean(xs); my=st.mean(ys); sxx=sum((a-mx)**2 for a in xs); sxy=sum((a-mx)*(b-my) for a,b in zip(xs,ys)); syy=sum((b-my)**2 for b in ys)
print("bad sessions: salvos with a nudge of 1 deg or more: %d of %d"%(sum(1 for y in ys if abs(y)>=1),len(bad)))
allr=[x for x in rows if not math.isnan(x["nudge"])]
import collections as C
dd=C.OrderedDict()
for x in allr: dd.setdefault(x["P"]["name"][:5],[]).append(abs(x["nudge"]))
print("nudge use by day (salvos with |nudge|>=1 / salvos):",{k:"%d/%d"%(sum(1 for a in v if a>=1),len(v)) for k,v in dd.items()})
big=[x for x in bad if abs(x["raw"])>=5]
print("salvos with |error|>=5: %d; of these with a nudge against the error of at least half its size: %d; with no nudge (|nudge|<1): %d"%(len(big),sum(1 for x in big if x["nudge"]*x["raw"]<0 and abs(x["nudge"])>=0.5*abs(x["raw"])) ,sum(1 for x in big if abs(x["nudge"])<1)))
print("\nsalvos with the Pinpoint heading off by 5 deg or more: log t cell dist | error raw -> A / A3 / C3 / B5 | sideways raw | driver nudge | lock")
for x in rows:
    if abs(x["raw"])>=5:
        f=lambda v: "%+.1f"%v if v is not None else "?"
        print("   %s t=%.1f %s %.0f in | %s -> %s / %s / %s / %s | %.1f in | nudge %+.1f | %s"%(x["P"]["name"],x["t"],x["cell"],x["dist"],f(x["raw"]),f(x["A"]),f(x["A3"]),f(x["C3"]),f(x["B5"]),abs(x["dist"]*math.sin(math.radians(x["raw"]))),x["nudge"],x["lock"]))
