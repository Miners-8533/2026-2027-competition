import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sim import *
PS=[P for P in imu_logs() if not P["isauto"]]
DES=collections.OrderedDict([
 ("A",dict(det={"qq"},T=5,timing="quiet",anchor="hybrid")),
 ("A3",dict(det={"qq"},T=5,timing="quiet2",anchor="hybrid")),
 ("C3",dict(det={"qq","qqf"},T=5,timing="quiet2",anchor="hybrid",T2=8.0)),
 ("B5",dict(det={"qq"},T=5,timing="quiet2",anchor="fixed")),
 ("C4",dict(det={"qq","qqf"},T=4,timing="quiet2",anchor="hybrid",T2=6.0))])
def at(E,P,t):
    S=series(P); best=None
    for k in S["K"]:
        if k in E and abs(P["tt"][k]-t)<=0.6 and S["metric"][k]:
            if best is None or abs(P["tt"][k]-t)<abs(P["tt"][best]-t): best=k
    return None if best is None else E[best]
def main():
    rows=[]; 
    for P in PS:
        ev=P["L"].events
        R={n:simulate(P,**kw) for n,kw in DES.items()}
        for te,e in ev:
            if not e.startswith("LAUNCH requested") or not (P["trun"]<=te<=P["tend"]): continue
            m=re.search(r"target (\w+) \([-\d., ]+\) ([\d.]+) in",e)
            dist=float(m.group(2)) if m else float('nan'); cell=m.group(1) if m else "?"
            e0=at(R["A"]["Eraw"],P,te)
            if e0 is None: continue
            rows.append(dict(P=P,t=te,dist=dist,cell=cell,raw=e0,**{n:at(R[n]["E"],P,te) for n in DES}))
    print("TeleOp launches with hub data:",len(rows))
    def summ(sel,label):
        r=[x for x in rows if sel(x)]
        if not r: return
        print("%s: %d launches"%(label,len(r)))
        for key in ["raw"]+list(DES):
            v=[abs(x[key]) for x in r if x[key] is not None]; lat=[abs(x["dist"]*math.sin(math.radians(x[key]))) for x in r if x[key] is not None]
            v.sort(); lat.sort()
            print("   %-4s heading error at the launch: median %.1f, p90 %.1f, worst %.1f deg | over 3 deg: %d, over 5: %d, over 8: %d | sideways at the cell: median %.1f, worst %.1f in"%(key,st.median(v),v[int(.9*(len(v)-1))],v[-1],sum(1 for a in v if a>3),sum(1 for a in v if a>5),sum(1 for a in v if a>8),st.median(lat),lat[-1]))
    summ(lambda x:"clean" in session(x["P"]),"clean sessions")
    summ(lambda x:"12-11 pm" in session(x["P"]),"12-11 evening (bad)")
    summ(lambda x:"12-12 09h" in session(x["P"]),"12-12 morning (bad)")
    summ(lambda x:"11-13h" in session(x["P"]),"12-12 noon")
    d=[x["dist"] for x in rows]; print("launch distance: median %.0f in, range %.0f-%.0f"%(st.median(d),min(d),max(d)))
    print("\nlaunches that fired with the Pinpoint heading off by 3 deg or more (hub as truth): log, time, cell, distance, error raw -> A / A3 / C3 / B5, sideways raw")
    for x in rows:
        if abs(x["raw"])>=3:
            f=lambda v: "%+.1f"%v if v is not None else "?"
            print("   %s t=%.1f %s %.0f in | %s -> %s / %s / %s / %s | %.1f in"%(x["P"]["name"],x["t"],x["cell"],x["dist"],f(x["raw"]),f(x["A"]),f(x["A3"]),f(x["C3"]),f(x["B5"]),abs(x["dist"]*math.sin(math.radians(x["raw"])))))

if __name__=='__main__': main()
