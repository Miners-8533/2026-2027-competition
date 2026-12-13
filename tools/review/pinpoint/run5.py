import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from run2 import *
DES=[("A hybrid qq5",dict(det={"qq"},T=5,timing="quiet",anchor="hybrid")),
     ("B fixed qq5",dict(det={"qq"},T=5,timing="quiet",anchor="fixed")),
     ("C hybrid qq5 + total 8",dict(det={"qq","qqf"},T=5,timing="quiet",anchor="hybrid",T2=8.0)),
     ("D hybrid qq3",dict(det={"qq"},T=3,timing="quiet",anchor="hybrid")),
     ("E win8 immediate, hub delta",dict(det={"win"},T=8,timing="imm",anchor="slide")),
     ("F hybrid qq5 at launch",dict(det={"qq"},T=5,timing="launch",anchor="hybrid")),
     ("G slide qq5",dict(det={"qq"},T=5,timing="quiet",anchor="slide"))]
for name,kw in DES:
    print("\n=====",name)
    by=collections.OrderedDict(); falses=[]
    for P in PS:
        R=simulate(P,**kw); S=series(P)
        m0,f0=stats(R["Eraw"],S); m1,f1=stats(R["E"],S)
        key=(session(P),"auto" if P["isauto"] else "teleop")
        by.setdefault(key,[]).append((m0,m1,f0,f1,len(R["adopts"]),P["name"],sum(1 for a in R["adopts"] if a.get("worse"))))
        for d in R["dets"]:
            sz,txt=classify(P,d)
            if abs(sz)<3: falses.append("     no step>=3 nearby: %s t=%.1f %s | total divergence from the anchor %+.1f"%(P["name"],d["t"],txt,R["Eraw"][d["k"]]))
    print("session | runs | per-run max error (deg) raw: median, worst -> after: median, worst | share of slow reads over 5 deg raw -> after | adoptions total (max per run) | worse")
    for k,v in by.items():
        a=sorted(x[0] for x in v); b=sorted(x[1] for x in v)
        print("  %s %s | %d | %.1f, %.1f -> %.1f, %.1f | %.0f%% -> %.0f%% | %d (%d) | %d"%(k[0],k[1],len(v),st.median(a),a[-1],st.median(b),b[-1],st.mean(x[2] for x in v),st.mean(x[3] for x in v),sum(x[4] for x in v),max(x[4] for x in v),sum(x[6] for x in v)))
    if name[0] in "ABC":
        for x in falses: print(x)
    if name[0]=="A":
        print("  per run (TeleOps of the bad sessions): raw max -> after max, adoptions")
        for k,v in by.items():
            if "BAD" in k[0] and k[1]=="teleop":
                for x in v: print("     %s %.1f -> %.1f (%d)"%(x[5],x[0],x[1],x[4]))
    print("  wall checks (snap time, wall correction = truth - Pinpoint): Pinpoint error raw -> with this design")
    for P in PS:
        R=simulate(P,**kw)
        for (te,corr,c,what) in R["csnap"]:
            print("     %s t=%.1f %s: raw %+.1f -> %+.1f (corrections applied before it %+.1f)"%(P["name"],te,what,-corr,-corr+c,c))
