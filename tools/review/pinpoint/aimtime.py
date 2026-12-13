import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sim import *
PS=[P for P in imu_logs() if not P["isauto"]]
pts=[]
for P in PS:
    on=None
    for te,e in P["L"].events:
        if e.startswith("TARGET LOCK on"):
            m=re.search(r"robot pose \(([-\d.]+), ([-\d.]+), ([-\d.]+) deg\)",e); on=(te,float(m.group(1)),float(m.group(2)),float(m.group(3))) if m else None
        elif e.startswith("TARGET LOCK aligned") and on:
            m=re.search(r"robot pose \(([-\d.]+), ([-\d.]+), ([-\d.]+) deg\)",e)
            if m:
                x,y,h=float(m.group(1)),float(m.group(2)),float(m.group(3))
                if math.hypot(x-on[1],y-on[2])<4: pts.append((abs(wrap(h-on[3])),te-on[0]))
            on=None
        elif e.startswith("TARGET LOCK off") or e.startswith("TARGET LOCK released"): on=None
print("aim lock: lock on -> first aligned, robot moved under 4 in (n %d)"%len(pts))
for lo,hi in ((0,3),(3,6),(6,12),(12,25),(25,60),(60,181)):
    v=sorted(t for a,t in pts if lo<=a<hi)
    if v: print("   turn %3d-%3d deg: n %3d, median %.2f s, p90 %.2f s"%(lo,hi,len(v),st.median(v),v[int(.9*(len(v)-1))]))
