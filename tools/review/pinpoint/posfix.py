import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sim import *
def rot(dx,dy,deg):
    a=math.radians(deg); return dx*math.cos(a)-dy*math.sin(a), dx*math.sin(a)+dy*math.cos(a)
cases=[("12-11 181731_teleop",35.6,39.82),("12-12 092742_teleop",57.6,114.6),("12-12 094902_teleop",84.3,95.8),("12-11 173802_teleop",59.2,97.3),("12-12 094902_teleop",280.0,281.5)]
for P in imu_logs():
    for name,ts,tsnap in cases:
        if name!=P["name"]: continue
        L=P["L"]; t=L.col("t"); x=L.col("x"); y=L.col("y"); h=L.col("hdg_deg")
        ev=[(te,e) for te,e in L.events if abs(te-tsnap)<0.6 and e.startswith(("WALL SNAP:","CORNER SQUARE:"))]
        S=series(P)
        st_=[s for s in S["steps"] if abs(s[3]-ts)<1.0]
        print("==",name,"step",st_[0] if st_ else None)
        if not ev: print("   no snap"); continue
        te,e=ev[0]; print("   ",e[:260])
        m=re.search(r"pose \(([-\d.]+), ([-\d.]+), ([-\d.]+) deg\) -> \(([-\d.]+), ([-\d.]+), ([-\d.]+) deg\)",e)
        px,py,ph,tx,ty,th=[float(v) for v in m.groups()]
        E=wrap(ph-th)   # Pinpoint heading error at the snap by the wall
        # try step positions: at the last row before the step window start, and at the largest jump time
        for label,t0 in (("pose at the last quiet read before the step",st_[0][0] if st_ else ts-0.5),("pose at the largest jump",ts),("pose just after the step window",st_[0][1] if st_ else ts+1)):
            i0=max(i for i in range(len(t)) if t[i]<=t0)
            dx,dy=px-x[i0],py-y[i0]
            rx,ry=rot(dx,dy,-E)
            cx,cy=x[i0]+rx,y[i0]+ry
            print("   %s (t=%.1f, %.1f, %.1f): robot then moved %.1f in (net) to the snap | heading-only fix leaves x %+.1f y %+.1f | rotating the move back by %+.1f deg gives (%.1f, %.1f): left over x %+.1f y %+.1f (wall: x %s y %s)"%(label,t[i0],x[i0],y[i0],math.hypot(dx,dy),px-tx,py-ty,-E,cx,cy,cx-tx,cy-ty,"moved" if abs(px-tx)>0.01 else "not checked","moved" if abs(py-ty)>0.01 else "not checked"))
