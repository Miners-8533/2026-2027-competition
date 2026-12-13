import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sim import *
name,t0,t1=sys.argv[1],float(sys.argv[2]),float(sys.argv[3])
for P in imu_logs():
    if name in P["name"]:
        S=series(P); D=S["D"]; tt=P["tt"]
        base=None
        for k in range(len(tt)):
            if t0<=tt[k]<=t1:
                if base is None: base=D[k]
                print("t=%.2f pp %.1f hub %.1f | D-D0 %+.1f (uncompensated %+.1f) | pp rate %+.0f hub rate %+.0f speed %.0f tilt %.1f %s %s"%(tt[k],P["pp"][k],P["imu"][k],D[k]-base,P["pp"][k]-P["imu"][k]-base+0*TAU,P["wp"][k],P["wi"][k],P["sp"][k],P["tilt"][k],"Q" if S["quiet"].get(k) else "", "" if k in S["quiet"] else "(excluded)"))
        for te,e in P["L"].events:
            if t0<=te<=t1 and e.startswith(("WALL","CORNER","TARGET LOCK on","LAUNCH req","PINPOINT","DRIVER")): print("  E %.2f %s"%(te,e[:150]))
