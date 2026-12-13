import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import math, re
from pplib import *
import steps as S
print("log | corner pose at slide end (x, y, h) | pp-imu there | garden aim pose | pp-imu at garden salvo | flower contact | pp-imu | 2nd aim pose | pp-imu | bad reads | long loops")
for f in logs(("auto",)):
    L=Log(f)
    if "Daryl" not in L.opmode or not L.has("imu_qw"): continue
    t=L.col("t"); x=L.col("x"); y=L.col("y"); h=L.col("hdg_deg"); qw=L.col("imu_qw"); qx=L.col("imu_qx"); qy=L.col("imu_qy"); qz=L.col("imu_qz"); ru=L.col("imu_read_us"); lu=L.col("pp_loop_us_max")
    fr=[i for i in range(len(t)) if not math.isnan(qw[i]) and ru[i]>0]
    if len(fr)<30: continue
    q0=(qw[fr[0]],qx[fr[0]],qy[fr[0]],qz[fr[0]])
    imu=unwrap([yaw_x(q0,(qw[i],qx[i],qy[i],qz[i])) for i in fr]); ppu=unwrap(h)
    off=ppu[fr[0]]-imu[0]
    def diff_at(te):
        ks=[k for k in range(len(fr)) if abs(t[fr[k]]-te)<0.35]
        if not ks: return float('nan')
        k=min(ks,key=lambda k:abs(t[fr[k]]-te))
        return ppu[fr[k]]-imu[k]-off
    def row_at(te):
        i=max(k for k in range(len(t)) if t[k]<=te); return x[i],y[i],h[i]
    ev=L.events
    tc=next((te for te,e in ev if e.startswith("AUTO Around the outside")),None)
    aims=[(te,e) for te,e in ev if e.startswith("AIM aligned") and "BLUE_AUDIENCE" in e or e.startswith("AIM aligned") and "RED_AUDIENCE" in e]
    js=next(((te,e) for te,e in ev if e.startswith("AUTO JOSTLE start")),None)
    if tc is None or not aims: continue
    out=[short(f)]
    out.append("%.2f %.2f %.1f"%row_at(tc-0.05)); out.append("%+.1f"%diff_at(tc-0.1))
    m=re.search(r"pose \(([^)]*)\)",aims[0][1]); out.append(m.group(1)); out.append("%+.1f"%diff_at(aims[0][0]+0.3))
    if js:
        m=re.search(r"start at \(([^)]*)\)",js[1]); out.append(m.group(1)); out.append("%+.1f"%diff_at(js[0]))
    else: out+=["-","-"]
    if len(aims)>1:
        m=re.search(r"pose \(([^)]*)\)",aims[1][1]); out.append(m.group(1)); out.append("%+.1f"%diff_at(aims[1][0]+0.3))
    else: out+=["-","-"]
    out.append(str(sum(1 for te,e in ev if e.startswith("PINPOINT fault")))); out.append(str(sum(1 for v in lu if 1500<v<20000)))
    print(" | ".join(out))
