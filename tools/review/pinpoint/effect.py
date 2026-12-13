import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import math, statistics as st
from pplib import *
import steps as S
# TeleOps: worst and end divergence Pinpoint vs hub IMU at quiet samples; and with steps >= 5 deg repaired (ideal detector)
print("log | start | dur s | turning deg | max |pp-imu| | at end | n steps>=5 | max after repairing steps>=5 | end after repair")
tab={}
for f in logs(("teleop",)):
    r=S.analyse(f)
    if not r or r["dur"]<60: continue
    L=r["L"]
    # rebuild quiet series
    t=L.col("t"); h=L.col("hdg_deg"); w=L.col("pp_w_dps"); ru=L.col("imu_read_us")
    qw=L.col("imu_qw"); qx=L.col("imu_qx"); qy=L.col("imu_qy"); qz=L.col("imu_qz")
    idx=[i for i in range(len(t)) if not math.isnan(qw[i]) and ru[i]>0]
    q0=(qw[idx[0]],qx[idx[0]],qy[idx[0]],qz[idx[0]])
    imu=unwrap([yaw_x(q0,(qw[i],qx[i],qy[i],qz[i])) for i in idx]); ppu=unwrap(h); pp=[ppu[i] for i in idx]; tt=[t[i] for i in idx]
    wt=[te for te,e in L.events if e.startswith(S.POSEW)]
    tend=next((te for te,e in L.events if e.startswith(("RUN ENDED","STOP ALL"))),tt[-1])
    cum=[0.0]
    for k in range(1,len(idx)):
        d=(pp[k]-pp[k-1])-(imu[k]-imu[k-1])
        if any(tt[k-1]-0.45<=te<=tt[k]+0.1 for te in wt) or tt[k]-tt[k-1]>1.5: d=0.0
        cum.append(cum[-1]+d)
    quiet=[k for k in range(1,len(idx)-1) if abs(w[idx[k]])<8 and abs(imu[k]-imu[k-1])/max(1e-3,tt[k]-tt[k-1])<8 and tt[k]<tend-1.0]
    if len(quiet)<10: continue
    rep=0.0; series=[]; nst=0
    for a,b in zip(quiet,quiet[1:]):
        d=cum[b]-cum[a]
        if abs(d)>=5 and tt[b]-tt[a]<8: rep+=d; nst+=1
        series.append((cum[b],cum[b]-rep))
    mx=max(abs(s[0]) for s in series); mxr=max(abs(s[1]) for s in series)
    print("%s | %s | %.0f | %.0f | %.1f | %+.1f | %d | %.1f | %+.1f"%(short(f),r["start"][:5],r["dur"],r["turn"],mx,series[-1][0],nst,mxr,series[-1][1]))
    tab.setdefault(short(f)[:5]+(" pm" if short(f)[6:8]>="12" else " am"),[]).append((mx,mxr))
print()
for k,v in tab.items(): print(k,"TeleOps",len(v),"median max divergence %.1f deg, worst %.1f | with steps>=5 repaired: median %.1f, worst %.1f"%(st.median(a[0] for a in v),max(a[0] for a in v),st.median(a[1] for a in v),max(a[1] for a in v)))
