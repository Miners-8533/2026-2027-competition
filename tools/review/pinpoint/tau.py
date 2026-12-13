import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import math, statistics as st
from simlib import *
# lag between the Pinpoint heading and the hub IMU read in the same row; tilt statistics
num=den=0.0
for P in imu_logs():
    if session(P) not in ("12-10 clean","12-11 am clean"): continue
    tt,pp,imu,wp=P["tt"],P["pp"],P["imu"],P["wp"]
    for k in range(1,len(tt)):
        if tt[k]-tt[k-1]>0.5 or tt[k]>P["tend"]-1: continue
        dd=(pp[k]-imu[k])-(pp[k-1]-imu[k-1]); dw=wp[k]-wp[k-1]
        if abs(dd)>40: continue
        num+=dd*dw; den+=dw*dw
tau=-num/den
print("lag tau = %.1f ms (hub read newer than the Pinpoint heading in the same row)"%(tau*1000))
# noise of the divergence between consecutive reads by turn rate, raw and lag-compensated
bins=[0,15,50,100,200,600]; raw={b:[] for b in bins[:-1]}; comp={b:[] for b in bins[:-1]}
for P in imu_logs():
    if session(P) not in ("12-10 clean","12-11 am clean"): continue
    tt,pp,imu,wp=P["tt"],P["pp"],P["imu"],P["wp"]
    # reference: linear interpolation of quiet divergence ~ use running median of last quiet
    lastq=None
    for k in range(1,len(tt)):
        if tt[k]>P["tend"]-1: break
        d=pp[k]-imu[k]
        if abs(wp[k])<15 and abs(P["wi"][k])<15: lastq=d; continue
        if lastq is None: continue
        b=max(x for x in bins[:-1] if abs(wp[k])>=x)
        raw[b].append(abs(d-lastq)); comp[b].append(abs(d+tau*wp[k]-lastq))
print("turn rate bin | n | |div - last quiet div| raw: median, p95 | lag-compensated: median, p95   (clean sessions)")
for b in bins[:-1]:
    a=sorted(raw[b]); c=sorted(comp[b])
    if a: print("%3d+ | %d | %.1f %.1f | %.1f %.1f"%(b,len(a),a[len(a)//2],a[int(.95*(len(a)-1))],c[len(c)//2],c[int(.95*(len(c)-1))]))
print("\ntilt (swing from the first read), deg: per log max while running, and the time above 5 deg")
for P in imu_logs():
    tt=P["tt"]; ti=P["tilt"]
    run=[k for k in range(len(tt)) if tt[k]<=P["tend"]]
    mx=max(ti[k] for k in run); p95=sorted(ti[k] for k in run)[int(.95*(len(run)-1))]
    hi=[tt[k] for k in run if ti[k]>5]
    if mx>4: print("  %s %s max %.1f p95 %.1f, above 5 deg at %s"%(P["name"],P["opmode"][:16],mx,p95,("%.0f-%.0f s (%d reads)"%(hi[0],hi[-1],len(hi))) if hi else "-"))
allp=[]
for P in imu_logs():
    allp+= [P["tilt"][k] for k in range(len(P["tt"])) if P["tt"][k]<=P["tend"]]
allp.sort(); print("all reads: tilt median %.2f p95 %.2f p99 %.2f p99.9 %.2f max %.1f (n %d)"%(allp[len(allp)//2],allp[int(.95*len(allp))],allp[int(.99*len(allp))],allp[int(.999*len(allp))],allp[-1],len(allp)))
