import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import math, statistics as st, re
from pplib import *
# Hub IMU (quaternion, about x) vs Pinpoint heading. Segments restart at pose writes.
POSEW=("WALL SNAP:","CORNER SQUARE:","POSE reseeded","PINPOINT INIT manual reset","RESEED","PINPOINT INIT WATCH")
print("log|opmode|start|dur|turn_abs_deg|turn_net|n|diff_end(pp-imu)|rate_fit_deg_per_min|scale_fit_pct|rms_resid|max_jump|still_pp_dps|still_imu_dps|faults")
detail = len(sys.argv)>1
for f in logs():
    L=Log(f)
    if not L.rows or not L.has("imu_qw"): continue
    t=L.col("t"); h=L.col("hdg_deg"); w=L.col("pp_w_dps"); ru=L.col("imu_read_us")
    qw=L.col("imu_qw"); qx=L.col("imu_qx"); qy=L.col("imu_qy"); qz=L.col("imu_qz")
    ex=L.col("pp_enc_x"); ey=L.col("pp_enc_y")
    start="-"
    for (te,e) in L.events:
        if e.startswith("PINPOINT START mode"): start=e.split("mode ")[1].split(",")[0][:6]
    runstart=next((te for te,e in L.events if e.startswith("RUN STARTED")), None)
    wtimes=[te for te,e in L.events if e.startswith(POSEW) and "REFUSED" not in e and " at Start" not in e]
    # fresh imu rows
    idx=[i for i in range(len(t)) if not math.isnan(qw[i]) and (ru[i]>0)]
    if len(idx)<20: continue
    q0=(qw[idx[0]],qx[idx[0]],qy[idx[0]],qz[idx[0]])
    imu=unwrap([yaw_x(q0,(qw[i],qx[i],qy[i],qz[i])) for i in idx])
    pp=unwrap([h[i] for i in idx])
    tt=[t[i] for i in idx]
    # cumulative diff, skipping intervals containing a pose write
    cum=0.0; diffs=[0.0]; turn_abs=0.0; turn_net=0.0; maxjump=0.0; jumps=[]
    turnc=[0.0]
    for k in range(1,len(idx)):
        dpp=pp[k]-pp[k-1]; dimu=imu[k]-imu[k-1]
        wrote=any(tt[k-1]-0.15<=x<=tt[k]+0.15 for x in wtimes)
        d=dpp-dimu
        if wrote or tt[k]-tt[k-1]>1.0: d=0.0
        else:
            turn_abs+=abs(dimu); turn_net+=dimu
            # a jump: both rates low, yet a step
            if abs(d)>2.0 and abs(dimu)<3 :
                jumps.append((tt[k],d))
            if abs(d)>abs(maxjump) and abs(dimu)<3: maxjump=d
        cum+=d; diffs.append(cum); turnc.append(turn_net)
    # fit cum = a*t + b*turn_net (least squares, no intercept after centering at start)
    T=[x-tt[0] for x in tt]
    # use only rows where turning slowly, to avoid sync noise
    sel=[k for k in range(len(idx)) if abs(w[idx[k]])<20 or math.isnan(w[idx[k]])]
    if len(sel)<10: sel=list(range(len(idx)))
    Sxx=sum(T[k]*T[k] for k in sel); Sxy=sum(T[k]*turnc[k] for k in sel); Syy=sum(turnc[k]*turnc[k] for k in sel)
    Sxd=sum(T[k]*diffs[k] for k in sel); Syd=sum(turnc[k]*diffs[k] for k in sel)
    det=Sxx*Syy-Sxy*Sxy
    if abs(det)>1e-6 and Syy>1e4:
        a=(Sxd*Syy-Syd*Sxy)/det; b=(Syd*Sxx-Sxd*Sxy)/det
    else:
        a=Sxd/Sxx if Sxx>0 else float('nan'); b=0.0
    res=math.sqrt(sum((diffs[k]-a*T[k]-b*turnc[k])**2 for k in sel)/len(sel))
    # still segments: enc unchanged >= 2 s
    spp=[];simu=[]
    if ex:
        k0=0
        for k in range(1,len(idx)+1):
            same = k<len(idx) and ex[idx[k]]==ex[idx[k0]] and ey[idx[k]]==ey[idx[k0]]
            if not same:
                if tt[k-1]-tt[k0]>=2.0 and not any(tt[k0]<=x<=tt[k-1] for x in wtimes):
                    dt=tt[k-1]-tt[k0]
                    spp.append((pp[k-1]-pp[k0])/dt*1.0); simu.append((imu[k-1]-imu[k0])/dt)
                k0=k
    def med(a): return st.median(a) if a else float('nan')
    faults=sum(1 for (te,e) in L.events if e.startswith("PINPOINT fault"))
    print("%s|%s|%s|%.0f|%.0f|%.0f|%d|%+.2f|%+.2f|%+.3f|%.2f|%+.1f|%+.4f(%d)|%+.4f|%d"%(short(f),L.opmode[:22],start,tt[-1]-tt[0],turn_abs,turn_net,len(idx),cum,a*60,b*100,res,maxjump,med(spp),len(spp),med(simu),faults))
    if detail and (short(f).startswith(sys.argv[1]) or sys.argv[1]=="all"):
        for (tj,d) in jumps[:30]: print("    jump t=%.1f d=%+.1f"%(tj,d))
        step=max(1,len(idx)//25)
        print("    "+" ".join("%.0f:%+.1f"%(T[k]+tt[0],diffs[k]) for k in range(0,len(idx),step)))
