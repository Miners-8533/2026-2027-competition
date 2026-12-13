import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import math, re
from pplib import *
POSEW=("WALL SNAP:","CORNER SQUARE:","POSE reseeded","PINPOINT INIT manual reset","RESEED")
STEP=1.5
allsteps=[]; persum=[]
def analyse(f):
    L=Log(f)
    if not L.rows or not L.has("imu_qw"): return None
    t=L.col("t"); h=L.col("hdg_deg"); w=L.col("pp_w_dps"); ru=L.col("imu_read_us")
    qw=L.col("imu_qw"); qx=L.col("imu_qx"); qy=L.col("imu_qy"); qz=L.col("imu_qz")
    vx=L.col("pp_vx"); vy=L.col("pp_vy"); nr=L.col("pp_notready"); x=L.col("x"); y=L.col("y")
    n=len(t)
    idx=[i for i in range(n) if not math.isnan(qw[i]) and ru[i]>0]
    if len(idx)<20: return None
    q0=(qw[idx[0]],qx[idx[0]],qy[idx[0]],qz[idx[0]])
    imu=unwrap([yaw_x(q0,(qw[i],qx[i],qy[i],qz[i])) for i in idx])
    ppu=unwrap(h); pp=[ppu[i] for i in idx]; tt=[t[i] for i in idx]
    writes=[(te,e) for te,e in L.events if e.startswith(POSEW)]
    wt=[te for te,e in writes]
    start="-"
    for (te,e) in L.events:
        if e.startswith("PINPOINT START mode"): start=e.split("mode ")[1].split(",")[0]
    # accumulated diff with pose writes removed
    cum=[0.0]; wrote_at=[]
    for k in range(1,len(idx)):
        d=(pp[k]-pp[k-1])-(imu[k]-imu[k-1])
        if any(tt[k-1]-0.45<=te<=tt[k]+0.1 for te in wt) or tt[k]-tt[k-1]>1.5: d=0.0
        cum.append(cum[-1]+d)
    # quiet samples
    quiet=[]
    for k in range(1,len(idx)-1):
        ri=abs(imu[k]-imu[k-1])/max(1e-3,tt[k]-tt[k-1])
        if abs(w[idx[k]])<8 and ri<8: quiet.append(k)
    steps=[]; slow=0.0; turn=0.0
    for a,b in zip(quiet,quiet[1:]):
        d=cum[b]-cum[a]
        i0,i1=idx[a],idx[b]
        turn_seg=sum(abs(imu[k]-imu[k-1]) for k in range(a+1,b+1))
        if abs(d)>=STEP and tt[b]-tt[a]<8:
            mw=max(abs(w[i]) for i in range(i0,i1+1))
            mi=max(abs(imu[k]-imu[k-1])/max(1e-3,tt[k]-tt[k-1]) for k in range(a+1,b+1))
            # peak pp heading rate from logged heading
            mh=max(abs(ppu[i]-ppu[i-1])/max(1e-3,t[i]-t[i-1]) for i in range(i0+1,i1+1))
            sp=max(math.hypot(vx[i],vy[i]) for i in range(i0,i1+1))
            # max speed change between rows (in/s per row): impact indicator
            dv=max(math.hypot(vx[i]-vx[i-1],vy[i]-vy[i-1]) for i in range(i0+1,i1+1))
            flt=sum(nr[i] for i in range(i0,i1+1))
            wall=min(71-abs(x[i]) for i in range(i0,i1+1)), min(71-abs(y[i]) for i in range(i0,i1+1))
            steps.append((tt[a],tt[b],d,turn_seg,mw,mh,mi,sp,dv,flt,x[i1],y[i1]))
        else: slow+=d
        turn+=turn_seg
    # truth checks at snaps
    checks=[]
    for te,e in writes:
        m=re.search(r"heading -?\d+ \(was (-?[\d.]+), ([+-][\d.]+)\)",e)
        if not m: continue
        corr=float(m.group(2))
        # diff since last truth
        prev=[x_ for x_ in wt if x_<te-0.5]
        t_prev=max(prev) if prev else -1
        ka=next((k for k in range(len(idx)) if tt[k]>t_prev+0.5),0)
        kb=max(k for k in range(len(idx)) if tt[k]<te-0.05) if tt[0]<te else 0
        checks.append((te,corr,cum[kb]-cum[ka],"since "+("%.0f s"%t_prev if prev else "log start/"+start[:5])))
    return dict(f=f,L=L,start=start,dur=tt[-1]-tt[0],turn=turn,steps=steps,slow=slow,end=cum[-1],checks=checks)
if __name__=="__main__":
    print("== per log: start | dur | turn | end diff | slow part | n steps | sum|steps|")
    res=[]
    for f in logs(("auto","teleop")):
        r=analyse(f)
        if r: res.append(r)
    for r in res:
        print("%s|%s|%s|%.0f s|%.0f deg|end %+.1f|slow %+.1f|steps %d|%.1f"%(short(r["f"]),r["L"].opmode[:20],r["start"][:6],r["dur"],r["turn"],r["end"],r["slow"],len(r["steps"]),sum(abs(s[2]) for s in r["steps"])))
    print("\n== steps (>=%.1f deg between quiet samples): log t0-t1 step | turn_in_gap | max pp_w | max pp hdg rate | max imu rate | speed | dv | notready | x y"%STEP)
    for r in res:
        for s in r["steps"]:
            print("%s %.1f-%.1f %+.1f | %.0f | %.0f | %.0f | %.0f | %.0f | %.0f | %d | %.0f %.0f"%((short(r["f"]),)+s))
    print("\n== truth checks at snaps: log t | correction applied (truth-pp) | pp-imu accumulated | basis")
    for r in res:
        for c in r["checks"]:
            print("%s %.1f | %+.1f | %+.1f | %s"%((short(r["f"]),)+c))
