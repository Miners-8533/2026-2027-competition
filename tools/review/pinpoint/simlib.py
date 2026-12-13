import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import math, re
from pplib import *
import freeze as F
WRITES=("WALL SNAP:","CORNER SQUARE:","POSE reseeded","PINPOINT INIT manual reset","RESEED","DRIVER pose reseeded","PINPOINT INIT WATCH")
LAUNCH_T=("TARGET LOCK on","LAUNCH requested")
LAUNCH_A=("AUTO Aim",)
TAU=0.0415
AXIS=(0.9975,-0.0096,0.0701)
def swing_twist(q0,q):
    q0w,q0x,q0y,q0z=q0; w,x,y,z=q
    rw=q0w*w+q0x*x+q0y*y+q0z*z
    rx=q0w*x-q0x*w-q0y*z+q0z*y
    ry=q0w*y+q0x*z-q0y*w-q0z*x
    rz=q0w*z-q0x*y+q0y*x-q0z*w
    p=rx*AXIS[0]+ry*AXIS[1]+rz*AXIS[2]
    ox,oy,oz=rx-p*AXIS[0],ry-p*AXIS[1],rz-p*AXIS[2]
    yaw=math.degrees(2.0*math.atan2(p,rw))
    tilt=math.degrees(2.0*math.atan2(math.sqrt(ox*ox+oy*oy+oz*oz),math.hypot(rw,p)))
    return yaw,tilt
_cache={}
def prep(f):
    if f in _cache: return _cache[f]
    L=Log(f)
    if not L.rows or not L.has("imu_qw"): _cache[f]=None; return None
    t=L.col("t"); h=unwrap(L.col("hdg_deg")); w=L.col("pp_w_dps"); x=L.col("x"); y=L.col("y"); st=L.col("pp_status",str)
    qw=L.col("imu_qw"); qx=L.col("imu_qx"); qy=L.col("imu_qy"); qz=L.col("imu_qz"); ru=L.col("imu_read_us")
    n=len(t)
    idx=[i for i in range(n) if not math.isnan(qw[i]) and ru[i]>0 and not (abs(qw[i]-1.0)<1e-6 and abs(qx[i])<1e-6)]
    if len(idx)<20: _cache[f]=None; return None
    q0=(qw[idx[0]],qx[idx[0]],qy[idx[0]],qz[idx[0]])
    yt=[swing_twist(q0,(qw[i],qx[i],qy[i],qz[i])) for i in idx]
    imu=unwrap([a for a,b in yt]); tilt=[b for a,b in yt]
    tt=[t[i] for i in idx]; pp=[h[i] for i in idx]
    wi=[0.0]+[(imu[k]-imu[k-1])/max(1e-3,tt[k]-tt[k-1]) for k in range(1,len(idx))]
    wp=[]; sp=[]
    for k,i in enumerate(idx):
        v=w[i]
        if st[i]!="READY" or math.isnan(v) or abs(v)>600: v=wi[k]
        wp.append(v)
        j=max(0,i-2); dt=max(1e-3,t[i]-t[j]); sp.append(min(200.0,math.hypot(x[i]-x[j],y[i]-y[j])/dt))
    ev=L.events
    start="-"
    for (te,e) in ev:
        if e.startswith("PINPOINT START mode"): start=e.split("mode ")[1].split(",")[0]
    writes=[(te,e) for te,e in ev if e.startswith(WRITES) and " at Start" not in e and "REFUSED" not in e]
    isauto="Auton" in L.opmode
    launches=[te for te,e in ev if e.startswith(LAUNCH_A if isauto else LAUNCH_T)]
    tend=next((te for te,e in ev if e.startswith(("RUN ENDED","STOP ALL","AUTO stopped"))),tt[-1])
    trun=next((te for te,e in ev if e.startswith("RUN STARTED")),tt[0])
    r=F.episodes(L); eps=[e for e in (r[0] if r else []) if (math.isnan(e["ups"]) or e["ups"]>=2)]
    P=dict(f=f,L=L,name=short(f),opmode=L.opmode,isauto=isauto,start=start,tt=tt,pp=pp,imu=imu,tilt=tilt,wi=wi,wp=wp,sp=sp,writes=writes,launches=launches,tend=tend,trun=trun,
           freezes=[(e["t0"],e["t1"]) for e in eps])
    _cache[f]=P; return P
def imu_logs():
    out=[]
    for f in logs(("auto","teleop")):
        P=prep(f)
        if P: out.append(P)
    return out
def session(P):
    d=P["name"][:5]; hh=int(P["name"][6:8])
    if d=="12-10": return "12-10 clean"
    if d=="12-11" and hh<12: return "12-11 am clean"
    if d=="12-11": return "12-11 pm BAD"
    if d=="12-12" and hh<10: return "12-12 09h BAD"
    return "12-12 11-13h"
