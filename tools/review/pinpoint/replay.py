import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import math, re
from pplib import *
POSEW=("WALL SNAP:","CORNER SQUARE:","POSE reseeded","PINPOINT INIT manual reset","RESEED")
def load(f):
    L=Log(f)
    t=L.col("t"); x=L.col("x"); y=L.col("y"); h=unwrap(L.col("hdg_deg")); ex=L.col("pp_enc_x"); ey=L.col("pp_enc_y"); st=L.col("pp_status",str)
    qw=L.col("imu_qw"); qx=L.col("imu_qx"); qy=L.col("imu_qy"); qz=L.col("imu_qz"); ru=L.col("imu_read_us")
    n=len(t)
    # imu yaw at fresh rows, linear interpolation to all rows
    fr=[i for i in range(n) if not math.isnan(qw[i]) and ru[i]>0]
    q0=(qw[fr[0]],qx[fr[0]],qy[fr[0]],qz[fr[0]])
    yw=unwrap([yaw_x(q0,(qw[i],qx[i],qy[i],qz[i])) for i in fr])
    imu=[float('nan')]*n; k=0
    for i in range(n):
        while k+1<len(fr) and fr[k+1]<=i: k+=1
        if i<fr[0]: imu[i]=yw[0]
        elif k+1<len(fr):
            a,b=fr[k],fr[k+1]; imu[i]=yw[k]+(yw[k+1]-yw[k])*(t[i]-t[a])/max(1e-6,t[b]-t[a])
        else: imu[i]=yw[-1]
    return L,t,x,y,h,ex,ey,st,imu
def fit(f):
    L,t,x,y,h,ex,ey,st,imu=load(f)
    # least squares: dex = a1*fwd + b1*dth ; dey = a2*left + b2*dth
    S=[[0.0]*3 for _ in range(2)]; S2=[[0.0]*3 for _ in range(2)]
    for i in range(1,len(t)):
        if st[i]!="READY" or st[i-1]!="READY" or t[i]-t[i-1]>0.25: continue
        dx=x[i]-x[i-1]; dy=y[i]-y[i-1]
        if math.hypot(dx,dy)>12: continue
        thm=math.radians(0.5*(h[i]+h[i-1])); dth=math.radians(h[i]-h[i-1])
        fwd=dx*math.cos(thm)+dy*math.sin(thm); left=-dx*math.sin(thm)+dy*math.cos(thm)
        de=ex[i]-ex[i-1]; S[0][0]+=fwd*fwd; S[0][1]+=fwd*dth; S[0][2]+=dth*dth; S2[0][0]+=fwd*de; S2[0][1]+=dth*de
        de=ey[i]-ey[i-1]; S[1][0]+=left*left; S[1][1]+=left*dth; S[1][2]+=dth*dth; S2[1][0]+=left*de; S2[1][1]+=dth*de
    out=[]
    for k in range(2):
        A,B,C=S[k]; p,q=S2[k][0],S2[k][1]; det=A*C-B*B
        out.append(((p*C-q*B)/det,(q*A-p*B)/det))
    return out
def replay(f,K,report=True):
    L,t,x,y,h,ex,ey,st,imu=load(f)
    (a1,b1),(a2,b2)=K
    writes=[(te,e) for te,e in L.events if e.startswith(POSEW)]
    n=len(t)
    res=[]
    # two replays: heading from pp (check of the method) and from imu
    def run(i0,i1,src,x0,y0):
        px,py=x0,y0
        off=h[i0]-imu[i0]
        for i in range(i0+1,i1+1):
            if st[i]!="READY" or st[i-1]!="READY":
                # skip bad-read rows: find next ready handled by using last good encoder
                pass
            j=i-1
            de_x=ex[i]-ex[j]; de_y=ey[i]-ey[j]
            if st[i]!="READY" or st[j]!="READY": continue
            if src=="pp": th0,th1=h[j],h[i]
            else: th0,th1=imu[j]+off,imu[i]+off
            dth=math.radians(th1-th0); thm=math.radians(0.5*(th0+th1))
            fwd=(de_x-b1*dth)/a1; left=(de_y-b2*dth)/a2
            px+=fwd*math.cos(thm)-left*math.sin(thm); py+=fwd*math.sin(thm)+left*math.cos(thm)
        return px,py,(imu[i1]+off)
    # segments between truth points
    marks=[]
    for te,e in writes:
        i=max(k for k in range(n) if t[k]<=te+0.02)  # last row before the write shows
        # the row after the event has the new pose; find first row whose pose differs strongly
        marks.append((te,e,i))
    seg_start=0
    for te,e,i in marks:
        # make sure i is before the write took effect: step back while pose equals the written one
        m=re.search(r"pose \((-?[\d.]+), (-?[\d.]+), (-?[\d.]+) deg\) -> \((-?[\d.]+), (-?[\d.]+), (-?[\d.]+) deg\)",e)
        if not m:
            seg_start=min(n-1,i+3); continue
        ox,oy,oh,nx,ny,nh=[float(v) for v in m.groups()]
        # find the row closest to the "was" pose near the event
        cand=[k for k in range(max(0,i-5),min(n,i+3)) if abs(x[k]-ox)<0.3 and abs(y[k]-oy)<0.3]
        if not cand: seg_start=min(n-1,i+3); continue
        i1=cand[-1]
        if i1-seg_start>20:
            ppx,ppy,_=run(seg_start,i1,"pp",x[seg_start],y[seg_start])
            ix,iy,ih=run(seg_start,i1,"imu",x[seg_start],y[seg_start])
            cx = None if abs(nx-ox)<1e-6 and "x " not in e else nx
            xs = (" x" in e and ("on the +x wall" in e or "on the -x wall" in e))
            ys = ("on the +y wall" in e or "on the -y wall" in e)
            res.append(dict(t=te,dur=t[i1]-t[seg_start],dev=(ox,oy,oh),truth=(nx if xs else None, ny if ys else None, nh),method=(ppx-ox,ppy-oy),imu=(ix,iy,wrap(ih))))
        seg_start=min(n-1,i1+3)
    return res,(L,t,x,y,h,imu)
if __name__=="__main__":
    K=fit(ROOT+"/2026-12-10/200759_teleop.log")
    print("fit: enc_x per in fwd %.2f, per rad %.1f ; enc_y per in left %.2f, per rad %.1f  (19.894 ticks/mm = 505.3 per in)"%(K[0][0],K[0][1],K[1][0],K[1][1]))
    for f in ["2026-12-10/203039_teleop.log","2026-12-11/113345_teleop.log"]:
        K2=fit(ROOT+"/"+f); print("  refit on",f,"%.2f %.1f %.2f %.1f"%(K2[0][0],K2[0][1],K2[1][0],K2[1][1]))
    print("\nsnap | seg s | device err (x,y,h) vs wall | replay-with-pp-heading minus device (method check) | hub-IMU-heading replay err (x,y,h)")
    for f in logs(("teleop",)):
        if short(f)[:5] not in ("12-10","12-11","12-12"): continue
        try: res,_=replay(f,K)
        except Exception as ex_: continue
        for r in res:
            tx,ty,th=r["truth"]; ox,oy,oh=r["dev"]; ix,iy,ih=r["imu"]
            de="x %s y %s h %+.1f"%("%+.1f"%(ox-tx) if tx is not None else "  - ","%+.1f"%(oy-ty) if ty is not None else "  - ",wrap(oh-th))
            ie="x %s y %s h %+.1f"%("%+.1f"%(ix-tx) if tx is not None else "  - ","%+.1f"%(iy-ty) if ty is not None else "  - ",wrap(ih-th))
            print("%s %.1f | %.0f | %s | %+.1f %+.1f | %s"%(short(f),r["t"],r["dur"],de,r["method"][0],r["method"][1],ie))
