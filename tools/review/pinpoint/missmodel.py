import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import bisect
from sim import *
def rot(dx,dy,deg):
    a=math.radians(deg); return dx*math.cos(a)-dy*math.sin(a), dx*math.sin(a)+dy*math.cos(a)
def model(P,kw,repair=False):
    """returns dict with per-row time, logged x,y, and for raw and the design: heading error and position error (logged - true)"""
    S=series(P); L=P["L"]; t=L.col("t"); x=L.col("x"); y=L.col("y"); tt=P["tt"]
    R=simulate(P,**kw)
    K=[k for k in S["K"] if k in R["Eraw"]]
    seg=S["seg"]
    # median-of-3 filtered raw error per read, inside a segment
    Ef={}
    for n,k in enumerate(K):
        w=[R["Eraw"][j] for j in K[max(0,n-1):n+2] if seg[j]==seg[k]]
        Ef[k]=sorted(w)[len(w)//2]
    kt=[tt[k] for k in K]
    def Eraw_at(tq):
        i=bisect.bisect_left(kt,tq)
        if i<=0: return Ef[K[0]] if K else 0.0
        if i>=len(K): return Ef[K[-1]]
        a,b=K[i-1],K[i]
        if seg[a]!=seg[b]: return Ef[a]
        f=(tq-tt[a])/max(1e-6,tt[b]-tt[a]); return Ef[a]+f*(Ef[b]-Ef[a])
    ad=sorted(R["adopts"],key=lambda a:a["t"])
    # pose writes
    wr=[]
    for te,e in P["writes"]:
        if e.startswith("CORNER SQUARE") or "reseed" in e.lower() or "INIT" in e: wr.append((te,"xy"))
        elif e.startswith("WALL SNAP"):
            m=re.search(r"; (x|y) [A-Z]+ on",e); wr.append((te,m.group(1) if m else "xy"))
    out=dict(t=[],x=[],y=[],E0=[],e0=[],E1=[],e1=[])
    e0=[0.0,0.0]; e1=[0.0,0.0]; c=0.0; ai=0; wi=0; curseg=None
    hist=[]  # (t, logged x,y) since last adoption for repair
    # step-time finder: largest jump of the lag-compensated divergence between consecutive reads in (ta-30, ta]
    def step_time(t_from,ta):
        best=(0,ta)
        for n in range(1,len(K)):
            a,b=K[n-1],K[n]
            if t_from<tt[b]<=ta and seg[a]==seg[b]:
                j=abs(R["Eraw"][b]-R["Eraw"][a])
                if j>best[0]: best=(j,0.5*(tt[a]+tt[b]))
        return best
    last_ad=P["trun"]
    for i in range(1,len(t)):
        if t[i]<P["trun"] or t[i]>P["tend"]: continue
        while wi<len(wr) and wr[wi][0]<=t[i]:
            if "x" in wr[wi][1]: e0[0]=0.0; e1[0]=0.0
            if "y" in wr[wi][1]: e0[1]=0.0; e1[1]=0.0
            c=0.0; last_ad=wr[wi][0]; wi+=1
            ai=sum(1 for a in ad if a["t"]<=t[i]) ; hist=[]
            dx=dy=0.0
            break
        else:
            dx,dy=x[i]-x[i-1],y[i]-y[i-1]
            if math.isnan(dx) or math.isnan(dy) or math.hypot(dx,dy)>40: dx=dy=0.0
        E0=Eraw_at(t[i])
        while ai<len(ad) and ad[ai]["t"]<=t[i]:
            a=ad[ai]; c+=a["dc"]
            if repair:
                jump,ts=step_time(max(last_ad,a["t"]-(10 if repair=="safe" else 30)),a["t"])
                # the move made in the sim's logged frame since ts
                h=[q for q in hist if q[0]>=ts]
                okrep=(repair!="safe") or (jump>=0.6*abs(a["dc"]))
                out.setdefault("rep",[]).append((a["t"],a["dc"],jump,ts,okrep))
                if h and okrep:
                    mx=sum(q[1] for q in h); my=sum(q[2] for q in h)
                    rx,ry=rot(mx,my,a["dc"])
                    e1[0]+=rx-mx; e1[1]+=ry-my
            last_ad=a["t"]; hist=[]; ai+=1
        E1=E0+c
        # raw: logged step dp = R(E0) true
        tx,ty=rot(dx,dy,-E0); e0[0]+=dx-tx; e0[1]+=dy-ty
        # design: its logged step = R(E1) true
        sx,sy=rot(tx,ty,E1); e1[0]+=sx-tx; e1[1]+=sy-ty; hist.append((t[i],sx,sy))
        out["t"].append(t[i]); out["x"].append(x[i]); out["y"].append(y[i]); out["E0"].append(E0); out["e0"].append(tuple(e0)); out["E1"].append(E1); out["e1"].append(tuple(e1))
    out["R"]=R
    return out
def miss(px,py,E,err,cx,cy):
    """logged pose (px,py), heading error E (pp - truth), position error err = logged - true. Returns (deg, in): + = lands LEFT of the cell"""
    tx,ty=px-err[0],py-err[1]
    point=math.degrees(math.atan2(cy-py,cx-px))-E
    want=math.degrees(math.atan2(cy-ty,cx-tx))
    d=wrap(point-want); dist=math.hypot(cx-tx,cy-ty)
    return d, dist*math.sin(math.radians(d))
if __name__=="__main__":
    PS=[P for P in imu_logs() if not P["isauto"]]
    RAW=dict(det=set(),T=5,timing="quiet",anchor="hybrid")
    print("== model check at the wall: predicted position error from the heading error alone vs what the wall snap / corner square found (logged - true, in)")
    for P in PS:
        M=None
        for te,e in P["writes"]:
            if not (P["trun"]<=te<=P["tend"]) or not e.startswith(("WALL SNAP:","CORNER SQUARE:")): continue
            m=re.search(r"pose \(([-\d.]+), ([-\d.]+), ([-\d.]+) deg\) -> \(([-\d.]+), ([-\d.]+), ([-\d.]+) deg\)",e)
            if not m: continue
            px,py,ph,qx,qy,qh=[float(v) for v in m.groups()]
            if abs(wrap(ph-qh))<3 and math.hypot(px-qx,py-qy)<3: continue
            if M is None: M=model(P,RAW)
            i=max(j for j in range(len(M["t"])) if M["t"][j]<te-0.05)
            print("  %s t=%.1f %s | wall: heading %+.1f, x %s, y %s | model just before: heading %+.1f, x %+.1f, y %+.1f"%(P["name"],te,e.split(":")[0],wrap(ph-qh),"%+.1f"%(px-qx) if abs(px-qx)>0.01 else "n/a","%+.1f"%(py-qy) if abs(py-qy)>0.01 else "n/a",M["E0"][i],M["e0"][i][0],M["e0"][i][1]))
