import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import math, collections
from pplib import *
# Frozen-data episodes: consecutive sample rows with identical Pinpoint data while the robot moves.
def episodes(L):
    t=L.col("t"); x=L.col("x"); y=L.col("y"); h=L.col("hdg_deg")
    if not t or x is None or h is None: return None
    ex=L.col("pp_enc_x"); ey=L.col("pp_enc_y"); lu=L.col("pp_loop_us"); up=L.col("pp_updates"); st=L.col("pp_status",str)
    vx=L.col("pp_vx"); vy=L.col("pp_vy"); w=L.col("pp_w_dps")
    n=len(t); eps=[]; moving_s=0.0
    i=1
    def same(a,b):
        if ex: return ex[a]==ex[b] and ey[a]==ey[b] and lu[a]==lu[b] and h[a]==h[b] and x[a]==x[b]
        return x[a]==x[b] and y[a]==y[b] and h[a]==h[b]
    def moving(a):  # was the robot moving at row a (from row a-1 to a)?
        if a<1: return False
        dt=t[a]-t[a-1]
        if dt<=0 or dt>0.5: return False
        sp=math.hypot(x[a]-x[a-1],y[a]-y[a-1])/dt; wr=abs(wrap(h[a]-h[a-1]))/dt
        return sp>6 or wr>25
    for a in range(1,n):
        if moving(a): moving_s+=t[a]-t[a-1]
    while i<n:
        if same(i,i-1) and moving(i-1) and (st is None or st[i]=="READY") and not math.isnan(x[i]):
            j=i
            while j+1<n and same(j+1,i-1): j+=1
            # i-1 = last fresh row, j = last stale row, j+1 = first changed row
            if j+1<n:
                ups=sum(up[k] for k in range(i,j+1)) if up else float('nan')
                dt=t[j+1]-t[i-1]
                jump=math.hypot(x[j+1]-x[i-1],y[j+1]-y[i-1])
                dh=wrap(h[j+1]-h[i-1])
                wprev=w[i-1] if w else float('nan')
                eps.append(dict(t0=t[i-1],t1=t[j+1],stale=j-i+1,ups=ups,jump=jump,dh=dh,w=wprev,i0=i-1,i1=j+1))
            i=j+1
        else: i+=1
    return eps,moving_s
if __name__=="__main__":
    byday=collections.OrderedDict()
    detail=len(sys.argv)>1
    for f in logs():
        L=Log(f)
        if not L.rows: continue
        r=episodes(L)
        if not r: continue
        eps,ms=r
        # with pp_updates known, require >=2 updates in stale rows (else the loop just did not read)
        good=[e for e in eps if (math.isnan(e["ups"]) or e["ups"]>=2)]
        d=short(f)[:5]; kind=f.split("_")[-1][:-4]
        key=(d,"bringup" if kind=="bringup" else "comp")
        b=byday.setdefault(key,[0,0.0,0,0,0])
        b[0]+=len(good); b[1]+=ms; b[2]+=1; b[3]+=sum(1 for (te,e) in L.events if e.startswith("PINPOINT fault")); b[4]+=sum(1 for e in good if e["stale"]>=2 or (e["t1"]-e["t0"])>0.25)
        if detail:
            for e in good: print("%s t=%.2f-%.2f stale_rows=%d updates=%s catch-up jump %.1f in, dh %+.1f, w_before %+.0f"%(short(f),e["t0"],e["t1"],e["stale"],e["ups"],e["jump"],e["dh"],e["w"]))
    print("day|kind|logs|moving_min|freeze episodes|per moving min|long(>=2 rows)|FAULT_BAD_READ events|per moving min")
    for (d,k),b in byday.items():
        mm=b[1]/60
        print("%s|%s|%d|%.1f|%d|%.2f|%d|%d|%.2f"%(d,k,b[2],mm,b[0],b[0]/mm if mm>0.2 else float('nan'),b[4],b[3],b[3]/mm if mm>0.2 else float('nan')))
