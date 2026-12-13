import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import math, re, statistics as st, collections
from simlib import *
WQ=15.0; VQ=1e9; TQ=1e9; WIN=1.0; FRZ_HOLD=3.0; ANCHOR_AGE=0.7
def series(P):
    """reads inside the run, pose-write windows removed; segments start after each pose write"""
    if "S" in P: return P["S"]
    tt=P["tt"]; n=len(tt)
    D=[P["pp"][k]-P["imu"][k]+TAU*P["wp"][k] for k in range(n)]
    wt=[te for te,e in P["writes"]]
    seg=[]; cur=0; ok=[]
    for k in range(n):
        t=tt[k]
        if t<P["trun"] or t>P["tend"]-0.3: ok.append(False); seg.append(-1); continue
        if any(te-0.15<=t<=te+0.45 for te in wt): ok.append(False); seg.append(-1); continue
        ok.append(True); seg.append(sum(1 for te in wt if te+0.45<t))
    K=[k for k in range(n) if ok[k]]
    quiet={k:(abs(P["wp"][k])<WQ and abs(P["wi"][k])<WQ and P["sp"][k]<VQ and P["tilt"][k]<TQ) for k in K}
    metric={k:(abs(P["wp"][k])<30 and abs(P["wi"][k])<30) for k in K}
    # raw steps between consecutive very quiet reads
    vq=[k for k in K if abs(P["wp"][k])<8 and abs(P["wi"][k])<8]
    steps=[]
    for a,b in zip(vq,vq[1:]):
        if seg[a]!=seg[b] or tt[b]-tt[a]>8: continue
        d=D[b]-D[a]
        if abs(d)>=1.5:
            ks=[k for k in K if a<k<=b]; prev=a; best=(0,tt[b])
            for k in ks:
                j=abs(D[k]-D[prev])
                if j>best[0]: best=(j,tt[k])
                prev=k
            steps.append((tt[a],tt[b],d,best[1]))
    P["S"]=dict(D=D,K=K,seg=seg,quiet=quiet,metric=metric,steps=steps)
    return P["S"]
def snaps(P):
    out=[]
    for te,e in P["writes"]:
        m=re.search(r"heading -?\d+ \(was (-?[\d.]+), ([+-][\d.]+)\)",e)
        if m and P["trun"]<=te<=P["tend"]: out.append((te,float(m.group(2)),e.split(":")[0]))
    return out
def simulate(P,det,T,timing,anchor,Tb=3.0,T2=8.0,confirm=False,gate=None,Tg=5.0,Tw=None):
    """det: set of 'win','qq','frz'; timing 'imm','quiet','launch'; anchor 'slide','fixed'"""
    S=series(P); tt=P["tt"]; D=S["D"]; K=S["K"]; seg=S["seg"]; quiet=S["quiet"]
    c=0.0; A=None; B=None; cand=[]; buf=[]; pending=None; curseg=None
    E={}; Eraw={}; dets=[]; adopts=[]; csnap=[]; cancels=[]; gates=[]
    fz=[e for e in P["freezes"]]
    snp=snaps(P); si=0
    lau=P["launches"]
    gl=[te for te,e in P["L"].events if e.startswith("SALVO started")]
    for n_,k in enumerate(K):
        t=tt[k]
        while si<len(snp) and snp[si][0]<t:
            csnap.append((snp[si][0],snp[si][1],c,snp[si][2])); si+=1
        if seg[k]!=curseg:
            curseg=seg[k]; c=0.0; A=D[k]; B=D[k]; cand=[]; buf=[]; pending=None
        Ds=D[k]+c
        q1=quiet[k]; Dq=Ds
        if confirm:
            q1=quiet[k] and bool(buf) and buf[-1][2] and t-buf[-1][0]<=0.45 and abs(buf[-1][1]-Ds)<=2.0
            if q1: Dq=0.5*(Ds+buf[-1][1])
        # anchor update (sliding): the newest quiet value that is at least ANCHOR_AGE old
        if anchor in ("slide","hybrid") and pending is None:
            while cand and cand[0][0]<=t-ANCHOR_AGE:
                A=cand.pop(0)[1]
        trig=None
        if gate and quiet[k] and buf and t-buf[-1][0]<=0.45 and abs(buf[-1][1]-Ds)<=2.0 and any(tl-0.05<=t<tl+0.45 for tl in gl):
            Dg=0.5*(Ds+buf[-1][1])
            dev=Dg-(B if gate=="total" else A)
            if gate=="both" and abs(dev)<Tg and abs(Dg-B)>=T2: dev=Dg-B; Tg_=T2
            else: Tg_=Tg
            if abs(dev)>=Tg_:
                tgt=B if (gate in ("total","both") or anchor=="hybrid") else A
                dc=-(Dg-tgt); c+=dc
                adopts.append(dict(t=t,tdet=t,by="gate",dc=dc,k=k,n=n_))
                pending=None; buf=[]; cand=[]; Ds=D[k]+c; A=tgt if anchor!="fixed" else A
                gates.append((t,dev))
        if pending is None:
            if "win" in det and len(buf)>=2:
                p1=buf[-1]
                for (tj,dj,_q) in buf[:-1]:
                    if 0.3<=t-tj<=WIN+0.25:
                        a1=Ds-dj; a0=p1[1]-dj
                        TW=Tw if Tw else T
                        if (a1>=TW and a0>=TW) or (a1<=-TW and a0<=-TW): trig="win"; break
            if trig is None and "qq" in det and q1 and abs(Dq-A)>=T:
                # confirm: the previous read also off by T/2 the same way or also quiet
                trig="qq"
            if trig is None and "qqf" in det and q1 and abs(Dq-B)>=T2: trig="qqf"
            if trig is None and "frz" in det and buf:
                if any(0<=t-f1<=FRZ_HOLD for (f0,f1) in fz):
                    a1=Ds-A; a0=buf[-1][1]-A
                    if (a1>=Tb and a0>=Tb) or (a1<=-Tb and a0<=-Tb): trig="frz"
            if trig:
                pending=dict(t=t,by=trig,dev=Ds-A,k=k,ds=Ds)
                cand=[x for x in cand if x[0]<=t-ANCHOR_AGE-0.5]
                if anchor in ("slide","hybrid") and cand: A=cand[-1][1]; cand=[]
                dets.append(pending)
        if pending is not None:
            go=False
            if timing=="imm": go=True
            elif timing=="mixed": go=(pending["by"]=="win") or quiet[k]
            elif timing=="quiet": go=q1
            elif timing=="quiet2":
                if quiet[k] and k!=pending["k"]:
                    ref=B if anchor=="hybrid" else A
                    if abs(Ds-pending["ds"])<=2.0: go=True; Dq=0.5*(Ds+pending["ds"])
                    elif abs(Ds-A)<T*0.6 and abs(Ds-ref)<max(T,T2 if "qqf" in det else T)*0.6:
                        pending=None; cancels.append(t)
                    else: pending["ds"]=Ds; pending["k"]=k
                    if pending is None:
                        buf.append((t,Ds,quiet[k])); E[k]=Ds-B; Eraw[k]=D[k]-B
                        if anchor in ("slide","hybrid"): cand.append((t,Ds))
                        continue
            elif timing=="launch":
                tl=next((x for x in lau if x>=pending["t"]-0.2),None)
                go=(tl is not None and t>=tl and q1)
            if go:
                dc=-((Dq if timing not in ("imm","mixed") else Ds)-(B if anchor=="hybrid" else A)); c+=dc
                if anchor=="hybrid": A=B
                adopts.append(dict(t=t,tdet=pending["t"],by=pending["by"],dc=dc,k=k,n=n_))
                pending=None; buf=[]; cand=[]; Ds=D[k]+c
        if pending is None and quiet[k] and anchor in ("slide","hybrid"): cand.append((t,Ds))
        buf.append((t,Ds,quiet[k])); buf=[x for x in buf if t-x[0]<=WIN+0.3]
        E[k]=Ds-B; Eraw[k]=D[k]-B
    while si<len(snp): csnap.append((snp[si][0],snp[si][1],c,snp[si][2])); si+=1
    # worse check: at the first metric read at/after the adoption
    for a in adopts:
        km=next((k for k in K[a["n"]:] if S["metric"][k] and tt[k]<=a["t"]+5),None)
        if km is None: a["worse"]=None; continue
        after=E[km]; before=after-a["dc"]
        a["before"]=before; a["after"]=after; a["worse"]=abs(after)>abs(before)+1.0
    return dict(E=E,Eraw=Eraw,dets=dets,adopts=adopts,pending=pending,csnap=csnap,cancels=cancels,gates=gates)
def classify(P,d):
    """is a detection near a real step? returns (size, text)"""
    S=series(P); best=0.0
    for (ta,tb,dd,ts) in S["steps"]:
        if ta-0.3<=d["t"]<=tb+1.5 and abs(dd)>abs(best): best=dd
    tt=P["tt"]; ks=[k for k in S["K"] if d["t"]-1.2<=tt[k]<=d["t"]]
    mw=max([abs(P["wp"][k]) for k in ks]+[0]); mi=max([abs(P["wi"][k]) for k in ks]+[0]); mt=max([P["tilt"][k] for k in ks]+[0]); ms=max([P["sp"][k] for k in ks]+[0])
    fr=any(-0.2<=d["t"]-f1<=3 for f0,f1 in P["freezes"])
    return best,"dev %+.1f by %s | last 1.2 s: pp rate %.0f, hub rate %.0f dps, speed %.0f in/s, tilt %.1f%s"%(d["dev"],d["by"],mw,mi,ms,mt," | freeze just before" if fr else "")
def stats(E,S):
    v=[abs(E[k]) for k in S["K"] if S["metric"][k] and k in E]
    if not v: return 0.0,0.0
    return max(v), 100.0*sum(1 for x in v if x>5)/len(v)
