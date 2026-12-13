import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sim import *
PS=[P for P in imu_logs() if not P["isauto"]]
DES=collections.OrderedDict([
 ("raw (no change)",dict(det=set(),T=5,timing="quiet",anchor="hybrid")),
 ("Q5: quiet-moment adoption, step 5 (one read)",dict(det={"qq"},T=5,timing="quiet",anchor="hybrid")),
 ("Q5c: same, second quiet 5 Hz read confirms",dict(det={"qq"},T=5,timing="quiet2",anchor="hybrid")),
 ("G5: launch gate only, step 5",dict(det=set(),T=5,timing="quiet",anchor="hybrid",gate="step",Tg=5.0)),
 ("Q5c+G5: quiet (confirmed) + launch gate, step 5",dict(det={"qq"},T=5,timing="quiet2",anchor="hybrid",gate="step",Tg=5.0)),
 ("Q5c+G5 hub change only",dict(det={"qq"},T=5,timing="quiet2",anchor="slide",gate="step",Tg=5.0)),
 ("Q4c+G4: step 4",dict(det={"qq"},T=4,timing="quiet2",anchor="hybrid",gate="step",Tg=4.0)),
 ("Q3c+G3: step 3",dict(det={"qq"},T=3,timing="quiet2",anchor="hybrid",gate="step",Tg=3.0)),
 ("GT5: launch gate only, total 5 vs hub",dict(det=set(),T=5,timing="quiet",anchor="fixed",gate="total",Tg=5.0)),
 ("Q5c+G5+GT8: step 5 anywhere, total 8 at the gate",dict(det={"qq"},T=5,timing="quiet2",anchor="hybrid",gate="both",Tg=5.0,T2=8.0)),
 ("Q5c+G5+GT6: step 5 anywhere, total 6 at the gate",dict(det={"qq"},T=5,timing="quiet2",anchor="hybrid",gate="both",Tg=5.0,T2=6.0)),
 ("Q4c+G4+GT6: step 4 anywhere, total 6 at the gate",dict(det={"qq"},T=4,timing="quiet2",anchor="hybrid",gate="both",Tg=4.0,T2=6.0)),
 ("T5c+GT5: total 5 at quiet moments and at the gate",dict(det={"qq"},T=5,timing="quiet2",anchor="fixed",gate="total",Tg=5.0)),
])
def at2(E,P,t,off=0.0):
    S=series(P)
    for k in S["K"]:
        if k in E and t-0.05+off<=P["tt"][k]<=t+0.7+off and S["metric"][k]: return E[k]
    return None
def salvo_list(P):
    out=[]; last=None
    for te,e in P["L"].events:
        if e.startswith("LAUNCH requested"): last=(te,e)
        if e.startswith("SALVO started") and last and te-last[0]<3 and P["trun"]<=te<=P["tend"]:
            m=re.search(r"target (\w+) \([-\d., ]+\) ([\d.]+) in",last[1])
            if m: out.append((last[0],m.group(1),float(m.group(2)),te))
            last=None
    return out
if __name__=="__main__":
    print("heading error at the salvo (hub as truth). groups: clean = 12-10 + 12-11 morning; bad = 12-11 evening + 12-12 morning")
    for name,kw in DES.items():
        res={"clean":[], "bad":[]}; nad=collections.Counter(); ngate=collections.Counter(); mx=collections.Counter()
        for P in PS:
            g="clean" if "clean" in session(P) else ("bad" if "BAD" in session(P) else None)
            if not g: continue
            R=simulate(P,**kw)
            nad[g]+=len(R["adopts"]); ngate[g]+=len(R["gates"]); mx[g]=max(mx[g],len(R["adopts"]))
            for (tl,cell,dist,tsv) in salvo_list(P):
                e=at2(R["E"],P,tsv,0.5) if kw.get("gate") else at2(R["E"],P,tl)
                if e is not None: res[g].append((abs(e),abs(dist*math.sin(math.radians(e)))))
        out=[]
        for g in ("clean","bad"):
            v=sorted(a for a,b in res[g]); l=sorted(b for a,b in res[g])
            out.append("%s %d salvos: median %.1f p90 %.1f worst %.1f deg; over 3: %d, over 5: %d, over 8: %d; sideways p90 %.1f worst %.1f in; adoptions %d (gate %d, most per run %d)"%(g,len(v),st.median(v),v[int(.9*(len(v)-1))],v[-1],sum(1 for a in v if a>3),sum(1 for a in v if a>5),sum(1 for a in v if a>8),l[int(.9*(len(l)-1))],l[-1],nad[g],ngate[g],mx[g]))
        print("%-52s\n     %s\n     %s"%(name,out[0],out[1]))
