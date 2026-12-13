import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sim import *
PS=imu_logs()
def grp(P):
    s=session(P)
    if P["isauto"]: return "auto"
    if "clean" in s: return "T clean"
    if "BAD" in s: return "T bad"
    return "T 12-12 noon"
mins=collections.Counter()
for P in PS: mins[grp(P)]+=max(0,P["tend"]-P["trun"])/60
print("exposure min:",dict((k,round(v,1)) for k,v in mins.items()))
big=[(P,s) for P in PS for s in series(P)["steps"] if abs(s[2])>=5]
def run(det,T,timing,anchor,show=False,Tb=3.0,**kw):
    caught8=caught5=0; false=collections.Counter(); small=collections.Counter(); nad=0; worse=[]; delays=[]; falselist=[]; pend=0
    for P in PS:
        R=simulate(P,det,T,timing,anchor,Tb,**kw)
        g=grp(P)
        for d in R["dets"]:
            sz,txt=classify(P,d)
            if abs(sz)<3: false[g]+=1; falselist.append((P["name"],g,d["t"],txt))
            elif abs(sz)<5: small[g]+=1
        for (ta,tb,dd,ts) in series(P)["steps"]:
            if abs(dd)>=5:
                hit=[d for d in R["dets"] if ta-0.3<=d["t"]<=tb+1.5]
                if hit:
                    caught5+=1; caught8+= abs(dd)>=8
                    ad=[a for a in R["adopts"] if a["tdet"]==hit[0]["t"]]
                    if ad: delays.append(ad[0]["t"]-ts)
        nad+=len(R["adopts"]); pend+= R["pending"] is not None
        for a in R["adopts"]:
            if a.get("worse"): worse.append((P["name"],a["t"],a["dc"],a["before"],a["after"]))
    n8=sum(1 for P,s in big if abs(s[2])>=8)
    fh=lambda g: "%d (%.0f/h)"%(false[g],false[g]/mins[g]*60) if mins[g] else "-"
    dl=sorted(delays)
    print("%-10s T=%d %-6s %-5s | caught %d/%d (>=8) %d/%d (>=5) | small real 3-5: %d | false: clean T %s, autos %s, bad T %s, noon T %s | adoptions %d, worse %d, left pending %d | delay med %.1f max %.1f s"%(
        "+".join(sorted(det)),T,timing,anchor,caught8,n8,caught5,len(big),sum(small.values()),fh("T clean"),fh("auto"),fh("T bad"),fh("T 12-12 noon"),nad,len(worse),pend,dl[len(dl)//2] if dl else float('nan'),dl[-1] if dl else float('nan')))
    if show:
        for x in falselist: print("     FALSE %s [%s] t=%.1f %s"%x)
        for x in worse: print("     WORSE %s t=%.1f change %+.1f: error %+.1f -> %+.1f"%x)
if __name__=="__main__":
    show=len(sys.argv)>1
    print("== 1. detection only (timing quiet, sliding anchor)")
    for det in (("win",),("frz",),("win","frz"),("qq",),("qq","frz")):
        for T in (3,5,8):
            run(set(det),T,"quiet","slide",show)
