import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from run2 import *
from salvos2 import salvo_list
print("== tilt gate removed: detection summary again")
run({"qq"},5,"quiet","hybrid"); run({"qq"},5,"quiet2","hybrid"); run({"qq"},5,"quiet2","fixed"); run({"win"},8,"quiet","hybrid"); run({"win"},5,"quiet","hybrid")
print("\n== per step >=5 deg: what follows it (TeleOp)")
print("log | step | at | lock on at the step? | flagged while moving (2 reads, 8 deg) after | first slow moment (<15 in/s, <60 deg/s) after | first quiet read after | next salvo after | salvo before the quiet read? | moved step->quiet (net in) | position error left by a heading-only fix then")
rows=[]
for P in PS:
    if P["isauto"]: continue
    S=series(P); tt=P["tt"]; L=P["L"]; t=L.col("t"); x=L.col("x"); y=L.col("y")
    ev=L.events
    Rw=simulate(P,{"win"},8,"quiet","hybrid")
    sal=[s[3] for s in salvo_list(P)]
    for (ta,tb,d,ts) in S["steps"]:
        if abs(d)<5: continue
        lock=False
        for te,e in ev:
            if te>ts: break
            if e.startswith("TARGET LOCK on"): lock=True
            if e.startswith("TARGET LOCK off") or e.startswith("TARGET LOCK released"): lock=False
        fl=next((dd["t"] for dd in Rw["dets"] if ta-0.3<=dd["t"]<=tb+1.5),None)
        slow=next((tt[k] for k in S["K"] if tt[k]>ts and P["sp"][k]<15 and abs(P["wp"][k])<60 and abs(P["wi"][k])<60),None)
        q=next((tt[k] for k in S["K"] if tt[k]>ts and S["quiet"][k]),None)
        ns=next((s for s in sal if s>ts-0.2),None)
        i0=max(i for i in range(len(t)) if t[i]<=ts-0.1); i1=max(i for i in range(len(t)) if t[i]<=q) if q else i0
        mv=math.hypot(x[i1]-x[i0],y[i1]-y[i0]); pe=2*math.sin(math.radians(abs(d))/2)*mv
        f=lambda v: "%.1f s"%(v-ts) if v is not None else "none"
        rows.append((q-ts if q else None, slow-ts if slow else None, ns-ts if ns else None, fl-ts if fl else None))
        print("  %s | %+.1f | %.1f | %s | %s | %s | %s | %s | %s | %.0f | %.1f in"%(P["name"],d,ts,"yes" if lock else "no",f(fl),f(slow),f(q),f(ns),"YES" if (ns and q and ns<q) else "no",mv,pe))
qs=sorted(r[0] for r in rows if r[0] is not None); sl=sorted(r[1] for r in rows if r[1] is not None); nsv=sorted(r[2] for r in rows if r[2] is not None)
print("quiet read after the step: within 1 s %d, within 3 s %d of %d (median %.1f, max %.1f s)"%(sum(1 for v in qs if v<=1),sum(1 for v in qs if v<=3),len(rows),st.median(qs),qs[-1]))
print("slow moment after the step: within 1 s %d, within 3 s %d of %d (median %.1f, max %.1f s)"%(sum(1 for v in sl if v<=1),sum(1 for v in sl if v<=3),len(rows),st.median(sl),sl[-1]))
print("next salvo after the step: within 1 s %d, within 3 s %d, of %d with a later salvo (median %.1f, max %.1f s)"%(sum(1 for v in nsv if v<=1),sum(1 for v in nsv if v<=3),len(nsv),st.median(nsv),nsv[-1]))
print("\n== from any moment of a TeleOp run: wait for the next quiet read / slow moment / salvo (all TeleOps with hub data)")
wq=[];ws=[];wl=[]
for P in PS:
    if P["isauto"] or P["tend"]-P["trun"]<60: continue
    S=series(P); tt=P["tt"]; K=S["K"]
    qt=[tt[k] for k in K if S["quiet"][k]]; stt=[tt[k] for k in K if P["sp"][k]<15 and abs(P["wp"][k])<60]; sal=[s[3] for s in salvo_list(P)]
    import bisect
    for k in K:
        t0=tt[k]
        i=bisect.bisect_left(qt,t0); wq.append(qt[i]-t0 if i<len(qt) else 99)
        i=bisect.bisect_left(stt,t0); ws.append(stt[i]-t0 if i<len(stt) else 99)
        i=bisect.bisect_left(sal,t0); wl.append(sal[i]-t0 if i<len(sal) else 99)
for name,v in (("quiet read (turn under 15 deg/s on both gyros)",wq),("slow moment (<15 in/s and <60 deg/s)",ws),("salvo start",wl)):
    v=sorted(v); print("  %s: within 1 s %.0f%%, within 3 s %.0f%%, median %.1f s, p90 %.1f s"%(name,100*sum(1 for a in v if a<=1)/len(v),100*sum(1 for a in v if a<=3)/len(v),st.median(v),v[int(.9*len(v))]))
