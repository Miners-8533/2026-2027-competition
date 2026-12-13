import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from run2 import *
print("== hub vs Pinpoint on clean TeleOps with the fitted turn axis: max |divergence| at slow reads, per log")
for P in PS:
    if P["isauto"] or "clean" not in session(P): continue
    R=simulate(P,set(),5,"quiet","slide"); m,f=stats(R["Eraw"],series(P))
    print("   %s %.0f s max %.1f deg"%(P["name"],P["tend"]-P["trun"],m))
print("== anchor and timing variants")
for det,T,timing,anchor in (
    (("qq",),5,"quiet","slide"),(("qq",),5,"quiet","hybrid"),(("qq",),5,"quiet","fixed"),
    (("qq",),3,"quiet","hybrid"),(("qq",),3,"quiet","fixed"),(("qq",),4,"quiet","fixed"),(("qq",),8,"quiet","fixed"),(("qq",),8,"quiet","hybrid"),
    (("win",),5,"imm","slide"),(("win",),8,"imm","slide"),(("win",),8,"imm","fixed"),(("win",),8,"quiet","fixed"),(("win","frz"),8,"quiet","fixed"),
    (("win","qq"),8,"quiet","fixed"),
    (("qq",),5,"launch","fixed"),(("qq",),5,"launch","hybrid"),(("win",),8,"launch","fixed")):
    run(set(det),T,timing,anchor,len(sys.argv)>1)
