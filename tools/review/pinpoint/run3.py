import sys, os; sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from run2 import *
import run2
for det,T in ((("qq",),5),(("qq",),3),(("win",),8),(("frz",),3)):
    print("=====",det,T)
    run(set(det),T,"quiet","slide",True)
    for P in PS:
        R=simulate(P,set(det),T,"quiet","slide")
        if det==("qq",) and T==5:
            for a in R["adopts"]:
                print("   ADOPT %s det %.1f adopt %.1f change %+.1f | hub-truth error %+.1f -> %+.1f %s"%(P["name"],a["tdet"],a["t"],a["dc"],a.get("before",float('nan')),a.get("after",float('nan')),"WORSE" if a.get("worse") else ""))
