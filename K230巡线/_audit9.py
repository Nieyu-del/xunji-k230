# -*- coding: utf-8 -*-
import sys, types
for n in ("media", "media.sensor", "media.display", "media.media"):
    sys.modules[n] = types.ModuleType(n)
mc = types.ModuleType("machine")
class U:
    UART2 = 2; EIGHTBITS = 8; PARITY_NONE = 0; STOPBITS_ONE = 1
    def __init__(self, *a, **k): pass
    def write(self, b): pass
class F:
    UART2_TXD = 1; UART2_RXD = 2
    def set_function(self, *a): pass
mc.UART = U; mc.FPIOA = F
sys.modules["machine"] = mc
src = open("main_reverse.py", encoding="utf-8").read().rstrip()
G = {"__name__": "a"}
exec(compile(src[: -len("main()")], "a", "exec"), G)
CTL = G["control"]
print("注释里 FWD_MIN 那段写「spin=60 时 0.83b -> 1.04b」，实测：")
for sp in (40, 50, 60, 61):
    for tr in (0.0, 30.0):
        mx, mt, f = CTL(tr, float(sp))
        print("  trans={:>4.0f} spin={:>3}  fwd={:6.1f} mt={:6.1f} R={:.2f}b".format(
            tr, sp, f, mt, f / abs(mt) if abs(mt) > 1 else 0))
print()
print("极弯 R（注释说 1.70b）：")
for sp in (120, 140, 160):
    mx, mt, f = CTL(30.0, float(sp))
    print("  spin={:>3}  fwd={:5.1f} mt={:6.1f} R={:.2f}b".format(sp, f, mt, f / abs(mt) if abs(mt) > 1 else 0))
