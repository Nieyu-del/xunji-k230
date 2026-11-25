# -*- coding: utf-8 -*-
"""找灰区样本：shape_out 声称四轮都 >= WD，为何还有 |v|<22？"""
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

BASE = open("main_reverse.py", encoding="utf-8").read().rstrip()
BASE = BASE[: -len("main()")]


def load(fm):
    s = BASE.replace("FWD_MIN = 30 ", "FWD_MIN = {} ".format(fm))
    G = {"__name__": "t"}
    exec(compile(s, "t", "exec"), G)
    return G


def wheels(mx, mt, fwd):
    return (fwd + mx + mt, fwd - mx - mt, fwd - mx + mt, fwd + mx - mt)


for fm in (30, 50):
    G = load(fm)
    CTL, WD = G["control"], G["WHEEL_DEAD"]
    cases = []
    n = 0
    for trans in range(-160, 161, 8):
        for spin in range(-160, 161, 4):
            mx, mt, fwd = CTL(float(trans), float(spin))
            w = wheels(mx, mt, fwd)
            n += 1
            bad = [v for v in w if abs(v) < WD - 1e-6]
            if bad:
                cases.append((trans, spin, mx, mt, fwd, w, min(abs(v) for v in w)))
    cases.sort(key=lambda c: c[6])
    print("FWD_MIN={}  灰区帧 {} / {} = {:.1f}%".format(fm, len(cases), n, 100.0 * len(cases) / n))
    for c in cases[:4]:
        print("   trans={:+4d} spin={:+5d} -> mx={:+6.1f} mt={:+6.1f} fwd={:5.1f} 四轮={} 最小|v|={:.1f}".format(
            c[0], c[1], c[2], c[3], c[4], tuple(round(v, 1) for v in c[5]), c[6]))
    print()
