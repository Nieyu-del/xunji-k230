# -*- coding: utf-8 -*-
"""B 区入口对应的 spin 随 FWD_MIN 怎么漂（trans=40）。"""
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
assert "FWD_MIN = 50 " in BASE


def load(fm):
    s = BASE.replace("FWD_MIN = 50 ", "FWD_MIN = {} ".format(fm))
    G = {"__name__": "t"}
    exec(compile(s, "t", "exec"), G)
    return G


print("  {:>7} {:>8} {:>10} {:>10} {:>10}".format(
    "FWD_MIN", "B区门槛s", "入口spin", "入口fwd", "入口R/b"))
print("  " + "-" * 50)
for fm in (30, 38, 40, 45, 50):
    G = load(fm)
    CTL = G["control"]
    WD, FMIN, WMAX = G["WHEEL_DEAD"], G["FWD_MIN"], G["WHEEL_MAX"]
    entry = None
    for spin in range(0, 161):
        mx, mt, f = CTL(40.0, float(spin))
        s = abs(mx) + abs(mt)
        d = abs(abs(mx) - abs(mt))
        b_lo = max(FMIN, d + WD)
        b_hi = min(s - WD, WMAX - s)
        if b_lo <= b_hi and s > 1:
            entry = (spin, f, f / abs(mt) if abs(mt) > 1 else 0, s)
            break
    if entry:
        print("  {:>7} {:>8.0f} {:>10} {:>10.1f} {:>10.2f}".format(
            fm, FMIN + WD, entry[0], entry[1], entry[2]))
    else:
        print("  {:>7} {:>8.0f} {:>10} {:>10} {:>10}".format(fm, FMIN + WD, "无", "-", "-"))
