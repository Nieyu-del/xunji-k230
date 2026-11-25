# -*- coding: utf-8 -*-
"""扫 FWD_MIN：对跳变、R、灰区、直道速度的影响。"""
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
OLDFM = "FWD_MIN = 30 "
assert OLDFM in BASE


def load(fm):
    s = BASE.replace(OLDFM, "FWD_MIN = {} ".format(fm))
    assert "FWD_MIN = {} ".format(fm) in s
    G = {"__name__": "t"}
    exec(compile(s, "t", "exec"), G)
    return G


def wheels(mx, mt, fwd):
    return (fwd + mx + mt, fwd - mx - mt, fwd - mx + mt, fwd + mx - mt)


print("  {:>7} {:>7} {:>9} {:>8} {:>8} {:>8} {:>7}".format(
    "FWD_MIN", "直道fwd", "跳变次数", "最大跳", "R@40", "R@60", "灰区%"))
print("  " + "-" * 62)
for fm in (30, 38, 45, 50, 55, 60, 65, 70):
    G = load(fm)
    CTL = G["control"]
    nj = 0
    mx_j = 0.0
    for trans in range(-160, 161, 4):
        prev = None
        for spin in range(-160, 161, 1):
            _, _, fwd = CTL(float(trans), float(spin))
            if prev is not None:
                d = fwd - prev
                if abs(d) > 8:
                    nj += 1
                    mx_j = max(mx_j, abs(d))
            prev = fwd
    grey = tot = 0
    rr = {}
    for trans in range(-160, 161, 8):
        for spin in range(-160, 161, 4):
            mx, mt, fwd = CTL(float(trans), float(spin))
            w = wheels(mx, mt, fwd)
            tot += 1
            if any(abs(v) < 22 for v in w):
                grey += 1
    for sp in (40, 60):
        mx, mt, fwd = CTL(30.0, float(sp))
        rr[sp] = fwd / abs(mt) if abs(mt) > 1 else 0
    d0 = CTL(0.0, 0.0)[2]
    print("  {:>7} {:>7.0f} {:>9} {:>8.0f} {:>8.2f} {:>8.2f} {:>6.1f}%".format(
        fm, d0, nj, mx_j, rr[40], rr[60], 100.0 * grey / tot))
