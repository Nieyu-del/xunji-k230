# -*- coding: utf-8 -*-
"""FWD_MIN=40 时为什么入口是 48 而不是公式的 40：逐点打 s/d/b_lo/b_hi。"""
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
SRC = BASE.replace("FWD_MIN = 50 ", "FWD_MIN = 40 ")
G = {"__name__": "t"}
exec(compile(SRC, "t", "exec"), G)
SHAPE, CTL = G["shape_out"], G["control"]
WD, FMIN, WMAX = G["WHEEL_DEAD"], G["FWD_MIN"], G["WHEEL_MAX"]
MXM, CMDM = G["MX_MAX"], G["CMD_MAX"]
SEEN = []

def spy(mx, mt, fwd):
    SEEN.append((mx, mt, fwd))
    return SHAPE(mx, mt, fwd)

print("  {:>5} {:>7} {:>7} {:>7} {:>7} {:>7} {:>7}  {}".format(
    "spin", "raw_mx", "raw_mt", "s_est", "d_est", "b_lo", "b_hi", "判定"))
for spin in range(34, 51, 2):
    SEEN.clear()
    G["shape_out"] = spy
    CTL(40.0, float(spin))
    G["shape_out"] = SHAPE
    mx, mt, _ = SEEN[0]
    mxc = max(-MXM, min(MXM, mx))
    mtc = max(-CMDM, min(CMDM, mt))
    s = abs(mxc) + abs(mtc)
    d = abs(abs(mxc) - abs(mtc))
    b_lo = max(FMIN, d + WD)
    b_hi = min(s - WD, WMAX - s)
    print("  {:>5} {:>7.1f} {:>7.1f} {:>7.1f} {:>7.1f} {:>7.1f} {:>7.1f}  {}".format(
        spin, mx, mt, s, d, b_lo, b_hi,
        "B区" if b_lo <= b_hi else "空"))
