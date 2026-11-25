# -*- coding: utf-8 -*-
"""FWD_MIN=30（桌面现状）vs 50（仓库）在常见弯档的 R 对比。"""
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


GS = {30: load(30), 50: load(50)}
print("  {:>5} {:>6} {:>7} {:>7} {:>7} {:>8} {:>8}".format(
    "spin", "mt", "s", "fwd@30", "fwd@50", "R@30", "R@50"))
print("  " + "-" * 54)
for spin in (30, 35, 40, 45, 50, 55, 60, 65, 70, 80):
    row = []
    for fm in (30, 50):
        G = GS[fm]
        mx, mt, f = G["control"](30.0, float(spin))
        # raw s（漂移后、clamp 前）
        raw_mt = spin * G["K_SPIN"]
        row.append((f, f / abs(mt) if abs(mt) > 1 else 0, G))
    mt_raw = spin * 0.8
    s_raw = 30 + mt_raw
    print("  {:>5} {:>6.1f} {:>7.1f} {:>7.1f} {:>7.1f} {:>8.2f} {:>8.2f}".format(
        spin, mt_raw, s_raw, row[0][0], row[1][0], row[0][1], row[1][1]))
print()
print("B 区门槛 s >= FWD_MIN + WHEEL_DEAD + ?")
for fm in (30, 50):
    G = GS[fm]
    wd = G["WHEEL_DEAD"]
    # b_lo <= b_hi 需要 max(FMIN, d+WD) <= min(s-WD, 150-s)
    # d=0 时最宽松：FMIN <= s-WD 且 FMIN <= 150-s
    print("  FWD_MIN={}: 需 s >= FWD_MIN+WD = {}".format(fm, fm + wd))
