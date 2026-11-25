# -*- coding: utf-8 -*-
"""定位弯道里的 fwd 跳变：mx 的漂移触发边界 vs fwd 的可行区边界。"""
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


def load(drift_on):
    s = BASE.replace("DRIFT_ON = True ", "DRIFT_ON = {} ".format(drift_on))
    assert "DRIFT_ON = {} ".format(drift_on) in s
    G = {"__name__": "t"}
    exec(compile(s, "t", "exec"), G)
    return G


def wheels(mx, mt, fwd):
    return (fwd + mx + mt, fwd - mx - mt, fwd - mx + mt, fwd + mx - mt)


for drift_on in (True, False):
    G = load(drift_on)
    CTL = G["control"]
    print("=" * 74)
    print("DRIFT_ON = {}".format(drift_on))
    print("  {:>5} {:>5} {:>6} {:>6} {:>6} {:>6} {:>7}  四轮".format(
        "spin", "trans", "mx", "mt", "fwd", "Δfwd", "R/b"))
    prev = None
    jumps = []
    for spin in range(20, 121, 2):
        trans = 30.0
        mx, mt, fwd = CTL(trans, float(spin))
        w = wheels(mx, mt, fwd)
        r = fwd / abs(mt) if abs(mt) > 1 else 0.0
        d = 0.0 if prev is None else fwd - prev
        mark = ""
        if prev is not None and abs(d) > 8:
            mark = "  <<< 跳变"
            jumps.append((spin, d))
        if spin % 10 == 0 or abs(d) > 8:
            print("  {:>5} {:>5.0f} {:>6.1f} {:>6.1f} {:>6.1f} {:>+6.1f} {:>7.2f}  {}".format(
                spin, trans, mx, mt, fwd, d, r,
                tuple(round(v) for v in w)))
        prev = fwd
    print("  跳变点：{}".format(jumps if jumps else "无"))
    print()
