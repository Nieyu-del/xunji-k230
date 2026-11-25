# -*- coding: utf-8 -*-
"""扫 FWD_MIN：目标是把「大跳」压下去，同时不牺牲 R。"""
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
EPS = 1e-6


def load(fm):
    s = BASE.replace("FWD_MIN = 50 ", "FWD_MIN = {} ".format(fm))
    G = {"__name__": "t"}
    exec(compile(s, "t", "exec"), G)
    return G


def stat(G):
    CTL = G["control"]
    WD = G["WHEEL_DEAD"]
    big = small = 0
    sum_big = 0.0
    keep = raw = 0.0
    rsum = rn = 0
    bad = 0
    n = 0
    for trans in range(-160, 161, 4):
        prev = None
        for spin in range(-160, 161, 1):
            mx, mt, f = CTL(float(trans), float(spin))
            w = (f + mx + mt, f - mx - mt, f - mx + mt, f + mx - mt)
            n += 1
            if min(abs(v) for v in w) < WD - EPS:
                bad += 1
            keep += abs(mt)
            raw += abs(spin * 0.8)
            if abs(mt) > 2:
                rsum += f / abs(mt)
                rn += 1
            if prev is not None:
                d = abs(f - prev)
                if d > 20:
                    big += 1
                    sum_big += d
                elif d > 8:
                    small += 1
            prev = f
    return big, small, sum_big, 100.0 * keep / raw, rsum / rn if rn else 0, 100.0 * bad / n


print("  {:>8} {:>9} {:>9} {:>10} {:>8} {:>7} {:>7}".format(
    "FWD_MIN", "大跳>20", "总幅度", "小跳8-20", "mt保留", "均R", "死区"))
print("  " + "-" * 66)
A = load("_noop_") if False else None
for fm in (35, 40, 45, 50, 55, 60, 65, 70):
    try:
        G = load(fm)
    except Exception as e:
        print("  {} 失败 {}".format(fm, e))
        continue
    b, s, sb, k, r, d = stat(G)
    print("  {:>8} {:>9} {:>9.0f} {:>10} {:>7.1f}% {:>7.2f} {:>6.1f}%".format(
        fm, b, sb, s, k, r, d))

print()
print("  对照：")
for tag, p in (("中午零反转", "_noon_ref.py"), ("混合版", "main_hybrid.py")):
    s = open(p, encoding="utf-8").read().rstrip()
    if s.endswith("main()"):
        s = s[: -len("main()")]
    G = {"__name__": "t"}
    exec(compile(s, p, "exec"), G)
    b, sm, sb, k, r, d = stat(G)
    print("  {:<10} {:>9} {:>9.0f} {:>10} {:>7.1f}% {:>7.2f} {:>6.1f}%".format(
        tag, b, sb, sm, k, r, d))
