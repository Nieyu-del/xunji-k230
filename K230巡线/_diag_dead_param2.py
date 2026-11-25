# -*- coding: utf-8 -*-
"""对比 B 区取值策略：P=取上界(现状A)  Q=取下界(能多低就多低)
   扫描 WHEEL_DEAD，看均 R / mt 保留 / 风险帧。
"""
import sys, types

for n in ("media", "media.sensor", "media.display", "media.media"):
    sys.modules[n] = types.ModuleType(n)
mc = types.ModuleType("machine")


class U:
    UART2 = 2
    EIGHTBITS = 8
    PARITY_NONE = 0
    STOPBITS_ONE = 1

    def __init__(self, *a, **k):
        pass

    def write(self, b):
        pass


class F:
    UART2_TXD = 1
    UART2_RXD = 2

    def set_function(self, *a):
        pass


mc.UART = U
mc.FPIOA = F
sys.modules["machine"] = mc

SRC = open("main_reverse.py", encoding="utf-8").read().rstrip()
SRC = SRC[: -len("main()")]
OLD4 = '''    lo_b = d_est + WHEEL_DEAD               # B 区下界：中间轮不落死区
    hi_b = s_est - WHEEL_DEAD               # B 区上界：最慢轮明确反转
    if lo_b <= hi_b:
        fwd = max(lo_b, min(hi_b, fwd))     # 有反转区就用它，R 最小
    else:
        fwd = max(fwd, s_est + WHEEL_DEAD)  # 没有就退回全正转区
    fwd = max(FWD_MIN, min(WHEEL_MAX - WHEEL_DEAD, fwd))'''
assert OLD4 in SRC

P = '''    a_lo = s_est + WHEEL_DEAD
    a_hi = min(WHEEL_MAX - s_est, WHEEL_MAX - WHEEL_DEAD)
    b_lo = max(FWD_MIN, d_est + WHEEL_DEAD)
    b_hi = s_est - WHEEL_DEAD
    if b_lo <= b_hi:
        fwd = max(b_lo, min(b_hi, fwd))
    else:
        fwd = max(a_lo, min(a_hi, fwd))
    fwd = max(FWD_MIN, fwd)'''
Q = '''    a_lo = s_est + WHEEL_DEAD
    a_hi = min(WHEEL_MAX - s_est, WHEEL_MAX - WHEEL_DEAD)
    b_lo = max(FWD_MIN, d_est + WHEEL_DEAD)
    b_hi = s_est - WHEEL_DEAD
    if b_lo <= b_hi:
        fwd = b_lo
    else:
        fwd = max(a_lo, min(a_hi, fwd))
    fwd = max(FWD_MIN, fwd)'''

BANDS = [(0, 40), (40, 60), (60, 80), (80, 100), (100, 165)]
HARD, EPS = 20.0, 0.5


def run(strategy, wd):
    s = SRC.replace(OLD4, strategy).replace("FWD_MIN = 40 ", "FWD_MIN = 30 ")
    s = s.replace("WHEEL_DEAD = 25 ", "WHEEL_DEAD = {} ".format(wd))
    assert "WHEEL_DEAD = {} ".format(wd) in s
    G = {"__name__": "t"}
    exec(compile(s, "main_reverse.py", "exec"), G)
    REAL, REC = G["shape_out"], {}

    def spy(mx, mt, fwd):
        out = REAL(mx, mt, fwd)
        REC["v"] = (max(-G["MX_MAX"], min(G["MX_MAX"], mx)),
                    max(-G["CMD_MAX"], min(G["CMD_MAX"], mt)), fwd, out[0], out[1])
        return out

    G["shape_out"] = spy
    CTL = G["control"]
    st = {b: dict(n=0, r=0.0, hard=0, grey=0, f=0.0) for b in BANDS}
    keep = [0.0, 0.0]
    for trans in range(-160, 161, 4):
        for spin in range(-160, 161, 4):
            CTL(float(trans), float(spin))
            mxp, mtp, fwd, mxo, mto = REC["v"]
            w = (fwd + mxo + mto, fwd - mxo - mto, fwd - mxo + mto, fwd + mxo - mto)
            key = None
            for b in BANDS:
                if b[0] <= abs(spin) < b[1]:
                    key = b
                    break
            x = st[key]
            x["n"] += 1
            x["f"] += fwd
            if abs(mto) > 2.0:
                x["r"] += fwd / abs(mto)
            if any(abs(v) < HARD - EPS for v in w):
                x["hard"] += 1
            if any(HARD <= abs(v) < 25 - EPS for v in w):
                x["grey"] += 1
            keep[0] += abs(mto)
            keep[1] += abs(mtp)
    n = sum(st[b]["n"] for b in BANDS)
    av = lambda b: st[b]["r"] / st[b]["n"] if st[b]["n"] else 0.0
    return (av((0, 40)), av((40, 60)), av((60, 80)), av((80, 100)),
            100.0 * keep[0] / keep[1], 100.0 * sum(st[b]["hard"] for b in BANDS) / n,
            100.0 * sum(st[b]["grey"] for b in BANDS) / n,
            sum(st[b]["f"] for b in BANDS) / n)


print("  策略P = B区取上界(现状A)   策略Q = B区取下界(能多低就多低)")
print()
print("  {:<4} {:<5} {:>8} {:>8} {:>8} {:>8} {:>8} {:>8} {:>7} {:>7}".format(
    "策略", "WDEAD", "R 0-39", "R 40-59", "R 60-79", "R 80-99", "mt保留", "硬死区", "灰区", "均fwd"))
print("  " + "-" * 84)
for tag, strat in (("P", P), ("Q", Q)):
    for wd in (20, 22, 25, 28, 30):
        a, b, c, d, k, h, g, f = run(strat, wd)
        print("  {:<4} {:<5} {:>8.2f} {:>8.2f} {:>8.2f} {:>8.2f} {:>7.1f}% {:>7.1f}% {:>6.1f}% {:>7.1f}".format(
            tag, wd, a, b, c, d, k, h, g, f))
    print()
