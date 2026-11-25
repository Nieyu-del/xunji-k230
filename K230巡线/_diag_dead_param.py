# -*- coding: utf-8 -*-
"""WHEEL_DEAD 参数扫描（基于 A 修法）：调小到底让车更好转还是更差？
   硬死区线 = 20（实测 cmd=20 → 19.6%，在死区边缘）；灰区 = [20, 25)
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
NEW4 = '''    a_lo = s_est + WHEEL_DEAD
    a_hi = min(WHEEL_MAX - s_est, WHEEL_MAX - WHEEL_DEAD)
    b_lo = max(FWD_MIN, d_est + WHEEL_DEAD)
    b_hi = s_est - WHEEL_DEAD
    if b_lo <= b_hi:
        fwd = max(b_lo, min(b_hi, fwd))          # B 区优先：R 最小
    else:
        fwd = max(a_lo, min(a_hi, fwd))          # 退回 A 区，但守住上界
    fwd = max(FWD_MIN, fwd)'''
assert OLD4 in SRC
BASE = SRC.replace(OLD4, NEW4).replace("FWD_MIN = 40 ", "FWD_MIN = 30 ")
BANDS = [(0, 40), (40, 60), (60, 80), (80, 100), (100, 165)]
HARD = 20.0
EPS = 0.5


def build(wd):
    s = BASE.replace("WHEEL_DEAD = 25 ", "WHEEL_DEAD = {} ".format(wd))
    assert "WHEEL_DEAD = {} ".format(wd) in s
    G = {"__name__": "t"}
    exec(compile(s, "main_reverse.py", "exec"), G)
    REAL, REC = G["shape_out"], {}

    def spy(mx, mt, fwd):
        out = REAL(mx, mt, fwd)
        mxp = max(-G["MX_MAX"], min(G["MX_MAX"], mx))
        mtp = max(-G["CMD_MAX"], min(G["CMD_MAX"], mt))
        REC["v"] = (mxp, mtp, fwd, out[0], out[1])
        return out

    G["shape_out"] = spy
    return G, REC


def wheels(mx, fwd, mt):
    return (fwd + mx + mt, fwd - mx - mt, fwd - mx + mt, fwd + mx - mt)


print("  基准：A 修法（B 区优先 + A 区守上界）+ FWD_MIN=30")
print("  硬死区 = |cmd| < 20（实测 cmd=20 → 19.6% 占空比，在死区边缘）")
print()
print("  {:<7} {:>9} {:>9} {:>9} {:>9} {:>9} {:>8} {:>8}".format(
    "WDEAD", "均R 0-39", "均R 40-59", "均R 60-79", "mt保留%", "落硬死区", "落灰区", "总均R"))
print("  " + "-" * 78)
rows = []
for wd in (25, 22, 20, 18, 15):
    G, REC = build(wd)
    CTL = G["control"]
    st = {b: dict(n=0, r=0.0, hard=0, grey=0) for b in BANDS}
    keep = [0.0, 0.0]      # 整形后 |mt| 和 / 整形前 |mt| 和
    for trans in range(-160, 161, 4):
        for spin in range(-160, 161, 4):
            CTL(float(trans), float(spin))
            mxp, mtp, fwd, mxo, mto = REC["v"]
            w = wheels(mxo, fwd, mto)
            key = None
            for b in BANDS:
                if b[0] <= abs(spin) < b[1]:
                    key = b
                    break
            s = st[key]
            s["n"] += 1
            if abs(mto) > 2.0:
                s["r"] += fwd / abs(mto)
            if any(abs(v) < HARD - EPS for v in w):
                s["hard"] += 1
            if any(HARD <= abs(v) < 25 - EPS for v in w):
                s["grey"] += 1
            keep[0] += abs(mto)
            keep[1] += abs(mtp)
    def av(b):
        x = st[b]
        return x["r"] / x["n"] if x["n"] else 0.0
    n = sum(st[b]["n"] for b in BANDS)
    hard = sum(st[b]["hard"] for b in BANDS)
    grey = sum(st[b]["grey"] for b in BANDS)
    tr = sum(av(b) * st[b]["n"] for b in BANDS) / n
    print("  {:<7} {:>9.2f} {:>9.2f} {:>9.2f} {:>8.1f}% {:>8.1f}% {:>8.1f}% {:>8.2f}".format(
        wd, av((0, 40)), av((40, 60)), av((60, 80)),
        100.0 * keep[0] / keep[1] if keep[1] else 0.0,
        100.0 * hard / n, 100.0 * grey / n, tr))
    rows.append((wd, tr, 100.0 * hard / n, 100.0 * grey / n))

print()
print("  单帧验证（trans=60, spin=32, mx 漂移打满, mt=25.6, s=55.6, d=4.4）:")
for wd in (25, 20):
    G, REC = build(wd)
    G["control"](60.0, 32.0)
    mxp, mtp, fwd, mxo, mto = REC["v"]
    w = wheels(mxo, fwd, mto)
    print("    WDEAD={:<3} fwd={:5.1f}  四轮={}  R/b={:.2f}".format(
        wd, fwd, "[" + " ".join("{:6.1f}".format(v) for v in w) + "]",
        fwd / abs(mto) if abs(mto) > 1e-6 else 0))
