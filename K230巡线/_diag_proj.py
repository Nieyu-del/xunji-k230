# -*- coding: utf-8 -*-
"""验证修法：把第 4 步的 fwd 投影到 A∪B 两个可行区间，且 FWD_MIN 降到 30。
   关键断言：直道 fwd 必须还是 115（不能把提速改回去）。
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
assert SRC.endswith("main()")
SRC = SRC[: -len("main()")]

OLD4 = '''    lo_b = d_est + WHEEL_DEAD               # B 区下界：中间轮不落死区
    hi_b = s_est - WHEEL_DEAD               # B 区上界：最慢轮明确反转
    if lo_b <= hi_b:
        fwd = max(lo_b, min(hi_b, fwd))     # 有反转区就用它，R 最小
    else:
        fwd = max(fwd, s_est + WHEEL_DEAD)  # 没有就退回全正转区
    fwd = max(FWD_MIN, min(WHEEL_MAX - WHEEL_DEAD, fwd))'''
assert OLD4 in SRC

# 修法：A 区 [s+25, 150-s]，B 区 [max(FWD_MIN,d+25), s-25]；取离期望 fwd 最近的可行解
NEW4 = '''    a_lo = s_est + WHEEL_DEAD
    a_hi = min(WHEEL_MAX - s_est, WHEEL_MAX - WHEEL_DEAD)
    b_lo = max(FWD_MIN, d_est + WHEEL_DEAD)
    b_hi = s_est - WHEEL_DEAD
    if b_lo <= b_hi:
        fwd = max(b_lo, min(b_hi, fwd))          # B 区优先：R 最小
    else:
        fwd = max(a_lo, min(a_hi, fwd))          # 退回 A 区，但守住上界
    fwd = max(FWD_MIN, fwd)'''

EPS = 0.5
BANDS = [(0, 40), (40, 60), (60, 80), (80, 100), (100, 165)]


def build(src):
    G = {"__name__": "t"}
    exec(compile(src, "main_reverse.py", "exec"), G)
    REAL = G["shape_out"]
    MX, CM = G["MX_MAX"], G["CMD_MAX"]
    WN, WX, WD = G["WHEEL_MIN"], G["WHEEL_MAX"], G["WHEEL_DEAD"]
    REC = {}

    def spy(mx, mt, fwd):
        real = REAL(mx, mt, fwd)
        REC["last"] = (mx, mt, fwd, real)
        return real

    G["shape_out"] = spy
    return G, REC


def wheels(mx, fwd, mt):
    return (fwd + mx + mt, fwd - mx - mt, fwd - mx + mt, fwd + mx - mt)


def kin(w):
    LF, RF, LR, RR = w
    return ((LF - RF - LR + RR) / 4.0, (LF + RF + LR + RR) / 4.0, (LF - RF + LR - RR) / 4.0)


def scan(G, REC, tag):
    CTL = G["control"]
    st = {b: dict(n=0, cut=0, loss=0.0, dead=0, fsum=0.0, rsum=0.0) for b in BANDS}
    for trans in range(-160, 161, 4):
        for spin in range(-160, 161, 4):
            CTL(float(trans), float(spin))
            mxr, mtr, fwd, (xo, to) = REC["last"]
            mxc = max(-G["MX_MAX"], min(G["MX_MAX"], mxr))
            mtc = max(-G["CMD_MAX"], min(G["CMD_MAX"], mtr))
            w = wheels(xo, fwd, to)
            dead = any(abs(v) < G["WHEEL_DEAD"] - EPS for v in w)
            key = None
            for b in BANDS:
                if b[0] <= abs(spin) < b[1]:
                    key = b
                    break
            s = st[key]
            s["n"] += 1
            s["fsum"] += fwd
            if abs(to) > 2.0:
                s["rsum"] += fwd / abs(to)
            if abs(mtc) > 1e-6 and abs(to) < abs(mtc) - 1e-6:
                s["cut"] += 1
                s["loss"] += 1.0 - abs(to) / abs(mtc)
            if dead:
                s["dead"] += 1
    print()
    print("【{}】".format(tag))
    print("  {:<9} {:>5} {:>7} {:>7} {:>8} {:>9} {:>8}".format(
        "|spin|", "帧数", "均fwd", "均R/b", "砍mt", "均损失", "落死区"))
    print("  " + "-" * 60)
    for b in BANDS:
        s = st[b]
        if not s["n"]:
            continue
        print("  {:<9} {:>5} {:>7.1f} {:>7.2f} {:>7.1f}% {:>8.1f}% {:>7.1f}%".format(
            "{}-{}".format(b[0], b[1] - 1), s["n"], s["fsum"] / s["n"],
            s["rsum"] / s["n"] if s["n"] else 0,
            100.0 * s["cut"] / s["n"], 100.0 * s["loss"] / s["cut"] if s["cut"] else 0.0,
            100.0 * s["dead"] / s["n"]))


G0, R0 = build(SRC)
scan(G0, R0, "现状")

# 断言直道速度（现状与修法都应 = 115）
G0["control"](0.0, 0.0)
print("\n  直道 fwd（trans=0 spin=0）: 现状 = {:.1f}".format(R0["last"][2]))
assert abs(R0["last"][2] - 115) < 0.6, "现状直道不是 115，说明我对代码的理解错了"

FIX = SRC.replace(OLD4, NEW4)
FIX30 = FIX.replace("FWD_MIN = 40 ", "FWD_MIN = 30 ")
assert "FWD_MIN = 30 " in FIX30

G1, R1 = build(FIX)
scan(G1, R1, "只改投影（FWD_MIN 仍 40）")
G1["control"](0.0, 0.0)
print("\n  直道 fwd: 只改投影 = {:.1f}  {}".format(R1["last"][2], "OK" if abs(R1["last"][2] - 115) < 0.6 else "<<< 破坏提速"))
assert abs(R1["last"][2] - 115) < 0.6, "修法把直道速度改坏了"

G2, R2 = build(FIX30)
scan(G2, R2, "改投影 + FWD_MIN 40->30")
G2["control"](0.0, 0.0)
print("\n  直道 fwd: 改投影+FWD_MIN30 = {:.1f}  {}".format(R2["last"][2], "OK" if abs(R2["last"][2] - 115) < 0.6 else "<<< 破坏提速"))
assert abs(R2["last"][2] - 115) < 0.6

# 急弯半径对比（spin=40/56/75, trans=60 给足 mx）
print()
print("  急弯半径 R/b 对比（trans=60px 让 mx 接近满）")
print("  {:<10} {:>10} {:>10} {:>10}".format("spin", "现状", "改投影", "改投影+FWD30"))
print("  " + "-" * 44)
for sp in (30, 40, 56, 75, 90):
    row = []
    for G_, R_ in ((G0, R0), (G1, R1), (G2, R2)):
        G_["control"](60.0, float(sp))
        mxr, mtr, fwd, (xo, to) = R_["last"]
        row.append("{:.2f}".format(fwd / abs(to)) if abs(to) > 2 else "--")
    print("  {:<10} {:>10} {:>10} {:>10}".format(sp, *row))
