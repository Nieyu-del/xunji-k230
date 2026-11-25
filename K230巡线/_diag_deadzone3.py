# -*- coding: utf-8 -*-
"""死区能不能不管 —— 决定性一版。
   容差 0.5（cmd=24.9 与 25.0 物理上没区别，别让浮点决定结论）。
   核心输出：轮子落进死区后，底盘 (x,y,z) 偏多少、转向半径 R 变成多少。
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
        mxc = max(-MX, min(MX, mx))
        mtc = max(-CM, min(CM, mt))
        cap = min(max(0.0, fwd - WN), max(0.0, WX - fwd))
        s = abs(mxc) + abs(mtc)
        k1 = 1.0
        if cap > 0 and s > cap:
            k1 = cap / s
            s = cap
        x, t = mxc * k1, mtc * k1
        d = abs(abs(x) - abs(t))
        lim = fwd - WD
        k2 = 1.0
        real = REAL(mx, mt, fwd)
        if abs(real[0] - x) < 1e-6 and abs(real[1] - t) < 1e-6:
            pass
        else:
            k2 = abs(real[1]) / abs(t) if abs(t) > 1e-9 else 1.0
        REC["last"] = (mxc, mtc, fwd, real, k1, k2)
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
    st = {b: dict(n=0, cap=0, dz=0, cut=0, loss=0.0, dead=0) for b in BANDS}
    devs = []
    rrat = []
    for trans in range(-160, 161, 4):
        for spin in range(-160, 161, 4):
            CTL(float(trans), float(spin))
            mxc, mtc, fwd, (xo, to), k1, k2 = REC["last"]
            w_exp = wheels(xo, fwd, to)
            di = [i for i, v in enumerate(w_exp) if abs(v) < G["WHEEL_DEAD"] - EPS]
            key = None
            for b in BANDS:
                if b[0] <= abs(spin) < b[1]:
                    key = b
                    break
            s = st[key]
            s["n"] += 1
            if k1 < 1 - 1e-9:
                s["cap"] += 1
            if k2 < 1 - 1e-9:
                s["dz"] += 1
            if abs(mtc) > 1e-6 and abs(to) < abs(mtc) - 1e-6:
                s["cut"] += 1
                s["loss"] += 1.0 - abs(to) / abs(mtc)
            if di:
                s["dead"] += 1
                w_act = list(w_exp)
                for i in di:
                    w_act[i] = 0.0
                ex, ey, ez = kin(w_exp)
                ax, ay, az = kin(w_act)
                if abs(ez) > 2.0 and abs(ey) > 2.0 and abs(ay / az) > 1e-6:
                    rrat.append((ey / ez) / (ay / az))
                for e, a, nm in ((ex, ax, "x漂移"), (ey, ay, "y前进"), (ez, az, "z转向")):
                    if abs(e) > 5.0:
                        devs.append((nm, abs(a - e) / abs(e)))
    print()
    print("【{}】".format(tag))
    print("  {:<9} {:>5} {:>8} {:>9} {:>7} {:>9} {:>9}".format(
        "|spin|", "帧数", "cap压", "死区压", "砍mt", "均损失", "轮落死区"))
    print("  " + "-" * 64)
    for b in BANDS:
        s = st[b]
        if not s["n"]:
            continue
        print("  {:<9} {:>5} {:>7.1f}% {:>8.1f}% {:>6.1f}% {:>8.1f}% {:>8.1f}%".format(
            "{}-{}".format(b[0], b[1] - 1), s["n"],
            100.0 * s["cap"] / s["n"], 100.0 * s["dz"] / s["n"],
            100.0 * s["cut"] / s["n"], 100.0 * s["loss"] / s["cut"] if s["cut"] else 0.0,
            100.0 * s["dead"] / s["n"]))
    if devs:
        devs.sort(key=lambda v: v[1])
        by = {}
        for nm, v in devs:
            by.setdefault(nm, []).append(v)
        print("  落死区帧的底盘偏差（最坏假设：该轮完全不转）")
        for k in sorted(by):
            v = sorted(by[k])
            print("    {:>5}: 中位 {:>5.1f}%   90分位 {:>5.1f}%   最大 {:>5.1f}%  (n={})".format(
                k, 100 * v[len(v) // 2], 100 * v[int(len(v) * 0.9)], 100 * v[-1], len(v)))
    if rrat:
        rrat.sort()
        print("  转向半径保持率 (实际R/期望R, >1=弯变大): 中位 {:.2f}  [{:.2f}, {:.2f}]".format(
            rrat[len(rrat) // 2], rrat[int(len(rrat) * 0.1)], rrat[int(len(rrat) * 0.9)]))


G, REC = build(SRC)
scan(G, REC, "现状（cap + 死区两道）")

i = SRC.index("    # 死区校验。四个轮子的幅值只有两种偏移：s 和 d。")
j = SRC.index("    return mx, mt", SRC.index("    if not (safe_a or safe_b):", i)) + len("    return mx, mt")
G2, REC2 = build(SRC[:i] + "    return mx, mt" + SRC[j:])
scan(G2, REC2, "删掉死区校验（只留 cap）")

OLD4 = '''    lo_b = d_est + WHEEL_DEAD               # B 区下界：中间轮不落死区
    hi_b = s_est - WHEEL_DEAD               # B 区上界：最慢轮明确反转
    if lo_b <= hi_b:
        fwd = max(lo_b, min(hi_b, fwd))     # 有反转区就用它，R 最小
    else:
        fwd = max(fwd, s_est + WHEEL_DEAD)  # 没有就退回全正转区
    fwd = max(FWD_MIN, min(WHEEL_MAX - WHEEL_DEAD, fwd))'''
NEW4 = '''    lo_b = max(FWD_MIN, d_est + WHEEL_DEAD)
    hi_b = s_est - WHEEL_DEAD
    if lo_b <= hi_b:
        fwd = max(lo_b, min(hi_b, fwd))
    else:
        fwd = max(FWD_MIN, s_est + WHEEL_DEAD)
    fwd = min(WHEEL_MAX - WHEEL_DEAD, fwd)'''
assert OLD4 in SRC
G3, REC3 = build(SRC.replace(OLD4, NEW4))
scan(G3, REC3, "修第4步夹取顺序 + 保留死区校验")

G4, REC4 = build(SRC.replace(OLD4, NEW4)[:i] + "    return mx, mt" + SRC.replace(OLD4, NEW4)[j:])
scan(G4, REC4, "修第4步 + 删死区校验")
