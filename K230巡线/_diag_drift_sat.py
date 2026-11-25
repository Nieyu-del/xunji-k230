# -*- coding: utf-8 -*-
"""漂移系数 vs cap 触发率：1.5/0.9（原帖原值）对 0.75/0.45（按 150/300 折算）"""
import sys, types, re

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


def build(kt, ks):
    s = SRC.replace("DRIFT_K_TRANS = 1.50", "DRIFT_K_TRANS = {}".format(kt))
    s = s.replace("DRIFT_K_SPIN  = 0.90", "DRIFT_K_SPIN  = {}".format(ks))
    s = re.sub(r"DRIFT_K_SPIN = 0\.90", "DRIFT_K_SPIN = {}".format(ks), s)
    assert "DRIFT_K_TRANS = {}".format(kt) in s, "TRANS 替换失败"
    G = {"__name__": "t"}
    exec(compile(s, "main_reverse.py", "exec"), G)
    REAL = G["shape_out"]
    rec = {}
    MX, CM, WN, WX, WD = G["MX_MAX"], G["CMD_MAX"], G["WHEEL_MIN"], G["WHEEL_MAX"], G["WHEEL_DEAD"]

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
        if not (s <= lim or (s >= fwd + WD and (d <= lim or d >= fwd + WD))) and lim > 1e-6:
            k2 = lim / s
            t *= k2
        out = (x, t) if cap else (0.0, 0.0)
        r = REAL(mx, mt, fwd)
        rec["last"] = (mxc, mtc, fwd, r, k1, k2, abs(mx))
        return out

    G["shape_out"] = spy
    return G, rec


def run(kt, ks, tag):
    G, rec = build(kt, ks)
    ctl = G["control"]
    N = capn = deadn = cutn = 0
    lsum = 0.0
    mxsum = 0.0
    sat = 0
    for trans in range(-160, 161, 4):
        for spin in range(-160, 161, 4):
            if abs(spin) > 80:
                continue          # 只看赛道实际会出现的范围
            N += 1
            ctl(float(trans), float(spin))
            mxc, mtc, fwd, (xo, to), k1, k2, mxr = rec["last"]
            if k1 < 1 - 1e-9:
                capn += 1
            if k2 < 1 - 1e-9:
                deadn += 1
            if abs(mtc) > 1e-6 and abs(to) < abs(mtc) - 1e-6:
                cutn += 1
                lsum += 1 - abs(to) / abs(mtc)
            mxsum += abs(mxc)
            if mxr > G["MX_MAX"]:
                sat += 1
    print("  {:<22} cap{:>5.1f}%  死区{:>5.1f}%  砍mt{:>5.1f}%  均损失{:>5.1f}%  平均|mx|={:>5.1f}  漂移饱和{:>5.1f}%".format(
        tag, 100.0 * capn / N, 100.0 * deadn / N, 100.0 * cutn / N,
        100.0 * lsum / cutn if cutn else 0.0, mxsum / N, 100.0 * sat / N))


print("只看 |spin| <= 80（赛道实况），{} 组".format(0))
print()
print("  {:<22} {:>8} {:>9} {:>8} {:>9} {:>11} {:>12}".format("漂移系数", "cap", "死区关卡", "砍mt", "均损失", "平均|mx|", "mx超30"))
print("  " + "-" * 86)
run(1.50, 0.90, "1.5 / 0.9 原帖原值")
run(0.75, 0.45, "0.75 / 0.45 折半")
run(0.50, 0.30, "0.50 / 0.30")
print()
print("  参考：DRIFT_ON=False 时")
s = SRC.replace("DRIFT_ON = True", "DRIFT_ON = False")
G = {"__name__": "t"}
exec(compile(s, "main_reverse.py", "exec"), G)
ctl = G["control"]
N = capn = deadn = cutn = 0
lsum = 0.0
mxsum = 0.0
REC2 = {}
REAL = G["shape_out"]
MX, CM, WN, WX, WD = G["MX_MAX"], G["CMD_MAX"], G["WHEEL_MIN"], G["WHEEL_MAX"], G["WHEEL_DEAD"]


def spy2(mx, mt, fwd):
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
    if not (s <= lim or (s >= fwd + WD and (d <= lim or d >= fwd + WD))) and lim > 1e-6:
        k2 = lim / s
        t *= k2
    r = REAL(mx, mt, fwd)
    REC2["last"] = (mxc, mtc, fwd, r, k1, k2)
    return (x, t) if cap else (0.0, 0.0)


G["shape_out"] = spy2
for trans in range(-160, 161, 4):
    for spin in range(-160, 161, 4):
        if abs(spin) > 80:
            continue
        N += 1
        ctl(float(trans), float(spin))
        mxc, mtc, fwd, (xo, to), k1, k2 = REC2["last"]
        if k1 < 1 - 1e-9:
            capn += 1
        if k2 < 1 - 1e-9:
            deadn += 1
        if abs(mtc) > 1e-6 and abs(to) < abs(mtc) - 1e-6:
            cutn += 1
            lsum += 1 - abs(to) / abs(mtc)
        mxsum += abs(mxc)
    print("  {:<22} cap{:>5.1f}%  死区{:>5.1f}%  砍mt{:>5.1f}%  均损失{:>5.1f}%  平均|mx|={:>5.1f}".format(
        "DRIFT_ON=False", 100.0 * capn / N, 100.0 * deadn / N, 100.0 * cutn / N,
        100.0 * lsum / cutn if cutn else 0.0, mxsum / N))
