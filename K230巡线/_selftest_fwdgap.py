# -*- coding: utf-8 -*-
"""改动后的全量自检：四轮合法性 + fwd 连续性 + 快轮顶满率。

对比基准：把 s_est 换回 abs(mx_c)+abs(mt_c) 的老写法，逐点比。
"""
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

src = open("main_hybrid.py", encoding="utf-8").read().rstrip()
G = {"__name__": "t"}
exec(compile(src[: -len("main()")], "t", "exec"), G)
CTL, SHAPE = G["control"], G["shape_out"]
K_SPIN, K_TRANS, SPIN_DEAD = G["K_SPIN"], G["K_TRANS"], G["SPIN_DEAD"]
MX, CMD = G["MX_MAX"], G["CMD_MAX"]
WMAX, WMIN, FMIN, FWD = G["WHEEL_MAX"], G["WHEEL_MIN"], G["FWD_MIN"], G["FORWARD"]
WD, SZ = G["WHEEL_DEAD"], G["S_ZERO"]
DEN, DFD = G["DRIFT_ENTER"], G["DRIFT_FADE_MT"]
DHM, DHF = G["DRIFT_HEADING_MIN"], G["DRIFT_FADE_HEADING"]
DKT, DKS = G["DRIFT_K_TRANS"], G["DRIFT_K_SPIN"]


def cl(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def old_control(trans, spin):
    """旧写法：s_est = |mx_c| + |mt_c|。用来逐点对比。"""
    mt = 0.0 if abs(spin) < SPIN_DEAD else spin * K_SPIN
    mx = trans * K_TRANS
    hd = spin - trans
    if abs(mt) > 1e-9:
        wm = cl((abs(mt) - DFD) / (DEN - DFD), 0.0, 1.0)
        wh = cl((abs(hd) - DHF) / (DHM - DHF), 0.0, 1.0)
        w = wm * wh
        if w > 0.0:
            sg = 1.0 if mt > 0 else -1.0
            md = cl(-sg * (DKT * abs(mx) + DKS * abs(mt)), -MX, MX)
            mx = mx + w * (md - mx)
    mx_c = cl(mx, -MX, MX)
    mt_c = cl(mt, -CMD, CMD)
    s = abs(mx_c) + abs(mt_c)
    d = abs(abs(mx_c) - abs(mt_c))
    if s <= SZ:
        fwd = min(FWD, WMAX - s)
    else:
        b = WMAX - s
        lo, hi = max(FMIN, d + WD), min(s - WD, WMAX - s)
        if lo <= hi:
            k = cl((s - 82.0) * 0.125, 0.0, 1.0)
            fwd = b + k * (lo - b)
        else:
            fwd = b if b >= FMIN else G["_pick_fwd"](mx, mt, s, d)
    omx, omt = SHAPE(mx, mt, fwd)
    return omx, omt, fwd


bad = []
worst = (0.0, None)
diff_zone = 0
total = 0
fast_lt150 = 0
for spin in [i * 1.0 for i in range(-130, 131)]:
    for trans in [j * 1.0 for j in range(-80, 81)]:
        total += 1
        mx, mt, fwd = CTL(trans, spin)
        ws = (fwd + mx + mt, fwd - mx - mt, fwd - mx + mt, fwd + mx - mt)
        if max(ws) > WMAX + 1e-6:
            bad.append(("快轮超限", trans, spin, max(ws)))
        if min(ws) < WMIN - 1e-6:
            bad.append(("慢轮超限", trans, spin, min(ws)))
        if fwd > FWD + 1e-6 or fwd < FMIN - 1e-6:
            bad.append(("fwd越界", trans, spin, fwd))
        s_real = abs(mx) + abs(mt)
        if abs(max(ws) - WMAX) > 0.5:
            fast_lt150 += 1
        omx, omt, ofwd = old_control(trans, spin)
        if abs(fwd - ofwd) > 1e-6:
            diff_zone += 1
            if abs(fwd - ofwd) > worst[0]:
                worst = (abs(fwd - ofwd), (trans, spin, ofwd, fwd))

print("网格点数: %d" % total)
print("四轮/边界违例: %d" % len(bad))
for b in bad[:5]:
    print("   ", b)
print("快轮未顶满 150 的点: %d (%.2f%%)" % (fast_lt150, 100.0 * fast_lt150 / total))
print("与旧写法不同的点: %d (%.2f%%)" % (diff_zone, 100.0 * diff_zone / total))
if worst[1]:
    print("最大差异: %.2f 点 @ trans=%.0f spin=%.0f (旧 %.1f -> 新 %.1f)"
          % (worst[0], worst[1][0], worst[1][1], worst[1][2], worst[1][3]))
else:
    print("最大差异: 0")

# 旧写法的「快轮未顶满」比例，用来对比代价
old_lt = 0
for spin in [i * 1.0 for i in range(-130, 131)]:
    for trans in [j * 1.0 for j in range(-80, 81)]:
        omx, omt, ofwd = old_control(trans, spin)
        ows = (ofwd + omx + omt, ofwd - omx - omt, ofwd - omx + omt, ofwd + omx - omt)
        if abs(max(ows) - WMAX) > 0.5:
            old_lt += 1
print("旧写法的快轮未顶满: %d (%.2f%%)   -> 代价 %+.2f 个百分点"
      % (old_lt, 100.0 * old_lt / total, 100.0 * (fast_lt150 - old_lt) / total))

# 连续性：沿 spin 方向逐点最大跳变
mxj = (0.0, None)
for trans in [j * 1.0 for j in range(-80, 81)]:
    prev = None
    for spin in [i * 1.0 for i in range(-130, 131)]:
        _, _, fwd = CTL(trans, spin)
        if prev is not None and abs(fwd - prev) > mxj[0]:
            mxj = (abs(fwd - prev), (trans, spin, prev, fwd))
        prev = fwd
print("单帧最大 fwd 跳变: %.2f @ trans=%.0f spin=%.0f (%.1f -> %.1f)"
      % (mxj[0], mxj[1][0], mxj[1][1], mxj[1][2], mxj[1][3]))

# 各 trans 下的代价：新写法比旧写法低多少
print("\n=== 各 trans 下 fwd 的降低量（新-旧，负数=变慢）===")
print("%6s" % "trans" + "".join("%8s" % ("spin%d" % s) for s in (20, 30, 45, 60, 75, 90)))
for trans in (10, 20, 30, 40, 50, 60, 80):
    cells = []
    for spin in (20, 30, 45, 60, 75, 90):
        _, _, nf = CTL(float(trans), float(spin))
        _, _, of = old_control(float(trans), float(spin))
        cells.append("%8.1f" % (nf - of))
    print("%6d" % trans + "".join(cells))
