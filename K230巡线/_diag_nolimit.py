# -*- coding: utf-8 -*-
"""量化「删掉零反转约束」到底改变了什么。

三种 shape_out 定义，其余代码完全不变：
  A 现状   cap = min(fwd-25, 150-fwd)
  B 删慢轮 cap = 150-fwd              （轮子可反转，但快轮仍守 WHEEL_MAX）
  C 全删   不缩放，只保留 CMD_MAX 夹 mt（危险，仅作对照）

control() 调用 shape_out 时按模块全局名查找，所以直接替换 G['shape_out'] 即生效。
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

src = open("main_corner.py", encoding="utf-8").read().rstrip()
assert src.endswith("main()")
G = {"__name__": "t"}
exec(compile(src[: -len("main()")], "main_corner.py", "exec"), G)

MX_MAX, CMD_MAX = G["MX_MAX"], G["CMD_MAX"]
WMIN, WMAX = G["WHEEL_MIN"], G["WHEEL_MAX"]
ctl = G["control"]
shapeA = G["shape_out"]


def shapeB(mx, mt, fwd):
    mx = max(-MX_MAX, min(MX_MAX, mx))
    mt = max(-CMD_MAX, min(CMD_MAX, mt))
    cap = max(0.0, WMAX - fwd)          # 只守快轮，慢轮放开
    s = abs(mx) + abs(mt)
    if s <= cap:
        return mx, mt
    if cap <= 0.0:
        return 0.0, 0.0
    k = cap / s
    return mx * k, mt * k


def shapeC(mx, mt, fwd):
    mx = max(-MX_MAX, min(MX_MAX, mx))
    mt = max(-CMD_MAX, min(CMD_MAX, mt))
    return mx, mt                        # 完全不缩放


def wheels(mx, fwd, mt):
    return (fwd + mx + mt, fwd - mx - mt, fwd - mx + mt, fwd + mx - mt)


SCEN = [
    ("直道", 0, 0),
    ("缓弯 T20 S25", 20, 25),
    ("中弯 T40 S40", 40, 40),
    ("急弯 T40 S61", 40, 61),
    ("极弯 T60 S100", 60, 100),
]

print("=" * 92)
print("一、同一组 trans/spin，三种 cap 定义下的实际输出")
print("=" * 92)
print("{:<14} {:>5} {:>22} {:>22} {:>22}".format("场景", "cap", "A 现状", "B 删慢轮下限", "C 全删"))
print("-" * 92)
for name, T, S in SCEN:
    row = [name]
    for shp in (shapeA, shapeB, shapeC):
        G["shape_out"] = shp
        mx, mt, fwd = ctl(T, S)
        cap = min(max(0.0, fwd - WMIN), max(0.0, WMAX - fwd))
        row.append("mx%+6.1f mt%6.1f f%5.1f" % (mx, mt, fwd))
    # cap 一栏用 A 的 fwd 算
    G["shape_out"] = shapeA
    _, _, f0 = ctl(T, S)
    print("{:<14} {:>5.0f} {:>22} {:>22} {:>22}".format(
        row[0], min(max(0.0, f0 - WMIN), max(0.0, WMAX - f0)), row[1], row[2], row[3]))

print()
print("=" * 92)
print("二、急弯 T40 S61：四轮目标值与最慢轮")
print("=" * 92)
for tag, shp in (("A 现状", shapeA), ("B 删慢轮下限", shapeB), ("C 全删", shapeC)):
    G["shape_out"] = shp
    mx, mt, fwd = ctl(40, 61)
    w = wheels(mx, fwd, mt)
    R = fwd / mt if abs(mt) > 1e-6 else float("inf")
    print("  %-14s mx%+6.1f mt%6.1f fwd%6.1f  R=%5.2fb  四轮=[%6.1f %6.1f %6.1f %6.1f]  最慢=%6.1f"
          % (tag, mx, mt, fwd, R, w[0], w[1], w[2], w[3], min(w)))

G["shape_out"] = shapeA

print()
print("=" * 92)
print("三、关键问题：不同 fwd 下，两种 cap 的额度差")
print("=" * 92)
print("  说明 = 现在的 mt 上限是 K_SPIN*61 = %.1f，mx 上限是 %d" % (G["K_SPIN"] * 61.0, MX_MAX))
print()
print("{:>6} {:>12} {:>14} {:>10} {:>28}".format("fwd", "A cap", "B cap", "差", "急弯(mt=48.8,mx=17.8)能否装下"))
print("-" * 92)
for fwd in (55, 62, 64, 70, 78, 87, 92, 100, 115):
    capA = min(max(0.0, fwd - WMIN), max(0.0, WMAX - fwd))
    capB = max(0.0, WMAX - fwd)
    need = 48.8 + 17.8
    a_ok = "装不下，缩到 k=%.2f" % (capA / need) if capA < need else "装得下"
    b_ok = "装不下，缩到 k=%.2f" % (capB / need) if capB < need else "装得下"
    print("{:>6} {:>12.0f} {:>14.0f} {:>10.0f} {:>28}".format(fwd, capA, capB, capB - capA, a_ok + " / B: " + b_ok))

print()
print("=" * 92)
print("四、A 与 B 的实际差异有多大（全网格扫描）")
print("=" * 92)
maxd_mt = 0.0
maxd_mx = 0.0
worst = None
for T in range(-60, 61, 4):
    for S in range(-61, 62, 4):
        G["shape_out"] = shapeA
        ax, at, af = ctl(T, S)
        G["shape_out"] = shapeB
        bx, bt, bf = ctl(T, S)
        d1 = abs(bt - at)
        d2 = abs(bx - ax)
        if d1 > maxd_mt:
            maxd_mt = d1
            worst = (T, S, at, bt, ax, bx, af)
        maxd_mx = max(maxd_mx, d2)
G["shape_out"] = shapeA
print("  mt 最大差异 = %.2f" % maxd_mt)
print("  mx 最大差异 = %.2f" % maxd_mx)
if worst:
    print("  最坏场景: trans=%d spin=%d  A: mt=%.1f mx=%.1f  B: mt=%.1f mx=%.1f  fwd=%.1f"
          % (worst[0], worst[1], worst[2], worst[4], worst[3], worst[5], worst[6]))
print()
print("  换成转弯半径：R = b*fwd/mt")
for name, T, S in (("急弯 T40 S61", 40, 61), ("中弯 T40 S40", 40, 40)):
    G["shape_out"] = shapeA
    ax, at, af = ctl(T, S)
    G["shape_out"] = shapeB
    bx, bt, bf = ctl(T, S)
    G["shape_out"] = shapeA
    ra = af / at if abs(at) > 1e-6 else float("inf")
    rb = bf / bt if abs(bt) > 1e-6 else float("inf")
    print("    %-14s A: R=%.2fb   B: R=%.2fb   改善 %.1f%%"
          % (name, ra, rb, (ra / rb - 1) * 100 if rb else 0))
