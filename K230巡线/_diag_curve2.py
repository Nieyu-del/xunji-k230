# -*- coding: utf-8 -*-
"""诊断 2：确认「弯越急 mt 越小」是不是 CROSS_FILL 截断造成的

对照组：把 CROSS_FILL 临时改成 1.01（等于关闭横线判据），
同一张图再算一遍 mt。差值 = 截断吃掉的转向量。
"""
import sys
import types
import math
import os

for _n in ("media", "media.sensor", "media.display", "media.media"):
    _m = types.ModuleType(_n)
    sys.modules[_n] = _m
sys.modules["media"].sensor = sys.modules["media.sensor"]
sys.modules["media"].display = sys.modules["media.display"]
sys.modules["media"].media = sys.modules["media.media"]

_mc = types.ModuleType("machine")


class _FakeUART(object):
    UART2 = 2
    EIGHTBITS = 8
    PARITY_NONE = 0
    STOPBITS_ONE = 1

    def __init__(self, *a, **k):
        pass

    def write(self, b):
        pass


class _FakeFPIOA(object):
    UART2_TXD = 1
    UART2_RXD = 2

    def set_function(self, *a):
        pass


_mc.UART = _FakeUART
_mc.FPIOA = _FakeFPIOA
sys.modules["machine"] = _mc

SRC = os.path.join(os.path.dirname(os.path.abspath(__file__)), "main_corner.py")
src = open(SRC, encoding="utf-8").read().rstrip()[:-len("main()")]
G = {"__name__": "mc_under_test", "__file__": SRC}
exec(compile(src, SRC, "exec"), G)

find_line = G["find_line"]
compute_error = G["compute_error"]
control = G["control"]
_base_row_center = G["_row_center"]
MIDPOINT = G["MIDPOINT"]
CROSS_FILL = G["CROSS_FILL"]
HALF = G["LINE_HALF"]
print("真实 CROSS_FILL = {}".format(CROSS_FILL))


class LineImg(object):
    HALF_W = 10.0

    def __init__(self, xc_fn):
        self.xc = xc_fn

    def get_pixel(self, x, y):
        xc = self.xc(y)
        d = (self.xc(y + 0.5) - self.xc(y - 0.5))
        c = math.cos(math.atan(d))
        if c < 0.02:
            c = 0.02
        return 0 if abs(x - xc) * c <= self.HALF_W else 255


def para(e0, beta_deg, kappa):
    tb = math.tan(math.radians(beta_deg))

    def xc(y):
        u = 239.0 - y
        return 160.0 + e0 + tb * u + kappa * u * u
    return LineImg(xc)


print("\n=== A. fill 与「线与竖直夹角」的真实关系（start 跟随线）===")
print("   阈值 0.85 对应 fill>=0.85 -> 68px/80px")
for b in (0, 20, 40, 55, 62, 66, 68, 70, 72, 73, 74, 76, 78):
    img = para(0, b, 0)
    y = 210
    xc = img.xc(y)
    c, fill = _base_row_center(img, y, int(round(xc)))
    # 理论：水平截距 = 2*HALF_W/cos(b)，除以窗口 80
    theo = 2 * 10.0 / math.cos(math.radians(b)) / 80.0
    print("  beta={:2d}deg  实测 fill={:.3f}  理论={:.3f}  中线偏移={} {}".format(
        b, fill, min(1.0, theo), c, "  <== 判横线" if fill >= CROSS_FILL else ""))

print("\n=== B. 一行里出现几个黑段（S 弯 / 圆环闭合处）===")


def seg_count(img, y, start, half=HALF):
    lo = max(0, start - half)
    hi = min(320, start + half)
    n = 0
    prev = False
    for x in range(lo, hi):
        cur = img.get_pixel(x, y) <= G["THRESH_HI"]
        if cur and not prev:
            n += 1
        prev = cur
    return n


def sine(A, period=59.0, phase=0.0):
    def xc(y):
        u = 239.0 - y
        return 160.0 + A * math.sin(2 * math.pi * u / period + phase)
    return LineImg(xc)


for A in (20, 35, 50, 70):
    img = sine(A)
    cnts = []
    for u in range(0, 60, 6):
        y = 239 - u
        cnts.append(seg_count(img, y, int(round(img.xc(y)))))
    print("  S A={:2d} -> 每行黑段数(每 6 行): {}".format(A, cnts))

print("\n=== C. 单调弯：真实判据 vs 关闭横线判据（同一张图）===")
print("    kappa  顶端px   valid  cross_y   真实mt   关闭后mt   损失")
rows_tbl = []
for k in (0.010, 0.015, 0.020, 0.025, 0.030, 0.032, 0.035, 0.040, 0.045, 0.050, 0.060, 0.070):
    img = para(0, 0, k)
    rows1, hit1, cy1, _ = find_line(img)
    if rows1:
        t1, s1 = compute_error(rows1)
        m1 = control(t1, s1)[1]
    else:
        t1 = s1 = m1 = 0.0
    # 关闭 CROSS_FILL
    G["CROSS_FILL"] = 1.01
    rows2, hit2, cy2, _ = find_line(img)
    G["CROSS_FILL"] = CROSS_FILL
    if rows2:
        t2, s2 = compute_error(rows2)
        m2 = control(t2, s2)[1]
    else:
        m2 = 0.0
    print("  {:.3f}   {:5.0f}   {:3d}   {:5d}   {:+7.1f}   {:+7.1f}   {:6.1f}".format(
        k, k * 59 * 59, len(rows1), cy1, m1, m2, m2 - m1))

print("\n=== D. 弯 + 车头滞后：真实 vs 关闭（看截断会不会把 mt 拉回 0）===")
for k in (0.025, 0.035, 0.045):
    for b in (0, 15, 30, 45):
        img = para(0, b, k)
        rows1, hit1, cy1, _ = find_line(img)
        m1 = control(*compute_error(rows1))[1] if rows1 else 0.0
        G["CROSS_FILL"] = 1.01
        rows2, hit2, cy2, _ = find_line(img)
        G["CROSS_FILL"] = CROSS_FILL
        m2 = control(*compute_error(rows2))[1] if rows2 else 0.0
        print("  k={:.3f} b={:2d} -> valid {:2d}/{:2d}  hit {}  mt {:+6.1f} / 关闭 {:+6.1f}".format(
            k, b, len(rows1), len(rows2), int(hit1), m1, m2))

print("\n=== E. 圆环：半径 vs mt（真实/关闭）===")
for R in (40, 55, 70, 90, 120, 170):
    def mk(R=R):
        def xc(y):
            u = 239.0 - y
            return 160.0 + u * u / (2.0 * R)
        return xc
    img = LineImg(mk())
    rows1, hit1, cy1, _ = find_line(img)
    m1 = control(*compute_error(rows1))[1] if rows1 else 0.0
    G["CROSS_FILL"] = 1.01
    rows2, _, _, _ = find_line(img)
    G["CROSS_FILL"] = CROSS_FILL
    m2 = control(*compute_error(rows2))[1] if rows2 else 0.0
    print("  R={:3d}px 顶端偏移={:5.0f}px 转角={:4.1f}deg -> mt {:+6.1f} / 关闭 {:+6.1f}".format(
        R, 59 * 59 / (2.0 * R), math.degrees(59.0 / R), m1, m2))
