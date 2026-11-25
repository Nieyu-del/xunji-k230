# -*- coding: utf-8 -*-
"""诊断 3：截断发生时，主循环会走哪条分支（停车 / 直角 / 直冲）"""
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


class _U(object):
    UART2 = 2
    EIGHTBITS = 8
    PARITY_NONE = 0
    STOPBITS_ONE = 1

    def __init__(self, *a, **k):
        pass

    def write(self, b):
        pass


class _F(object):
    UART2_TXD = 1
    UART2_RXD = 2

    def set_function(self, *a):
        pass


_mc.UART = _U
_mc.FPIOA = _F
sys.modules["machine"] = _mc

SRC = os.path.join(os.path.dirname(os.path.abspath(__file__)), "main_corner.py")
src = open(SRC, encoding="utf-8").read().rstrip()[:-len("main()")]
G = {"__name__": "mc_under_test", "__file__": SRC}
exec(compile(src, SRC, "exec"), G)

find_line = G["find_line"]
compute_error = G["compute_error"]
control = G["control"]
cross_direction = G["cross_direction"]
MIN_ROWS = G["MIN_ROWS"]
MAX_TRANS = G["MAX_TRANS"]
TRIG_ROWS = G["CORNER_TRIGGER_ROWS"]
COOL = G["CORNER_COOLDOWN_MS"]
print("MIN_ROWS={} MAX_TRANS={} TRIGGER_ROWS={} COOLDOWN={}ms".format(
    MIN_ROWS, MAX_TRANS, TRIG_ROWS, COOL))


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


print("\n=== 截断帧的完整分支判定（k=0.035 / 0.045 / 0.055，b 从 0 到 60）===")
print("  k      b   valid cy  dir  T      S      mt    fwd  分支")
for k in (0.030, 0.035, 0.045, 0.055):
    for b in (0, 10, 20, 30, 40, 50, 60):
        img = para(0, b, k)
        rows, hit, cy, jx = find_line(img)
        valid = len(rows)
        if valid == 0:
            print("  {:.3f} {:3d}   {:2d}  {:3d}   -    -      -      -     -    STOP(无线)".format(k, b, valid, cy))
            continue
        trans, spin = compute_error(rows)
        d = cross_direction(img, cy, jx) if hit else 0
        mx, mt, fwd = control(trans, spin)
        if valid < MIN_ROWS and not hit:
            branch = "STOP(丢线)"
        elif abs(trans) > MAX_TRANS:
            branch = "STOP(偏出{}px)".format(int(trans))
        elif hit and valid >= TRIG_ROWS and d != 0:
            branch = ">>> 进直角状态 mt=58 硬转"
        elif hit:
            branch = "直冲(hit 但方向判不出)"
        else:
            branch = "正常"
        print("  {:.3f} {:3d}   {:2d}  {:3d}  {:+d}  {:+6.1f} {:+6.1f} {:+6.1f} {:5.0f}  {}".format(
            k, b, valid, cy, d, trans, spin, mt, fwd, branch))

print("\n=== 关掉横线判据后，同一条弯的 mt（对照：应该转多少）===")
CF = G["CROSS_FILL"]
for k in (0.030, 0.035, 0.045, 0.055):
    line = "  k={:.3f}: ".format(k)
    for b in (0, 20, 40, 60):
        img = para(0, b, k)
        G["CROSS_FILL"] = 1.01
        rows, _, _, _ = find_line(img)
        G["CROSS_FILL"] = CF
        m = control(*compute_error(rows))[1] if rows else 0.0
        line += "b={}->{:.0f}  ".format(b, m)
    print(line)

print("\n=== 圆环（同一侧连续弯）：mt 够不够转过去 ===")
print("  零反转下 R = b*fwd/mt，b=小车轴距。要求 mt >= fwd*b/R，R 用画面像素推不准，")
print("  这里只列 mt 的绝对值，跟上面弯道表对比。")
for R in (35, 45, 60, 80, 120):
    def mk(R=R):
        def xc(y):
            u = 239.0 - y
            return 160.0 + u * u / (2.0 * R)
        return xc
    img = LineImg(mk())
    rows, hit, cy, jx = find_line(img)
    if not rows:
        print("  R={:3d}px -> 无线".format(R))
        continue
    t, s = compute_error(rows)
    mx, mt, fwd = control(t, s)
    print("  R={:3d}px 转角{:4.1f}deg -> valid={:2d} hit={} T={:+.0f} S={:+.0f} mt={:+.1f} fwd={:.0f}".format(
        R, math.degrees(59.0 / R), len(rows), int(hit), t, s, mt, fwd))
