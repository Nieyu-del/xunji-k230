# -*- coding: utf-8 -*-
"""诊断：连续弯道 / 圆环里 mt 为什么会掉到 0

不动 main_corner.py，只把它的 find_line / compute_error / control 原样 exec 出来，
喂合成图像（画面坐标里的线，法向粗细 20px），扫描「线的形状」看输出。

画面坐标里的线用三个量描述（这三个量就是算法真正看到的东西）：
    u    = 239 - y        距底行的行数，0..59
    e0   底行（最近处）的偏移 px，正=线在右
    beta 底行处线与竖直方向的夹角 deg（= 车身没对准线的程度）
    kappa 弯曲项，xc = 160 + e0 + tan(beta)*u + kappa*u*u
          顶端偏移 = kappa*59^2，取正 = 往右弯

不涉及车速、摩擦、PID —— 只测「给定画面，算法给什么指令」，这部分是确定的。
"""
import sys
import types
import math
import os

# ---------- 假外设模块 ----------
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
src = open(SRC, encoding="utf-8").read()
assert src.rstrip().endswith("main()"), "文件末尾不是 main()，先确认结构"
src = src.rstrip()[:-len("main()")]
G = {"__name__": "mc_under_test", "__file__": SRC}
exec(compile(src, SRC, "exec"), G)

find_line = G["find_line"]
compute_error = G["compute_error"]
control = G["control"]
cross_direction = G["cross_direction"]
MIDPOINT = G["MIDPOINT"]
WIN_H = G["WIN_H"]
WIN_Y = G["WIN_Y"]
LINE_STEP = G["LINE_STEP"]
LINE_ROWS = G["LINE_ROWS"]
LINE_HALF = G["LINE_HALF"]
CROSS_FILL = G["CROSS_FILL"]
MIN_ROWS = G["MIN_ROWS"]
MAX_TRANS = G["MAX_TRANS"]
SPIN_DEAD = G["SPIN_DEAD"]
K_SPIN = G["K_SPIN"]
K_TRANS = G["K_TRANS"]
print("参数: CROSS_FILL={} MIN_ROWS={} MAX_TRANS={} SPIN_DEAD={} K_SPIN={} K_TRANS={}".format(
    CROSS_FILL, MIN_ROWS, MAX_TRANS, SPIN_DEAD, K_SPIN, K_TRANS))


# ---------- 合成图 ----------
class LineImg(object):
    """xc(y) 给中心线，法向半宽 HALF_W。get_pixel 返回灰度（黑=0）。"""

    HALF_W = 10.0

    def __init__(self, xc_fn):
        self.xc = xc_fn
        self.hits = 0

    def get_pixel(self, x, y):
        self.hits += 1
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


def sine(A, period=59.0, phase=0.0):
    def xc(y):
        u = 239.0 - y
        return 160.0 + A * math.sin(2 * math.pi * u / period + phase)
    return LineImg(xc)


def arc(R, side, e0=0.0, beta_deg=0.0):
    """半径 R(px) 的圆弧，圆心在 side(+1 右 / -1 左) 侧。
    用「沿弧长前进」生成，避免抛物线在大 u 处斜率爆掉。"""
    tb = math.tan(math.radians(beta_deg))

    def xc(y):
        u = 239.0 - y
        # 起点在 (160+e0, u=0)，初始斜率 tb；之后按曲率 1/R 转向 side 侧
        # 极坐标：theta = 初始角 + s/R，s ~ u（忽略高阶）
        th0 = math.atan(tb)
        th = th0 + side * (u / R)
        # 用数值积分太重，这里用解析近似：dx/du = tan(th0 + side*u/R)
        # 积分 => -R*side * ln|cos(th)| + C，太丑；直接用一阶 + 二阶泰勒
        # x(u) = e0 + tan(th0)*u + side*u^2/(2*R*cos(th0)^2)
        return 160.0 + e0 + tb * u + side * u * u / (2.0 * R * max(0.2, math.cos(th0)) ** 2)
    return LineImg(xc)


def report(tag, img):
    rows, hit_cross, cross_y, junction = find_line(img)
    valid = len(rows)
    if valid == 0:
        print("{:<26} valid=0  hit={}  -> STOP(无线)".format(tag, int(hit_cross)))
        return
    trans, spin = compute_error(rows)
    mx, mt, fwd = control(trans, spin)
    # 主循环实际的 stop 判据
    stop = (valid == 0) or (valid < MIN_ROWS and not hit_cross)
    if not stop and abs(trans) > MAX_TRANS:
        stop = True
    print("{:<26} valid={:2d} hit={} cy={:3d} T={:+7.1f} S={:+7.1f} -> mx={:+6.1f} mt={:+6.1f} fwd={:.0f} {}".format(
        tag, valid, int(hit_cross), cross_y, trans, spin, mx, mt, fwd,
        "STOP" if stop else ""))


print("\n=== 1. 直道/直道偏移（基线）===")
for e0 in (0, 20, 40, 60):
    report("直道 e0={}".format(e0), para(e0, 0, 0))

print("\n=== 2. 斜直道：车身没对准线（beta）===")
for b in (0, 10, 20, 30, 45, 60, 70, 75, 80):
    report("斜线 beta={}deg".format(b), para(0, b, 0))

print("\n=== 3. 单调弯：kappa 扫描（beta=0，车头对准切线）===")
print("    kappa=0.02 -> 顶端偏移 70px ; 0.03 -> 104px ; 0.04 -> 139px")
for k in (0.005, 0.010, 0.015, 0.020, 0.025, 0.030, 0.035, 0.040, 0.050, 0.060):
    report("弯 kappa={:.3f} top={:.0f}px".format(k, k * 59 * 59), para(0, 0, k))

print("\n=== 4. 单调弯 + 车头滞后 beta（真实入弯瞬间）===")
for k in (0.015, 0.025, 0.035):
    for b in (0, 10, 20, 30):
        report("k={:.3f} b={}".format(k, b), para(0, b, k))

print("\n=== 5. 圆弧弯：半径扫描（side=+1 右弯）===")
for R in (40, 60, 80, 100, 130, 170, 250, 400):
    report("arc R={}px".format(R), arc(R, +1))
print("   --- 左弯 ---")
for R in (60, 100, 170):
    report("arc L R={}px".format(R), arc(R, -1))

print("\n=== 6. S 弯（连续弯）：振幅扫描，相位=0 表示底行在拐点 ===")
for A in (20, 35, 50, 70):
    report("S A={} ph=0".format(A), sine(A, phase=0.0))
print("   --- 相位偏移：底行偏一侧 ---")
for ph in (0.0, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0):
    report("S A=50 ph={:.1f}".format(ph), sine(50, phase=ph))

print("\n=== 7. 圆环（同一侧连续弯，远段能否被误判横线）===")
for R in (55, 70, 90, 120):
    report("circle R={}px".format(R), arc(R, +1))

print("\n=== 8. 临界角度核对：多斜的线会被判成横线 ===")
for b in (68, 70, 72, 73, 74, 76):
    img = para(0, b, 0)
    y = 210
    c, fill = G["_row_center"](img, y, 160)
    print("  beta={}deg -> 单行 fill={:.3f} (阈值 {})".format(b, fill, CROSS_FILL))

print("\n=== 9. cross_direction 在斜线/弯道上会不会误判出方向 ===")
for b in (60, 70, 75, 80):
    img = para(0, b, 0)
    print("  beta={:2d}deg -> dir={:+d}".format(b, cross_direction(img, 210, 160)))
for k in (0.02, 0.03, 0.04, 0.05):
    img = para(0, 0, k)
    print("  kappa={:.2f}    -> dir={:+d}".format(k, cross_direction(img, 210, 160)))
img = sine(50, phase=0.0)
print("  S A=50       -> dir={:+d}".format(cross_direction(img, 210, 160)))
