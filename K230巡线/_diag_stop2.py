# -*- coding: utf-8 -*-
"""诊断二：|trans|>MAX_TRANS 的停车是否死锁；MAX_TRANS 合理上限是多少。

死锁条件：停车 -> 车不动 -> 摄像头画面不变 -> 下一帧 trans 还是那个值
         -> 还是 stop -> 永远 M0,0,0。
它与 ②（丢线）不同：② 有 LOST_KEEP_MS 续跑 + last_mt 判断，③ 什么都没有。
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
shape_out = G["shape_out"]
MIN_ROWS = G["MIN_ROWS"]
MAX_TRANS = G["MAX_TRANS"]
IMG_W = G["IMG_W"]
LINE_HALF = G["LINE_HALF"]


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


print("=" * 78)
print("A. 死锁验证：车停在偏出状态，连跑 12 帧，看发出什么")
print("   （这里不推进车辆位置 —— 正是因为停了车不动，画面才不变）")
print("=" * 78)

for e0 in (61, 70, 90, 120):
    img = para(e0, 0, 0.0)
    frames = []
    t0 = 0
    last_mt = 42.0          # 假设停下前确实在转（弯道里这是常态）
    lost_t0 = -9999
    relax_t0 = -9999
    for n in range(12):
        now_ms = t0 + n * 40            # 25fps
        rows, hit, cy, jx = find_line(img)
        valid = len(rows)
        stop = (valid == 0) or (valid < MIN_ROWS and not hit)
        trans = spin = 0.0
        if not stop:
            trans, spin = compute_error(rows)
            if abs(trans) > MAX_TRANS and (now_ms - relax_t0) > 400:
                stop = True
        if stop:
            lost_line = valid < MIN_ROWS
            if lost_line and abs(last_mt) > 1.0 and (now_ms - lost_t0) <= 700:
                frames.append("L")
                last_mt = 32.0
                lost_t0 = now_ms
            else:
                frames.append("S")
        else:
            mx, mt, fwd = control(trans, spin)
            frames.append("N")
            if abs(mt) > 1.0:
                lost_t0 = now_ms
                last_mt = mt
    print("  trans={:+4d}: valid={:2d}  12 帧状态 = {}  {}".format(
        e0, valid, " ".join(frames),
        "<-- 全程停死，无任何自救" if set(frames) == {"S"} else ""))

print("\n" + "=" * 78)
print("B. trans 在多大开始失真（_row_center 的 ±{}px 窗口被画面边缘截断）".format(LINE_HALF))
print("=" * 78)
print("  真实e0  量到的trans  误差   线右边缘是否出画")
for e0 in (100, 120, 130, 140, 145, 150, 155, 160):
    img = para(e0, 0, 0.0)
    rows, hit, cy, jx = find_line(img)
    t = compute_error(rows)[0] if rows else -999
    x_right = 160 + e0 + 10
    print("  {:5d}   {:+9.1f}   {:+5.1f}   {}".format(
        e0, t, t - e0, "是" if x_right > IMG_W else "否"))

print("\n" + "=" * 78)
print("C. 弯道里 trans 超 60 之后，control 还能不能给出有用的转向")
print("=" * 78)
print("  trans  spin   mt     mx    说明")
for tr, sp in ((60, 61), (70, 70), (80, 80), (100, 100), (120, 120), (140, 140)):
    mx, mt, fwd = control(tr, sp)
    print("  {:+5.0f}  {:+5.0f}  {:+5.1f} {:+5.1f}  {}".format(
        tr, sp, mt, mx,
        "还在正常纠偏" if abs(mt) > 30 else "转向已饱和但方向对"))

print("\n" + "=" * 78)
print("D. MAX_TRANS 取不同值时，哪些 e0 会停")
print("=" * 78)
cands = (60, 90, 110, 120, 130, 140, 150)
print("  e0   " + "  ".join("{:>4d}".format(c) for c in cands))
for e0 in (60, 61, 80, 100, 120, 130, 140, 150, 160):
    img = para(e0, 0, 0.0)
    rows, hit, cy, jx = find_line(img)
    t = compute_error(rows)[0] if rows else 0
    line = "  {:3d}  ".format(e0)
    for c in cands:
        line += "  {:>4s}".format("停" if abs(t) > c else "走")
    print(line)
print("\n  注：e0=160 时线中点正好在画面右边缘，再大就 valid=0（自然丢线停）。")
