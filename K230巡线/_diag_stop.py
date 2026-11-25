# -*- coding: utf-8 -*-
"""诊断：弯道「走着走着突然停了」到底哪条判据触发的。

四条停车/异常路径（对照 main_corner.py 主循环）：
  ① valid == 0                    -> stop
  ② valid < MIN_ROWS and not hit  -> stop（且可续跑 LOST_KEEP_MS）
  ③ |trans| > MAX_TRANS           -> 立刻 stop（无减速，最像"突然"）
  ④ hit_cross and valid < TRIG    -> 不 stop，但 rows 被截断 -> mt 变小 -> 直冲

本脚本只做纯几何静态扫描，不引入任何"拍的"物理参数（速度/摩擦/惯量）。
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
cross_direction = G["cross_direction"]
shape_out = G["shape_out"]
MIN_ROWS = G["MIN_ROWS"]
MAX_TRANS = G["MAX_TRANS"]
TRIG = G["CORNER_TRIGGER_ROWS"]
EXIT_TRANS = G["CORNER_EXIT_TRANS"]
MX_MAX = G["MX_MAX"]
LINE_HALF = G["LINE_HALF"]

print("参数: MIN_ROWS={} MAX_TRANS={} CORNER_TRIGGER_ROWS={} CORNER_EXIT_TRANS={} "
      "MX_MAX={} LINE_HALF={}".format(MIN_ROWS, MAX_TRANS, TRIG, EXIT_TRANS, MX_MAX, LINE_HALF))


class LineImg(object):
    """竖直切向宽度恒 20px 的曲线（胶带垂直于线方向量是 20px）。"""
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
    """底行横向偏差 e0(px)、底行切线角 beta、曲率 kappa(px/u^2)。"""
    tb = math.tan(math.radians(beta_deg))

    def xc(y):
        u = 239.0 - y
        return 160.0 + e0 + tb * u + kappa * u * u
    return LineImg(xc)


def verdict(rows, hit, trans):
    valid = len(rows)
    if valid == 0:
        return "①STOP 无线"
    if valid < MIN_ROWS and not hit:
        return "②STOP 丢线(可续跑)"
    if abs(trans) > MAX_TRANS:
        return "③STOP 偏出{:+.0f}px".format(trans)
    if hit and valid < TRIG:
        return "④hit截断 mt缩水"
    return "正常"


print("\n" + "=" * 78)
print("A. 纯直道平行偏出：trans 就是横向偏差本身，看多少 px 触发 ③")
print("=" * 78)
print("  e0    valid  T       S       mt     fwd   mx    分支")
for e0 in (0, 20, 40, 55, 60, 61, 70, 80, 100):
    img = para(e0, 0, 0.0)
    rows, hit, cy, jx = find_line(img)
    if not rows:
        print("  {:3d}     0    -       -       -      -     -     {}".format(e0, verdict(rows, hit, 0)))
        continue
    t, s = compute_error(rows)
    mx, mt, fwd = control(t, s)
    print("  {:3d}   {:2d}   {:+6.1f} {:+6.1f}  {:+6.1f} {:5.0f} {:+5.1f}  {}".format(
        e0, len(rows), t, s, mt, fwd, mx, verdict(rows, hit, t)))

print("\n" + "=" * 78)
print("B. 弯道里 trans 的自然取值：车正在过弯，底行必然先偏出去")
print("   kappa=0.045 对应 60 行窗口内横跨约 157px（中急弯）")
print("=" * 78)
print("  kappa  e0   valid  T       S       mt     mx    分支")
for kappa in (0.020, 0.035, 0.045, 0.055):
    for e0 in (0, 15, 30, 45, 60, 75):
        img = para(e0, 0, kappa)
        rows, hit, cy, jx = find_line(img)
        if not rows:
            print("  {:.3f}  {:3d}    0     -       -       -      -    {}".format(
                kappa, e0, verdict(rows, hit, 0)))
            continue
        t, s = compute_error(rows)
        mx, mt, fwd = control(t, s)
        print("  {:.3f}  {:3d}   {:2d}   {:+6.1f} {:+6.1f}  {:+6.1f} {:+5.1f}  {}".format(
            kappa, e0, len(rows), t, s, mt, mx, verdict(rows, hit, t)))

print("\n" + "=" * 78)
print("C. 直角退出后的 400ms 宽限一过，会发生什么")
print("   退出判据允许 |trans| <= CORNER_EXIT_TRANS，然后 MAX_TRANS 接管")
print("=" * 78)
for e0 in (0, 40, 60, 61, 70, 80, 90, 95):
    img = para(e0, 0, 0.0)
    rows, hit, cy, jx = find_line(img)
    t, s = compute_error(rows) if rows else (0, 0)
    print("  退出时 T={:+3.0f}（允许到 ±{:.0f}）→ 宽限结束后: {}".format(
        e0, EXIT_TRANS, verdict(rows, hit, t)))

print("\n" + "=" * 78)
print("D. MX 抢 MT 额度：shape_out 等比缩放后 mt 实际剩多少")
print("=" * 78)
print("  trans  spin   mt请求  mx请求  -> mt实际 mx实际 fwd   损失")
for tr, sp in ((0, 10), (20, 25), (40, 40), (60, 55), (60, 61), (80, 61)):
    mx0, mt0, fwd = control(tr, sp)
    mx1, mt1 = shape_out(mx0, mt0, fwd)
    print("  {:+5.0f}  {:+5.0f}  {:+6.1f}  {:+6.1f}  -> {:+6.1f} {:+6.1f} {:4.0f}   {:+.1f}".format(
        tr, sp, mt0, mx0, mt1, mx1, fwd, mt1 - mt0))

print("\n" + "=" * 78)
print("E. DRIFT 在弯道里会不会触发，触发后 mx 有多大")
print("=" * 78)
DRIFT_ON = G["DRIFT_ON"]
DRIFT_ENTER = G["DRIFT_ENTER"]
HEAD_MIN = G["DRIFT_HEADING_MIN"]
print("  DRIFT_ON={} DRIFT_ENTER={} DRIFT_HEADING_MIN={}".format(DRIFT_ON, DRIFT_ENTER, HEAD_MIN))
print("  trans  spin   mt     heading  |mt|>ENTER  heading>MIN  飘移?  mx")
for tr, sp in ((0, 10), (10, 20), (20, 35), (30, 50), (40, 61), (60, 61), (60, 60)):
    mx, mt, fwd = control(tr, sp)
    heading = abs(sp - tr)
    cond1 = abs(mt) > DRIFT_ENTER
    cond2 = heading >= HEAD_MIN
    print("  {:+5.0f}  {:+5.0f}  {:+5.1f}  {:+6.1f}   {:<10} {:<11} {:<5}  {:+5.1f}".format(
        tr, sp, mt, heading, cond1, cond2, "是" if (cond1 and cond2) else "否", mx))

print("\n" + "=" * 78)
print("F. 关键问题：|trans| 超 60 时，线还在不在画面里？还能不能跟随？")
print("=" * 78)
for e0 in (60, 80, 100, 120, 140, 160):
    img = para(e0, 0, 0.0)
    seed = G["_find_seed"](img, 239)
    rows, hit, cy, jx = find_line(img)
    t, s = compute_error(rows) if rows else (0, 0)
    print("  底行偏差 {:3d}px -> 线绝对 x={:3d}  种子={} valid={:2d} trans={:+.0f} {}".format(
        e0, 160 + e0, seed, len(rows), t,
        "线仍在画面内(占宽{:.0f}%)".format((160 + e0) / 320.0 * 100)))
