# -*- coding: utf-8 -*-
"""诊断 3：放开零反转要付什么代价 —— 真漂移的轮速与 R。

对比三档：
  A 现状    shape_out 零反转（最慢轮 >= WHEEL_MIN=25）
  B 允许反转 REVERSE_ALLOW=25（最慢轮 >= -25）
  C 完全放开 只受 WHEEL_MAX 约束
"""
import sys, types, math

for n in ('media', 'media.sensor', 'media.display', 'media.media'):
    sys.modules[n] = types.ModuleType(n)
mc = types.ModuleType('machine')


class U:
    UART2 = 2; EIGHTBITS = 8; PARITY_NONE = 0; STOPBITS_ONE = 1

    def __init__(self, *a, **k): pass

    def write(self, b): pass


class F:
    UART2_TXD = 1; UART2_RXD = 2

    def set_function(self, *a): pass


mc.UART = U; mc.FPIOA = F; sys.modules['machine'] = mc

_src = open('main_corner.py', encoding='utf-8').read().rstrip()
M = types.ModuleType('main_corner')
M.__dict__['__name__'] = 'main_corner'
exec(compile(_src[:-len('main()')], 'main_corner.py', 'exec'), M.__dict__)

WMAX = M.WHEEL_MAX


def wheels(mx, fwd, mt):
    x, y, z = mx, fwd, mt
    return [y + x + z, y - x - z, y - x + z, y + x - z]


def fit(mx, mt, fwd, lo):
    """把 (mx,mt,fwd) 压到 最慢轮>=lo 且 最快轮<=WMAX。等比缩 (mx,mt) 优先，不够再降 fwd。"""
    for _ in range(200):
        w = wheels(mx, fwd, mt)
        if min(w) >= lo - 1e-9 and max(w) <= WMAX + 1e-9:
            return mx, mt, fwd, w
        # 先缩转向与横移
        span = abs(mx) + abs(mt)
        ok_lo = fwd - span
        ok_hi = fwd + span
        k = 1.0
        if ok_lo < lo and span > 0:
            k = min(k, (fwd - lo) / span)
        if ok_hi > WMAX and span > 0:
            k = min(k, (WMAX - fwd) / span)
        if k < 1.0:
            mx *= k; mt *= k
        else:
            fwd -= 1.0
        if fwd < 30:
            return mx, mt, fwd, wheels(mx, fwd, mt)
    return mx, mt, fwd, wheels(mx, fwd, mt)


print("=" * 92)
print("放开零反转后，能拿到多大的侧滑角 / 多小的转弯半径")
print("=" * 92)
print("目标侧滑角由 mx = fwd*tan(theta) 给出；mt 保持弯道所需量级。")
print()
hdr = "{:<10} {:<8} {:>7} {:>7} {:>7} {:>8} {:>7} {:>8} {:>9}".format(
    "方案", "目标侧滑", "mx", "mt", "fwd", "最慢轮", "R/b", "实际侧滑", "轮速四元组")
print("-" * 100)

for tag, lo in (("A 现状", M.WHEEL_MIN), ("B 允许-25", -25.0), ("C 全放开", -150.0)):
    for deg in (10, 20, 25, 30):
        # 弯道需求：mt=45.4（急弯），fwd 从 87 起
        mt_want = 45.4
        fwd0 = 87.0
        mx_want = fwd0 * math.tan(math.radians(deg))
        mx, mt, fwd, w = fit(mx_want, mt_want, fwd0, lo)
        R = fwd / mt if mt else 99
        real = math.degrees(math.atan2(mx, fwd))
        print("{:<10} {:>6}° {:>7.1f} {:>7.1f} {:>7.1f} {:>8.1f} {:>7.2f} {:>7.1f}° {:>9}".format(
            tag, deg, mx, mt, fwd, min(w), R, real,
            "[{:>5.0f},{:>5.0f},{:>5.0f},{:>5.0f}]".format(*w)))
    print()

print("=" * 92)
print("结论对照：现状（零反转 + 漂移）vs 关漂移 vs 真漂移")
print("=" * 92)
print("{:<26} {:>8} {:>8} {:>9} {:>10} {:>9}".format(
    "方案", "mt", "fwd", "R/b", "侧滑角", "最慢轮"))
print("-" * 92)

saved = M.DRIFT_ON
M.DRIFT_ON = True
mx, mt, fwd = M.control(20, 61)
w = wheels(mx, fwd, mt)
print("{:<26} {:>8.1f} {:>8.1f} {:>9.2f} {:>9.1f}° {:>9.1f}".format(
    "现状（零反转 + 漂移）", mt, fwd, fwd / mt, math.degrees(math.atan2(mx, fwd)), min(w)))

M.DRIFT_ON = False
mx, mt, fwd = M.control(20, 61)
w = wheels(mx, fwd, mt)
print("{:<26} {:>8.1f} {:>8.1f} {:>9.2f} {:>9.1f}° {:>9.1f}".format(
    "关掉漂移（零反转）", mt, fwd, fwd / mt, math.degrees(math.atan2(mx, fwd)), min(w)))

mx, mt, fwd, w = fit(87 * math.tan(math.radians(25)), 45.4, 87, -150.0)
print("{:<26} {:>8.1f} {:>8.1f} {:>9.2f} {:>9.1f}° {:>9.1f}".format(
    "真漂移 25°（全放开）", mt, fwd, fwd / mt, math.degrees(math.atan2(mx, fwd)), min(w)))
M.DRIFT_ON = saved
