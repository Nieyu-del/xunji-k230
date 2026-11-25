# -*- coding: utf-8 -*-
"""诊断 2：漂移对「转弯半径」和「侧滑角」的净效果。

零反转下麦轮退化为差速车：
    R = b * fwd / mt        （b = 轮距/2，单位随意，取 b=1）
    侧滑角 = atan(mx / fwd)  （mx 是横向速度指令，fwd 是前向）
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
assert _src.endswith('main()')
M = types.ModuleType('main_corner')
M.__dict__['__name__'] = 'main_corner'
exec(compile(_src[:-len('main()')], 'main_corner.py', 'exec'), M.__dict__)
CC = M.control


def wheels(mx, fwd, mt):
    """麦轮逆解，四个轮子的目标值"""
    x, y, z = mx, fwd, mt
    return y + x + z, y - x - z, y - x + z, y + x - z


print("=" * 84)
print("1. 漂移 ON / OFF：转弯半径 R 与侧滑角")
print("=" * 84)
print("R = b*fwd/mt（零反转下等价 R = b*(快+慢)/(快-慢)）  侧滑 = atan(mx/fwd)")
print()
print("{:<14} {:>7} {:>7} {:>9} {:>9} {:>10} {:>10}".format(
    "场景", "fwd", "mt", "R/b(ON)", "R/b(OFF)", "侧滑ON", "侧滑OFF"))
print("-" * 84)

saved = M.DRIFT_ON
for (t, s) in [(5, 30), (10, 40), (15, 50), (20, 61), (30, 61), (40, 61)]:
    M.DRIFT_ON = True
    mx_on, mt_on, fwd_on = CC(t, s)
    M.DRIFT_ON = False
    mx_off, mt_off, fwd_off = CC(t, s)
    R_on = fwd_on / mt_on if mt_on else 9.99
    R_off = fwd_off / mt_off if mt_off else 9.99
    a_on = math.degrees(math.atan2(mx_on, fwd_on))
    a_off = math.degrees(math.atan2(mx_off, fwd_off))
    print("{:<14} {:>7.1f} {:>7.1f} {:>9.2f} {:>9.2f} {:>9.1f}° {:>9.1f}°".format(
        "T=%d S=%d" % (t, s), fwd_on, mt_on, R_on, R_off, a_on, a_off))
M.DRIFT_ON = saved

print()
print("=" * 84)
print("2. 为什么侧滑角上不去 —— 算术上限，不是参数问题")
print("=" * 84)
print("想让侧滑角到 θ，需要 |mx| = fwd*tan(θ)。但零反转要求 |mx|+|mt| <= cap。")
print("cap 最大就是 62.5（fwd=87.5 的顶点），mt 在急弯就吃掉 45+。")
print()
print("{:<10} {:>8} {:>10} {:>12} {:>12} {:>10}".format(
    "目标侧滑", "需要mx", "cap", "mt占用", "实际可用mx", "能否达到"))
print("-" * 84)
fwd, mt = 87.0, 45.4
cap = min(fwd - M.WHEEL_MIN, M.WHEEL_MAX - fwd)
avail = cap - mt
for deg in (10, 15, 20, 25, 30, 40):
    need = fwd * math.tan(math.radians(deg))
    ok = "能" if need <= avail else "不能（差 %.0f）" % (need - avail)
    print("{:<10} {:>8.1f} {:>10.1f} {:>12.1f} {:>12.1f} {:>10}".format(
        str(deg) + "°", need, cap, mt, avail, ok))

print()
print("=" * 84)
print("3. 真实轮速：漂移到底做了什么（急弯 T=20 S=61）")
print("=" * 84)
for drift, tag in ((False, "漂移 OFF"), (True, "漂移 ON ")):
    M.DRIFT_ON = drift
    mx, mt, fwd = CC(20, 61)
    LF, RF, LR, RR = wheels(mx, fwd, mt)
    print("{:<10} mx={:>6.1f} mt={:>5.1f} fwd={:>5.1f}  ->  LF={:>6.1f} RF={:>6.1f} LR={:>6.1f} RR={:>6.1f}".format(
        tag, mx, mt, fwd, LF, RF, LR, RR))
    print("           R = {:.2f}b   侧滑 = {:.1f}°   最慢轮 {:.1f} (WHEEL_MIN={})".format(
        fwd / mt, math.degrees(math.atan2(mx, fwd)), min(LF, RF, LR, RR), M.WHEEL_MIN))
M.DRIFT_ON = saved

print()
print("=" * 84)
print("4. 漂移系数是按哪个 fwd 折算的")
print("=" * 84)
print("原帖：mx = -1.5|T| - 0.9|S|，straight=300")
print("当前：DRIFT_K_TRANS={} = 1.5 x 92/300 = {:.4f}".format(
    M.DRIFT_K_TRANS, 1.5 * 92 / 300))
print("      DRIFT_K_SPIN ={} = 0.9 x 92/300 = {:.4f}".format(
    M.DRIFT_K_SPIN, 0.9 * 92 / 300))
print("      但 FORWARD 现在是 {}，按 115 折算应是 1.5x115/300={:.4f} / 0.9x115/300={:.4f}".format(
    M.FORWARD, 1.5 * M.FORWARD / 300, 0.9 * M.FORWARD / 300))
print("      -> 漂移系数仍停在 fwd=92 时代，比现在小 {:.0f}%".format(
    (1 - 92.0 / M.FORWARD) * 100))

print()
print("=" * 84)
print("5. 若把漂移系数按 115 折算，会被谁挡住")
print("=" * 84)
k_t, k_s = 1.5 * M.FORWARD / 300, 0.9 * M.FORWARD / 300
print("{:<14} {:>10} {:>10} {:>10} {:>10}".format("场景", "想mx", "MX_MAX", "cap余量", "最终mx"))
print("-" * 84)
for (t, s) in [(10, 40), (15, 50), (20, 61), (30, 61), (40, 61)]:
    mt = s * M.K_SPIN
    want = -(k_t * abs(t * M.K_TRANS) + k_s * abs(mt))
    fwd = max(M.FWD_MIN, M.FORWARD - M.K_FWD_MT * abs(mt))
    cap = min(fwd - M.WHEEL_MIN, M.WHEEL_MAX - fwd)
    left = cap - abs(mt)
    final = max(-M.MX_MAX, min(M.MX_MAX, want))
    final = max(-left, min(left, final))
    print("{:<14} {:>10.1f} {:>10.1f} {:>10.1f} {:>10.1f}".format(
        "T=%d S=%d" % (t, s), want, M.MX_MAX, left, final))
