# -*- coding: utf-8 -*-
"""诊断 4：额度守恒到底卡在哪一侧，以及三种改法的完整画像。

约束（不依赖零反转假设，直接从麦轮逆解推）：
  最慢轮 = fwd - (|mx|+|mt|)      最快轮 = fwd + (|mx|+|mt|)
  下限 WHEEL_MIN=25 只在「不许反转」时才约束；上限 WHEEL_MAX=150 永远约束。
所以真正的额度是：
  |mx| + |mt| <= min(fwd - 25, 150 - fwd)   <- 零反转
  |mx| + |mt| <= 150 - fwd                   <- 允许反转（只受上限）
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

WMIN, WMAX, DEAD = M.WHEEL_MIN, M.WHEEL_MAX, 10.0
SCALE = 0.80


def duty(c):
    """指令 -> 占空比%，按 STM32 的 ccr = DEAD + |c|*(100-DEAD)/150，再乘 speed scale"""
    return DEAD + abs(c) * SCALE / WMAX * (100 - DEAD)


def wheels(mx, fwd, mt):
    x, y, z = mx, fwd, mt
    return [y + x + z, y - x - z, y - x + z, y + x - z]


print("=" * 96)
print("1. 额度到底被谁卡住：下限(零反转) vs 上限(WHEEL_MAX)")
print("=" * 96)
print("{:<8} {:>8} {:>10} {:>10} {:>22} {:>10}".format(
    "fwd", "mt", "零反转额度", "只受上限额度", "哪一侧卡住", "哪个才是瓶颈"))
print("-" * 96)
for fwd in (60, 64, 70, 78, 87, 92, 100, 110, 115):
    mt = 45.4
    zero = min(fwd - WMIN, WMAX - fwd)
    upper = WMAX - fwd
    side = "下限" if (fwd - WMIN) < (WMAX - fwd) else "上限"
    print("{:<8} {:>8.1f} {:>10.1f} {:>10.1f} {:>22} {:>10}".format(
        fwd, mt, zero, upper, "零反转时看 " + side,
        "上限" if upper < zero else "—"))

print()
print("=" * 96)
print("2. 四种方案在「急弯 T=20 S=61」下的完整画像")
print("=" * 96)
print("{:<30} {:>7} {:>7} {:>8} {:>9} {:>9} {:>9} {:>18}".format(
    "方案", "mx", "mt", "fwd", "R/b", "侧滑", "占空%", "四轮 [LF RF LR RR]"))
print("-" * 120)


def show(tag, mx, mt, fwd):
    w = wheels(mx, fwd, mt)
    R = fwd / mt if mt else 99
    print("{:<30} {:>7.1f} {:>7.1f} {:>8.1f} {:>9.2f} {:>8.1f}° {:>8.1f} {:>18}".format(
        tag, mx, mt, fwd, R, math.degrees(math.atan2(mx, fwd)), duty(fwd),
        "[{:.0f} {:.0f} {:.0f} {:.0f}]".format(*w)))


saved = M.DRIFT_ON

# P0 现状
M.DRIFT_ON = True
mx, mt, fwd = M.control(20, 61)
show("P0 现状（漂移 ON）", mx, mt, fwd)

# P1 关漂移
M.DRIFT_ON = False
mx1, mt1, fwd1 = M.control(20, 61)
show("P1 关漂移", mx1, mt1, fwd1)
M.DRIFT_ON = saved

# P2 漂移系数按 115 折算
k_t, k_s = 1.5 * M.FORWARD / 300, 0.9 * M.FORWARD / 300
mt2 = 61 * M.K_SPIN
mx2 = -(k_t * abs(20 * M.K_TRANS) + k_s * abs(mt2))
fwd2 = max(M.FWD_MIN, M.FORWARD - M.K_FWD_MT * abs(mt2))
cap2 = min(fwd2 - WMIN, WMAX - fwd2)
mx2 = max(-M.MX_MAX, min(M.MX_MAX, mx2))
s2 = abs(mx2) + abs(mt2)
if s2 > cap2:
    mx2 *= cap2 / s2; mt2 *= cap2 / s2
show("P2 系数按 115 折算", mx2, mt2, fwd2)

# P3 真漂移：主动降 fwd 腾额度 + 允许反转
for target_deg in (20, 25):
    fwd3 = 64.0
    mt3 = 45.4
    mx3 = fwd3 * math.tan(math.radians(target_deg))
    # 只受上限约束
    span = abs(mx3) + abs(mt3)
    if fwd3 + span > WMAX:
        k = (WMAX - fwd3) / span
        mx3 *= k; mt3 *= k
    show("P3 真漂移 %.0f° fwd=64" % target_deg, mx3, mt3, fwd3)

print()
print("=" * 96)
print("3. 关掉漂移后，各弯道场景是否都变好")
print("=" * 96)
print("{:<14} {:>22} {:>22} {:>12}".format(
    "", "漂移 ON", "漂移 OFF", "R 变化"))
print("{:<14} {:>8} {:>7} {:>7} {:>8} {:>7} {:>7} {:>12}".format(
    "场景", "R/b", "侧滑", "占空", "R/b", "侧滑", "占空", ""))
print("-" * 96)
for (t, s) in [(5, 30), (10, 40), (15, 50), (20, 61), (30, 61), (40, 61)]:
    M.DRIFT_ON = True
    a = M.control(t, s)
    M.DRIFT_ON = False
    b = M.control(t, s)
    Ra = a[2] / a[1] if a[1] else 99
    Rb = b[2] / b[1] if b[1] else 99
    print("{:<14} {:>8.2f} {:>6.1f}° {:>7.1f} {:>8.2f} {:>6.1f}° {:>7.1f} {:>11.1f}%".format(
        "T=%d S=%d" % (t, s), Ra, math.degrees(math.atan2(a[0], a[2])), duty(a[2]),
        Rb, math.degrees(math.atan2(b[0], b[2])), duty(b[2]),
        (Rb / Ra - 1) * 100))
M.DRIFT_ON = saved
