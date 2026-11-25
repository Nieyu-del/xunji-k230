# -*- coding: utf-8 -*-
"""验证「额度 cap」的来源：直接从麦轮逆解穷举，看 min/max 轮是否等于 fwd±(|mx|+|mt|)。"""
import itertools, random

WMIN, WMAX = 25, 150


def wheels(mx, fwd, mt):
    x, y, z = mx, fwd, mt
    return [y + x + z, y - x - z, y - x + z, y + x - z]


print("=" * 84)
print("1. 穷举验证：最慢轮 = fwd-(|mx|+|mt|)，最快轮 = fwd+(|mx|+|mt|)")
print("=" * 84)
bad = 0
n = 0
for mx in range(-60, 61, 6):
    for mt in range(-60, 61, 6):
        for fwd in (64, 87, 100, 115):
            w = wheels(mx, fwd, mt)
            span = abs(mx) + abs(mt)
            if abs(min(w) - (fwd - span)) > 1e-9 or abs(max(w) - (fwd + span)) > 1e-9:
                bad += 1
                if bad <= 3:
                    print("  不符 mx={} mt={} fwd={} -> {}".format(mx, mt, fwd, w))
            n += 1
print("  扫了 {} 组，不符 {} 组  {}".format(n, bad, "OK" if bad == 0 else "<<< 公式错"))

print()
print("=" * 84)
print("2. 两个约束怎么变成 cap")
print("=" * 84)
print("  最慢轮 >= 25   ->  fwd - (|mx|+|mt|) >= 25   ->  |mx|+|mt| <= fwd - 25")
print("  最快轮 <= 150  ->  fwd + (|mx|+|mt|) <= 150  ->  |mx|+|mt| <= 150 - fwd")
print()
print("  两条同时成立  ->  |mx|+|mt| <= min(fwd-25, 150-fwd)  =  cap")
print()
print("{:<8} {:>12} {:>12} {:>10} {:>28}".format(
    "fwd", "左式 fwd-25", "右式 150-fwd", "cap", "谁在卡"))
print("-" * 84)
for fwd in (50, 64, 75, 87, 87.5, 92, 100, 115, 125, 140):
    a, b = fwd - WMIN, WMAX - fwd
    cap = min(a, b)
    who = "左侧(慢轮)" if a < b else ("右侧(快轮)" if b < a else "两侧相等=顶点")
    print("{:<8} {:>12} {:>12} {:>10.1f} {:>28}".format(fwd, a, b, cap, who))

print()
print("=" * 84)
print("3. 额度是「加法共享」，不是各自独立上限")
print("=" * 84)
print("急弯 fwd=87 -> cap=62。mt 吃多少，mx 就少多少：")
print()
print("{:<10} {:>10} {:>14} {:>16}".format("mt", "mx可用", "总和", "说明"))
print("-" * 84)
for mt in (0, 16, 24, 32, 40, 45.4, 48.8, 55, 62):
    print("{:<10} {:>10.1f} {:>14.1f} {:>16}".format(
        mt, max(0, 62 - mt), mt + max(0, 62 - mt),
        "直道" if mt == 0 else ("急弯实测量级" if mt == 45.4 else "")))

print()
print("=" * 84)
print("4. 漂移为什么「偷」mt：一次完整的缩放")
print("=" * 84)
fwd = 87.0
cap = min(fwd - WMIN, WMAX - fwd)
mt_raw = 61 * 0.8          # K_SPIN * spin
mx_want = -(0.46 * abs(20 * 0.45) + 0.28 * abs(mt_raw))   # 漂移公式
print("  fwd={} cap={:.1f}".format(fwd, cap))
print("  mt（漂移前）= {:.1f}".format(mt_raw))
print("  漂移想给的 mx = {:.1f}".format(mx_want))
print("  |mx|+|mt| = {:.1f} + {:.1f} = {:.1f}".format(abs(mx_want), mt_raw, abs(mx_want) + mt_raw))
print("  超了 {:.1f}".format(abs(mx_want) + mt_raw - cap))
k = cap / (abs(mx_want) + mt_raw)
print("  等比缩放 k = cap / 总和 = {:.1f}/{:.1f} = {:.4f}".format(cap, abs(mx_want) + mt_raw, k))
print("  最终 mx = {:.1f} x {:.4f} = {:.1f}".format(mx_want, k, mx_want * k))
print("  最终 mt = {:.1f} x {:.4f} = {:.1f}   <- 被从 {:.1f} 削到 {:.1f}，少 {:.1f}".format(
    mt_raw, k, mt_raw * k, mt_raw, mt_raw * k, mt_raw - mt_raw * k))
print()
print("  如果漂移没触发（mx = +9.0）：")
mx_ok = 9.0
print("  |mx|+|mt| = {:.1f} + {:.1f} = {:.1f} <= {:.1f}  不触发缩放，mt 保住 {:.1f}".format(
    abs(mx_ok), mt_raw, abs(mx_ok) + mt_raw, cap, mt_raw))
w = wheels(mx_ok, fwd, mt_raw)
print("  四轮 = [{:.0f} {:.0f} {:.0f} {:.0f}]  最慢轮 {:.0f} >= 25  OK".format(
    *w, min(w)))
