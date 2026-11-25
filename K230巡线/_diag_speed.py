# -*- coding: utf-8 -*-
"""诊断：直道提速的几种取法，各自的代价。

约束（零反转）：cap = min(fwd-WHEEL_MIN, WHEEL_MAX-fwd) >= |mx|+|mt|
所以 fwd 越高，cap 越小 —— 直道速度和转弯额度共用同一个 WHEEL_MAX。

fwd 的实现：fwd = max(FWD_MIN, FORWARD - K_FWD_MT*|mt|)
要让「弯道 fwd 仍 = 87」，K 必须 = (FORWARD-FWD_MIN)/MT_PEAK，
其中 MT_PEAK = K_SPIN * spin_max = 0.8*61 = 48.8。

本脚本扫不同 FORWARD，检查：
  1. 直道 fwd 与占空比（scale=80 下）
  2. 急弯/中弯的 mt 缩水程度（与当前 FORWARD=92 对比）
  3. 零反转是否越界
"""
import math
import os

WHEEL_MIN = 25
WHEEL_MAX = 150
MX_MAX = 22
K_SPIN = 0.80
SPIN_MAX = 61.0          # spin 实测上限（画面宽 320，中点最多偏 160，等权平均约 61）
MT_PEAK = K_SPIN * SPIN_MAX
K_TRANS = 0.45
SCALE = 80               # STM32 的 APP_SPEED_SCALE_PCT
DEAD = 10                # APP_MOTOR_DEAD_PCT


def duty(cmd, scale=SCALE):
    """cmd → 占空比 %。与 motor.c 的补偿公式一致。"""
    v = abs(cmd) * scale / 100.0
    if v > WHEEL_MAX:
        v = WHEEL_MAX
    if v == 0:
        return 0.0
    return DEAD + v / WHEEL_MAX * (100.0 - DEAD)


def shape_out(mx, mt, fwd):
    mx = max(-MX_MAX, min(MX_MAX, mx))
    mt = max(-100.0, min(100.0, mt))
    cap = min(max(0.0, fwd - WHEEL_MIN), max(0.0, WHEEL_MAX - fwd))
    s = abs(mx) + abs(mt)
    if s <= cap:
        return mx, mt, cap
    if cap <= 0.0:
        return 0.0, 0.0, cap
    k = cap / s
    return mx * k, mt * k, cap


def run(FORWARD, trans, spin):
    mt_raw = 0.0 if abs(spin) < 3.0 else spin * K_SPIN
    mx_raw = trans * K_TRANS
    K = (FORWARD - 87.0) / MT_PEAK
    fwd = max(87.0, FORWARD - K * abs(mt_raw))
    mx, mt, cap = shape_out(mx_raw, mt_raw, fwd)
    return fwd, cap, mx, mt, mt_raw


print("MT_PEAK = {:.1f}（K_SPIN={} × spin上限 {}）".format(MT_PEAK, K_SPIN, SPIN_MAX))
print("\n" + "=" * 84)
print("A. 各 FORWARD 取值：直道速度与占空比")
print("=" * 84)
print("  FORWARD  K_FWD_MT  直道fwd  直道cap  占空比   相对92")
base_duty = duty(92)
for F in (92, 100, 105, 110, 115, 120, 125, 130):
    K = (F - 87.0) / MT_PEAK
    d = duty(F)
    print("  {:7d}  {:8.3f}  {:7d}  {:7d}  {:6.1f}%  {:+.0f}%".format(
        F, K, F, min(F - WHEEL_MIN, WHEEL_MAX - F), d, (d / base_duty - 1) * 100))

print("\n" + "=" * 84)
print("B. 弯道代价：同一个 spin 下，改前/改后的实际 mt")
print("   （mx 按 trans=40 估，急弯里底行通常偏这么多）")
print("=" * 84)
for F in (92, 110, 115, 120, 130):
    row = "  FORWARD={:3d}: ".format(F)
    for spin in (20, 30, 40, 48, 55, 61):
        fwd, cap, mx, mt, mr = run(F, 40, spin)
        row += "spin{:.0f}->mt{:.0f}(fwd{:.0f})  ".format(spin, mt, fwd)
    print(row)

print("\n" + "=" * 84)
print("C. 零反转越界检查（全网格）")
print("=" * 84)
for F in (92, 110, 115, 120, 130):
    K = (F - 87.0) / MT_PEAK
    bad = 0
    n = 0
    worst = 999
    for tt in range(-160, 161, 4):
        for ss in range(-160, 161, 4):
            mt_raw = 0.0 if abs(ss * 1.0) < 3.0 else ss * K_SPIN
            mx_raw = tt * K_TRANS
            fwd = max(87.0, F - K * abs(mt_raw))
            mx, mt, cap = shape_out(mx_raw, mt_raw, fwd)
            w = [fwd + mx + mt, fwd - mx - mt, fwd - mx + mt, fwd + mx - mt]
            n += 1
            if min(w) < WHEEL_MIN - 1e-6 or max(w) > WHEEL_MAX + 1e-6:
                bad += 1
            worst = min(worst, min(w))
    print("  FORWARD={:3d}  {} 组，越界 {}，最慢轮 {:.2f}".format(F, n, bad, worst))

print("\n" + "=" * 84)
print("D. 进弯速度落差（直道 mt=0 -> 急弯 mt=48）")
print("=" * 84)
print("  FORWARD  直道fwd  急弯fwd  一帧落差   占空比落差")
for F in (92, 105, 110, 115, 120, 130):
    K = (F - 87.0) / MT_PEAK
    f_straight = F
    f_turn = max(87.0, F - K * 48.0)
    print("  {:7d}  {:7d}  {:7d}  {:8.1f}   {:.1f} 个百分点".format(
        F, int(f_straight), int(f_turn), f_straight - f_turn,
        duty(f_straight) - duty(f_turn)))
