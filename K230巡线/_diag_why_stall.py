# -*- coding: utf-8 -*-
"""为什么加速后弯道会「冲一下、停一下」——把每一帧的四轮与车速算出来。

只做开环计算（给定 trans/spin 求 control 输出），不猜车体动力学：
  1. 验证「车体前进速度 == fwd」这条恒等式
  2. 找出内侧轮落进死区的 s 窗口有多宽
  3. 对比 FORWARD=115 / 140 时 fwd 对 s 的斜率
"""
import sys, types

for n in ("media", "media.sensor", "media.display", "media.media"):
    sys.modules[n] = types.ModuleType(n)
mc = types.ModuleType("machine")


class U:
    UART2 = 2; EIGHTBITS = 8; PARITY_NONE = 0; STOPBITS_ONE = 1
    def __init__(self, *a, **k): pass
    def write(self, b): pass


class F:
    UART2_TXD = 1; UART2_RXD = 2
    def set_function(self, *a): pass


mc.UART = U; mc.FPIOA = F
sys.modules["machine"] = mc

src = open("main_hybrid.py", encoding="utf-8").read().rstrip()
G = {"__name__": "t"}
exec(compile(src[: -len("main()")], "t", "exec"), G)
CTL = G["control"]
WD = G["WHEEL_DEAD"]
SCALE = 80.0          # STM32 APP_SPEED_SCALE_PCT
DEAD_PCT = 10.0       # STM32 APP_MOTOR_DEAD_PCT（11.1V 供电）


def duty(cmd):
    """K230 指令 → STM32 实际占空比%（含死区补偿，实测对照表反推）。"""
    return DEAD_PCT + abs(cmd) * (SCALE / 100.0) * (100.0 - DEAD_PCT) / 150.0


print("=" * 76)
print("① 恒等式验证：四轮均值是否恒等于 fwd（麦轮逆解 y 分量）")
print("=" * 76)
print("%8s %8s %8s %8s %8s %8s %8s %10s" %
      ("trans", "spin", "fwd", "LF", "RF", "LR", "RR", "均值-fwd"))
worst = 0.0
for trans in (0.0, 20.0, 45.0, 80.0, -80.0):
    for spin in (0.0, 20.0, 55.0, 90.0, 120.0):
        mx, mt, fwd = CTL(trans, spin)
        lf = fwd + mx + mt
        rf = fwd - mx - mt
        lr = fwd - mx + mt
        rr = fwd + mx - mt
        avg = (lf + rf + lr + rr) / 4.0
        worst = max(worst, abs(avg - fwd))
        if abs(trans) in (0.0, 20.0) and spin in (0.0, 55.0):
            print("%8.1f %8.1f %8.1f %8.1f %8.1f %8.1f %8.1f %10.4f" %
                  (trans, spin, fwd, lf, rf, lr, rr, avg - fwd))
print("\n>>> 全扫描最大偏差 %.10f 点（四轮均值恒等于 fwd，即车体前进速度 = fwd）" % worst)

print()
print("=" * 76)
print("② 内侧轮的死区窗口：s 从 40 扫到 100（trans=20，逐步加深的弯）")
print("=" * 76)
print("%6s %6s %7s %7s %8s %7s %8s %8s %s" %
      ("spin", "s", "fwd", "慢轮cmd", "慢轮duty", "快轮cmd", "快轮duty", "车速%", "内轮状态"))
SW = []
for spin in [i * 2.0 for i in range(0, 71)]:
    mx, mt, fwd = CTL(20.0, spin)
    s = abs(mx) + abs(mt)
    slow = fwd - s
    fast = fwd + s
    st = "停转(死区)" if abs(slow) < WD else ("反转" if slow < 0 else "正转")
    mark = "   <<<" if st == "停转(死区)" else ""
    if st == "停转(死区)":
        SW.append(s)
    print("%6.1f %6.1f %7.1f %7.1f %8.1f %7.1f %8.1f %8.1f %s%s" %
          (spin, s, fwd, slow, duty(slow), fast, duty(fast),
           100.0 * fwd / 140.0, st, mark))
if SW:
    print("\n>>> 内轮卡在死区的 s 窗口: %.1f ~ %.1f（宽 %.1f 点）" %
          (min(SW), max(SW), max(SW) - min(SW)))

print()
print("=" * 76)
print("③ fwd 对 s 的斜率：FORWARD=115 vs 140（trans=0 直道，s 只由 mt 贡献）")
print("=" * 76)
print("%6s %10s %10s %10s" % ("s", "fwd@140", "fwd@115", "斜率@140"))
prev = None
for spin in range(0, 161, 4):
    mx, mt, fwd = CTL(0.0, spin)
    s = abs(mx) + abs(mt)
    f115 = min(115.0, 150.0 - s)
    f140 = min(140.0, 150.0 - s)
    if prev is None or s <= prev[0]:
        sl = ""
    else:
        sl = "%+.3f" % ((f140 - prev[1]) / (s - prev[0]))
    mark = ""
    if s <= 10.0:
        mark = "  <-- min() 还在压，fwd 是常数"
    elif s < 12.0:
        mark = "  <-- 刚脱离 min()，斜率开始 -1"
    print("%6.1f %10.1f %10.1f %10s%s" % (s, f140, f115, sl, mark))
    prev = (s, f140)

print()
print("=" * 76)
print("④ 弯里一次 mx 换向：车速掉多少（trans=20 的真实输出）")
print("=" * 76)
print("%6s %7s %7s %7s %7s %8s %9s" %
      ("spin", "mx", "mt", "s", "fwd", "车速%", "Δ车速%"))
base = None
for spin in [i * 1.0 for i in range(20, 33)]:
    mx, mt, fwd = CTL(20.0, spin)
    s = abs(mx) + abs(mt)
    v = 100.0 * fwd / 140.0
    if base is None:
        base = v
    print("%6.1f %7.1f %7.1f %7.1f %7.1f %8.1f %9s" %
          (spin, mx, mt, s, fwd, v, "" if spin == 20 else "%+.1f" % (v - base),
           ))
    base = v
