# -*- coding: utf-8 -*-
"""实验版自检：放开反转后，四轮是否全部躲开死区、快轮是否守 150。"""
import sys, types

for n in ("media", "media.sensor", "media.display", "media.media"):
    sys.modules[n] = types.ModuleType(n)
mc = types.ModuleType("machine")


class U:
    UART2 = 2
    EIGHTBITS = 8
    PARITY_NONE = 0
    STOPBITS_ONE = 1

    def __init__(self, *a, **k):
        pass

    def write(self, b):
        pass


class F:
    UART2_TXD = 1
    UART2_RXD = 2

    def set_function(self, *a):
        pass


mc.UART = U
mc.FPIOA = F
sys.modules["machine"] = mc

src = open("main_reverse.py", encoding="utf-8").read().rstrip()
assert src.endswith("main()")
G = {"__name__": "t"}
exec(compile(src[: -len("main()")], "main_reverse.py", "exec"), G)

ctl, WMAX, WDEAD = G["control"], G["WHEEL_MAX"], G["WHEEL_DEAD"]
MX_MAX, CMD_MAX = G["MX_MAX"], G["CMD_MAX"]


def wheels(mx, fwd, mt):
    return (fwd + mx + mt, fwd - mx - mt, fwd - mx + mt, fwd + mx - mt)


print("=" * 86)
print("一、全网格：四个轮子是否有落在死区 / 是否超 150")
print("=" * 86)
bad_dead = []
bad_max = []
n = 0
for T in range(-60, 61, 3):
    for S in range(-61, 62, 3):
        mx, mt, fwd = ctl(T, S)
        w = wheels(mx, fwd, mt)
        n += 1
        if max(w) > WMAX + 1e-6:
            bad_max.append((T, S, mx, mt, fwd, max(w)))
        for x in w:
            if -WDEAD + 1e-6 < x < WDEAD - 1e-6:
                bad_dead.append((T, S, mx, mt, fwd, x, w))
                break
print("  组合 %d 组" % n)
print("  快轮越过 WHEEL_MAX : %d 组 %s" % (len(bad_max), "OK" if not bad_max else "!!"))
print("  有轮子落在死区     : %d 组 %s" % (len(bad_dead), "OK" if not bad_dead else "!!"))
if bad_dead[:3]:
    for b in bad_dead[:3]:
        print("     T=%d S=%d mx=%.1f mt=%.1f fwd=%.1f 死区轮=%.1f 四轮=%s"
              % (b[0], b[1], b[2], b[3], b[4], b[5], ["%.1f" % x for x in b[6]]))

print()
print("=" * 86)
print("二、典型场景输出与转弯半径（实验版 vs 主版本）")
print("=" * 86)
print("%-20s %-34s %-34s" % ("场景", "实验版 mx/mt/fwd  R", "主版本 mx/mt/fwd  R"))
print("-" * 86)

src2 = open("main_corner.py", encoding="utf-8").read().rstrip()
G2 = {"__name__": "t2"}
exec(compile(src2[: -len("main()")], "main_corner.py", "exec"), G2)
ctl2 = G2["control"]

for name, T, S in (("直道", 0, 0), ("缓弯 T20 S25", 20, 25), ("中弯 T40 S40", 40, 40),
                   ("急弯 T40 S61", 40, 61), ("急弯 T20 S61", 20, 61),
                   ("极弯 T60 S100", 60, 100)):
    mx, mt, fwd = ctl(T, S)
    mx2, mt2, fwd2 = ctl2(T, S)
    R = fwd / abs(mt) if abs(mt) > 1e-6 else float("inf")
    R2 = fwd2 / abs(mt2) if abs(mt2) > 1e-6 else float("inf")
    print("%-20s %-34s %-34s" % (
        name,
        "mx%+6.1f mt%6.1f f%5.1f  R=%5.2fb" % (mx, mt, fwd, R),
        "mx%+6.1f mt%6.1f f%5.1f  R=%5.2fb" % (mx2, mt2, fwd2, R2)))

print()
print("=" * 86)
print("三、90 度弯通过时间  1.571*R/v（越小越快）")
print("=" * 86)
for name, T, S in (("缓弯 T20 S25", 20, 25), ("中弯 T40 S40", 40, 40), ("急弯 T40 S61", 40, 61)):
    mx, mt, fwd = ctl(T, S)
    mx2, mt2, fwd2 = ctl2(T, S)
    t1 = 1.5708 * (fwd / abs(mt)) / fwd if abs(mt) > 1e-6 else 0
    t2 = 1.5708 * (fwd2 / abs(mt2)) / fwd2 if abs(mt2) > 1e-6 else 0
    print("  %-16s 实验 %.4f b*s  主版 %.4f b*s   变化 %+.1f%%"
          % (name, t1, t2, (t1 / t2 - 1) * 100 if t2 else 0))

print()
print("=" * 86)
print("四、直道 / 缓弯有没有被拖慢（占空比）")
print("=" * 86)


def duty(c):
    return 10.0 + (abs(c) * 0.8 / 150.0) * 90.0


for name, T, S in (("直道", 0, 0), ("缓弯 T20 S25", 20, 25), ("中弯 T40 S40", 40, 40),
                   ("急弯 T40 S61", 40, 61)):
    _, _, f1 = ctl(T, S)
    _, _, f2 = ctl2(T, S)
    print("  %-16s 实验 fwd%6.1f (%.1f%%)   主版 fwd%6.1f (%.1f%%)"
          % (name, f1, duty(f1), f2, duty(f2)))
