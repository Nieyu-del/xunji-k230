# -*- coding: utf-8 -*-
"""放开零反转之后，四个轮子会不会掉进死区？

零反转约束 s = |mx|+|mt| <= fwd-25 其实一石二鸟：
  |B-C| <= B+C = s <= fwd-25  →  fwd-|B-C| >= 25
中间那两个轮子（fwd±(|mx|-|mt|)）也被顺带保护了。
放开之后这条保护没了，必须逐个检查四个轮子。
"""
WMIN_OLD = 25
WMAX = 150
WDEAD = 25
FORWARD = 115
MX, MTPK = 30, 48.8


def wheels(mx, fwd, mt):
    return (fwd + mx + mt, fwd - mx - mt, fwd - mx + mt, fwd + mx - mt)


def bad(w):
    """落在死区 = 轮子拿到的指令不足以转起来"""
    return [x for x in w if -WDEAD < x < WDEAD]


def fwd_quad(mt):
    r = min(1.0, abs(mt) / MTPK)
    return FORWARD - (FORWARD - 45) * r * r


print("=" * 96)
print("放开反转（cap = 150-fwd）后，四轮是否都远离死区｜目标 fwd_min=45, MX_MAX=30")
print("=" * 96)
print("%-22s %6s %6s %6s %6s   %-30s %s" % ("场景", "mx", "mt", "fwd", "s", "四轮", "死区轮"))
print("-" * 96)

CASES = [
    ("直道 T0 S0", 0, 0, 0.0),
    ("缓弯 T20 S25", 20, 25, 9.0),
    ("中弯 T40 S40", 40, 40, 18.0),
    ("急弯 T40 S61 漂移", 40, 61, -30.0),
    ("急弯 T40 S61 不漂移", 40, 61, 18.0),
    ("极弯 T60 S100 漂移", 60, 100, -30.0),
    ("直角盲转", 0, 58, 0.0),
]
for name, T, S, mx in CASES:
    mt = 0.0 if abs(S) < 3 else S * 0.8
    if mx == 0.0 and "盲转" in name:
        fwd = 87.0                      # 直角状态机用的是 CORNER_FWD，不走曲线
        mx = 0.0
    else:
        fwd = fwd_quad(mt)
    s = abs(mx) + abs(mt)
    cap = min(fwd + 150, WMAX - fwd)    # WHEEL_MIN=-150
    if s > cap:
        k = cap / s
        mx, mt, s = mx * k, mt * k, cap
    w = wheels(mx, fwd, mt)
    b = bad(w)
    print("%-22s %6.1f %6.1f %6.1f %6.1f   [%6.1f %6.1f %6.1f %6.1f]  %s"
          % (name, mx, mt, fwd, s, w[0], w[1], w[2], w[3],
             ("!! " + ",".join("%.1f" % x for x in b)) if b else "无"))

print()
print("=" * 96)
print("为什么 mx=0 时会坏：中间两个轮子 = fwd ± (|mx|-|mt|)")
print("=" * 96)
for name, mx, mt, fwd in (("急弯 mt=48.8 mx=0", 0.0, 48.8, 45.0),
                          ("急弯 mt=48.8 mx=18", 18.0, 48.8, 45.0),
                          ("急弯 mt=48.8 mx=30", 30.0, 48.8, 45.0)):
    mid = fwd - abs(abs(mx) - abs(mt))
    slow = fwd - (abs(mx) + abs(mt))
    print("  %-22s |mx|-|mt|=%6.1f  中间轮=%7.1f %s   最慢轮=%7.1f %s"
          % (name, abs(mx) - abs(mt), mid, "死区" if abs(mid) < 25 else "OK",
             slow, "死区" if abs(slow) < 25 else "OK"))

print()
print("=" * 96)
print("反转区可达性：要 |mx|+|mt| 落进 [fwd+25, 150-fwd]，同时 |mx|-|mt| 不能落在 fwd±25")
print("=" * 96)
print("%6s %12s %14s %10s" % ("fwd", "反转区下界", "反转区上界", "宽度"))
print("-" * 50)
for fwd in (30, 40, 45, 50, 55, 60, 62, 70, 87, 115):
    lo, hi = fwd + 25, 150 - fwd
    print("%6d %12d %14d %10s" % (fwd, lo, hi, (hi - lo) if hi >= lo else "空"))
