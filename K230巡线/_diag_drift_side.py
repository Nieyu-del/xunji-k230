# -*- coding: utf-8 -*-
"""拉宽漂移斜坡（14/20 -> 8/30）到底改了什么：逐量对比 mx/mt/fwd/R/w。

重点看三件事，都是「过渡变缓」之外的副作用：
  1. 中弯（spin 25~37.5）漂移权重 wm 从 1 掉到 0.7 以下 -> 漂移量被削
  2. 弯里 |mx| 变小 -> s 变小 -> fwd 变高 -> 弯中车速上升
  3. 缓弯（spin 10~17.5）开始有漂移，只靠 heading 门限挡
"""
import sys, types, re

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

SRC = open("main_hybrid.py", encoding="utf-8").read().rstrip()


def build(**over):
    src = SRC
    for k, v in over.items():
        src = re.sub(r"^%s\s*=\s*[-0-9.]+" % k,
                     "%s = %r" % (k, v), src, count=1, flags=re.M)
    G = {"__name__": "t"}
    exec(compile(src[: -len("main()")], "t", "exec"), G)
    return G["control"], G


OLD, GO = build()
NEW, GN = build(DRIFT_FADE_MT=8.0, DRIFT_ENTER=30.0)
K_SPIN = GO["K_SPIN"]
K_TRANS = GO["K_TRANS"]
MXX = GO["MX_MAX"]
FADE_H = GO["DRIFT_FADE_HEADING"]
HDG_MIN = GO["DRIFT_HEADING_MIN"]
K_T = GO["DRIFT_K_TRANS"]
K_S = GO["DRIFT_K_SPIN"]


def wm_of(mt, lo, hi):
    x = (abs(mt) - lo) / (hi - lo)
    return 0.0 if x < 0 else (1.0 if x > 1 else x)


print("=" * 92)
print("① 漂移权重 wm 随 spin 的变化（wh 另算，w = wm*wh）")
print("=" * 92)
print("%6s %7s %10s %10s %10s %10s" %
      ("spin", "|mt|", "wm@14/20", "wm@8/30", "wh", "w 的变化"))
for spin in (8, 10, 12, 14, 16, 18, 20, 22, 25, 28, 30, 33, 36, 40, 45, 50):
    mt = spin * K_SPIN
    a = wm_of(mt, 14.0, 20.0)
    b = wm_of(mt, 8.0, 30.0)
    hdg = spin - 20.0        # trans 固定 20，用来给 wh 一个真实量级
    wh = (abs(hdg) - FADE_H) / (HDG_MIN - FADE_H)
    wh = 0.0 if wh < 0 else (1.0 if wh > 1 else wh)
    print("%6.0f %7.1f %10.3f %10.3f %10.3f %10s" %
          (spin, mt, a, b, wh,
           "无" if abs(a - b) < 1e-9 and abs(a * wh - b * wh) < 1e-9
           else "w %.3f -> %.3f" % (a * wh, b * wh)))

print()
print("=" * 92)
print("② 同一条弯上的输出对比（trans=20）：mx / mt / fwd / 车速 / R")
print("=" * 92)
print("%6s | %7s %7s %7s %8s | %7s %7s %7s %8s | %8s" %
      ("spin", "mx旧", "mt旧", "fwd旧", "R/b旧", "mx新", "mt新", "fwd新", "R/b新", "Δ车速"))
for spin in (20, 24, 28, 32, 36, 40, 45, 50, 55, 60, 65, 70, 75, 80):
    mx1, mt1, f1 = OLD(20.0, spin)
    mx2, mt2, f2 = NEW(20.0, spin)
    r1 = f1 / mt1 if abs(mt1) > 1e-9 else 0.0
    r2 = f2 / mt2 if abs(mt2) > 1e-9 else 0.0
    print("%6.0f | %7.1f %7.1f %7.1f %8.2f | %7.1f %7.1f %7.1f %8.2f | %8s" %
          (spin, mx1, mt1, f1, r1, mx2, mt2, f2, r2,
           "%+.1f%%" % (100.0 * (f2 - f1) / f1) if abs(f1) > 1e-9 else "-"))

print()
print("=" * 92)
print("③ 全平面统计（trans -80..80 步长 5, spin 0..140 步长 1）")
print("=" * 92)
worst_v = (0.0, 0, 0)
worst_r = (0.0, 0, 0)
worst_mx = (0.0, 0, 0)
faster = 0
slower = 0
total = 0
for trans in range(-80, 81, 5):
    for spin in range(0, 141, 1):
        mx1, mt1, f1 = OLD(float(trans), float(spin))
        mx2, mt2, f2 = NEW(float(trans), float(spin))
        total += 1
        if f2 > f1 + 1e-9:
            faster += 1
        elif f2 < f1 - 1e-9:
            slower += 1
        dv = abs(f2 - f1)
        if dv > worst_v[0]:
            worst_v = (dv, trans, spin)
        if abs(mt1) > 5 and abs(mt2) > 5:
            dr = abs(f2 / mt2 - f1 / mt1)
            if dr > worst_r[0]:
                worst_r = (dr, trans, spin)
        dm = abs(mx2 - mx1)
        if dm > worst_mx[0]:
            worst_mx = (dm, trans, spin)
print("采样点 %d，其中变快 %d (%.1f%%)、变慢 %d (%.1f%%)、相同 %d" %
      (total, faster, 100.0 * faster / total, slower, 100.0 * slower / total,
       total - faster - slower))
print("最大 fwd 变化: %+.1f 点 @ trans=%d spin=%d" % worst_v)
print("最大 |mx| 变化: %.1f 点 @ trans=%d spin=%d" % worst_mx)
print("最大 |ΔR/b| : %.2f @ trans=%d spin=%d" % worst_r)

print()
print("=" * 92)
print("④ 直道斜走（heading 大）时会不会被带出漂移：trans=0, spin 10~17")
print("=" * 92)
print("%6s %8s %8s %8s %8s %8s" % ("spin", "heading", "wh", "mx旧", "mx新", "Δmx"))
for spin in (8, 10, 12, 14, 16, 17, 18):
    mx1, _, _ = OLD(0.0, float(spin))
    mx2, _, _ = NEW(0.0, float(spin))
    hdg = spin - 0.0
    wh = (abs(hdg) - FADE_H) / (HDG_MIN - FADE_H)
    wh = 0.0 if wh < 0 else (1.0 if wh > 1 else wh)
    print("%6.0f %8.1f %8.3f %8.1f %8.1f %8.1f" %
          (spin, hdg, wh, mx1, mx2, mx2 - mx1))
