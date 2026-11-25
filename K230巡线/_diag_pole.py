# -*- coding: utf-8 -*-
"""验证解析式能否替代枚举：在「无解区」逐点比较两者选中的 R。"""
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

src = open("main_reverse.py", encoding="utf-8").read().rstrip()
G = {"__name__": "t"}
exec(compile(src[: -len("main()")], "t", "exec"), G)
SHAPE, WD, WMAX = G["shape_out"], G["WHEEL_DEAD"], G["WHEEL_MAX"]
FMIN, FWD = G["FWD_MIN"], G["FORWARD"]


def enum_best(mx, mt):
    best, bf = -1.0, FMIN
    f = FMIN
    while f <= FWD + 1e-6:
        _, t2 = SHAPE(mx, mt, f)
        if abs(t2) > best:
            best, bf = abs(t2), f
        f += 0.5
    return bf


def analytic(mx, mt, s, d):
    avail = WMAX - FMIN
    s_c = s if s < avail else avail
    if d * s_c >= (FMIN + WD) * s:
        return FMIN
    f = ((WD + 1.0) * s + WMAX * d) / (s + d)
    if f < FMIN:
        return FMIN
    if f > FWD:
        return FWD
    return f


print("  {:>6} {:>6} {:>8} {:>8} {:>7} {:>7}".format(
    "mt", "mx", "枚举fwd", "解析fwd", "R枚举", "R解析"))
print("  " + "-" * 50)
rows = []
for mx in (0, 10, 20, 30):
    for mt in range(52, 151, 6):
        s, d = mx + mt, abs(mx - mt)
        # 只测「无解区」：B 区空
        b_lo = max(FMIN, d + WD)
        b_hi = min(s - WD, WMAX - s)
        if b_lo <= b_hi:
            continue
        fe, fa = enum_best(float(mx), float(mt)), analytic(float(mx), float(mt), s, d)
        _, te = SHAPE(mx, mt, fe)
        _, ta = SHAPE(mx, mt, fa)
        re = fe / abs(te) if abs(te) > 1 else 1e9
        ra = fa / abs(ta) if abs(ta) > 1 else 1e9
        rows.append((mx, mt, fe, fa, re, ra))
        print("  {:>6} {:>6} {:>8.1f} {:>8.1f} {:>7.2f} {:>7.2f}".format(
            mt, mx, fe, fa, re, ra))

worse = [r for r in rows if r[5] > r[4] * 1.02]
print()
print("  点位数 {}，解析式比枚举差 >2% 的：{} 个".format(len(rows), len(worse)))
for r in worse[:10]:
    print("    mx={} mt={}  枚举 {:.1f}(R {:.2f}) 解析 {:.1f}(R {:.2f})".format(
        r[0], r[1], r[2], r[4], r[3], r[5]))
