# -*- coding: utf-8 -*-
"""验证三候选是否覆盖了全枚举的最优（步长 0.5）。"""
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
SHAPE, PICK = G["shape_out"], G["_pick_fwd"]
WD, WMAX, FMIN, FWD = G["WHEEL_DEAD"], G["WHEEL_MAX"], G["FWD_MIN"], G["FORWARD"]


def enum_best(mx, mt):
    best, bf = -1.0, FMIN
    f = FMIN
    while f <= FWD + 1e-6:
        _, t2 = SHAPE(mx, mt, f)
        if abs(t2) > best:
            best, bf = abs(t2), f
        f += 0.5
    return bf, best


rows = []
for mx in (0, 5, 10, 15, 20, 25, 30):
    for mt in range(30, 151, 2):
        for sx in (1,):
            s, d = mx + mt, abs(mx - mt)
            b_lo = max(FMIN, d + WD)
            b_hi = min(s - WD, WMAX - s)
            a_lo, a_hi = max(FMIN, s + WD), WMAX - s
            if b_lo <= b_hi or a_lo <= a_hi:
                continue                      # 只在「无解区」
            fp = PICK(float(mx), float(mt), float(s), float(d))
            fe, ke = enum_best(float(mx), float(mt))
            _, kp = SHAPE(mx, mt, fp)
            re = fe / abs(ke) if abs(ke) > 1 else 1e9
            rp = fp / abs(kp) if abs(kp) > 1 else 1e9
            rows.append((mx, mt, fe, fp, re, rp, abs(kp) / abs(ke)))

print("  无解区点位 {} 个".format(len(rows)))
bad = [r for r in rows if r[6] < 0.98]
print("  三候选 mt 保留量 < 全枚举 98% 的：{} 个".format(len(bad)))
for r in bad[:12]:
    print("    mx={:<3} mt={:<4} 枚举 f={:<5.1f} R={:<5.2f} | 三候选 f={:<5.1f} R={:<5.2f} 保留比={:.0f}%".format(
        r[0], r[1], r[2], r[4], r[3], r[5], 100 * r[6]))

rmin = min(r[6] for r in rows) if rows else 1.0
print("  最差保留比：{:.0f}%".format(100 * rmin))
