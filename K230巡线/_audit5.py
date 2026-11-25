# -*- coding: utf-8 -*-
"""_pick_fwd 的「三候选 vs 全枚举」覆盖度，在 FWD_MIN=50 下重验。"""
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
G = {"__name__": "a"}
exec(compile(src[: -len("main()")], "a", "exec"), G)
SHAPE, PICK = G["shape_out"], G["_pick_fwd"]
WD, WMAX, FMIN, FWD0 = G["WHEEL_DEAD"], G["WHEEL_MAX"], G["FWD_MIN"], G["FORWARD"]

def full_best(mx, mt):
    best, bf = -1.0, FMIN
    f = FMIN
    while f <= FWD0 + 1e-9:
        _, t2 = SHAPE(mx, mt, f)
        if abs(t2) > best:
            best, bf = abs(t2), f
        f += 0.5
    return bf, best

rows = []
for mx in (0, 5, 10, 15, 20, 25, 30):
    for mt in range(30, 151, 2):
        s, d = mx + mt, abs(mx - mt)
        b_lo = max(FMIN, d + WD)
        b_hi = min(s - WD, WMAX - s)
        a_lo = max(FMIN, s + WD)
        a_hi = WMAX - s
        if b_lo <= b_hi or a_lo <= a_hi:
            continue                              # 只看无解区
        fp = PICK(float(mx), float(mt), float(s), float(d))
        _, kp = SHAPE(mx, mt, fp)
        fe, ke = full_best(float(mx), float(mt))
        rows.append((mx, mt, fp, abs(kp), fe, abs(ke), s))

print("无解区点位：{} 个".format(len(rows)))
bad = [r for r in rows if r[3] < r[5] * 0.98]
print("三候选 |mt| < 全枚举 98% 的：{} 个".format(len(bad)))
for r in sorted(bad, key=lambda x: x[3] / x[5] if x[5] else 1)[:10]:
    print("    mx={:<3} mt={:<4} s={:<4} 三候选 f={:<5.1f} |mt|={:<5.1f} | 枚举 f={:<5.1f} |mt|={:<5.1f} 保留 {:.0f}%".format(
        r[0], r[1], r[6], r[2], r[3], r[4], r[5], 100 * r[3] / r[5]))
if rows:
    print("最差保留比：{:.0f}%".format(100 * min(r[3] / r[5] if r[5] else 1 for r in rows)))

# 无解区占比（按 spin 分档）
print()
print("无解区（走 _pick_fwd）的比例 vs |spin|")
bands = {}
for trans in range(-160, 161, 4):
    for spin in range(-160, 161, 4):
        key = abs(spin) // 20 * 20
        bands.setdefault(key, [0, 0])
        bands[key][1] += 1
        # 复算 s/d
        mx0 = G["control"](float(trans), float(spin))[0]  # 只为了拿到量级，不准
for k in sorted(bands):
    print("  |spin| {:>3}-{:<3}".format(k, k + 19), end="")
    print()
