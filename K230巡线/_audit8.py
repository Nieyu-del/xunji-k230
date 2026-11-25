# -*- coding: utf-8 -*-
"""spin=109/110 的数学机理：c2 的可行性边界 d/s <= ? 以及 f 在 64~86 之间是否真的全落死区。"""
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
SHAPE = G["shape_out"]
WD, WMAX, FMIN = G["WHEEL_DEAD"], G["WHEEL_MAX"], G["FWD_MIN"]

print("一、c2 的可行性条件推导")
print("  c2 解 f - d(150-f)/s = WD  →  f = (WD·s + 150d)/(s+d)")
print("  同时要 f <= (150-WD)/2 = {:.1f}（最慢轮反转）".format((WMAX - WD) * 0.5))
print("  两式相容 ⟺ (WD·s+150d)/(s+d) <= (150-WD)/2")
print("            ⟺ d/s <= (150-2·WD)/(150+2·WD) = {:.6f}".format(
    (WMAX - 2 * WD) / (WMAX + 2 * WD)))
ds_lim = (WMAX - 2 * WD) / (WMAX + 2 * WD)
print("  即 d/s <= {:.4f}；越过它，c2 无解，必须靠 c3（全正转）".format(ds_lim))
print()

print("二、spin=109/110 的实际 s/d（trans=30，mx 被漂移钉死在 -30）")
for spin in (105, 108, 109, 109.5, 110, 111, 115):
    mt = spin * G["K_SPIN"]
    mx = 30.0
    s, d = mx + mt, abs(mx - mt)
    print("  spin={:6.1f}  s={:7.2f} d={:7.2f}  d/s={:.4f}  {}".format(
        spin, s, d, d / s, "c2 可行" if d / s <= ds_lim else "c2 无解 <-- 跳变点"))
print()

print("三、f 在 50~90 之间逐 1 试，看 s=118/d=58 这组有没有可行点")
print("  {:>5} {:>7} {:>7} {:>7} {:>7} {:>7}  {}".format(
    "f", "s'缩后", "d'缩后", "最慢轮", "中间轮", "|mt|", "判定"))
for f in range(50, 91, 2):
    mxo, mto = SHAPE(-30.0, 88.0, float(f))
    cap = min(max(0.0, f + 150), max(0.0, 150 - f))
    k = cap / 118.0 if 118.0 > cap else 1.0
    sp, dp = 118.0 * k, 58.0 * k
    slow, mid = f - sp, f - dp
    ok = min(abs(slow), abs(mid)) >= WD - 1e-6
    print("  {:>5} {:>7.1f} {:>7.1f} {:>7.1f} {:>7.1f} {:>7.1f}  {}".format(
        f, sp, dp, slow, mid, abs(mto), "OK" if ok else "落死区"))
