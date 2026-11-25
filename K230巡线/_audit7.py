# -*- coding: utf-8 -*-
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
SHAPE, CTL = G["shape_out"], G["control"]
WD, WMAX, FMIN = G["WHEEL_DEAD"], G["WHEEL_MAX"], G["FWD_MIN"]

def wheels(mx, mt, fwd):
    return (fwd + mx + mt, fwd - mx - mt, fwd - mx + mt, fwd + mx - mt)

print("trans=30，spin 104~116 逐 1")
print("  {:>5} {:>7} {:>7} {:>7} {:>6} {:>6} {:>6} {:>7}  四轮".format(
    "spin", "mx", "mt", "fwd", "s_raw", "d", "R/b", "占空比%"))
for spin in range(104, 117):
    mx, mt, fwd = CTL(30.0, float(spin))
    # 反推 raw（未缩）的 s/d：从 fwd 与输出反算不准，直接打结果
    s = abs(mx) + abs(mt)
    d = abs(abs(mx) - abs(mt))
    w = wheels(mx, mt, fwd)
    duty = 10.0 + abs(fwd) * 0.8 / 150 * 90
    print("  {:>5} {:>7.1f} {:>7.1f} {:>7.1f} {:>6.1f} {:>6.1f} {:>6.2f} {:>7.1f}  {}".format(
        spin, mx, mt, fwd, s, d, fwd / abs(mt) if abs(mt) > 1 else 0,
        duty, tuple(round(v) for v in w)))

print()
print("同一段看 |mt| 保留：raw mt = spin*K_SPIN = spin*{:.2f}".format(G["K_SPIN"]))
for spin in range(104, 117):
    mx, mt, fwd = CTL(30.0, float(spin))
    raw = spin * G["K_SPIN"]
    print("  spin={:>4}  raw_mt={:6.1f}  实际={:6.1f}  保留={:5.1f}%".format(
        spin, raw, abs(mt), 100 * abs(mt) / raw))
