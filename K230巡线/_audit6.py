# -*- coding: utf-8 -*-
"""fwd 连续性与 _pick_fwd 调用分布（FWD_MIN=50 现状）。"""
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
PICKCALL = [0]

def spy(mx, mt, fwd):
    PICKCALL[0] += 1
    return SHAPE(mx, mt, fwd)
G["shape_out"] = spy
CTL = G["control"]

print("一、每帧 shape_out 调用次数分布（>1 说明走了 _pick_fwd）")
band = {}
for trans in range(-160, 161, 4):
    for spin in range(-160, 161, 4):
        PICKCALL[0] = 0
        CTL(float(trans), float(spin))
        k = abs(spin) // 20 * 20
        band.setdefault(k, [0, 0])
        band[k][1] += 1
        if PICKCALL[0] > 1:
            band[k][0] += 1
print("  {:>10} {:>10} {:>9}".format("|spin|", "走试算", "占比"))
for k in sorted(band):
    a, b = band[k]
    print("  {:>4}-{:<5} {:>10} {:>8.1f}%".format(k, min(k + 19, 160), a, 100.0 * a / b if b else 0))

print()
print("二、fwd 逐像素轨迹（trans=0 / 30 / 60），只打跳变")
for trans in (0.0, 30.0, 60.0):
    prev = None
    jumps = []
    for spin in range(0, 161):
        _, _, f = CTL(trans, float(spin))
        if prev is not None and abs(f - prev) > 8:
            jumps.append((spin, prev, f))
        prev = f
    print("  trans={:>4.0f}  跳变 {} 处：{}".format(
        trans, len(jumps),
        " ".join("spin{}:{:.0f}->{:.0f}".format(j[0], j[1], j[2]) for j in jumps[:8])))
