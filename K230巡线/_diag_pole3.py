# -*- coding: utf-8 -*-
"""连续性：spin 逐 1 像素扫过，看 fwd / mt / R 有没有断崖。"""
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
CTL = G["control"]

for trans in (0.0, 25.0):
    print("  trans = {:+.0f}   （|Δ| 是与前一像素的跳变）".format(trans))
    print("  {:>5} {:>7} {:>7} {:>7} {:>8} {:>8}".format(
        "spin", "fwd", "mt", "R/b", "Δfwd", "ΔR"))
    prev = None
    big = []
    for spin in range(60, 161):
        mx, mt, fwd = CTL(trans, float(spin))
        r = fwd / abs(mt) if abs(mt) > 1 else 0.0
        if prev is None:
            print("  {:>5} {:>7.1f} {:>7.1f} {:>7.2f}".format(spin, fwd, mt, r))
        else:
            df, dr = fwd - prev[0], r - prev[1]
            flag = ""
            if abs(df) > 10:
                flag = "  <-- fwd 断崖"
                big.append((spin, df, dr))
            if spin % 5 == 0 or abs(df) > 10:
                print("  {:>5} {:>7.1f} {:>7.1f} {:>7.2f} {:>+8.1f} {:>+8.2f}{}".format(
                    spin, fwd, mt, r, df, dr, flag))
        prev = (fwd, r)
    print("    断崖（|Δfwd|>10）：{} 处 {}".format(
        len(big), [b[0] for b in big]))
    print()
