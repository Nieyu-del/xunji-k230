# -*- coding: utf-8 -*-
"""对比不同 FORWARD 下 fwd 随 spin 的曲线：确认「加速前被 min() 吸收」的判断。"""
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

src = open("main_hybrid.py", encoding="utf-8").read().rstrip()
G = {"__name__": "t"}
exec(compile(src[: -len("main()")], "t", "exec"), G)
CTL = G["control"]

for trans in (20.0, 30.0, 45.0):
    print("\n================ trans=%.0f px ================" % trans)
    print("%6s %7s %7s %8s %8s %8s %8s" %
          ("spin", "mx", "s_out", "fwd@115", "fwd@130", "fwd@140", "140-115"))
    for spin in [i * 2.0 for i in range(4, 36)]:
        row = []
        for fw in (115, 130, 140):
            G["FORWARD"] = fw
            mx, mt, fwd = CTL(trans, spin)
            row.append((mx, mt, fwd))
        mx, mt, _ = row[2]
        s = abs(mx) + abs(mt)
        print("%6.1f %7.1f %7.1f %8.1f %8.1f %8.1f %+8.1f" %
              (spin, mx, s, row[0][2], row[1][2], row[2][2], row[2][2] - row[0][2]))
