# -*- coding: utf-8 -*-
"""定位 fwd 单帧跳变的具体位置（逐帧打印 >2 的地方）。"""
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

for trans in (20.0, 30.0):
    print("\n======== trans=%.0f ========" % trans)
    print("%6s %7s %7s %7s %7s %7s %8s %8s" %
          ("spin", "mx", "mt", "s_out", "fwd", "快轮", "Δfwd", "分支"))
    prev = None
    for spin in [i * 1.0 for i in range(0, 95)]:
        mx, mt, fwd = CTL(trans, spin)
        s = abs(mx) + abs(mt)
        fast = fwd + s
        d = abs(abs(mx) - abs(mt))
        # 判断走了哪个分支
        if s <= 64.0:
            br = "A零反转"
        else:
            b_lo = max(60.0, d + 22.0)
            b_hi = min(s - 22.0, 150.0 - s)
            if b_lo <= b_hi:
                br = "B软过渡"
            elif 150.0 - s >= 60.0:
                br = "C孔区"
            else:
                br = "D_pick_fwd"
        df = "" if prev is None else "%+.1f" % (fwd - prev)
        flag = ""
        if prev is not None and abs(fwd - prev) > 2.0:
            flag = "  <<<<<<"
        print("%6.1f %7.1f %7.1f %7.1f %7.1f %7.1f %8s %8s%s" %
              (spin, mx, mt, s, fwd, fast, df, br, flag))
        prev = fwd
