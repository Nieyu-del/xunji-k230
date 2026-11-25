# -*- coding: utf-8 -*-
"""13:48 版（零反转 main_corner）vs 当前 main_reverse：fwd 轨迹与四轮跳变对比。"""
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


def load(path, cutoff="main()"):
    s = open(path, encoding="utf-8").read().rstrip()
    if s.endswith(cutoff):
        s = s[: -len(cutoff)]
    G = {"__name__": "t"}
    exec(compile(s, path, "exec"), G)
    return G


A = load("_noon_ref.py")          # 13:48 零反转
B = load("main_reverse.py")              # 当前实验版

def wheels(mx, mt, fwd):
    return (fwd + mx + mt, fwd - mx - mt, fwd - mx + mt, fwd + mx - mt)

for tag, G in (("13:48 零反转(main_corner)", A), ("当前 放开反转(main_reverse)", B)):
    CTL = G["control"]
    print("=" * 76)
    print(tag)
    print("  常量: FORWARD={} FWD_MIN={} WHEEL_MIN={} MX_MAX={} CMD_MAX={}".format(
        G["FORWARD"], G["FWD_MIN"], G["WHEEL_MIN"], G["MX_MAX"], G["CMD_MAX"]))
    fs, jump, wjump = [], 0, 0
    maxdf = 0.0
    for trans in range(-160, 161, 4):
        prev = None
        for spin in range(-160, 161, 1):
            mx, mt, f = CTL(float(trans), float(spin))
            fs.append(f)
            w = wheels(mx, mt, f)
            if prev is not None:
                df = abs(f - prev[0])
                maxdf = max(maxdf, df)
                if df > 8:
                    jump += 1
                if max(abs(a - b) for a, b in zip(w, prev[1])) > 40:
                    wjump += 1
            prev = (f, w)
    print("  fwd 范围: [{:.1f}, {:.1f}]  跨度 {:.1f}".format(min(fs), max(fs), max(fs) - min(fs)))
    print("  |Δfwd|>8 的帧: {}  最大单帧跳变: {:.1f}".format(jump, maxdf))
    print("  四轮中任一帧间变化 >40 的帧: {}".format(wjump))
    print()
