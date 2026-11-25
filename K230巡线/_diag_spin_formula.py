# -*- coding: utf-8 -*-
"""验证解析式：B 区入口 spin = (FWD_MIN + WHEEL_DEAD - MX_MAX) / K_SPIN
   （前提：漂移已饱和，|mx| 被钉在 MX_MAX）"""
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

BASE = open("main_reverse.py", encoding="utf-8").read().rstrip()
BASE = BASE[: -len("main()")]
assert "FWD_MIN = 50 " in BASE


def load(fm, mxm=None):
    s = BASE.replace("FWD_MIN = 50 ", "FWD_MIN = {} ".format(fm))
    if mxm is not None:
        s = s.replace("MX_MAX = 30 ", "MX_MAX = {} ".format(mxm))
        assert "MX_MAX = {} ".format(mxm) in s
    G = {"__name__": "t"}
    exec(compile(s, "t", "exec"), G)
    return G


def entry(G):
    SHAPE, CTL = G["shape_out"], G["control"]
    WD, FMIN, WMAX = G["WHEEL_DEAD"], G["FWD_MIN"], G["WHEEL_MAX"]
    MXM, CMDM = G["MX_MAX"], G["CMD_MAX"]
    SEEN = []

    def spy(mx, mt, fwd):
        SEEN.append((mx, mt))
        return SHAPE(mx, mt, fwd)

    for spin in range(0, 200):
        SEEN.clear()
        G["shape_out"] = spy
        CTL(40.0, float(spin))
        G["shape_out"] = SHAPE
        mx, mt = SEEN[0]
        s = abs(max(-MXM, min(MXM, mx))) + abs(max(-CMDM, min(CMDM, mt)))
        d = abs(abs(max(-MXM, min(MXM, mx))) - abs(max(-CMDM, min(CMDM, mt))))
        if max(FMIN, d + WD) <= min(s - WD, WMAX - s) and s > 1:
            return spin
    return None


print("  {:>7} {:>7} {:>9} {:>11} {:>9} {:>7}".format(
    "FWD_MIN", "MX_MAX", "K_SPIN", "公式预测", "实测入口", "差"))
print("  " + "-" * 56)
for fm, mxm in ((30, None), (38, None), (40, None), (45, None), (50, None),
                (50, 22), (50, 26), (50, 34)):
    G = load(fm, mxm)
    ks, mx = G["K_SPIN"], G["MX_MAX"]
    pred = (G["FWD_MIN"] + G["WHEEL_DEAD"] - mx) / ks
    got = entry(G)
    print("  {:>7} {:>7} {:>9.2f} {:>11.1f} {:>9} {:>7}".format(
        fm, mx, ks, pred, got if got is not None else "无",
        "{:+.1f}".format(got - pred) if got is not None else "-"))
