# -*- coding: utf-8 -*-
"""spin=55 这个分界到底对应什么：逐 5px 扫 spin，看 mt/s/fwd/R 与是否进 B 区。"""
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


def load(p):
    s = open(p, encoding="utf-8").read().rstrip()
    if s.endswith("main()"):
        s = s[: -len("main()")]
    G = {"__name__": "t"}
    exec(compile(s, p, "exec"), G)
    return G


A = load("_noon_ref.py")       # 13:48 零反转
B = load("main_reverse.py")    # 当前 放开反转
print("零反转: FORWARD={} WHEEL_MIN={} FWD_MIN={}".format(
    A["FORWARD"], A["WHEEL_MIN"], A["FWD_MIN"]))
print("当前  : FORWARD={} WHEEL_MIN={} FWD_MIN={} WHEEL_DEAD={} MX_MAX={}".format(
    B["FORWARD"], B["WHEEL_MIN"], B["FWD_MIN"], B["WHEEL_DEAD"], B["MX_MAX"]))
print()

for trans in (0.0, 40.0):
    print("=" * 78)
    print("trans = {:.0f}".format(trans))
    print("  {:>5} {:>6} {:>6} {:>6} {:>6} {:>7} {:>7} {:>7}".format(
        "spin", "mt", "s", "d", "fwd", "Δfwd", "R/b", "备注"))
    print("  " + "-" * 68)
    prev = None
    for spin in range(0, 161, 5):
        mx, mt, f = B["control"](trans, float(spin))
        s = abs(mx) + abs(mt)
        d = abs(abs(mx) - abs(mt))
        r = f / abs(mt) if abs(mt) > 1 else 0.0
        df = 0.0 if prev is None else f - prev
        note = ""
        # B 区判定（用源码同款公式）
        if s < 0.5:
            note = "直道"
        else:
            b_lo = max(B["FWD_MIN"], d + B["WHEEL_DEAD"])
            b_hi = min(s - B["WHEEL_DEAD"], B["WHEEL_MAX"] - s)
            note = "B区(反转)" if b_lo <= b_hi else "A区(全正转)"
        if abs(df) > 8:
            note += " <<< 跳变"
        print("  {:>5} {:>6.1f} {:>6.1f} {:>6.1f} {:>6.1f} {:>+7.1f} {:>7.2f}  {}".format(
            spin, mt, s, d, f, df, r, note))
        prev = f
    print()

print("=" * 78)
print("两版 fwd 对照（trans=40），看 55 是不是真正的分歧点")
print("  {:>5} {:>9} {:>9} {:>8}".format("spin", "零反转fwd", "当前fwd", "差"))
for spin in range(30, 111, 5):
    fa = A["control"](40.0, float(spin))[2]
    fb = B["control"](40.0, float(spin))[2]
    print("  {:>5} {:>9.1f} {:>9.1f} {:>+8.1f}".format(spin, fa, fb, fb - fa))
