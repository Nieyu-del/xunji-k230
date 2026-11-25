# -*- coding: utf-8 -*-
"""用 shape_out 探针拿到 control 第4步真正用的 s_est / d_est，找 B 区入口 spin。
   （外部用压缩后的 mx/mt 复算会失真，必须读第4步的输入）"""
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
SHAPE, CTL = G["shape_out"], G["control"]
WD, FMIN, WMAX, MXM, CMDM = (G["WHEEL_DEAD"], G["FWD_MIN"], G["WHEEL_MAX"],
                             G["MX_MAX"], G["CMD_MAX"])

SEEN = []
def spy(mx, mt, fwd):
    SEEN.append((mx, mt, fwd))
    return SHAPE(mx, mt, fwd)

# control 内部会调 shape_out 1 次（正常）或 4 次（走 _pick_fwd）。
# 第 4 步用的是第一个 shape_out 的输入；出口是最后一个。
def probe(trans, spin):
    SEEN.clear()
    G["shape_out"] = spy
    out = CTL(trans, spin)
    G["shape_out"] = SHAPE
    mx, mt, fwd = SEEN[0]
    s = abs(max(-MXM, min(MXM, mx))) + abs(max(-CMDM, min(CMDM, mt)))
    d = abs(abs(max(-MXM, min(MXM, mx))) - abs(max(-CMDM, min(CMDM, mt))))
    return s, d, out, len(SEEN)


print("B 区入口的 spin，随 trans 怎么漂（FWD_MIN=50，门槛 s>=72）")
print("  {:>7} {:>10} {:>10} {:>9} {:>9}".format(
    "trans", "入口spin", "入口s", "入口fwd", "入口R/b"))
print("  " + "-" * 50)
ents = []
for trans in (-80, -60, -40, -20, 0, 20, 40, 60, 80):
    hit = None
    for spin in range(0, 161):
        s, d, out, n = probe(float(trans), float(spin))
        b_lo = max(FMIN, d + WD)
        b_hi = min(s - WD, WMAX - s)
        if b_lo <= b_hi and s > 1:
            hit = (spin, s, out[2], out[2] / abs(out[1]) if abs(out[1]) > 1 else 0)
            break
    if hit:
        ents.append(hit[0])
        print("  {:>7} {:>10} {:>10.1f} {:>9.1f} {:>9.2f}".format(
            trans, hit[0], hit[1], hit[2], hit[3]))
    else:
        print("  {:>7} {:>10} {:>10} {:>9} {:>9}".format(trans, "无", "-", "-", "-"))
if ents:
    print()
    print("  入口 spin 范围：{} ~ {}（跨度 {}）".format(min(ents), max(ents), max(ents) - min(ents)))
