# -*- coding: utf-8 -*-
"""三版本 fwd 轨迹对比：36435fc(初版) / a5759f9(B区取下界) / 当前(修极弯)"""
import sys, types, subprocess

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

VERS = [("36435fc 初版", "36435fc"), ("a5759f9 B区下界", "a5759f9"), ("722e203 修极弯", "HEAD")]
GS = {}
for tag, rev in VERS:
    src = subprocess.check_output(["git", "show", rev + ":K230巡线/main_reverse.py"],
                                  cwd="..", text=True, encoding="utf-8")
    src = src.rstrip()
    i = src.rfind("main()")
    G = {"__name__": tag}
    exec(compile(src[:i], tag, "exec"), G)
    GS[tag] = G

print("trans = 30（车头偏内侧 30px），spin 20->120 逐 2")
print()
hdr = "  {:>5}".format("spin")
for tag, _ in VERS:
    hdr += " {:>10}".format(tag.split()[0])
hdr += "   {:>9}".format("Δ最大")
print(hdr)
print("  " + "-" * 62)
tracks = {t: [] for t, _ in VERS}
for spin in range(20, 121, 2):
    line = "  {:>5}".format(spin)
    mx_ref = None
    for tag, _ in VERS:
        G = GS[tag]
        mx, mt, fwd = G["control"](30.0, float(spin))
        tracks[tag].append((spin, fwd))
        line += " {:>10.1f}".format(fwd)
    print(line)
print()
for tag, _ in VERS:
    tr = tracks[tag]
    jumps = [(tr[i][0], tr[i][1] - tr[i - 1][1])
             for i in range(1, len(tr)) if abs(tr[i][1] - tr[i - 1][1]) > 8]
    print("  {}: 跳变 {} 处  {}".format(tag, len(jumps),
          ["spin={} Δ{:+.0f}".format(j[0], j[1]) for j in jumps]))
