# -*- coding: utf-8 -*-
"""极限测试：完全放开死区校验，fwd 只走二次曲线。看跳变 / R / 灰区比例。"""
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

SRC = open("main_reverse.py", encoding="utf-8").read().rstrip()
SRC = SRC[: -len("main()")]

# 1) 把 control 第 4 步的可行性投影换成「只用二次曲线」
OLD = SRC[SRC.index("    mx_c = max(-MX_MAX, min(MX_MAX, mx))"):SRC.index("    # 5. 唯一出口")]
NEW = "    fwd = max(FWD_MIN, min(FORWARD, fwd))\n\n"
G = {"__name__": "free"}
exec(compile(SRC.replace(OLD, NEW), "free", "exec"), G)

# 2) shape_out 去掉死区校验（只留 cap）
OLD2 = G["shape_out"].__code__
src2 = SRC.replace(OLD, NEW)
i = src2.index("    d = abs(abs(mx) - abs(mt))\n    lim = fwd - WHEEL_DEAD")
j = src2.index("    return mx, mt", i)
src2 = src2[:i] + src2[j:]
G2 = {"__name__": "free2"}
exec(compile(src2, "free2", "exec"), G2)

print("  场景 trans=30，逐 2px 扫 spin")
print("  {:>5} {:>7} {:>7} {:>7} {:>7}  四轮（>150 已由 cap 压）".format(
    "spin", "fwd", "mt", "R/b", "Δfwd"))
prev = None
jumps = []
for spin in range(30, 130, 2):
    mx, mt, fwd = G2["control"](30.0, float(spin))
    w = (fwd + mx + mt, fwd - mx - mt, fwd - mx + mt, fwd + mx - mt)
    d = 0.0 if prev is None else fwd - prev
    if prev is not None and abs(d) > 8:
        jumps.append((spin, d))
        mark = " <<<"
    else:
        mark = ""
    if spin % 10 == 0 or mark:
        print("  {:>5} {:>7.1f} {:>7.1f} {:>7.2f} {:>+7.1f}  {}{}".format(
            spin, fwd, mt, fwd / abs(mt) if abs(mt) > 1 else 0, d,
            tuple(round(v) for v in w), mark))
    prev = fwd
print("  跳变：{}".format(jumps if jumps else "无"))

# 灰区统计
grey = tot = 0
for trans in range(-160, 161, 4):
    for spin in range(-160, 161, 4):
        mx, mt, fwd = G2["control"](float(trans), float(spin))
        w = (fwd + mx + mt, fwd - mx - mt, fwd - mx + mt, fwd + mx - mt)
        tot += 1
        if any(abs(v) < 22 for v in w):
            grey += 1
print("  四轮有轮子落灰区(|v|<22)：{} / {} = {:.1f}%".format(grey, tot, 100.0 * grey / tot))
