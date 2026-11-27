# -*- coding: utf-8 -*-
"""扫描 control() 的 fwd 与四轮输出，找 (trans, spin) 平面上的不连续点。

判据：沿 spin 轴前进 0.5px（相当于视觉一帧抖动的量级）时，
四轮指令的最大变化。>1.5 点就是可疑台阶 —— 车会在这一点上反复跨进跨出。
"""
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
print("FORWARD=%s FWD_MIN=%s S_ZERO=%s MX_MAX=%s WD=%s\n"
      % (G["FORWARD"], G["FWD_MIN"], G["S_ZERO"], G["MX_MAX"], G["WHEEL_DEAD"]))


def wheels(mx, mt, fwd):
    return (fwd + mx + mt, fwd - mx - mt, fwd - mx + mt, fwd + mx - mt)


SPIN = [i * 0.5 for i in range(0, 241)]      # 0 ~ 120
TRANS = [i * 1.0 for i in range(0, 61)]      # 0 ~ 60
prev = None
jumps = []
for spin in SPIN:
    row = []
    for t in TRANS:
        mx, mt, fwd = CTL(t, spin)
        row.append((fwd, wheels(mx, mt, fwd), abs(mx) + abs(mt)))
    if prev is not None:
        for j, (cur, old) in enumerate(zip(row, prev)):
            dw = max(abs(cur[1][k] - old[1][k]) for k in range(4))
            if dw > 1.5:
                jumps.append((dw, spin, TRANS[j], old[0], cur[0], old[2], cur[2]))
    prev = row

jumps.sort(reverse=True)
print("=== 四轮跳变 >1.5 点（spin 步长 0.5）共 %d 处，取前 25 ===" % len(jumps))
print("%7s %6s %5s | %8s %8s | %8s %8s" %
      ("Δwheel", "spin", "trans", "fwd@前", "fwd@后", "s@前", "s@后"))
for dw, spin, t, f0, f1, s0, s1 in jumps[:25]:
    print("%7.2f %6.1f %5.0f | %8.1f %8.1f | %8.1f %8.1f" % (dw, spin, t, f0, f1, s0, s1))

# fwd 沿 s 的曲线（取几个固定 trans，看 fwd 的形状）
print("\n=== fwd 随 spin 的曲线（trans=30，漂移满舵区）===")
print("%6s %7s %7s %7s %7s %7s" % ("spin", "fwd", "mx", "mt", "s_out", "慢轮"))
last = None
for spin in [i * 2.0 for i in range(0, 61)]:
    mx, mt, fwd = CTL(30.0, spin)
    s = abs(mx) + abs(mt)
    slow = fwd - s
    mark = ""
    if last is not None and abs(fwd - last) > 1.5:
        mark = "  <== fwd 跳 %+.1f" % (fwd - last)
    print("%6.1f %7.1f %7.1f %7.1f %7.1f %7.1f%s" % (spin, fwd, mx, mt, s, slow, mark))
    last = fwd
