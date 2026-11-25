# -*- coding: utf-8 -*-
"""全网格：fwd 的帧间跳变统计（逐 1px 扫 spin），漂移开/关对比。"""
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


def load(drift_on):
    s = BASE.replace("DRIFT_ON = True ", "DRIFT_ON = {} ".format(drift_on))
    assert "DRIFT_ON = {} ".format(drift_on) in s
    G = {"__name__": "t"}
    exec(compile(s, "t", "exec"), G)
    return G


for drift_on in (True, False):
    G = load(drift_on)
    CTL = G["control"]
    n_pairs = 0
    n_jump = 0
    size = []
    spots = {}
    for trans in range(-160, 161, 4):
        prev = None
        for spin in range(-160, 161, 1):
            _, _, fwd = CTL(float(trans), float(spin))
            if prev is not None:
                n_pairs += 1
                d = fwd - prev
                if abs(d) > 8:
                    n_jump += 1
                    size.append(abs(d))
                    if abs(spin) >= 20:
                        key = abs(trans) // 20 * 20
                        spots[key] = spots.get(key, 0) + 1
            prev = fwd
    size.sort()
    print("DRIFT_ON = {:<5}  相邻帧 {} 组 | |Δfwd|>8 的 {} 组 ({:.2f}%)".format(
        drift_on, n_pairs, n_jump, 100.0 * n_jump / n_pairs))
    if size:
        print("   跳变幅度：中位 {:.0f} / 90分位 {:.0f} / 最大 {:.0f}".format(
            size[len(size) // 2], size[int(len(size) * 0.9)], size[-1]))
        print("   集中在 |trans| 段：{}".format(
            dict(sorted(spots.items())[:8])))
    print()

# 关漂移后，普通弯与极弯的 R 对比
print("  关漂移后的 R/b 对照（trans=30）")
print("  {:>5} {:>6} {:>6} {:>7} {:>7}".format("spin", "开(现)", "关", "R开", "R关"))
for spin in (30, 40, 50, 60, 70, 80, 90, 100, 120, 160):
    row = []
    for drift_on in (True, False):
        G = load(drift_on)
        mx, mt, fwd = G["control"](30.0, float(spin))
        row.append((fwd, fwd / abs(mt) if abs(mt) > 1 else 0))
    print("  {:>5} {:>6.1f} {:>6.1f} {:>7.2f} {:>7.2f}".format(
        spin, row[0][0], row[1][0], row[0][1], row[1][1]))
