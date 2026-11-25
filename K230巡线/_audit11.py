# -*- coding: utf-8 -*-
"""FWD_MIN 三档对比：R / 跳变 / 弯道占空比。"""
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


def load(fm):
    s = BASE.replace("FWD_MIN = 50 ", "FWD_MIN = {} ".format(fm))
    G = {"__name__": "t"}
    exec(compile(s, "t", "exec"), G)
    return G


def duty(f):
    return 10.0 + abs(f) * 0.8 / 150 * 90


print("  各档 FWD_MIN 在「常见弯」的表现（trans=30）")
print("  {:>5} {:>7} {:>7} {:>7} {:>7} {:>10} {:>8}".format(
    "spin", "R@30", "R@40", "R@44", "R@50", "fwd@40占空", "跳变@40"))
print("  " + "-" * 62)
GS = {fm: load(fm) for fm in (30, 40, 44, 50)}
for spin in (35, 38, 40, 42, 45, 50, 55, 60):
    rs = []
    for fm in (30, 40, 44, 50):
        G = GS[fm]
        mx, mt, f = G["control"](30.0, float(spin))
        rs.append(f / abs(mt) if abs(mt) > 1 else 0)
    G40 = GS[40]
    mx, mt, f40 = G40["control"](30.0, float(spin))
    print("  {:>5} {:>7.2f} {:>7.2f} {:>7.2f} {:>7.2f} {:>9.1f}%".format(
        spin, rs[0], rs[1], rs[2], rs[3], duty(f40)))
print()
print("  跳变点与幅度（trans=30，spin 0..160 逐 1）")
for fm in (30, 40, 44, 50):
    G = GS[fm]
    prev = None
    jumps = []
    for spin in range(0, 161):
        _, _, f = G["control"](30.0, float(spin))
        if prev is not None and abs(f - prev) > 8:
            jumps.append((spin, prev, f))
        prev = f
    print("    FWD_MIN={:<3} {} 处：{}".format(
        fm, len(jumps),
        " ".join("spin{}:{:.0f}->{:.0f}".format(j[0], j[1], j[2]) for j in jumps)))
print()
print("  全网格 |mt| 保留率与 R 均值")
for fm in (30, 40, 44, 50):
    G = GS[fm]
    CTL = G["control"]
    tot = keep = 0.0
    rsum = rn = 0
    for trans in range(-160, 161, 8):
        for spin in range(-160, 161, 4):
            mx, mt, f = CTL(float(trans), float(spin))
            raw = abs(float(spin) * G["K_SPIN"])
            tot += raw
            keep += abs(mt)
            if abs(mt) > 2:
                rsum += f / abs(mt)
                rn += 1
    print("    FWD_MIN={:<3}  mt保留 {:.1f}%   均R {:.2f}b".format(
        fm, 100 * keep / tot, rsum / rn if rn else 0))
