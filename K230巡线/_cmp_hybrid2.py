# -*- coding: utf-8 -*-
"""三版对比：13:48 零反转 / 当前 main_reverse / 混合版 main_hybrid。"""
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


VS = [("13:48 零反转", load("_noon_ref.py")),
      ("当前 reverse", load("main_reverse.py")),
      ("混合 hybrid", load("main_hybrid.py"))]

WD = 22.0
EPS = 1e-6


def wheels(mx, mt, f):
    return (f + mx + mt, f - mx - mt, f - mx + mt, f + mx - mt)


def duty(f):
    return 10.0 + abs(f) * 0.8 / 150 * 90


print("=" * 84)
print("A. 直道与关键点")
print("=" * 84)
print("  {:<14} {:>9} {:>9} {:>9} {:>9}".format("版本", "直道fwd", "直道占空", "s@spin40", "s@spin80"))
for tag, G in VS:
    f0 = G["control"](0.0, 0.0)[2]
    mx40, mt40, _ = G["control"](40.0, 40.0)
    mx80, mt80, _ = G["control"](40.0, 80.0)
    print("  {:<14} {:>9.1f} {:>8.1f}% {:>9.1f} {:>9.1f}".format(
        tag, f0, duty(f0), abs(mx40) + abs(mt40), abs(mx80) + abs(mt80)))

print()
print("=" * 84)
print("B. trans=40 逐档")
print("=" * 84)
hdr = "  {:>5} {:>5}".format("spin", "mt")
for tag, _ in VS:
    hdr += " | {:>7} {:>6}".format("fwd", "R/b")
print(hdr)
for spin in (0, 20, 30, 35, 40, 45, 50, 55, 60, 70, 80, 100, 120, 160):
    row = "  {:>5} {:>5.1f}".format(spin, spin * 0.8 if spin else 0)
    for tag, G in VS:
        mx, mt, f = G["control"](40.0, float(spin))
        r = f / abs(mt) if abs(mt) > 1 else 0
        row += " | {:>7.1f} {:>6.2f}".format(f, r)
    print(row)

print()
print("=" * 84)
print("C. 全网格：fwd 跳变 / 四轮非法 / mt 保留 / R 均值")
print("=" * 84)
print("  {:<14} {:>10} {:>8} {:>10} {:>10} {:>8} {:>8}".format(
    "版本", "Δfwd>8", "最大Δ", "落死区", "超150", "mt保留", "均R"))
for tag, G in VS:
    CTL = G["control"]
    nj = 0
    maxd = 0.0
    bad_low = bad_high = 0
    n = 0
    keep = raw = 0.0
    rsum = rn = 0
    for trans in range(-160, 161, 4):
        prev = None
        for spin in range(-160, 161, 2):
            mx, mt, f = CTL(float(trans), float(spin))
            w = wheels(mx, mt, f)
            n += 1
            if min(abs(v) for v in w) < WD - EPS:
                bad_low += 1
            if max(abs(v) for v in w) > 150 + EPS:
                bad_high += 1
            keep += abs(mt)
            raw += abs(spin * 0.8)
            if abs(mt) > 2:
                rsum += f / abs(mt)
                rn += 1
            if prev is not None:
                d = abs(f - prev)
                maxd = max(maxd, d)
                if d > 8:
                    nj += 1
            prev = f
    print("  {:<14} {:>10} {:>8.0f} {:>9.1f}% {:>9.1f}% {:>7.1f}% {:>8.2f}".format(
        tag, nj, maxd, 100.0 * bad_low / n, 100.0 * bad_high / n,
        100.0 * keep / raw, rsum / rn if rn else 0))

print()
print("=" * 84)
print("D. fwd 跳变点（trans=40，spin 0..160 逐 1）")
print("=" * 84)
for tag, G in VS:
    prev = None
    jumps = []
    for spin in range(0, 161):
        _, _, f = G["control"](40.0, float(spin))
        if prev is not None and abs(f - prev) > 8:
            jumps.append((spin, prev, f))
        prev = f
    print("  {:<14} {} 处：{}".format(
        tag, len(jumps),
        " ".join("spin{}:{:.0f}->{:.0f}".format(j[0], j[1], j[2]) for j in jumps[:6])))


print()
print("=" * 84)
print("E. 非单调（fwd 先降后升）—— 这才是「一顿一顿」的量化指标")
print("=" * 84)
print("  {:<14} {:>8} {:>10} {:>10} {:>10}".format("版本", "反弹次数", "平均反弹", "最大反弹", "占全网格"))
for tag, G in VS:
    CTL = G["control"]
    nb = 0
    tot = 0
    sizes = []
    maxb = 0.0
    for trans in range(-160, 161, 4):
        seq = []
        for spin in range(-160, 161, 1):
            seq.append(CTL(float(trans), float(spin))[2])
        for i in range(1, len(seq) - 1):
            tot += 1
            d1 = seq[i] - seq[i - 1]
            d2 = seq[i + 1] - seq[i]
            if d1 < -1.0 and d2 > 1.0:
                nb += 1
                b = d2 - d1
                sizes.append(b)
                maxb = max(maxb, b)
    avg = sum(sizes) / len(sizes) if sizes else 0
    print("  {:<14} {:>8} {:>10.1f} {:>10.1f} {:>9.3f}%".format(
        tag, nb, avg, maxb, 100.0 * nb / tot))
