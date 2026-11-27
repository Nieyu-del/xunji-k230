# -*- coding: utf-8 -*-
"""对比 5 套漂移斜坡参数：既要压入弯跳变，又不能削掉中弯/救车时的漂移量。"""
import sys, types, re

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

SRC = open("main_hybrid.py", encoding="utf-8").read().rstrip()


def build(**over):
    src = SRC
    for k, v in over.items():
        src = re.sub(r"^%s\s*=\s*[-0-9.]+" % k, "%s = %r" % (k, v), src, count=1, flags=re.M)
    G = {"__name__": "t"}
    exec(compile(src[: -len("main()")], "t", "exec"), G)
    return G["control"]


CASES = [
    ("现 14/20", dict()),
    ("8/30   ", dict(DRIFT_FADE_MT=8.0, DRIFT_ENTER=30.0)),
    ("8/20   ", dict(DRIFT_FADE_MT=8.0, DRIFT_ENTER=20.0)),
    ("10/22  ", dict(DRIFT_FADE_MT=10.0, DRIFT_ENTER=22.0)),
    ("12/24  ", dict(DRIFT_FADE_MT=12.0, DRIFT_ENTER=24.0)),
]

print("=" * 96)
print("A. 入弯过程（trans=20, spin 16->40）：跳变 vs 中弯代价")
print("=" * 96)
print("%9s %9s %9s %12s %12s %12s" %
      ("方案", "max单步", "fwd落差", "spin28的mx", "spin28 fwd", "spin28 R/b"))
base = None
for name, over in CASES:
    ctl = build(**over)
    seq = [ctl(20.0, 16.0 + i * 0.5)[2] for i in range(0, 49)]
    step = max(abs(seq[i + 1] - seq[i]) for i in range(len(seq) - 1))
    drop = seq[0] - min(seq)
    mx28, mt28, f28 = ctl(20.0, 28.0)
    r28 = f28 / mt28 if abs(mt28) > 1 else 0.0
    print("%9s %9.1f %9.1f %12.1f %12.1f %12.2f" %
          (name, step, drop, mx28, f28, r28))

print()
print("=" * 96)
print("B. 救车工况（车已偏 80px、正在猛打方向）：漂移还剩多少")
print("=" * 96)
print("%9s %10s %10s %10s %10s %10s" %
      ("方案", "mx@t80s25", "fwd@t80s25", "对比现版", "mx@t40s30", "fwd@t40s30"))
ref = None
for name, over in CASES:
    ctl = build(**over)
    mx1, mt1, f1 = ctl(80.0, 25.0)
    mx2, mt2, f2 = ctl(40.0, 30.0)
    if ref is None:
        ref = (f1, f2)
    print("%9s %10.1f %10.1f %10s %10.1f %10.1f" %
          (name, mx1, f1, "%+.1f%%" % (100.0 * (f1 - ref[0]) / ref[0]), mx2, f2))

print()
print("=" * 96)
print("C. 全平面（trans -80..80 步5, spin 0..140 步1）：变快的点占多少、最大多少")
print("=" * 96)
print("%9s %10s %10s %14s %14s" %
      ("方案", "变快点数", "占比", "最大+fwd", "最大|Δmx|"))
ref_ctl = build()
for name, over in CASES:
    ctl = build(**over)
    faster = 0
    tot = 0
    wv = (0.0, 0, 0)
    wm = (0.0, 0, 0)
    for trans in range(-80, 81, 5):
        for spin in range(0, 141, 2):
            _, _, f0 = ref_ctl(float(trans), float(spin))
            m1, _, f1 = ctl(float(trans), float(spin))
            tot += 1
            if f1 > f0 + 1e-9:
                faster += 1
            if f1 - f0 > wv[0]:
                wv = (f1 - f0, trans, spin)
            m0, _, _ = ref_ctl(float(trans), float(spin))
            if abs(m1 - m0) > wm[0]:
                wm = (abs(m1 - m0), trans, spin)
    print("%9s %10d %10s %14s %14s" %
          (name, faster, "%.1f%%" % (100.0 * faster / tot),
           "%+.1f@t%d,s%d" % wv, "%.1f@t%d,s%d" % wm))

print()
print("=" * 96)
print("D. 只在「入弯那一段」看 fwd 序列（trans=20，spin 22~34）")
print("=" * 96)
spins = [22 + i * 2 for i in range(7)]
print("%9s" % "方案" + "".join("%7d" % s for s in spins))
for name, over in CASES:
    ctl = build(**over)
    row = [ctl(20.0, float(s))[2] for s in spins]
    print("%9s" % name + "".join("%7.1f" % v for v in row))
