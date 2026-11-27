# -*- coding: utf-8 -*-
"""量化「漂移斜坡宽度」对入弯 fwd 落差的影响（只做开环敏感度，不仿真车体）。"""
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

SRC = open("main_hybrid.py", encoding="utf-8").read().rstrip()
BODY = compile(SRC[: -len("main()")], "t", "exec")


def build(**over):
    """复制一份源码，按需覆盖常量，返回 control()。"""
    src = SRC
    for k, v in over.items():
        import re
        src = re.sub(r"^%s\s*=\s*[-0-9.]+" % k, "%s = %r" % (k, v), src, count=1, flags=re.M)
    G = {"__name__": "t"}
    exec(compile(src[: -len("main()")], "t", "exec"), G)
    return G["control"], G


CASES = [
    ("现在 14/20", dict()),
    ("10/24   ", dict(DRIFT_FADE_MT=10.0, DRIFT_ENTER=24.0)),
    ("10/28   ", dict(DRIFT_FADE_MT=10.0, DRIFT_ENTER=28.0)),
    ("8/30    ", dict(DRIFT_FADE_MT=8.0, DRIFT_ENTER=30.0)),
    ("关漂移  ", dict(DRIFT_ON=False)),
]

print("=" * 78)
print("入弯段 fwd 落差（trans=20，spin 从 16 走到 40）—— 只看开环，不含车体动力学")
print("=" * 78)
print("%10s %9s %9s %9s %9s %9s %9s" %
      ("斜坡", "fwd@spin16", "最低点", "落差", "最大单步", "ds/dspin峰", "稳段fwd"))
for name, over in CASES:
    ctl, G = build(**over)
    seq = [ctl(20.0, s * 0.5)[2] for s in range(32, 81)]   # spin 16~40, 步长 0.5
    top = seq[0]
    low = min(seq)
    drop = top - low
    step = max(abs(seq[i + 1] - seq[i]) for i in range(len(seq) - 1))
    # ds/dspin 峰值（每 0.5px 一点，换算到每 px）
    ss = []
    for s in range(32, 81):
        mx, mt, fwd = ctl(20.0, s * 0.5)
        ss.append(abs(mx) + abs(mt))
    grad = max(abs(ss[i + 1] - ss[i]) / 0.5 for i in range(len(ss) - 1))
    print("%10s %9.1f %9.1f %9.1f %9.1f %9.1f %9.1f" %
          (name, top, low, drop, step, grad, seq[-1]))

print()
print("提示：稳段 fwd 是 spin=40 处的值；它跟斜坡无关，说明改动只影响「进入过程」，")
print("      不影响「弯里稳态」——这正是我们要的。")
