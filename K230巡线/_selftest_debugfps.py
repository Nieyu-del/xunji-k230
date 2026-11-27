# -*- coding: utf-8 -*-
"""回归：DEBUG_FPS 改动前后，control() 的输出必须逐位相同。

从 git 取改动前的版本（HEAD 或指定 commit），与新版本一起 exec，
对 (trans, spin) 全平面抽样逐点比对 mx/mt/fwd 的二进制表示。
"""
import subprocess
import sys
import types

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

REF = "2701e48"          # DEBUG_FPS 改动前的提交


def load(src_text, tag):
    src = src_text.rstrip()
    G = {"__name__": tag}
    exec(compile(src[: -len("main()")], tag, "exec"), G)
    return G


old_src = subprocess.check_output(
    ["git", "show", "%s:K230巡线/main_hybrid.py" % REF], text=True, encoding="utf-8")
new_src = open("main_hybrid.py", encoding="utf-8").read()

O = load(old_src, "old")
N = load(new_src, "new")

# 1) 开关差异
print("=== 开关 ===")
for k in ("DEBUG_DISPLAY", "DEBUG_PRINT", "FPS_EVERY"):
    print("  %-14s 旧=%s 新=%s %s" %
          (k, O.get(k), N.get(k), "" if O.get(k) == N.get(k) else "  <-- 变了"))
print("  %-14s 旧=%s 新=%s" % ("DEBUG_FPS", "<不存在>", N.get("DEBUG_FPS")))

# 2) 常量表逐项比对
print()
print("=== 所有模块级常量的差异 ===")
keys = sorted(set(O) | set(N))
diff = []
for k in keys:
    if k.startswith("__") or callable(O.get(k)) or callable(N.get(k)):
        continue
    if k in ("O", "N"):
        continue
    a, b = O.get(k, "<无>"), N.get(k, "<无>")
    if type(a).__name__.startswith("<") or type(b).__name__.startswith("<"):
        continue
    if a != b:
        diff.append((k, a, b))
if diff:
    for k, a, b in diff:
        print("  %-24s %r -> %r" % (k, a, b))
else:
    print("  （无差异）")

# 3) control() 全平面抽样逐位比对
print()
print("=== control() 输出比对 ===")
OC, NC = O["control"], N["control"]
total = 0
bad = 0
worst = None
for ti in range(-160, 161, 4):
    for si in range(-160, 161, 2):
        a = OC(float(ti), float(si))
        b = NC(float(ti), float(si))
        total += 1
        if a != b:
            bad += 1
            if worst is None:
                worst = (ti, si, a, b)
print("  采样 %d 点，不一致 %d 点" % (total, bad))
if worst:
    print("  首个不一致: trans=%d spin=%d 旧=%r 新=%r" % worst)

# 4) shape_out 单独比对（边界：cap<=0 等）
print()
print("=== shape_out() 比对（含极端入参）===")
OS, NS = O["shape_out"], N["shape_out"]
tot2 = bad2 = 0
for mx in (-200, -150, -30, -22, -1, 0, 1, 22, 30, 150, 200):
    for mt in (-200, -150, -100, -22, 0, 22, 100, 150, 200):
        for fwd in (-10, 0, 60, 64, 86, 100, 140, 150, 160):
            tot2 += 1
            if OS(float(mx), float(mt), float(fwd)) != NS(float(mx), float(mt), float(fwd)):
                bad2 += 1
print("  %d 组，不一致 %d 组" % (tot2, bad2))

print()
print(">>> " + ("通过：控制律逐位不变，改动只影响打印开关。"
               if bad == 0 and bad2 == 0 else "失败：存在数值差异，需复查！"))
