# -*- coding: utf-8 -*-
"""把 shape_out 的两道关卡拆开：谁在砍 mt —— cap(快轮超150) 还是 死区？
   复算 k1/k2 并与源码输出断言一致，避免归因错。
"""
import sys, types

for n in ("media", "media.sensor", "media.display", "media.media"):
    sys.modules[n] = types.ModuleType(n)
mc = types.ModuleType("machine")


class U:
    UART2 = 2
    EIGHTBITS = 8
    PARITY_NONE = 0
    STOPBITS_ONE = 1

    def __init__(self, *a, **k):
        pass

    def write(self, b):
        pass


class F:
    UART2_TXD = 1
    UART2_RXD = 2

    def set_function(self, *a):
        pass


mc.UART = U
mc.FPIOA = F
sys.modules["machine"] = mc

SRC = open("main_reverse.py", encoding="utf-8").read().rstrip()
assert SRC.endswith("main()")
SRC = SRC[: -len("main()")]
G = {"__name__": "t"}
exec(compile(SRC, "main_reverse.py", "exec"), G)

WMAX, WMIN, WDEAD = G["WHEEL_MAX"], G["WHEEL_MIN"], G["WHEEL_DEAD"]
FWD_MIN, MX_MAX, CMD_MAX = G["FWD_MIN"], G["MX_MAX"], G["CMD_MAX"]
CTL, K_SPIN = G["control"], G["K_SPIN"]

BAD = [0]


def spy(mx, mt, fwd):
    """复算 shape_out，返回 (out, k1_cap, k2_dead)。"""
    mxc = max(-MX_MAX, min(MX_MAX, mx))
    mtc = max(-CMD_MAX, min(CMD_MAX, mt))
    cap = min(max(0.0, fwd - WMIN), max(0.0, WMAX - fwd))
    s = abs(mxc) + abs(mtc)
    k1 = 1.0
    if cap > 0 and s > cap:
        k1 = cap / s
        s = cap
    x, t = mxc * k1, mtc * k1
    d = abs(abs(x) - abs(t))
    lim = fwd - WDEAD
    k2 = 1.0
    safe_a = s <= lim
    safe_b = (s >= fwd + WDEAD) and (d <= lim or d >= fwd + WDEAD)
    if not (safe_a or safe_b) and lim > 1e-6:
        k2 = lim / s
        x *= k2
        t *= k2
    out = (x, t) if cap > 0 else (0.0, 0.0)
    real = G["_real"](mx, mt, fwd)
    if abs(real[0] - out[0]) > 1e-6 or abs(real[1] - out[1]) > 1e-6:
        BAD[0] += 1
        if BAD[0] <= 3:
            print("  !! 复算不符 in=({:.2f},{:.2f},{:.2f}) 复算={} 源码={}".format(mx, mt, fwd, out, real))
    return out


G["_real"] = G["shape_out"]
G["shape_out"] = spy

BANDS = [(0, 40), (40, 60), (60, 80), (80, 100), (100, 165)]
st = {b: dict(tot=0, k1=0, k2=0, cut=0, loss=0.0, dead_raw=0, dead_out=0, over_raw=0, over_out=0,
              k1sum=0.0, k2sum=0.0) for b in BANDS}


def wheels(mx, fwd, mt):
    return (fwd + mx + mt, fwd - mx - mt, fwd - mx + mt, fwd + mx - mt)


for trans in range(-160, 161, 4):
    for spin in range(-160, 161, 4):
        G["control"](float(trans), float(spin))
        # spy 里没返回 k，重跑一次拿
        out = G["shape_out"]
        # 用闭包变量不方便，直接复算一遍（同样的算法）
        mxr = max(-MX_MAX, min(MX_MAX, float(trans) * G["K_TRANS"]))
        # 漂移可能改写 mx，所以从 spy 内部取不到；这里改用二分：记录到全局
        pass

# 上面写法太绕，改成 spy 写全局字典
REC = {}


def spy2(mx, mt, fwd):
    mxc = max(-MX_MAX, min(MX_MAX, mx))
    mtc = max(-CMD_MAX, min(CMD_MAX, mt))
    cap = min(max(0.0, fwd - WMIN), max(0.0, WMAX - fwd))
    s = abs(mxc) + abs(mtc)
    k1 = 1.0
    if cap > 0 and s > cap:
        k1 = cap / s
        s = cap
    x, t = mxc * k1, mtc * k1
    d = abs(abs(x) - abs(t))
    lim = fwd - WDEAD
    k2 = 1.0
    safe_a = s <= lim
    safe_b = (s >= fwd + WDEAD) and (d <= lim or d >= fwd + WDEAD)
    if not (safe_a or safe_b) and lim > 1e-6:
        k2 = lim / s
        x *= k2
        t *= k2
    out = (x, t) if cap > 0 else (0.0, 0.0)
    real = G["_real"](mx, mt, fwd)
    if abs(real[0] - out[0]) > 1e-6 or abs(real[1] - out[1]) > 1e-6:
        BAD[0] += 1
    REC["last"] = (mxc, mtc, fwd, out, k1, k2)
    return out


G["shape_out"] = spy2
for trans in range(-160, 161, 4):
    for spin in range(-160, 161, 4):
        G["control"](float(trans), float(spin))
        mxc, mtc, fwd, (xo, to), k1, k2 = REC["last"]
        wr = wheels(mxc, fwd, mtc)
        wo = wheels(xo, fwd, to)
        key = None
        for b in BANDS:
            if b[0] <= abs(spin) < b[1]:
                key = b
                break
        s = st[key]
        s["tot"] += 1
        if k1 < 1.0 - 1e-9:
            s["k1"] += 1
            s["k1sum"] += k1
        if k2 < 1.0 - 1e-9:
            s["k2"] += 1
            s["k2sum"] += k2
        if abs(mtc) > 1e-6 and abs(to) < abs(mtc) - 1e-6:
            s["cut"] += 1
            s["loss"] += 1.0 - abs(to) / abs(mtc)
        if sum(1 for v in wr if abs(v) < WDEAD):
            s["dead_raw"] += 1
        if sum(1 for v in wo if abs(v) < WDEAD):
            s["dead_out"] += 1
        if sum(1 for v in wr if abs(v) > WMAX + 1e-9):
            s["over_raw"] += 1
        if sum(1 for v in wo if abs(v) > WMAX + 1e-9):
            s["over_out"] += 1

print("复算与源码输出不符 {} 次（应为 0）".format(BAD[0]))
print()
print("常量 WMIN={} WMAX={} WDEAD={} FWD_MIN={} MX_MAX={} CMD_MAX={}".format(
    WMIN, WMAX, WDEAD, FWD_MIN, MX_MAX, CMD_MAX))
print()
print("  {:<9} {:>5} {:>9} {:>9} {:>8} {:>8} {:>9} {:>9} {:>9}".format(
    "|spin|", "帧数", "cap触发", "死区触发", "砍mt%", "均损失", "raw死区", "整形死区", "raw超150"))
print("  " + "-" * 88)
for b in BANDS:
    s = st[b]
    if not s["tot"]:
        continue
    print("  {:<9} {:>5} {:>8.0f}% {:>8.0f}% {:>7.1f}% {:>7.1f}% {:>8.1f}% {:>8.1f}% {:>8.1f}%".format(
        "{}-{}".format(b[0], b[1] - 1), s["tot"],
        100.0 * s["k1"] / s["tot"], 100.0 * s["k2"] / s["tot"],
        100.0 * s["cut"] / s["tot"],
        100.0 * s["loss"] / s["cut"] if s["cut"] else 0.0,
        100.0 * s["dead_raw"] / s["tot"], 100.0 * s["dead_out"] / s["tot"],
        100.0 * s["over_raw"] / s["tot"]))
print()
print("说明：cap触发 = 快轮会超 150，被等比压回；死区触发 = 有轮落 (-25,25)，被压到 s=fwd-25")
