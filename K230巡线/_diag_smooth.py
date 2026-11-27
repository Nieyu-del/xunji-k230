# -*- coding: utf-8 -*-
"""模拟三种修法，比较 fwd 序列的平滑度。

复现 control() 的前半段（spin→mt、trans→mx、漂移），只把 fwd 的取法换成
不同方案，看同一段弯道里 fwd 的单帧最大跳变能压到多少。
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
SHAPE, PICK = G["shape_out"], G["_pick_fwd"]

K_SPIN, K_TRANS = G["K_SPIN"], G["K_TRANS"]
SPIN_DEAD = G["SPIN_DEAD"]
MX_MAX, CMD_MAX = G["MX_MAX"], G["CMD_MAX"]
WMAX, WMIN, FMIN, FWD = G["WHEEL_MAX"], G["WHEEL_MIN"], G["FWD_MIN"], G["FORWARD"]
WD, S_ZERO = G["WHEEL_DEAD"], G["S_ZERO"]
D_ENTER, D_FADE = G["DRIFT_ENTER"], G["DRIFT_FADE_MT"]
D_HMIN, D_HFADE = G["DRIFT_HEADING_MIN"], G["DRIFT_FADE_HEADING"]
D_KT, D_KS = G["DRIFT_K_TRANS"], G["DRIFT_K_SPIN"]


def cl(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def pre(trans, spin):
    """复现 control() 前半段，返回漂移后的 mx/mt 及 s/d。"""
    mt = 0.0 if abs(spin) < SPIN_DEAD else spin * K_SPIN
    mx = trans * K_TRANS
    heading = spin - trans
    if abs(mt) > 1e-9:
        wm = cl((abs(mt) - D_FADE) / (D_ENTER - D_FADE), 0.0, 1.0)
        wh = cl((abs(heading) - D_HFADE) / (D_HMIN - D_HFADE), 0.0, 1.0)
        w = wm * wh
        if w > 0.0:
            sgn = 1.0 if mt > 0 else -1.0
            md = -sgn * (D_KT * abs(mx) + D_KS * abs(mt))
            md = cl(md, -MX_MAX, MX_MAX)
            mx = mx + w * (md - mx)
    mx_c = cl(mx, -MX_MAX, MX_MAX)
    mt_c = cl(mt, -CMD_MAX, CMD_MAX)
    return mx, mt, abs(mx_c) + abs(mt_c), abs(abs(mx_c) - abs(mt_c))


def base_fwd(mx, mt, s, d):
    """原版 fwd 选择（不含任何平滑）。"""
    if s <= S_ZERO:
        return min(FWD, WMAX - s)
    _b = WMAX - s
    b_lo = max(FMIN, d + WD)
    b_hi = min(s - WD, WMAX - s)
    if b_lo <= b_hi:
        k = cl((s - 82.0) * 0.125, 0.0, 1.0)
        return _b + k * (b_lo - _b)
    return _b if _b >= FMIN else PICK(mx, mt, s, d)


def run(trans, mode, step=1.0, fwd0=None):
    """扫 spin 0→80，返回 fwd 序列。"""
    fwd = 115.0 if fwd0 is None else fwd0
    s_env = 0.0
    out = []
    spin = 0.0
    while spin <= 80.0:
        mx, mt, s, d = pre(trans, spin)
        raw = base_fwd(mx, mt, s, d)
        if mode == "A":                      # 现状
            fwd = raw
        elif mode == "B":                    # s 一阶低通
            s_env = 0.5 * s_env + 0.5 * s
            fwd = base_fwd(mx, mt, s_env, d)
        elif mode == "C":                    # s 峰值保持 + 慢衰减
            s_env = s if s > s_env else max(0.0, s_env - 1.5)
            fwd = base_fwd(mx, mt, s_env, d)
        elif mode == "D":                    # fwd 上升限速 3/帧，下降立即
            fwd = raw if raw < fwd else min(raw, fwd + 3.0)
        elif mode == "E":                    # 只退 FORWARD 到 130
            fwd = min(130.0, WMAX - s) if s <= S_ZERO else raw
        out.append(fwd)
        spin += step
    return out


print("%-4s %-28s %8s %8s %8s" % ("方案", "说明", "最大跳变", "fwd范围", "平均fwd"))
for trans in (20.0, 30.0):
    print("\n---------------- trans=%.0f px（spin 0→80，步长 1）----------------" % trans)
    for mode, desc in (
        ("A", "现状 FORWARD=140"),
        ("B", "s 一阶低通 α=0.5"),
        ("C", "s 峰值保持，衰减1.5/帧"),
        ("D", "fwd 上升限速3，下降立即"),
        ("E", "退 FORWARD=130"),
    ):
        seq = run(trans, mode)
        mx_ = max(abs(seq[i + 1] - seq[i]) for i in range(len(seq) - 1))
        print("%-4s %-28s %8.1f %8.1f %8.1f" %
              (mode, desc, mx_, max(seq) - min(seq), sum(seq) / len(seq)))
