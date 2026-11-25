# -*- coding: utf-8 -*-
"""FWD_MIN=50 之后的全面审计。
   A. control() 算出的 fwd 是否会被 shape_out 兜底改写（兜底=第4步算错）
   B. 全网格四轮合法性（死区/超限）
   C. 常量一致性
   D. _pick_fwd 调用率（帧开销）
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

src = open("main_reverse.py", encoding="utf-8").read().rstrip()
G = {"__name__": "audit"}
exec(compile(src[: -len("main()")], "audit", "exec"), G)

CTL, SHAPE = G["control"], G["shape_out"]
WD, WMAX, WMIN = G["WHEEL_DEAD"], G["WHEEL_MAX"], G["WHEEL_MIN"]
FMIN, FWD0, MXM = G["FWD_MIN"], G["FORWARD"], G["MX_MAX"]

# ---- 插桩：记录 shape_out 的输入输出 ----
LOG = []
REAL = SHAPE
def spy(mx, mt, fwd):
    out = REAL(mx, mt, fwd)
    LOG.append((mx, mt, fwd, out[0], out[1]))
    return out
G["shape_out"] = spy

EPS = 1e-6
def wheels(mx, mt, fwd):
    return (fwd + mx + mt, fwd - mx - mt, fwd - mx + mt, fwd + mx - mt)

print("=" * 74)
print("A. shape_out 兜底触发统计（兜底 = control 第 4 步算错）")
print("=" * 74)
n_tot = n_rewrite = 0
worst = []
for trans in range(-160, 161, 4):
    for spin in range(-160, 161, 4):
        LOG.clear()
        CTL(float(trans), float(spin))
        for (mx, mt, fwd, mo, mto) in LOG:
            n_tot += 1
            # shape_out 内部先 clamp，再 cap 缩，再死区缩。
            # 「改写」= 输出与「仅 clamp」不同，且不是 cap 造成的
            mx_c = max(-MXM, min(MXM, mx))
            mt_c = max(-G["CMD_MAX"], min(G["CMD_MAX"], mt))
            if abs(mo - mx_c) > 1e-6 or abs(mto - mt_c) > 1e-6:
                # 区分：cap 缩 vs 死区缩
                cap = min(max(0.0, fwd - WMIN), max(0.0, WMAX - fwd))
                s = abs(mx_c) + abs(mt_c)
                k_cap = cap / s if s > cap else 1.0
                ex_mx, ex_mt = mx_c * k_cap, mt_c * k_cap
                if abs(mo - ex_mx) > 1e-6 or abs(mto - ex_mt) > 1e-6:
                    n_rewrite += 1
                    worst.append((abs(mto) / abs(ex_mt) if abs(ex_mt) > 1 else 1.0,
                                  trans, spin, fwd, mx_c, mt_c, mo, mto))
print("  shape_out 调用 {} 次，其中【死区兜底】改写 {} 次 = {:.2f}%".format(
    n_tot, n_rewrite, 100.0 * n_rewrite / n_tot))
worst.sort()
for w in worst[:6]:
    print("    保留 {:.0f}%  trans={:+4d} spin={:+5d} fwd={:5.1f} ({:.1f},{:.1f})->({:.1f},{:.1f})".format(
        100 * w[0], w[1], w[2], w[3], w[4], w[5], w[6], w[7]))

print()
print("=" * 74)
print("B. 全网格四轮合法性")
print("=" * 74)
n = bad_low = bad_high = bad_fwd = 0
for trans in range(-160, 161, 2):
    for spin in range(-160, 161, 2):
        G["shape_out"] = REAL
        mx, mt, fwd = CTL(float(trans), float(spin))
        w = wheels(mx, mt, fwd)
        n += 1
        if any(abs(v) < WD - EPS for v in w):
            bad_low += 1
        if any(abs(v) > WMAX + EPS for v in w):
            bad_high += 1
        if fwd < FMIN - EPS or fwd > FWD0 + EPS:
            bad_fwd += 1
print("  {} 组 | 落死区 {} | 超 150 {} | fwd 越界 {}".format(n, bad_low, bad_high, bad_fwd))

print()
print("=" * 74)
print("C. 常量一致性")
print("=" * 74)
ok = True
def chk(cond, msg):
    global ok
    print("  [{}] {}".format("OK  " if cond else "FAIL", msg))
    if not cond:
        ok = False
chk(G["CMD_MAX"] == WMAX, "CMD_MAX({}) == WHEEL_MAX({})".format(G["CMD_MAX"], WMAX))
chk(FWD0 <= G["CMD_MAX"], "FORWARD({}) <= CMD_MAX({})".format(FWD0, G["CMD_MAX"]))
chk(CTL(0.0, 0.0)[2] == FWD0, "直道 fwd == FORWARD({})".format(FWD0))
_, _, f = CTL(0.0, 0.0)
chk(abs(f - FWD0) < 1e-9, "直道实测 fwd = {}".format(f))
chk(G["CORNER_FWD"] + G["CORNER_MT"] <= WMAX,
    "CORNER_FWD+CORNER_MT = {} <= 150".format(G["CORNER_FWD"] + G["CORNER_MT"]))
chk(G["LOST_FWD"] + G["LOST_MT"] <= WMAX,
    "LOST_FWD+LOST_MT = {} <= 150".format(G["LOST_FWD"] + G["LOST_MT"]))
chk(G["LOST_FWD"] >= FMIN, "LOST_FWD({}) >= FWD_MIN({})".format(G["LOST_FWD"], FMIN))
chk(G["CORNER_FWD"] >= FMIN, "CORNER_FWD({}) >= FWD_MIN({})".format(G["CORNER_FWD"], FMIN))
kf = (FWD0 - FMIN) / G["MT_PEAK"]
print("  K_FWD_MT 实际 = {:.4f}（源码注释写 1.434）".format(kf))
chk(abs(kf - 1.434) < 0.001, "K_FWD_MT 注释与实值一致")
print("  二次曲线实际值：mt=20 -> {:.1f} / mt=32 -> {:.1f} / mt=48.8 -> {:.1f}".format(
    FWD0 - (FWD0 - FMIN) * (20 / 48.8) ** 2,
    FWD0 - (FWD0 - FMIN) * (32 / 48.8) ** 2,
    FWD0 - (FWD0 - FMIN) * 1.0))
print()
print("  结论：{}".format("全部通过" if ok else "有 FAIL，见上"))
