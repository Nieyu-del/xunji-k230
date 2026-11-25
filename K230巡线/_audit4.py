# -*- coding: utf-8 -*-
"""只统计 control() 的【最终输出】是否被 shape_out 兜底改写。
   做法：包住 control，只取它返回后紧跟的那次 shape_out。"""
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

WD, WMAX, WMIN = G["WHEEL_DEAD"], G["WHEEL_MAX"], G["WHEEL_MIN"]
FMIN, FWD0, MXM, CMDM = G["FWD_MIN"], G["FORWARD"], G["MX_MAX"], G["CMD_MAX"]
SHAPE = G["shape_out"]
EPS = 1e-6

n = rewrite = 0
worst = []
pick_cnt = 0
for trans in range(-160, 161, 2):
    for spin in range(-160, 161, 2):
        # 复算第 4 步，拿到 control 内部选定的 fwd（用探针截获最后一个值）
        seen = []
        def spy(mx, mt, fwd, _r=SHAPE, _s=seen):
            out = _r(mx, mt, fwd)
            _s.append((mx, mt, fwd, out[0], out[1]))
            return out
        G["shape_out"] = spy
        mxo, mto, fwd = G["control"](float(trans), float(spin))
        G["shape_out"] = SHAPE
        n += 1
        if len(seen) >= 3:
            pick_cnt += 1
        mx, mt, fwd_in, mo, mt_o = seen[-1]      # 最后一次 = 真正的出口
        mx_c = max(-MXM, min(MXM, mx))
        mt_c = max(-CMDM, min(CMDM, mt))
        cap = min(max(0.0, fwd_in - WMIN), max(0.0, WMAX - fwd_in))
        s0 = abs(mx_c) + abs(mt_c)
        k = cap / s0 if s0 > cap else 1.0
        ex_mx, ex_mt = mx_c * k, mt_c * k
        if abs(mo - ex_mx) > 1e-4 or abs(mt_o - ex_mt) > 1e-4:
            rewrite += 1
            r = abs(mt_o) / abs(ex_mt) if abs(ex_mt) > 1 else 1.0
            worst.append((r, trans, spin, fwd_in, mx_c, mt_c, mo, mt_o))

print("=" * 74)
print("control() 最终输出被死区兜底改写：{}/{} = {:.2f}%".format(n, rewrite, 100.0 * rewrite / n))
print("_pick_fwd 被调用（shape_out >= 3 次）：{} 帧 = {:.1f}%".format(pick_cnt, 100.0 * pick_cnt / n))
print("=" * 74)
worst.sort()
if worst:
    print("  最差的 10 帧（保留比 = 兜底后 |mt| / cap 后 |mt|）")
    for w in worst[:10]:
        print("    {:.0f}%  trans={:+4d} spin={:+5d} fwd={:5.1f} ({:+.1f},{:+.1f}) -> ({:+.1f},{:+.1f})".format(
            100 * w[0], w[1], w[2], w[3], w[4], w[5], w[6], w[7]))
    lo = sum(1 for w in worst if w[0] < 0.7)
    print("  保留 < 70% 的帧：{} / {} = {:.2f}%".format(lo, n, 100.0 * lo / n))
