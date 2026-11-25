# -*- coding: utf-8 -*-
"""诊断：弯道里为什么「只有转向环在工作」，漂移（mx 反打）去哪了。

全部用真 main_corner.py 里的 control() / shape_out()，不复制逻辑。
"""
import sys, types

# ---- 假外设，让 main_corner 能被 import ----
for n in ('media', 'media.sensor', 'media.display', 'media.media'):
    sys.modules[n] = types.ModuleType(n)
mc = types.ModuleType('machine')


class U:
    UART2 = 2; EIGHTBITS = 8; PARITY_NONE = 0; STOPBITS_ONE = 1

    def __init__(self, *a, **k): pass

    def write(self, b): pass


class F:
    UART2_TXD = 1; UART2_RXD = 2

    def set_function(self, *a): pass


mc.UART = U; mc.FPIOA = F; sys.modules['machine'] = mc
# 直接 import 会执行顶层 main()（真去开摄像头），先把末尾那行剥掉再 exec
_src = open('main_corner.py', encoding='utf-8').read().rstrip()
assert _src.endswith('main()')
_src = _src[:-len('main()')]
M = types.ModuleType('main_corner')
M.__dict__['__name__'] = 'main_corner'
exec(compile(_src, 'main_corner.py', 'exec'), M.__dict__)

CC = M.control
SH = M.shape_out
print("=" * 78)
print("0. 参数")
print("=" * 78)
print("K_SPIN={} K_TRANS={} MX_MAX={} WHEEL_MIN={} WHEEL_MAX={}".format(
    M.K_SPIN, M.K_TRANS, M.MX_MAX, M.WHEEL_MIN, M.WHEEL_MAX))
print("FORWARD={} FWD_MIN={} MT_PEAK={:.1f} K_FWD_MT={:.4f}".format(
    M.FORWARD, M.FWD_MIN, M.MT_PEAK, M.K_FWD_MT))
print("DRIFT_ON={} DRIFT_ENTER={} DRIFT_K_TRANS={} DRIFT_K_SPIN={} DRIFT_HEADING_MIN={}".format(
    M.DRIFT_ON, M.DRIFT_ENTER, M.DRIFT_K_TRANS, M.DRIFT_K_SPIN, M.DRIFT_HEADING_MIN))

# ---- 1. 真实弯道场景（trans 小、spin 大：车头已经歪了，车压在线附近）------
print()
print("=" * 78)
print("1. 真实弯道场景：control() 实际发出什么")
print("=" * 78)
print("弯道里 trans 小（车压线）、spin 大（远段偏出）。")
print()
print("{:<16} {:>7} {:>7} {:>7} {:>8} {:>9} {:>9} {:>8}".format(
    "场景 (T,S)", "mt原", "fwd", "cap", "漂移mx原", "发出mx", "发出mt", "mt损失"))
print("-" * 78)

# 关掉漂移做对照
DRIFT_SAVE = M.DRIFT_ON


def probe(trans, spin, drift):
    M.DRIFT_ON = drift
    mx0_raw = trans * M.K_TRANS
    if abs(spin) < M.SPIN_DEAD:
        mt_raw = 0.0
    else:
        mt_raw = spin * M.K_SPIN
    mx, mt, fwd = CC(trans, spin)
    return mt_raw, fwd, mx, mt


for (t, s, tag) in [
    (0, 20, "极缓弯 T=0"),
    (5, 30, "缓弯 T=5"),
    (10, 40, "中弯 T=10"),
    (15, 50, "较急弯 T=15"),
    (20, 61, "急弯 T=20"),
    (30, 61, "急弯+偏 T=30"),
    (40, 61, "急弯大偏 T=40"),
]:
    mt_raw, fwd, mx, mt = probe(t, s, True)
    cap = min(fwd - M.WHEEL_MIN, M.WHEEL_MAX - fwd)
    # 漂移想吃多少（未钳位）
    heading = s - t
    if abs(mt_raw) > M.DRIFT_ENTER and abs(heading) >= M.DRIFT_HEADING_MIN:
        want = -(1.0 if mt_raw > 0 else -1.0) * (
            M.DRIFT_K_TRANS * abs(t * M.K_TRANS) + M.DRIFT_K_SPIN * abs(mt_raw))
    else:
        want = t * M.K_TRANS
    loss = "%.1f%%" % ((mt - mt_raw) / mt_raw * 100) if mt_raw else "-"
    print("{:<16} {:>7.1f} {:>7.1f} {:>7.1f} {:>8.1f} {:>9.1f} {:>9.1f} {:>8}".format(
        tag + " S=%d" % s, mt_raw, fwd, cap, want, mx, mt, loss))

# ---- 2. 漂移开/关的净差异 -----------------------------------------------
print()
print("=" * 78)
print("2. 漂移 ON vs OFF：mx 到底动了多少")
print("=" * 78)
print("{:<18} {:>10} {:>10} {:>10} {:>8}".format(
    "场景", "mx(OFF)", "mx(ON)", "差值", "mt(ON)"))
print("-" * 78)
for (t, s) in [(5, 30), (10, 40), (15, 50), (20, 61), (30, 61), (40, 61)]:
    _, _, mx_off, mt_off = probe(t, s, False)
    _, _, mx_on, mt_on = probe(t, s, True)
    print("{:<18} {:>10.1f} {:>10.1f} {:>10.1f} {:>8.1f}".format(
        "T=%d S=%d" % (t, s), mx_off, mx_on, mx_on - mx_off, mt_on))

# ---- 3. 额度竞争：cap 被 mt 吃掉多少 -----------------------------------
print()
print("=" * 78)
print("3. 零反转额度：|mx|+|mt| <= cap，mt 一个人吃掉多少")
print("=" * 78)
print("{:<10} {:>7} {:>7} {:>8} {:>10} {:>12}".format(
    "spin", "mt", "fwd", "cap", "留给mx", "mx占cap"))
print("-" * 78)
for s in (0, 20, 30, 40, 50, 61, 70):
    mt = s * M.K_SPIN if abs(s) >= M.SPIN_DEAD else 0.0
    fwd = max(M.FWD_MIN, M.FORWARD - M.K_FWD_MT * abs(mt))
    cap = min(fwd - M.WHEEL_MIN, M.WHEEL_MAX - fwd)
    left = cap - abs(mt)
    pct = (abs(mt) / cap * 100) if cap else 0
    print("{:<10} {:>7.1f} {:>7.1f} {:>8.1f} {:>10.1f} {:>11.0f}%".format(
        s, mt, fwd, cap, left, pct))

# ---- 4. 漂移要的量 vs 能给的量 -----------------------------------------
print()
print("=" * 78)
print("4. 漂移「想要」vs「拿到」：缺口有多大")
print("=" * 78)
print("{:<12} {:>10} {:>10} {:>10} {:>9}".format("spin", "想mX", "MX_MAX", "最终mx", "满足率"))
print("-" * 78)
for s in (30, 40, 50, 61):
    mt = s * M.K_SPIN
    t = max(5.0, s * 0.33)     # 弯道里 trans 一般约为 spin 的 1/3
    want = -(M.DRIFT_K_TRANS * abs(t * M.K_TRANS) + M.DRIFT_K_SPIN * abs(mt))
    mx, mt_out, fwd = CC(t, s)
    print("{:<12} {:>10.1f} {:>10.1f} {:>10.1f} {:>8.0f}%".format(
        s, want, M.MX_MAX, mx, abs(mx) / abs(want) * 100 if want else 0))

# ---- 5. 扫描：漂移究竟在多少角度区间里「活着」--------------------------
print()
print("=" * 78)
print("5. 漂移实际生效区间（mt 被缩多少 + mx 反向多少）")
print("=" * 78)
print("按 trans = 0.33*spin 扫，看 mx 的符号翻转点")
print("{:<8} {:>8} {:>9} {:>9} {:>10}".format("spin", "mt原", "mt发", "mx发", "状态"))
print("-" * 78)
prev = None
for s in range(0, 75, 3):
    t = 0.33 * s
    mt_raw = s * M.K_SPIN if abs(s) >= M.SPIN_DEAD else 0
    mx, mt, fwd = CC(t, s)
    heading = s - t
    triggered = (abs(mt_raw) > M.DRIFT_ENTER and abs(heading) >= M.DRIFT_HEADING_MIN)
    st = "漂移" if triggered else ("直行" if mt_raw == 0 else "正常")
    flip = ""
    if prev is not None and prev * mx < 0 and abs(mx) > 1:
        flip = "  <<< mx 反号"
    prev = mx
    print("{:<8} {:>8.1f} {:>9.1f} {:>9.1f} {:>10}{}".format(
        s, mt_raw, mt, mx, st, flip))

M.DRIFT_ON = DRIFT_SAVE
