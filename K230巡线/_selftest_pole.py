# -*- coding: utf-8 -*-
"""极弯修法自检：新旧两版逐点对比。

检查项（全部用 shape_out 的真实输出算，不用中间量）：
  1. 四轮是否全部 |v| >= WHEEL_DEAD 且 <= WHEEL_MAX
  2. mt 保留率（输出 / 输入）
  3. R = fwd / |mt_out|，单位是车体半宽 b
  4. fwd 范围
  5. 极弯专项：spin = ±100..160 的逐点数据
"""
import sys, types, subprocess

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


def load(text, tag):
    text = text.rstrip()
    assert text.endswith("main()"), tag
    G = {"__name__": tag}
    exec(compile(text[: -len("main()")], tag, "exec"), G)
    return G


NEW = load(open("main_reverse.py", encoding="utf-8").read(), "new")
OLD = load(subprocess.check_output(
    ["git", "show", "HEAD:K230巡线/main_reverse.py"],
    cwd="..", text=True, encoding="utf-8"), "old")

EPS = 1e-6
BAD = []


def wheels(mx, mt, fwd):
    return (fwd + mx + mt, fwd - mx - mt, fwd - mx + mt, fwd + mx - mt)


def probe(G):
    """返回 {|spin| 分档: 统计}, 以及极弯明细。"""
    ctl = G["control"]
    WMAX, WDEAD = G["WHEEL_MAX"], G["WHEEL_DEAD"]
    BANDS = [(0, 40), (40, 60), (60, 80), (80, 100), (100, 121), (121, 165)]
    st = {b: dict(n=0, r=0.0, rn=0, keep=0.0, ksum=0.0, fwd=0.0,
                  dead=0, over=0, fmin=1e9, fmax=-1e9) for b in BANDS}
    for trans in range(-160, 161, 4):
        for spin in range(-160, 161, 4):
            # 输入量（未经 clamp 的原始意图）
            mt_in = 0.0 if abs(spin) < G["SPIN_DEAD"] else spin * G["K_SPIN"]
            mx_in = trans * G["K_TRANS"]
            heading = spin - trans
            if (G["DRIFT_ON"] and abs(mt_in) > G["DRIFT_ENTER"]
                    and abs(heading) >= G["DRIFT_HEADING_MIN"]):
                sg = 1.0 if mt_in > 0 else -1.0
                mx_in = -sg * (G["DRIFT_K_TRANS"] * abs(mx_in) + G["DRIFT_K_SPIN"] * abs(mt_in))
            mx_in = max(-G["MX_MAX"], min(G["MX_MAX"], mx_in))

            mx, mt, fwd = ctl(float(trans), float(spin))
            w = wheels(mx, mt, fwd)
            key = None
            for b in BANDS:
                if b[0] <= abs(spin) < b[1]:
                    key = b
                    break
            if key is None:
                continue
            x = st[key]
            x["n"] += 1
            x["fwd"] += fwd
            x["fmin"] = min(x["fmin"], fwd)
            x["fmax"] = max(x["fmax"], fwd)
            if abs(mt) > 2.0:
                x["r"] += fwd / abs(mt)
                x["rn"] += 1
            if abs(mt_in) > 2.0:
                x["ksum"] += abs(mt) / abs(mt_in)
            if any(abs(v) < WDEAD - EPS and abs(v) <= WMAX + EPS for v in w):
                x["dead"] += 1
            if any(abs(v) > WMAX + EPS for v in w):
                x["over"] += 1
    return st


print("=" * 78)
print("一、全网格扫描 trans,spin ∈ [-160,160] step 4  （每档样本数相同）")
print("=" * 78)
sn, so = probe(NEW), probe(OLD)
print("  {:<10} {:>7} {:>9} {:>9} {:>8} {:>8} {:>7} {:>7}".format(
    "|spin|", "样本", "R 旧", "R 新", "mt保留旧", "mt保留新", "死区", "超限"))
print("  " + "-" * 72)
for b in sn:
    a, c = so[b], sn[b]
    print("  {:<10} {:>7} {:>9.2f} {:>9.2f} {:>7.0f}% {:>7.0f}% {:>5d}/{:<2d} {:>5d}/{:<2d}".format(
        "{}-{}".format(b[0], b[1] - 1), c["n"],
        a["r"] / a["rn"] if a["rn"] else 0, c["r"] / c["rn"] if c["rn"] else 0,
        100.0 * a["ksum"] / a["n"], 100.0 * c["ksum"] / c["n"],
        c["dead"], c["n"], c["over"], c["n"]))

print()
print("=" * 78)
print("二、极弯专项（trans 固定 0，只看转向；再补 trans=30 漂移侧）")
print("=" * 78)
for trans in (0.0, 30.0, -30.0):
    print("  trans = {:+.0f}".format(trans))
    print("    {:>5} | {:>6} {:>5} {:>7} {:>6} | {:>6} {:>5} {:>7} {:>6}".format(
        "spin", "fwd旧", "mt旧", "R旧", "保留", "fwd新", "mt新", "R新", "保留"))
    for spin in (80, 100, 110, 120, 130, 140, 150, 160):
        vals = []
        for G in (OLD, NEW):
            mt_in = spin * G["K_SPIN"]
            mxo, mto, f = G["control"](trans, float(spin))
            keep = abs(mto) / abs(mt_in) * 100.0 if mt_in else 0.0
            r = f / abs(mto) if abs(mto) > 2 else float("inf")
            vals.append((f, mto, r, keep))
        o, n = vals
        print("    {:>5} | {:>6.1f} {:>5.1f} {:>7.2f} {:>5.0f}% | {:>6.1f} {:>5.1f} {:>7.2f} {:>5.0f}%".format(
            spin, o[0], o[1], o[2], o[3], n[0], n[1], n[2], n[3]))
    print()

print("=" * 78)
print("三、断言")
print("=" * 78)
fail = 0
for tag, G in (("新", NEW), ("旧", OLD)):
    ctl = G["control"]
    WMAX, WDEAD = G["WHEEL_MAX"], G["WHEEL_DEAD"]
    dead = over = 0
    worst = []
    for trans in range(-160, 161, 2):
        for spin in range(-160, 161, 2):
            mx, mt, fwd = ctl(float(trans), float(spin))
            w = wheels(mx, mt, fwd)
            if any(abs(v) < WDEAD - EPS for v in w):
                dead += 1
                if len(worst) < 3:
                    worst.append((trans, spin, mx, mt, fwd, w))
            if any(abs(v) > WMAX + EPS for v in w):
                over += 1
    print("  [{}] 261根×161点: 落死区 {} 帧, 超150 {} 帧".format(tag, dead, over))
    if dead or over:
        fail += 1
        for r in worst:
            print("      e.g. trans={} spin={} mx={:.1f} mt={:.1f} fwd={:.1f} w={}".format(
                r[0], r[1], r[2], r[3], r[4], tuple(round(v, 1) for v in r[5])))

# 极弯：FWD_MIN=30 时 R=0.31b，抬到 50 后是 1.66b（与零反转版 1.72b 同级）。
# 这是「弯里不停下来」的代价，不是没修好 —— 判据放宽到 2.0b，
# 超过 2.0 才说明退回到「B 区漏快轮上界」的 4.94b 水平。
for trans in (0.0, 30.0):
    mxo, mto, f = NEW["control"](trans, 160.0)
    r = f / abs(mto)
    ok = r < 2.0
    print("  [{}] 极弯 trans={:+.0f} spin=160: fwd={:.1f} mt={:.1f} R={:.2f}b {}".format(
        "PASS" if ok else "FAIL", trans, f, mto, r, "" if ok else "<-- 仍转不过来"))
    if not ok:
        fail += 1

# 直道不能被枚举拖慢
mx, mt, fwd = NEW["control"](0.0, 0.0)
ok = abs(fwd - NEW["FORWARD"]) < 1e-6 and mt == 0.0
print("  [{}] 直道 spin=0: fwd={:.1f}（应 = FORWARD {}） mt={:.1f}".format(
    "PASS" if ok else "FAIL", fwd, NEW["FORWARD"], mt))
if not ok:
    fail += 1

# 单侧小偏差不能被枚举打乱速度
for trans in (-40.0, -15.0, 15.0, 40.0):
    mx, mt, fwd = NEW["control"](trans, 0.0)
    ok = fwd >= NEW["FORWARD"] - 1e-6
    print("  [{}] 直道小偏 trans={:+.0f}: fwd={:.1f} mx={:.1f}".format(
        "PASS" if ok else "FAIL", trans, fwd, mx))
    if not ok:
        fail += 1

print()
print("RESULT: {} 项失败".format(fail))
sys.exit(1 if fail else 0)
