# -*- coding: utf-8 -*-
"""main_reverse.py 自检：fwd 投影修法（A）+ B 区取下界（Q）+ WD 25->22。
   覆盖：直道速度不变、全网格不超量程、不落硬死区、边界点单独验证。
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
assert SRC.endswith("main()"), "文件结尾不是 main()，可能被截断"
G = {"__name__": "t"}
exec(compile(SRC[: -len("main()")], "main_reverse.py", "exec"), G)

CTL = G["control"]
WMAX, WMIN, WD = G["WHEEL_MAX"], G["WHEEL_MIN"], G["WHEEL_DEAD"]
FWD_MIN, MX_MAX, CMD_MAX = G["FWD_MIN"], G["MX_MAX"], G["CMD_MAX"]
FORWARD = G["FORWARD"]
HARD = 20.0                     # 物理硬死区：|cmd| < 20 → 占空比 < 19.6%，实测不转
PASS = FAIL = 0


def chk(cond, msg):
    global PASS, FAIL
    if cond:
        PASS += 1
    else:
        FAIL += 1
        print("  [FAIL] " + msg)


def wheels(mx, fwd, mt):
    return (fwd + mx + mt, fwd - mx - mt, fwd - mx + mt, fwd + mx - mt)


print("=" * 78)
print("常量  FORWARD={} FWD_MIN={} WHEEL_MIN={} WHEEL_MAX={} WHEEL_DEAD={} MX_MAX={} CMD_MAX={}".format(
    FORWARD, FWD_MIN, WMIN, WMAX, WD, MX_MAX, CMD_MAX))
print("=" * 78)

# 1. 常量一致性
chk(WD == 22, "WHEEL_DEAD 应为 22，实际 {}".format(WD))
chk(FWD_MIN == 30, "FWD_MIN 应为 30，实际 {}".format(FWD_MIN))
chk(FORWARD > FWD_MIN, "FORWARD 必须大于 FWD_MIN")

# 2. 直道速度
mx, mt, fwd = CTL(0.0, 0.0)
chk(abs(fwd - 115.0) < 0.6, "直道 fwd 应为 115，实际 {:.1f}".format(fwd))
chk(mx == 0.0 and mt == 0.0, "直道 mx/mt 应为 0，实际 {}/{}".format(mx, mt))

# 3. 对称性（左右必须镜像）
print("\n[1] 对称性：control(-t,-s) 必须等于 control(t,s) 取反")
bad = 0
for t in (0, 20, 60, 100, 160):
    for s in (0, 15, 40, 70, 120, 160):
        a = CTL(float(t), float(s))
        b = CTL(float(-t), float(-s))
        if abs(a[0] + b[0]) > 1e-6 or abs(a[1] + b[1]) > 1e-6 or abs(a[2] - b[2]) > 1e-6:
            bad += 1
            if bad <= 3:
                print("  t={} s={} -> {} vs {}".format(t, s, a, b))
chk(bad == 0, "对称性破坏 {} 组".format(bad))

# 4. 全网格：超量程 / 硬死区
print("\n[2] 全网格 4225 组：四轮不超 ±{}、不落硬死区(<{})".format(WMAX, HARD))
over = hard = 0
worst_over = worst_hard = None
for trans in range(-160, 161, 4):
    for spin in range(-160, 161, 4):
        mx, mt, fwd = CTL(float(trans), float(spin))
        w = wheels(mx, fwd, mt)
        if max(abs(v) for v in w) > WMAX + 0.5:
            over += 1
            if worst_over is None:
                worst_over = (trans, spin, mx, mt, fwd, w)
        if min(abs(v) for v in w) < HARD - 0.5:
            hard += 1
            if worst_hard is None:
                worst_hard = (trans, spin, mx, mt, fwd, w)
chk(over == 0, "{} 组超量程，例 {}".format(over, worst_over))
chk(hard == 0, "{} 组落硬死区，例 {}".format(hard, worst_hard))

# 5. 落灰区统计（22~25 之间，物理上「可能转不动」）
grey = tot = 0
for trans in range(-160, 161, 4):
    for spin in range(-160, 161, 4):
        tot += 1
        mx, mt, fwd = CTL(float(trans), float(spin))
        w = wheels(mx, fwd, mt)
        if any(HARD - 0.5 <= abs(v) < 25 - 0.5 for v in w):
            grey += 1
print("  落在 ({}~25) 的帧: {} / {} = {:.1f}%  （WD={} 时 B 区边界轮恒为 -WD，属设计如此）".format(
    HARD, grey, tot, 100.0 * grey / tot, WD))

# 6. 半径与 mt 保留
print("\n[3] 半径 R/b 与 mt 保留（对比修前基线）")
BASE = {(0, 40): (9.73, 53.5), (40, 60): (1.14, None), (60, 80): (0.91, None), (80, 100): (1.73, None)}
BANDS = [(0, 40), (40, 60), (60, 80), (80, 100), (100, 165)]
st = {b: dict(n=0, r=0.0) for b in BANDS}
keep = [0.0, 0.0]
for trans in range(-160, 161, 4):
    for spin in range(-160, 161, 4):
        mx, mt, fwd = CTL(float(trans), float(spin))
        key = None
        for b in BANDS:
            if b[0] <= abs(spin) < b[1]:
                key = b
                break
        st[key]["n"] += 1
        if abs(mt) > 2.0:
            st[key]["r"] += fwd / abs(mt)
        keep[0] += abs(mt)
        keep[1] += abs(spin * G["K_SPIN"])
for b in BANDS:
    x = st[b]
    if not x["n"]:
        continue
    r = x["r"] / x["n"]
    old = BASE.get(b, (None, 0))[0]
    print("  |spin| {:<9} R/b={:6.2f}   修前 {:<6} {:>7}".format(
        "{}-{}".format(b[0], b[1] - 1), r,
        "{:.2f}".format(old) if old else "--",
        "{:+.0f}%".format(100.0 * (r - old) / old) if old else ""))
print("  mt 保留率 {:.1f}%（修前 53.5%）".format(100.0 * keep[0] / keep[1]))

# 7. 边界点：B 区门槛 min(|mx|,|mt|) == WD
print("\n[4] B 区门槛边界（min(|mx|,|mt|) 正好等于 WD={}）".format(WD))
for mt_v in (WD - 1, WD, WD + 1):
    # 反解 spin 让 mt == mt_v
    s_px = mt_v / G["K_SPIN"]
    mx, mt, fwd = CTL(60.0, s_px)
    w = wheels(mx, fwd, mt)
    ok = min(abs(v) for v in w) >= HARD - 0.5
    print("  mt={:5.1f} spin={:6.2f} -> fwd={:5.1f} 四轮={}  {}".format(
        mt_v, s_px, fwd, "[" + " ".join("{:6.1f}".format(v) for v in w) + "]",
        "OK" if ok else "<<< 落硬死区"))
    chk(ok, "mt={:.1f} 时四轮落硬死区".format(mt_v))

# 8. A 区/无解区边界：s 跨过 (150-WD)/2
print("\n[5] A/B 分区边界（s 跨过 {:.0f}）".format((WMAX - WD) / 2.0))
for spin_v in (70, 78, 80, 82, 90, 100):
    mx, mt, fwd = CTL(120.0, float(spin_v))
    w = wheels(mx, fwd, mt)
    s = abs(mx) + abs(mt)
    print("  spin={:3d} s={:5.1f} fwd={:5.1f} 四轮={}  {}".format(
        spin_v, s, fwd, "[" + " ".join("{:6.1f}".format(v) for v in w) + "]",
        "OK" if max(abs(v) for v in w) <= WMAX + 0.5 else "<<< 超量程"))

# 9. 极端值
print("\n[6] 四个角")
for t, s in ((-160, -160), (-160, 160), (160, -160), (160, 160)):
    mx, mt, fwd = CTL(float(t), float(s))
    w = wheels(mx, fwd, mt)
    print("  trans={:4d} spin={:4d} -> mx={:6.1f} mt={:6.1f} fwd={:5.1f} 四轮={}  {}".format(
        t, s, mx, mt, fwd, "[" + " ".join("{:6.1f}".format(v) for v in w) + "]",
        "OK" if max(abs(v) for v in w) <= WMAX + 0.5 else "<<< 超量程"))
    chk(max(abs(v) for v in w) <= WMAX + 0.5, "极端角超量程")

print()
print("=" * 78)
print("PASS {} / FAIL {}".format(PASS, FAIL))
print("=" * 78)
sys.exit(1 if FAIL else 0)
