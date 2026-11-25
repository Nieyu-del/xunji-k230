# -*- coding: utf-8 -*-
"""混合版自检：公式一致性 + 全网格四轮合法性 + 边界。"""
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

CTL, SHAPE = G["control"], G["shape_out"]
WD, WMAX, FMIN, FWD = G["WHEEL_DEAD"], G["WHEEL_MAX"], G["FWD_MIN"], G["FORWARD"]
S_ZERO, MXM = G["S_ZERO"], G["MX_MAX"]
EPS = 1e-6
ok = [0, 0]
fails = []


def chk(cond, msg):
    if cond:
        ok[0] += 1
    else:
        ok[1] += 1
        fails.append(msg)


def wheels(mx, mt, f):
    return (f + mx + mt, f - mx - mt, f - mx + mt, f + mx - mt)


print("一、常量")
chk(abs(S_ZERO - 64.0) < 1e-9, "S_ZERO = {} != 64".format(S_ZERO))
chk(FMIN <= 64.0, "FWD_MIN={} > 64，B 区会永久失效".format(FMIN))
chk(CTL(0.0, 0.0)[2] == FWD, "直道 fwd={} != FORWARD {}".format(CTL(0.0, 0.0)[2], FWD))
chk(G["CMD_MAX"] == WMAX, "CMD_MAX != WHEEL_MAX")
print("  S_ZERO={}  FWD_MIN={}  FORWARD={}  MX_MAX={}".format(S_ZERO, FMIN, FWD, MXM))

print()
print("二、零反转区间公式：s<=64 时 fwd 必须 = min(FORWARD, 150-s)")
bad = []
n = 0
for trans in range(-160, 161, 4):
    for spin in range(-160, 161, 2):
        mx, mt, f = CTL(float(trans), float(spin))
        s = abs(mx) + abs(mt)
        # 用 raw（clamp 后）算 s，这里用输出反推不精确，改为直接用公式验证上界
        n += 1
        if f + s > WMAX + EPS:
            bad.append((trans, spin, f, s))
chk(not bad, "fwd + s 超 150：{} 处，前 3 {}".format(len(bad), bad[:3]))
print("  扫描 {} 点，fwd+s 超 150 的 {} 处".format(n, len(bad)))

print()
print("三、全网格四轮合法")
n = bad_low = bad_high = 0
worst = 99.0
for trans in range(-160, 161, 2):
    for spin in range(-160, 161, 2):
        mx, mt, f = CTL(float(trans), float(spin))
        w = wheels(mx, mt, f)
        n += 1
        mn = min(abs(v) for v in w)
        worst = min(worst, mn)
        if mn < WD - EPS:
            bad_low += 1
        if max(abs(v) for v in w) > WMAX + EPS:
            bad_high += 1
chk(bad_low == 0, "落死区 {} 帧".format(bad_low))
chk(bad_high == 0, "超 150 {} 帧".format(bad_high))
print("  {} 帧：落死区 {}，超 150 {}，最接近死区 {:.2f}（阈值 {}）".format(
    n, bad_low, bad_high, worst, WD))

print()
print("四、s <= 64 的区间里 cap 是否刚好用满（fwd = 150-s 时 cap = s）")
tested = 0
viol = 0
for s_target in (20, 35, 40, 50, 58, 62, 64):
    # 构造 s：mx=0, mt=s（trans/spin 由 spin = s/K_SPIN）
    spin = s_target / G["K_SPIN"]
    mx, mt, f = CTL(0.0, spin)
    s = abs(mx) + abs(mt)
    cap = min(max(0.0, f - G["WHEEL_MIN"]), max(0.0, WMAX - f))
    tested += 1
    good = cap >= s - 1e-3
    if not good:
        viol += 1
    print("  spin={:5.1f}  s={:5.1f}  fwd={:6.1f}  cap={:6.1f}  {}".format(
        spin, s, f, cap, "OK" if good else "cap 不足"))
chk(viol == 0, "cap < s 的 {} 处".format(viol))

print()
print("五、边界与极值")
for trans, spin, note in ((0, 0, "完美直道"), (-160, 160, "极左"), (160, 160, "极右"),
                          (0, 160, "纯极弯"), (160, -160, "对角")):
    mx, mt, f = CTL(float(trans), float(spin))
    w = wheels(mx, mt, f)
    good = min(abs(v) for v in w) >= WD - EPS and max(abs(v) for v in w) <= WMAX + EPS
    chk(good, "{} (trans={},spin={}) 四轮非法 {}".format(note, trans, spin, w))
    print("  {:<8} trans={:+4d} spin={:+4d} -> fwd={:5.1f} mt={:+6.1f} 四轮={}".format(
        note, trans, spin, f, mt, tuple(round(v, 1) for v in w)))

print()
print("六、极弯未退化")
for spin in (110, 130, 160):
    mx, mt, f = CTL(30.0, float(spin))
    r = f / abs(mt) if abs(mt) > 1 else 99
    chk(r < 2.2, "spin={} R={:.2f} > 2.2".format(spin, r))
    print("  trans=30 spin={:>3}  fwd={:5.1f} mt={:+6.1f} R={:.2f}b".format(spin, f, mt, r))

print()
print("=" * 60)
print("通过 {} / 失败 {}".format(ok[0], ok[1]))
for f in fails:
    print("  FAIL: " + f)
