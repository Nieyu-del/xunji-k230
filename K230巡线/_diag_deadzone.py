# -*- coding: utf-8 -*-
"""死区能不能不管 —— 修正版：
   ① 四轮一律用「clamp 后、缩放前」的 mx/mt 算（MX_MAX 在 shape_out 里才生效）
   ② 按 |spin| 分档，避免 ±160 的极端值把统计拉偏
   ③ 顺便量漂移公式的饱和率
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


def load(src):
    G = {"__name__": "t"}
    exec(compile(src, "main_reverse.py", "exec"), G)
    rec = {}

    def spy(mx, mt, fwd, _o=G["shape_out"]):
        out = _o(mx, mt, fwd)
        rec["last"] = (mx, mt, fwd, out)
        return out

    G["shape_out"] = spy
    return G, rec


G, REC = load(SRC)
WMAX, WMIN, WDEAD = G["WHEEL_MAX"], G["WHEEL_MIN"], G["WHEEL_DEAD"]
FWD_MIN, MX_MAX, CMD_MAX = G["FWD_MIN"], G["MX_MAX"], G["CMD_MAX"]
CTL, MT_PEAK, K_SPIN = G["control"], G["MT_PEAK"], G["K_SPIN"]
print("常量  WMIN={} WMAX={} WDEAD={} FWD_MIN={} MX_MAX={} CMD_MAX={} MT_PEAK={:.1f} DRIFT_ON={}".format(
    WMIN, WMAX, WDEAD, FWD_MIN, MX_MAX, CMD_MAX, MT_PEAK, G["DRIFT_ON"]))


def wheels(mx, fwd, mt):
    return (fwd + mx + mt, fwd - mx - mt, fwd - mx + mt, fwd + mx - mt)


def n_dead(w):
    return sum(1 for x in w if abs(x) < WDEAD)


def n_over(w):
    return sum(1 for x in w if abs(x) > WMAX + 1e-9)


BANDS = [(0, 40), (40, 60), (60, 80), (80, 100), (100, 165)]


def run(ctl, rec, tag):
    st = {}
    for lo, hi in BANDS:
        st[(lo, hi)] = dict(tot=0, cut=0, rescue=0, pure=0, rd=0, od=0, ov=0, loss=0.0)
    sat = [0, 0]        # 漂移公式：饱和帧 / 触发帧
    xs = []
    for trans in range(-160, 161, 4):
        for spin in range(-160, 161, 4):
            out = ctl(float(trans), float(spin))
            mx_r, mt_r, fwd, (mx_o, mt_o) = rec["last"]
            # clamp 后、缩放前 —— 这才是真正会发下去的「意图」
            mxc = max(-MX_MAX, min(MX_MAX, mx_r))
            mtc = max(-CMD_MAX, min(CMD_MAX, mt_r))
            w_r = wheels(mxc, fwd, mtc)
            w_o = wheels(mx_o, fwd, mt_o)
            key = None
            for lo, hi in BANDS:
                if lo <= abs(spin) < hi:
                    key = (lo, hi)
                    break
            s = st[key]
            s["tot"] += 1
            if n_dead(w_r):
                s["rd"] += 1
            if n_dead(w_o):
                s["od"] += 1
                if len(xs) < 3 and abs(spin) < 60:
                    xs.append((trans, spin, mxc, mtc, fwd, w_r, mx_o, mt_o, w_o))
            if n_over(w_o):
                s["ov"] += 1
            if abs(mt_r) > 1e-6 and abs(mt_o) < abs(mt_r) - 1e-6:
                s["cut"] += 1
                s["loss"] += 1.0 - abs(mt_o) / abs(mt_r)
                if n_dead(w_r):
                    s["rescue"] += 1
                else:
                    s["pure"] += 1
            if abs(mt_r) > 1e-6 and abs(mx_r) > MX_MAX - 1e-6:
                pass
    print()
    print("【{}】".format(tag))
    print("  {:<10} {:>6} {:>8} {:>7} {:>7} {:>9} {:>9} {:>7} {:>8}".format(
        "|spin|", "帧数", "砍mt%", "救场", "误砍", "raw死区", "整形后死区", "超150", "平均损失"))
    print("  " + "-" * 84)
    for lo, hi in BANDS:
        s = st[(lo, hi)]
        if not s["tot"]:
            continue
        print("  {:<10} {:>6} {:>7.1f}% {:>7} {:>7} {:>8.1f}% {:>9.1f}% {:>7} {:>7.1f}%".format(
            "{}-{}".format(lo, hi - 1), s["tot"], 100.0 * s["cut"] / s["tot"],
            s["rescue"], s["pure"],
            100.0 * s["rd"] / s["tot"], 100.0 * s["od"] / s["tot"], s["ov"],
            100.0 * s["loss"] / s["cut"] if s["cut"] else 0.0))
    for x in xs:
        print("    低 spin 仍落死区: trans={:4d} spin={:4d} mx={:5.1f} mt={:6.1f} fwd={:5.1f} 四轮={} -> mx={:5.1f} mt={:5.1f} 四轮={}".format(
            x[0], x[1], x[2], x[3], x[4],
            "[" + " ".join("{:.0f}".format(v) for v in x[5]) + "]",
            x[6], x[7],
            "[" + " ".join("{:.0f}".format(v) for v in x[8]) + "]"))


print()
print("=" * 90)
print("【A】现状")
print("=" * 90)
run(CTL, REC, "现状")

CUT_FROM = "    # 死区校验。四个轮子的幅值只有两种偏移：s 和 d。"
i = SRC.index(CUT_FROM)
j = SRC.index("    return mx, mt", SRC.index("    if not (safe_a or safe_b):", i)) + len("    return mx, mt")
SRC_NODEAD = SRC[:i] + "    return mx, mt" + SRC[j:]
G2, REC2 = load(SRC_NODEAD)
print()
print("=" * 90)
print("【B】死区校验彻底删掉（只留 cap）")
print("=" * 90)
run(G2["control"], REC2, "不管死区")

OLD4 = '''    lo_b = d_est + WHEEL_DEAD               # B 区下界：中间轮不落死区
    hi_b = s_est - WHEEL_DEAD               # B 区上界：最慢轮明确反转
    if lo_b <= hi_b:
        fwd = max(lo_b, min(hi_b, fwd))     # 有反转区就用它，R 最小
    else:
        fwd = max(fwd, s_est + WHEEL_DEAD)  # 没有就退回全正转区
    fwd = max(FWD_MIN, min(WHEEL_MAX - WHEEL_DEAD, fwd))'''
NEW4 = '''    lo_b = max(FWD_MIN, d_est + WHEEL_DEAD)
    hi_b = s_est - WHEEL_DEAD
    if lo_b <= hi_b:
        fwd = max(lo_b, min(hi_b, fwd))
    else:
        fwd = max(FWD_MIN, s_est + WHEEL_DEAD)
    fwd = min(WHEEL_MAX - WHEEL_DEAD, fwd)'''
assert OLD4 in SRC
G3, REC3 = load(SRC.replace(OLD4, NEW4))
print()
print("=" * 90)
print("【C】修掉第 4 步夹取顺序（FWD_MIN 并进下界）")
print("=" * 90)
run(G3["control"], REC3, "修第4步")

G4, REC4 = load(SRC_NODEAD.replace(OLD4, NEW4))
print()
print("=" * 90)
print("【D】修第 4 步 + 死区校验删掉")
print("=" * 90)
run(G4["control"], REC4, "修第4步且不管死区")

# ---- 漂移公式饱和 ----
print()
print("=" * 90)
print("【E】漂移公式饱和率（DRIFT_K_TRANS={} DRIFT_K_SPIN={}）".format(
    G["DRIFT_K_TRANS"], G["DRIFT_K_SPIN"]))
print("=" * 90)
print("  mx = -s*(1.5|mx0| + 0.9|mt|)，MX_MAX={} 在 shape_out 才夹".format(MX_MAX))
print("  不饱和条件: 1.5|mx0| + 0.9|mt| <= 30")
print("  |mt| 只到 DRIFT_ENTER={:.0f}（最小）: 1.5|mx0| <= {:.1f} -> |mx0| <= {:.1f} -> |trans| <= {:.1f}px".format(
    G["DRIFT_ENTER"], 30 - 0.9 * G["DRIFT_ENTER"], (30 - 0.9 * G["DRIFT_ENTER"]) / 1.5,
    (30 - 0.9 * G["DRIFT_ENTER"]) / 1.5 / G["K_TRANS"]))
trig = sat_n = 0
for trans in range(-160, 161, 4):
    for spin in range(-160, 161, 4):
        mx0 = trans * G["K_TRANS"]
        mt = spin * K_SPIN
        if abs(mt) > G["DRIFT_ENTER"] and abs(spin - trans) >= G["DRIFT_HEADING_MIN"]:
            trig += 1
            raw = G["DRIFT_K_TRANS"] * abs(mx0) + G["DRIFT_K_SPIN"] * abs(mt)
            if raw > MX_MAX:
                sat_n += 1
print("  触发漂移 {} 帧，其中 mx 被打满 ±{} 的 {} 帧（{:.1f}%）".format(
    trig, MX_MAX, sat_n, 100.0 * sat_n / trig if trig else 0))

# ---- 结构性上限 ----
print()
print("=" * 90)
print("【F】s 的物理上限（车要保持 fwd>=40 前进）")
print("=" * 90)
for mx in (0, 15, 30):
    a = (62.5 - mx) / K_SPIN
    b = (87.5 - mx) / K_SPIN
    print("  mx={:2d}: A区(全正转) 可用到 spin={:5.1f}   B区(反转) 可用到 spin={:5.1f}".format(mx, a, b))
print("  超过 B 区上限就必须砍 s（等比缩放），没有第三种办法")
