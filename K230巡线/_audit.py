# -*- coding: utf-8 -*-
"""全代码静态审核：死参数、数值约束、分支覆盖、注释一致性"""
import re
import os
import sys
import types
import math

SRC = os.path.join(os.path.dirname(os.path.abspath(__file__)), "main_corner.py")
src = open(SRC, encoding="utf-8").read()

print("=" * 62)
print("1. 死参数（定义了但只有 1 次出现）")
print("=" * 62)
consts = sorted(set(re.findall(r"^([A-Z][A-Z0-9_]{2,})\s*=", src, re.M)))
dead = []
for c in consts:
    uses = len(re.findall(r"\b" + re.escape(c) + r"\b", src))
    if uses <= 1:
        dead.append((c, uses))
if dead:
    for c, n in dead:
        print("  [未使用] {:<22s} 出现 {} 次".format(c, n))
else:
    print("  无")
print("  常量总数 {}，函数 {} 个".format(len(consts), len(re.findall(r"^def ", src, re.M))))

# 载入求值
for _n in ("media", "media.sensor", "media.display", "media.media"):
    sys.modules[_n] = types.ModuleType(_n)
sys.modules["media"].sensor = sys.modules["media.sensor"]
sys.modules["media"].display = sys.modules["media.display"]
sys.modules["media"].media = sys.modules["media.media"]
_mc = types.ModuleType("machine")


class _U(object):
    UART2 = 2
    EIGHTBITS = 8
    PARITY_NONE = 0
    STOPBITS_ONE = 1

    def __init__(self, *a, **k):
        pass

    def write(self, b):
        pass


class _F(object):
    UART2_TXD = 1
    UART2_RXD = 2

    def set_function(self, *a):
        pass


_mc.UART = _U
_mc.FPIOA = _F
sys.modules["machine"] = _mc
G = {"__name__": "audit"}
exec(compile(src.rstrip()[:-len("main()")], SRC, "exec"), G)

print("\n" + "=" * 62)
print("2. 数值约束")
print("=" * 62)


def cap(fwd):
    return min(max(0.0, fwd - G["WHEEL_MIN"]), max(0.0, G["WHEEL_MAX"] - fwd))


checks = []


def chk(name, cond, detail):
    checks.append((name, cond, detail))


chk("窗口在画面内", G["WIN_Y"] + G["WIN_H"] <= G["IMG_H"],
    "WIN_Y+WIN_H={} <= IMG_H={}".format(G["WIN_Y"] + G["WIN_H"], G["IMG_H"]))
chk("爬线不越窗口", G["LINE_ROWS"] * G["LINE_STEP"] <= G["WIN_H"],
    "{}*{}={} <= {}".format(G["LINE_ROWS"], G["LINE_STEP"],
                            G["LINE_ROWS"] * G["LINE_STEP"], G["WIN_H"]))
chk("FORWARD 在 WHEEL_MIN..WHEEL_MAX 之间",
    G["WHEEL_MIN"] < G["FORWARD"] < G["WHEEL_MAX"],
    "{} < {} < {}".format(G["WHEEL_MIN"], G["FORWARD"], G["WHEEL_MAX"]))
chk("FWD_MIN 不低于 WHEEL_MIN", G["FWD_MIN"] > G["WHEEL_MIN"],
    "{} > {}".format(G["FWD_MIN"], G["WHEEL_MIN"]))
chk("CORNER_MT 不被 shape_out 缩", G["CORNER_MT"] <= cap(G["CORNER_FWD"]),
    "CORNER_MT={} <= cap({})={:.1f}".format(G["CORNER_MT"], G["CORNER_FWD"], cap(G["CORNER_FWD"])))
chk("CORNER_SOFT_MT 不被缩", G["CORNER_SOFT_MT"] <= cap(G["CORNER_FWD"]),
    "{} <= {:.1f}".format(G["CORNER_SOFT_MT"], cap(G["CORNER_FWD"])))
chk("LOST_MT 不被缩", G["LOST_MT"] <= cap(G["LOST_FWD"]),
    "{} <= cap({})={:.1f}".format(G["LOST_MT"], G["LOST_FWD"], cap(G["LOST_FWD"])))
chk("MX_MAX 不被缩", G["MX_MAX"] <= cap(G["FORWARD"]),
    "{} <= cap({})={:.1f}".format(G["MX_MAX"], G["FORWARD"], cap(G["FORWARD"])))
# K_FWD_MT 的自洽性：mt 到实测峰值时，fwd 必须正好落回 FWD_MIN。
# 旧版分母写死 60，而 mt 根本到不了 60，导致这条减速从没生效过。
_f_at_peak = G["FORWARD"] - G["K_FWD_MT"] * G["MT_PEAK"]
chk("K_FWD_MT 让 mt 到顶时 fwd 落到 FWD_MIN", abs(_f_at_peak - G["FWD_MIN"]) < 0.01,
    "{} - {}*{} = {:.2f} ≈ FWD_MIN={}".format(
        G["FORWARD"], round(G["K_FWD_MT"], 4), G["MT_PEAK"], _f_at_peak, G["FWD_MIN"]))
chk("MT_PEAK 与 K_SPIN 自洽", abs(G["MT_PEAK"] - G["K_SPIN"] * 61.0) < 0.01,
    "MT_PEAK={} = K_SPIN({})*61".format(G["MT_PEAK"], G["K_SPIN"]))
chk("直道 FORWARD 的 cap 够放下 MX_MAX", G["MX_MAX"] <= cap(G["FORWARD"]),
    "MX_MAX={} <= cap({})={:.1f}".format(G["MX_MAX"], G["FORWARD"], cap(G["FORWARD"])))
chk("直角分界有序", G["CORNER_MIN_MS"] < G["CORNER_OPEN_MS"] < G["CORNER_MAX_MS"],
    "{} < {} < {}".format(G["CORNER_MIN_MS"], G["CORNER_OPEN_MS"], G["CORNER_MAX_MS"]))
chk("停车判据只剩 valid（MAX_TRANS 已删）", "MAX_TRANS" not in G,
    "MAX_TRANS 不在模块命名空间 = 已彻底删除")
# 2026-11-25 新增：FORWARD=115 曾被 STM32 的 APP_CMD_MAX=100 静默夹回，
# 直道提速只拿到 7% 而不是 20%。这里把「发出的数必须都在协议量程内」钉死。
_max_sent = max(G["FORWARD"], G["MX_MAX"], G["CORNER_MT"], G["LOST_MT"],
                G["CORNER_SOFT_MT"])
chk("发出的量都不超协议量程 CMD_MAX", _max_sent <= G["CMD_MAX"],
    "max(FORWARD={}, MX_MAX={}, CORNER_MT={}, LOST_MT={}, SOFT_MT={}) = {} <= CMD_MAX={}".format(
        G["FORWARD"], G["MX_MAX"], G["CORNER_MT"], G["LOST_MT"],
        G["CORNER_SOFT_MT"], _max_sent, G["CMD_MAX"]))
# 软转「信不信 control」和退出判据用同一个门槛，否则 valid=MIN_ROWS..EXIT-1
# 会落进「走 control 但退不出」的空档
chk("直角软转门槛 >= 丢线门槛（不留空档）",
    G["CORNER_EXIT_MIN_ROWS"] >= G["MIN_ROWS"],
    "CORNER_EXIT_MIN_ROWS={} >= MIN_ROWS={}".format(
        G["CORNER_EXIT_MIN_ROWS"], G["MIN_ROWS"]))
# 方向判据的可靠性由「采样点数」决定，不是采样区像素宽度
chk("方向判据至少 10 个采样点", G["CORNER_DIR_MIN_PX"] / G["CORNER_DIR_STRIDE"] >= 10,
    "{}px / stride {} = {:.0f} 点".format(
        G["CORNER_DIR_MIN_PX"], G["CORNER_DIR_STRIDE"],
        G["CORNER_DIR_MIN_PX"] / G["CORNER_DIR_STRIDE"]))
chk("CROSS_WIDE 可被 2*LINE_HALF 探测到（不会恒不成立）",
    G["CROSS_WIDE"] <= G["IMG_W"],
    "{} <= IMG_W={}".format(G["CROSS_WIDE"], G["IMG_W"]))
chk("CROSS_FILL 在 (0,1]", 0 < G["CROSS_FILL"] <= 1.0, str(G["CROSS_FILL"]))
chk("THRESH 在灰度范围", 0 <= G["THRESH_HI"] <= 255, str(G["THRESH_HI"]))
chk("SPIN_DEAD < 满舵对应 spin", G["SPIN_DEAD"] * G["K_SPIN"] < G["CMD_MAX"],
    "{}*{}={:.1f} < {}".format(G["SPIN_DEAD"], G["K_SPIN"], G["SPIN_DEAD"] * G["K_SPIN"], G["CMD_MAX"]))

bad = 0
for name, cond, detail in checks:
    print("  [{}] {:<44s} {}".format("OK " if cond else "!!!", name, detail))
    if not cond:
        bad += 1
print("  不通过 {} 项".format(bad))

print("\n" + "=" * 62)
print("3. 状态覆盖（main 里所有 state 赋值）")
print("=" * 62)
states = re.findall(r'state\s*=\s*"(\w)"', src)
from collections import Counter
for s, n in sorted(Counter(states).items()):
    print("  state={}  出现 {} 处".format(s, n))
print("  打印注释里声明: ", end="")
m = re.search(r"st: (.+)", src)
print(m.group(1) if m else "?")

print("\n" + "=" * 62)
print("4. 分支互斥性（每个 state 的出口）")
print("=" * 62)
print("  corner_dir != 0 且 el<OPEN      -> R/L  盲转（mt=±58）")
print("  corner_dir != 0 且 el>=OPEN     -> r/l  软转（闭环 / 保底 28）")
print("  corner_dir == 0 且 stop 且丢线   -> L    续跑（mt=±32 fwd=62）")
print("  corner_dir == 0 且 stop 且非丢线 -> S    停车")
print("  corner_dir == 0 且 not stop     -> N    闭环")

print("\n" + "=" * 62)
print("5. 调用关系（每个函数被谁调用）")
print("=" * 62)
# 按 ^def 切片取出各自的函数体。旧写法 src.split("def g(")[1] 会从 g 的定义
# 一直取到文件末尾，把后面所有函数都算成 g 的调用者 → 输出全是错的。
_chunks = re.split(r"^def ", src, flags=re.M)
_bodies = {}
for _ch in _chunks[1:]:
    _m = re.match(r"(\w+)", _ch)
    if _m:
        _bodies[_m.group(1)] = _ch
funcs = list(_bodies)
for f in funcs:
    users = []
    for g, body in _bodies.items():
        if g == f:
            continue
        if re.search(r"\b{}\s*\(".format(re.escape(f)), body):
            users.append(g)
    print("  {:<18s} <- {}".format(f, ", ".join(users) if users else "（无，顶层或入口）"))
