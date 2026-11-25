# -*- coding: utf-8 -*-
"""自检 3：验证这一轮的三处改动 + 回归

1. 急弯不再被 CROSS_FILL 误截断（mt 恢复到「关闭判据」的水平）
2. 真 L 形直角仍然识别（arm>=130），短横段已知会漏
3. valid<MIN_ROWS 时按最后方向续跑，不当场停死
4. MAX_TRANS 已删除：底行偏出 80px 时不再停车（旧版会立刻 M0,0,0 并死锁）
5. 零反转网格
"""
import sys
import types
import math
import os
import time
import io
from contextlib import redirect_stdout

for _n in ("media", "media.sensor", "media.display", "media.media"):
    _m = types.ModuleType(_n)
    sys.modules[_n] = _m
sys.modules["media"].sensor = sys.modules["media.sensor"]
sys.modules["media"].display = sys.modules["media.display"]
sys.modules["media"].media = sys.modules["media.media"]

_T = [0]
time.ticks_ms = lambda: _T[0]
time.ticks_diff = lambda a, b: a - b
time.sleep_ms = lambda ms: None
os.exitpoint = lambda *a, **k: None
os.EXITPOINT_ENABLE_SLEEP = 1

FRAMES = []
UART_OUT = []


class FakeSensor(object):
    GRAYSCALE = 1

    def __init__(self, *a, **k):
        pass

    def reset(self):
        pass

    def set_framesize(self, *a, **k):
        pass

    def set_pixformat(self, *a, **k):
        pass

    def set_auto_exposure(self, *a, **k):
        pass

    def set_auto_gain(self, *a, **k):
        pass

    def run(self):
        pass

    def stop(self):
        pass

    def snapshot(self, *a, **k):
        _T[0] += 40
        if not FRAMES:
            raise KeyboardInterrupt()
        return FRAMES.pop(0)


class FakeUART(object):
    UART2 = 2
    EIGHTBITS = 8
    PARITY_NONE = 0
    STOPBITS_ONE = 1

    def __init__(self, *a, **k):
        pass

    def write(self, b):
        UART_OUT.append(b.decode() if isinstance(b, bytes) else str(b))

    def deinit(self):
        pass


class FakeFPIOA(object):
    UART2_TXD = 1
    UART2_RXD = 2

    def set_function(self, *a):
        pass


class FakeMedia(object):
    @staticmethod
    def init():
        pass

    @staticmethod
    def deinit():
        pass


class FakeDisplay(object):
    VIRT = 1

    @staticmethod
    def init(*a, **k):
        pass

    @staticmethod
    def show_image(img):
        pass

    @staticmethod
    def deinit():
        pass


_sk = sys.modules["media.sensor"]
_sk.Sensor = FakeSensor
_sk.CAM_CHN_ID_0 = 0
sys.modules["media.media"].MediaManager = FakeMedia
sys.modules["media.display"].Display = FakeDisplay
_mc = types.ModuleType("machine")
_mc.UART = FakeUART
_mc.FPIOA = FakeFPIOA
sys.modules["machine"] = _mc

SRC = os.path.join(os.path.dirname(os.path.abspath(__file__)), "main_corner.py")


def load():
    src = open(SRC, encoding="utf-8").read()
    assert src.rstrip().endswith("main()")
    src = src.rstrip()[:-len("main()")]
    G = {"__name__": "mc_selftest3", "__file__": SRC}
    exec(compile(src, SRC, "exec"), G)
    G["CAM_LOCK"] = False
    G["DEBUG_PRINT"] = True
    G["PRINT_EVERY"] = 1
    G["FPS_EVERY"] = 999999
    G["DEBUG_DISPLAY"] = False
    return G


G = load()
print("参数检查:")
for k in ("CROSS_WIDE", "WIDE_STRIDE", "LEAD_COMP", "LOST_KEEP_MS", "LOST_FWD",
          "LOST_MT", "CORNER_OPEN_MS", "CORNER_SOFT_MT",
          "CORNER_MAX_MS", "CORNER_COOLDOWN_MS"):
    print("  {:20s} = {}".format(k, G[k]))
cap = min(G["LOST_FWD"] - G["WHEEL_MIN"], G["WHEEL_MAX"] - G["LOST_FWD"])
print("  续跑额度 cap = min({}-25, 150-{}) = {} ; LOST_MT={} {}".format(
    G["LOST_FWD"], G["LOST_FWD"], cap, G["LOST_MT"],
    "OK" if G["LOST_MT"] <= cap else "*** 会被 shape_out 缩 ***"))


class LineImg(object):
    HALF_W = 10.0

    def __init__(self, fn):
        self.fn = fn

    def get_pixel(self, x, y):
        return 0 if self.fn(x, y) else 255


class EmptyImg(object):
    def get_pixel(self, x, y):
        return 255


def para_fn(e0, beta_deg, kappa):
    tb = math.tan(math.radians(beta_deg))

    def f(x, y):
        u = 239.0 - y
        xc = 160.0 + e0 + tb * u + kappa * u * u
        d = 2 * kappa * u + tb
        c = math.cos(math.atan(d))
        if c < 0.02:
            c = 0.02
        return abs(x - xc) * c <= 10.0
    return f


def L_fn(side, jx, jy, arm, half=10):
    def f(x, y):
        if abs(x - jx) <= half and y >= jy - half:
            return True
        if abs(y - jy) <= half:
            d = (x - jx) * side
            if 0 <= d <= arm:
                return True
        return False
    return f


def run_main(name, frames, show=12):
    global FRAMES, UART_OUT
    FRAMES = list(frames)
    UART_OUT = []
    _T[0] = 0
    g = load()
    buf = io.StringIO()
    try:
        with redirect_stdout(buf):
            g["main"]()
    except KeyboardInterrupt:
        pass
    print("\n---- {} ----".format(name))
    for ln in buf.getvalue().splitlines():
        if "exit=" in ln:
            print("  " + ln)
    seq = []
    for u in UART_OUT:
        u = u.strip()
        if seq and seq[-1][0] == u:
            seq[-1][1] += 1
        else:
            seq.append([u, 1])
    for u, n in seq[:show]:
        print("    x{:2d}  {}".format(n, u))
    if len(seq) > show:
        print("    ...")
    return [u.strip() for u in UART_OUT]


# ============ 1. 急弯 mt 恢复 ============
print("\n===== 1. 急弯：mt 是否恢复到「关闭横线判据」的水平 =====")
find_line = G["find_line"]
compute_error = G["compute_error"]
control = G["control"]
CF = G["CROSS_FILL"]
print("  k      b   valid  hit   mt新   mt(关闭判据)")
ok = True
for k in (0.030, 0.035, 0.045, 0.055, 0.070):
    for b in (0, 40):
        rows, hit, cy, jx = find_line(LineImg(para_fn(0, b, k)))
        m_new = control(*compute_error(rows))[1] if rows else 0.0
        G["CROSS_FILL"] = 1.01
        rows2, _, _, _ = find_line(LineImg(para_fn(0, b, k)))
        G["CROSS_FILL"] = CF
        m_ref = control(*compute_error(rows2))[1] if rows2 else 0.0
        d = abs(m_new - m_ref)
        if d > 3:
            ok = False
        print("  {:.3f} {:3d}   {:2d}    {}  {:+6.1f}  {:+6.1f}   {}".format(
            k, b, len(rows), int(hit), m_new, m_ref, "OK" if d <= 3 else "<<< 差 {}".format(d)))
print("  结论: {}".format("急弯不再被截断" if ok else "*** 仍有截断 ***"))

# ============ 2. 真直角仍识别 ============
print("\n===== 2. 真 L 形直角：arm 扫描 =====")
for arm in (80, 100, 130, 160, 220):
    rows, hit, cy, jx = find_line(LineImg(L_fn(+1, 160, 200, arm)))
    d = G["cross_direction"](LineImg(L_fn(+1, 160, 200, arm)), cy, jx) if hit else 0
    print("  arm={:3d}  valid={:2d} hit={} cy={:3d} dir={:+d} {}".format(
        arm, len(rows), int(hit), cy, d, "" if hit else "<< 漏判"))

# ============ 3. 失线续跑 ============
frames = [LineImg(L_fn(+1, 160, 200, 160)) for _ in range(16)]
frames += [EmptyImg() for _ in range(40)]
out = run_main("3. 直角中丢线 → 应出现 L（续跑）而不是一路 S", frames, show=10)
nL = len([u for u in out if u in ("M0,62,32", "M0,62,-32")])
nS = len([u for u in out if u == "M0,0,0"])
print("  续跑帧 {} 个（期望 ~17 = 700ms/40ms），停车帧 {} 个".format(nL, nS))

# ============ 4. 偏出不再停车（MAX_TRANS 已删除）============
# 旧版：直角退出时允许 |trans| 到 95，但 MAX_TRANS=60，宽限一过立刻停死。
# 现在没有这个判据了，偏出 80px 应该一路正常走，一帧 S 都不该出现。
frames = [LineImg(L_fn(+1, 160, 200, 160)) for _ in range(16)]
frames += [LineImg(para_fn(80, 0, 0)) for _ in range(40)]
out = run_main("4. 退出直角后 trans=80：旧版会停死，现在应全程走", frames, show=10)
body = out[:-1]        # 最后一条是 finally 里的安全帧 M0,0,0，不算
nS = len([u for u in body if u == "M0,0,0"])
print("  停车帧 {} 个（期望 0）{}".format(nS, "  <<< 仍在停车" if nS else "  OK"))

# ============ 5. 偏出多少才停车（MAX_TRANS 删除后的边界）============
# 旧版 61px 就停。现在唯一能停的是「看不到线」，所以 e0 一直到 150 都该走。
# e0=160 时线中点正好贴画面右边缘，_find_seed 扫不到 -> valid=0 -> 停，这是对的。
print("\n===== 5. 偏出边界扫描 =====")
for e0 in (60, 80, 100, 120, 140, 150, 160):
    frames = [LineImg(para_fn(e0, 0, 0)) for _ in range(8)]
    out = run_main("5. 底行偏出 {}px".format(e0), frames, show=2)
    body = out[:-1]
    nS = len([u for u in body if u == "M0,0,0"])
    print("  e0={:3d} 停车 {} 帧 {}".format(
        e0, nS, "OK(继续走)" if nS == 0 else "停(线已出画，符合预期)"))

# ============ 5.5 直角软转段：valid=4~5 必须走保底，不能信 control ============
# 旧版这里有两个门槛打架：软转信任 control 用 MIN_ROWS(4)，退出判据用
# CORNER_EXIT_MIN_ROWS(6)。valid=4~5 时「走 control 但永远退不出」，
# 而 control 拿 4~5 行数据算出的结果不可信 —— 线正好居中时给 mt=0 + fwd=115，
# 车停转直冲（实测）。修法：软转门槛也提到 6，不足就走保底 mt=28。
print("\n===== 5.5 直角软转段 valid=5：应发保底 M0,87,28 =====")
_CX = G["MIDPOINT"]
# 前 12 帧 L 形：触发直角 + 走完 400ms 盲转（10 帧）
# 之后只留画面最低 5 行竖直的线（centered），valid=5
frames = [LineImg(L_fn(+1, 160, 200, 160)) for _ in range(12)]
_only5 = lambda x, y: (y >= 231) and (abs(x - _CX) <= 10)
frames += [LineImg(_only5) for _ in range(8)]
out = run_main("5.5 软转段 valid=5（线在中心）", frames, show=8)
body = out[:-1]
soft = len([u for u in body if u == "M0,87,28"])
rush = len([u for u in body if u.startswith("M0,115,")])
print("  保底帧 {} 个（期望 >0）  直冲帧 M0,115,* {} 个（期望 0）  {}".format(
    soft, rush, "OK" if soft > 0 and rush == 0 else "  <<< 仍在信 control"))

# ============ 5.6 撞横线但 valid=1：不许拿单行数据给满舵 ============
# 旧版 stop = valid<MIN_ROWS and not hit_cross -> valid=1 且撞横线时判「可以走」，
# control 拿单行数据发出 mt=32。修法：撞横线也要 valid>=CORNER_TRIGGER_ROWS(3)
# 才算「进了路口」，否则按丢线处理（续跑）。
print("\n===== 5.6 撞横线但只剩 1 行：应续跑，不许 control 满舵 =====")
frames = [LineImg(para_fn(40, 0, 0)) for _ in range(2)]      # 先建立 last_mt=32
_hit_1row = lambda x, y: (abs(x - (_CX + 40)) <= 10) or (y <= 237)
frames += [LineImg(_hit_1row) for _ in range(6)]
out = run_main("5.6 valid=1 + hit_cross", frames, show=8)
body = out[2:-1]        # 前 2 帧是正常控制帧（用来建立 last_mt），不算
ctrl_bad = len([u for u in body if u == "M18,96,32"])
lost_ok = len([u for u in body if u.startswith("M0,62,")])
print("  body 帧数 {}  单行满舵帧 M18,96,32 {} 个（期望 0）  续跑帧 {} 个（期望 >0）  {}".format(
    len(body), ctrl_bad, lost_ok,
    "OK" if ctrl_bad == 0 and lost_ok > 0 else "  <<< 仍在信 control"))

# ============ 6. 零反转 ============
bad = 0
n = 0
worst = 999.0
WMIN, WMAX = G["WHEEL_MIN"], G["WHEEL_MAX"]
for tt in range(-160, 161, 4):
    for ss in range(-160, 161, 4):
        mx, mt, fwd = control(float(tt), float(ss))
        w = [fwd + mx + mt, fwd - mx - mt, fwd - mx + mt, fwd + mx - mt]
        n += 1
        if min(w) < WMIN - 1e-6 or max(w) > WMAX + 1e-6:
            bad += 1
        worst = min(worst, min(w))
print("\n===== 6. 零反转 =====")
print("  {} 组，越界 {}，最慢轮 {:.2f}".format(n, bad, worst))

import py_compile
py_compile.compile(SRC, doraise=True)
print("\n语法检查通过")
