# -*- coding: utf-8 -*-
"""审核用诊断：挖三个我没把握的地方

A. hit_cross=True 但 valid < MIN_ROWS 时会不会「单点噪声驱动满舵」
   stop = (valid == 0) or (valid < MIN_ROWS and not hit_cross)
   → valid=1,2,3 且撞横线时 stop=False，直接 control(rows[0], mean(rows))

B. cross_direction 在车贴边时采样点还剩几个（CORNER_DIR_MIN_PX=20 够不够）

C. CORNER_EXIT_ANGLE=15 的角度估计在不同 valid 下的精度
   （首尾两点法，噪声余量够不够）
"""
import sys
import types
import math
import os
import time

for _n in ("media", "media.sensor", "media.display", "media.media"):
    sys.modules[_n] = types.ModuleType(_n)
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
    def __init__(self, *a, **k): pass
    def reset(self): pass
    def set_framesize(self, *a, **k): pass
    def set_pixformat(self, *a, **k): pass
    def set_auto_exposure(self, *a, **k): pass
    def set_auto_gain(self, *a, **k): pass
    def run(self): pass
    def stop(self): pass
    def snapshot(self, *a, **k):
        _T[0] += 40
        if not FRAMES:
            raise KeyboardInterrupt()
        return FRAMES.pop(0)


class FakeUART(object):
    UART2 = 2; EIGHTBITS = 8; PARITY_NONE = 0; STOPBITS_ONE = 1
    def __init__(self, *a, **k): pass
    def write(self, b):
        UART_OUT.append(b.decode() if isinstance(b, bytes) else str(b))
    def deinit(self): pass


class FakeFPIOA(object):
    UART2_TXD = 1; UART2_RXD = 2
    def set_function(self, *a): pass


class FakeMedia(object):
    @staticmethod
    def init(): pass
    @staticmethod
    def deinit(): pass


class FakeDisplay(object):
    VIRT = 1
    @staticmethod
    def init(*a, **k): pass
    @staticmethod
    def show_image(img): pass
    @staticmethod
    def deinit(): pass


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
    src = src.rstrip()[:-len("main()")]
    G = {"__name__": "diag", "__file__": SRC}
    exec(compile(src, SRC, "exec"), G)
    G["CAM_LOCK"] = False
    G["DEBUG_PRINT"] = False
    G["FPS_EVERY"] = 999999
    G["DEBUG_DISPLAY"] = False
    return G


G = load()
find_line = G["find_line"]
cross_direction = G["cross_direction"]
compute_error = G["compute_error"]
control = G["control"]
MIDPOINT = G["MIDPOINT"]
WIN_Y = G["WIN_Y"]
WIN_H = G["WIN_H"]
LINE_STEP = G["LINE_STEP"]
LINE_HALF = G["LINE_HALF"]
THRESH = G["THRESH_HI"]
CORNER_DIR_MIN_PX = G["CORNER_DIR_MIN_PX"]
CORNER_DIR_STRIDE = G["CORNER_DIR_STRIDE"]
MIN_ROWS = G["MIN_ROWS"]
CORNER_TRIGGER_ROWS = G["CORNER_TRIGGER_ROWS"]
CORNER_EXIT_MIN_ROWS = G["CORNER_EXIT_MIN_ROWS"]
CORNER_EXIT_ANGLE = G["CORNER_EXIT_ANGLE"]
IMG_W = G["IMG_W"]

HW = 10.0


class Img(object):
    """fn(x,y) -> True 表示黑。线宽按「垂直于线方向 20px」建模。"""
    def __init__(self, fn):
        self.fn = fn
    def get_pixel(self, x, y):
        return 0 if self.fn(x, y) else 255


def vertical(cx, half=HW):
    return lambda x, y: abs(x - cx) <= half


def horizontal(cy, half=HW):
    return lambda x, y: abs(y - cy) <= half


def combine(*fns):
    return lambda x, y: any(f(x, y) for f in fns)


def slanted(e_bottom, beta_deg):
    """过底行 x=MIDPOINT+e_bottom、与竖直夹角 beta 的线（水平截距 20/cos）。"""
    tb = math.tan(math.radians(beta_deg))
    hw = HW / math.cos(math.radians(beta_deg))
    y0 = WIN_Y + WIN_H - 1
    return lambda x, y: abs(x - (MIDPOINT + e_bottom + tb * (y0 - y))) <= hw


print("=" * 76)
print("A. 撞横线但行数不够时，main() 到底发什么")
print("=" * 76)
print("构造：底行有一条偏 40px 的竖线，往上第 k 行开始整幅横线（3 行厚）")
print("      -> valid=k，hit_cross=True，cross_direction 判不出方向（左右都黑）")
print()
print("{:<6} {:>6} {:>7} {:>9} {:>22} {:>9} {:>9}".format(
    "场景", "valid", "方向", "会发什么", "帧", "现码stop", "建议stop"))
print("-" * 76)

for k in (1, 2, 3, 4, 5):
    y_cross = (WIN_Y + WIN_H - 1) - k * LINE_STEP
    fn = lambda x, y, yc=y_cross: (abs(x - (MIDPOINT + 40)) <= HW) or (y <= yc)
    img = Img(fn)
    rows, hit, cy, jx = find_line(img)
    d = cross_direction(img, cy, jx) if hit else 0
    v = len(rows)
    if not rows:
        frame, what = "（rows 空）", "停"
    else:
        trans, spin = compute_error(rows)
        mx, mt, fwd = control(trans, spin)
        frame = "M{}, {}, {}".format(int(mx), int(fwd), int(mt))
        what = "mt={:.0f}".format(mt)
    # 现码：只看 hit_cross
    stop_now = (v == 0) or (v < MIN_ROWS and not hit)
    # 建议：撞横线也要够行数才算「进了路口」
    cross_ok = hit and v >= CORNER_TRIGGER_ROWS
    stop_fix = (v == 0) or (v < MIN_ROWS and not cross_ok)
    print("{:<6} {:>6} {:>7} {:>9} {:>22} {:>9} {:>9}".format(
        "k=%d" % k, v, d, what, frame,
        "停" if stop_now else "**走**",
        "停" if stop_fix else "走"))

print()
print("  现码在 k=1~5 全部走 control —— valid=1 时用单行数据发了上面那个 mt。")
print("  建议修法只放行 k>=CORNER_TRIGGER_ROWS({}) 的，k=1,2 转成续跑。".format(
    CORNER_TRIGGER_ROWS))

print()
print("=" * 76)
print("B. cross_direction 在车贴边时的采样点数")
print("=" * 76)
print("CORNER_DIR_MIN_PX={}  CORNER_DIR_STRIDE={}".format(
    CORNER_DIR_MIN_PX, CORNER_DIR_STRIDE))
print()
print("{:>10} {:>8} {:>8} {:>8} {:>8} {:>28}".format(
    "junction", "lo", "hi", "左侧点数", "右侧点数", "后果"))
print("-" * 76)
for jx in (20, 30, 40, 60, 80, 120, 160, 200, 240, 280, 300):
    lo = max(0, jx - LINE_HALF)
    hi = min(IMG_W, jx + LINE_HALF)
    ln = len(range(0, lo, CORNER_DIR_STRIDE))
    rn = len(range(hi, IMG_W, CORNER_DIR_STRIDE))
    if lo < CORNER_DIR_MIN_PX or IMG_W - hi < CORNER_DIR_MIN_PX:
        verdict = "拒绝判方向（安全）"
    elif min(ln, rn) < 8:
        verdict = "*** 只用 %d 个点判 90° 方向 ***" % min(ln, rn)
    else:
        verdict = "ok"
    print("{:>10} {:>8} {:>8} {:>8} {:>8} {:>28}".format(jx, lo, hi, ln, rn, verdict))

print()
print("=" * 76)
print("C. CORNER_EXIT_ANGLE 的估计精度（首尾两点法）")
print("=" * 76)
print("真值 beta=0（完全竖直），看不同 valid 下 atan2(|rows[0]-rows[-1]|, dy) 的读数")
print()
print("{:>8} {:>8} {:>12} {:>14} {:>10}".format(
    "valid", "dy", "读数(度)", "判据<15 成立?", "余量"))
print("-" * 76)
for target_valid in (4, 6, 8, 10, 15, 20, 30):
    fn = vertical(MIDPOINT + 0)
    img = Img(fn)
    rows, hit, cy, jx = find_line(img)
    v = min(target_valid, len(rows))
    if v < 2:
        continue
    sub = rows[:v]
    dy = (v - 1) * LINE_STEP
    dx = abs(sub[0] - sub[-1])
    ang = math.degrees(math.atan2(dx, dy))
    print("{:>8} {:>8} {:>12.1f} {:>14} {:>10.1f}".format(
        v, dy, ang, "是" if ang < CORNER_EXIT_ANGLE else "否",
        CORNER_EXIT_ANGLE - ang))

print()
print("  再测「线本身偏 10° 时，valid 从 30 掉到 6，读数变成多少」")
print()
print("{:>8} {:>10} {:>12} {:>12}".format("valid", "真值", "读数", "误差"))
print("-" * 76)
for beta in (0, 5, 10, 20):
    fn = slanted(0, beta)
    img = Img(fn)
    rows, hit, cy, jx = find_line(img)
    for v in (6, 10, 20, 30):
        if v > len(rows):
            continue
        sub = rows[:v]
        dy = (v - 1) * LINE_STEP
        dx = abs(sub[0] - sub[-1])
        ang = math.degrees(math.atan2(dx, dy))
        print("{:>8} {:>10.1f} {:>12.1f} {:>12.1f}".format(
            v, beta, ang, ang - beta))
    print()

print("=" * 76)
print("D. 一致性问题：软转信任 control 的行数 vs 退出判据要求的行数")
print("=" * 76)
print("  MIN_ROWS           = {}   （valid >= 它才走 control）".format(MIN_ROWS))
print("  CORNER_EXIT_MIN_ROWS = {}   （valid >= 它才测角度 / 才可能退出）".format(
    CORNER_EXIT_MIN_ROWS))
if CORNER_EXIT_MIN_ROWS > MIN_ROWS:
    print("  *** valid={}~{} 时：走 control（可能给 mt=0），但永远不满足退出判据".format(
        MIN_ROWS, CORNER_EXIT_MIN_ROWS - 1))
    print("      -> 只能等 CORNER_MAX_MS={}ms 超时".format(G["CORNER_MAX_MS"]))
