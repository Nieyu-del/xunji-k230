# -*- coding: utf-8 -*-
"""验证「直角软转段 valid=4~5」到底发什么。

现状:
  软转信任 control 的门槛 = MIN_ROWS        = 4
  退出判据的行数门槛     = CORNER_EXIT_MIN_ROWS = 6
  -> valid=4,5 落在中间：走 control，但永远退不出

本脚本用真 find_line / compute_error / control，构造「直角转完后画面里只剩
5~6 行新方向的线」，看两种写法各自发什么帧。
"""
import sys
import types
import math
import os

for _n in ("media", "media.sensor", "media.display", "media.media"):
    sys.modules[_n] = types.ModuleType(_n)
sys.modules["media"].sensor = sys.modules["media.sensor"]
sys.modules["media"].display = sys.modules["media.display"]
sys.modules["media"].media = sys.modules["media.media"]
_mc = types.ModuleType("machine")
_mc.UART = object
_mc.FPIOA = object
sys.modules["machine"] = _mc

SRC = os.path.join(os.path.dirname(os.path.abspath(__file__)), "main_corner.py")
src = open(SRC, encoding="utf-8").read().rstrip()
src = src[:-len("main()")]
G = {"__name__": "diag"}
exec(compile(src, SRC, "exec"), G)

find_line = G["find_line"]
compute_error = G["compute_error"]
control = G["control"]
shape_out = G["shape_out"]
MIDPOINT = G["MIDPOINT"]
WIN_Y = G["WIN_Y"]
WIN_H = G["WIN_H"]
LINE_STEP = G["LINE_STEP"]
MIN_ROWS = G["MIN_ROWS"]
EXIT_MIN = G["CORNER_EXIT_MIN_ROWS"]
SOFT_MT = G["CORNER_SOFT_MT"]
CORNER_FWD = G["CORNER_FWD"]
FWD_MIN = G["FWD_MIN"]
WHEEL_MIN = G["WHEEL_MIN"]
WHEEL_MAX = G["WHEEL_MAX"]
HALF = 10


class Img(object):
    def __init__(self, fn):
        self.fn = fn

    def get_pixel(self, x, y):
        return 0 if self.fn(x, y) else 255


print("=" * 74)
print("门槛对照")
print("=" * 74)
print("  MIN_ROWS             = {}   <- 软转「走 control」的门槛".format(MIN_ROWS))
print("  CORNER_EXIT_MIN_ROWS = {}   <- 软转「允许退出」的门槛".format(EXIT_MIN))
print("  空档 = valid {}~{}".format(MIN_ROWS, EXIT_MIN - 1))
print()

print("=" * 74)
print("构造：直角转完后，画面里只剩下面几行新方向的线（竖直、偏移 e0）")
print("=" * 74)
print()
hdr = "{:<8} {:>6} {:>22} {:>24}".format("行数", "e0", "现码 (>=4 走 control)", "建议 (>=6 才走 control)")
print("-" * 74)

for n_rows in (4, 5, 6, 8):
    for e0 in (0, 20, 40):
        # 只让窗口最低的 n_rows 个采样行有线，往上全白
        y_low = WIN_Y + WIN_H - 1
        y_top = y_low - (n_rows - 1) * LINE_STEP
        fn = lambda x, y, yt=y_top, e=e0: (y >= yt) and (abs(x - (MIDPOINT + e)) <= HALF)
        img = Img(fn)
        rows, hit, cy, jx = find_line(img)
        v = len(rows)
        if v == 0:
            continue

        # --- 现码 ---
        if v >= MIN_ROWS and not hit:
            t, s = compute_error(rows)
            mx1, mt1, fwd1 = control(t, s)
            tag1 = "M{}, {}, {}  mt={:.0f}".format(int(mx1), int(fwd1), int(mt1), mt1)
        else:
            mx1 = 0.0
            mt1 = SOFT_MT
            fwd1 = CORNER_FWD
            mx1, mt1 = shape_out(mx1, mt1, fwd1)
            tag1 = "保底 M{}, {}, {}  mt={:.0f}".format(
                int(mx1), int(fwd1), int(mt1), mt1)

        # --- 建议 ---
        if v >= EXIT_MIN and not hit:
            t, s = compute_error(rows)
            mx2, mt2, fwd2 = control(t, s)
            tag2 = "M{}, {}, {}  mt={:.0f}".format(int(mx2), int(fwd2), int(mt2), mt2)
        else:
            mx2 = 0.0
            mt2 = SOFT_MT
            fwd2 = CORNER_FWD
            mx2, mt2 = shape_out(mx2, mt2, fwd2)
            tag2 = "保底 M{}, {}, {}  mt={:.0f}".format(
                int(mx2), int(fwd2), int(mt2), mt2)

        print("{:<8} {:>6} {:>22} {:>24}".format(v, e0, tag1, tag2))
    print()

print("=" * 74)
print("这个空档的第二个后果：状态退不出 -> 冷却不开始 -> 下一个折角进不去")
print("=" * 74)
print("  corner_dir 只有在退出判据成立（或超时）时才清零。")
print("  valid 卡在 4~5 时：")
print("    - 退出判据需要 valid >= {} -> 不成立".format(EXIT_MIN))
print("    - 只能等 CORNER_MAX_MS={}ms 超时".format(G["CORNER_MAX_MS"]))
print("    - 这 {}ms 内 corner_dir != 0，新的横线不会触发新的直角".format(
    G["CORNER_MAX_MS"]))
print("    - 台阶形（转90° -> 走一小段 -> 再折回来）的第二折角正好落在这段里")
