# -*- coding: utf-8 -*-
"""诊断 4：验证修法 —— 疑似行不要直接 break，先全宽复扫，
   跨度够宽才是真横线；不够宽说明只是窗口太窄（弯道远段），用全宽中点继续爬。

本脚本不改 main_corner.py，只在内存里替换 find_line 做 A/B 对比。
"""
import sys
import types
import math
import os

for _n in ("media", "media.sensor", "media.display", "media.media"):
    _m = types.ModuleType(_n)
    sys.modules[_n] = _m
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

SRC = os.path.join(os.path.dirname(os.path.abspath(__file__)), "main_corner.py")
src = open(SRC, encoding="utf-8").read().rstrip()[:-len("main()")]
G = {"__name__": "mc_under_test", "__file__": SRC}
exec(compile(src, SRC, "exec"), G)

find_line_old = G["find_line"]
_row_center = G["_row_center"]
_find_seed = G["_find_seed"]
compute_error = G["compute_error"]
control = G["control"]
THRESH = G["THRESH_HI"]
W = G["IMG_W"]
WY = G["WIN_Y"]
WH = G["WIN_H"]
STEP = G["LINE_STEP"]
NROWS = G["LINE_ROWS"]
MID = G["MIDPOINT"]
CF = G["CROSS_FILL"]

CROSS_WIDE = 130          # 真横线的全宽连续黑段下限（px）
WIDE_STRIDE = 2           # 复扫步长


def _row_wide(img, y, stride=WIDE_STRIDE):
    """全宽扫：返回 (最长连续黑段长度, 段中点-IMG_W/2, 黑像素总数)。"""
    best = 0
    best_c = 0
    left = -1
    cnt = 0
    for x in range(0, W, stride):
        if img.get_pixel(x, y) <= THRESH:
            cnt += 1
            if left < 0:
                left = x
            run = x - left + stride
            if run > best:
                best = run
                best_c = (left + x) // 2 - MID
        else:
            left = -1
    return best, best_c, cnt


def find_line_new(img):
    rows = []
    y = WY + WH - 1
    seed = _find_seed(img, y)
    if seed is None:
        return rows, False, -1, MID
    start = seed
    for _ in range(NROWS):
        if y < WY:
            break
        c, fill = _row_center(img, y, start)
        if c is None:
            break
        if fill >= CF:
            span, wc, cnt = _row_wide(img, y)
            if span >= CROSS_WIDE:
                return rows, True, y, start        # 真横线
            # 只是斜得厉害：用全宽中点继续，别截断
            rows.append(wc)
            start = wc + MID
            y -= STEP
            continue
        rows.append(c)
        start = c + MID
        y -= STEP
    return rows, False, -1, MID


class LineImg(object):
    HALF_W = 10.0

    def __init__(self, xc_fn):
        self.xc = xc_fn
        self.calls = 0

    def get_pixel(self, x, y):
        self.calls += 1
        xc = self.xc(y)
        d = (self.xc(y + 0.5) - self.xc(y - 0.5))
        c = math.cos(math.atan(d))
        if c < 0.02:
            c = 0.02
        return 0 if abs(x - xc) * c <= self.HALF_W else 255


def para(e0, beta_deg, kappa):
    tb = math.tan(math.radians(beta_deg))

    def xc(y):
        u = 239.0 - y
        return 160.0 + e0 + tb * u + kappa * u * u
    return LineImg(xc)


def L_img(side=+1, jx=160, jy=200, arm=150):
    """尖锐 90°：竖线在 x=jx（y>jy），横段从 (jx,jy) 往 side 侧延伸 arm。"""
    half = 10

    def is_black(x, y):
        if abs(x - jx) <= half and y >= jy - half:
            return True
        if abs(y - jy) <= half:
            d = (x - jx) * side
            if 0 <= d <= arm:
                return True
        return False

    class L(object):
        def __init__(self):
            self.calls = 0

        def get_pixel(self, x, y):
            self.calls += 1
            return 0 if is_black(x, y) else 255
    return L()


def run(tag, img, fn):
    rows, hit, cy, jx = fn(img)
    if rows:
        t, s = compute_error(rows)
        mt = control(t, s)[1]
    else:
        t = s = mt = 0.0
    return len(rows), int(hit), cy, t, mt


print("=== A. 弯道：旧 vs 新（新判据不该截断）===")
print("  k      b   valid旧/新   hit旧/新   cy旧/新    mt旧     mt新   应该")
for k in (0.030, 0.035, 0.045, 0.055, 0.070):
    for b in (0, 20, 40, 60):
        img1 = para(0, b, k)
        img2 = para(0, b, k)
        img3 = para(0, b, k)
        v1, h1, c1, t1, m1 = run("", img1, find_line_old)
        v2, h2, c2, t2, m2 = run("", img2, find_line_new)
        G["CROSS_FILL"] = 1.01
        v3, h3, c3, t3, m3 = run("", img3, find_line_old)
        G["CROSS_FILL"] = CF
        print("  {:.3f} {:3d}   {:2d}/{:2d}      {} / {}      {:3d}/{:3d}   {:+6.1f}  {:+6.1f}  {:+6.1f}".format(
            k, b, v1, v2, h1, h2, c1, c2, m1, m2, m3))

print("\n=== B. 真直角 L 形：新判据必须仍然识别（arm 长度扫描）===")
print("  arm   valid旧/新  hit旧/新  cy旧/新")
for arm in (50, 80, 100, 130, 160, 200, 250):
    for jy in (200, 215):
        i1 = L_img(+1, 160, jy, arm)
        i2 = L_img(+1, 160, jy, arm)
        R1 = find_line_old(i1)
        R2 = find_line_new(i2)
        print("  {:3d}@y{}   {:2d}/{:2d}       {} / {}      {:3d}/{:3d}".format(
            arm, jy, len(R1[0]), len(R2[0]), int(R1[1]), int(R2[1]), R1[2], R2[2]))

print("\n=== C. 成本：每帧 get_pixel 次数 ===")
for tag, k in (("直道", 0.0), ("缓弯 k=0.02", 0.020), ("急弯 k=0.045", 0.045), ("极急 k=0.070", 0.070)):
    a = para(0, 0, k)
    b2 = para(0, 0, k)
    find_line_old(a)
    find_line_new(b2)
    print("  {:<14} 旧 {:5d} 次   新 {:5d} 次   比值 {:.2f}".format(
        tag, a.calls, b2.calls, float(b2.calls) / max(1, a.calls)))
