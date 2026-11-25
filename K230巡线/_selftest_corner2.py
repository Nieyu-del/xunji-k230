# -*- coding: utf-8 -*-
"""自检：假外设跑真 main()，验证两段式直角状态机发出的每一帧指令。

覆盖：
  1. L 形直角（右折）→ 触发 → 盲转 mt=58 → 400ms 后软转 mt=28 → 看到竖线退出
  2. 左折方向相反
  3. 线一直不给出可用形状 → 1400ms 超时退出（exit=time）
  4. 零反转网格：所有可能输入下慢轮 >= WHEEL_MIN、快轮 <= WHEEL_MAX
"""
import sys
import types
import math
import os
import time

for _n in ("media", "media.sensor", "media.display", "media.media"):
    _m = types.ModuleType(_n)
    sys.modules[_n] = _m
sys.modules["media"].sensor = sys.modules["media.sensor"]
sys.modules["media"].display = sys.modules["media.display"]
sys.modules["media"].media = sys.modules["media.media"]

# ---- 时间桩 ----
_T = [0]
time.ticks_ms = lambda: _T[0]
time.ticks_diff = lambda a, b: a - b
time.sleep_ms = lambda ms: None
os.exitpoint = lambda *a, **k: None
os.EXITPOINT_ENABLE_SLEEP = 1

FRAMES = []
UART_OUT = []
SNAP_N = [0]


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
        SNAP_N[0] += 1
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
    G = {"__name__": "mc_selftest", "__file__": SRC}
    exec(compile(src, SRC, "exec"), G)
    G["CAM_LOCK"] = False
    G["DEBUG_PRINT"] = True
    G["PRINT_EVERY"] = 1
    G["FPS_EVERY"] = 999999
    G["DEBUG_DISPLAY"] = False
    return G


class LineImg(object):
    HALF_W = 10.0

    def __init__(self, fn):
        self.fn = fn

    def get_pixel(self, x, y):
        return 0 if self.fn(x, y) else 255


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


def line_fn(e0, kappa, beta_deg=0.0):
    tb = math.tan(math.radians(beta_deg))

    def f(x, y):
        u = 239.0 - y
        xc = 160.0 + e0 + tb * u + kappa * u * u
        d = (xc - (160.0 + e0 + tb * (u + 0.5) + kappa * (u + 0.5) ** 2)) / 1.0
        c = math.cos(math.atan(d))
        if c < 0.02:
            c = 0.02
        return abs(x - xc) * c <= 10.0
    return f


def run_case(name, frames, maxn=60):
    global FRAMES, UART_OUT, _T, SNAP_N
    FRAMES = list(frames)
    UART_OUT = []
    _T[0] = 0
    SNAP_N[0] = 0
    G = load()
    import io
    from contextlib import redirect_stdout
    buf = io.StringIO()
    try:
        with redirect_stdout(buf):
            G["main"]()
    except KeyboardInterrupt:
        pass
    except SystemExit:
        pass
    print("\n---------- {} ----------".format(name))
    for ln in buf.getvalue().splitlines():
        if ln.startswith("[CORNER]") or ln.startswith("[INFO] 原帖"):
            print("  " + ln)
    # 压缩连续相同的帧
    seq = []
    for u in UART_OUT:
        if seq and seq[-1][0] == u:
            seq[-1][1] += 1
        else:
            seq.append([u, 1])
    print("  发出帧序列（去重）:")
    for u, n in seq[:14]:
        print("    x{:2d}  {}".format(n, u.strip()))
    if len(seq) > 14:
        print("    ... 共 {} 种".format(len(seq)))
    return [u.strip() for u in UART_OUT], buf.getvalue()


# ---------------- 1. 右折 L ----------------
frames = [LineImg(L_fn(+1, 160, 200, 150)) for _ in range(16)]
frames += [LineImg(line_fn(0, 0)) for _ in range(40)]
out, log = run_case("右折 L：0..15 帧是横线，16 帧起是干净竖直新线", frames)
blind = [u for u in out if u == "M0,87,58"]
soft = [u for u in out if u == "M0,87,28"]
print("  盲转帧 {} 个（期望 9~10）  软转帧 {} 个（期望 6）".format(len(blind), len(soft)))
print("  退出原因：{}".format([l for l in log.splitlines() if "exit=" in l]))

# ---------------- 2. 左折 ----------------
frames = [LineImg(L_fn(-1, 160, 200, 150)) for _ in range(16)]
frames += [LineImg(line_fn(0, 0)) for _ in range(40)]
out, log = run_case("左折 L（方向应为负）", frames)
print("  盲转帧(M0,87,-58) {} 个  软转帧(M0,87,-28) {} 个".format(
    len([u for u in out if u == "M0,87,-58"]), len([u for u in out if u == "M0,87,-28"])))

# ---------------- 3. 一直是横线 -> 超时 ----------------
frames = [LineImg(L_fn(+1, 160, 200, 150)) for _ in range(60)]
out, log = run_case("一直是横线：应 1400ms 超时退出", frames)
print("  退出原因：{}".format([l for l in log.splitlines() if "exit=" in l]))
print("  最后 3 帧: {}".format(out[-3:]))

# ---------------- 4. 零反转网格 ----------------
G = load()
shape_out = G["shape_out"]
control = G["control"]
WMIN = G["WHEEL_MIN"]
WMAX = G["WHEEL_MAX"]
bad = 0
worst = 999.0
n = 0
for tt in range(-160, 161, 4):
    for ss in range(-160, 161, 4):
        for fw in [80, 85, 87, 90, 92, 100]:
            mx, mt, fwd = control(float(tt), float(ss))
            # 用 fwd 反推四轮
            wheels = [fwd + mx + mt, fwd - mx - mt, fwd - mx + mt, fwd + mx - mt]
            n += 1
            if min(wheels) < WMIN - 1e-6 or max(wheels) > WMAX + 1e-6:
                bad += 1
            worst = min(worst, min(wheels))
print("\n---------- 零反转网格 ----------")
print("  组合 {} 组，越界 {} 组，最慢轮 {:.2f}（下限 {}）".format(n, bad, worst, WMIN))

# ---------------- 5. 语法 ----------------
import py_compile
py_compile.compile(SRC, doraise=True)
print("\n语法检查通过：{}".format(SRC))
