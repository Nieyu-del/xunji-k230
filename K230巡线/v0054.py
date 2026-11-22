# -*- coding: utf-8 -*-
"""
庐山派 K230 / CanMV IDE 巡线主程序（main.py）
====================================================================
蓝本：B站 BV1ZT4y1D716《OpenMV视觉巡线(寻线)开源详细讲》配套源码
  - 视频中巡黑线程序.py   ← 主算法蓝本（6 段 ROI / 自适应阈值 / 双 PID）
  - pid.py                 ← PID 类（本文件内嵌移植版）
  - 早期巡红线程序.py       ← 只参考它的色块索引写法 b[5]

【相对原源码改了什么】
1. 删掉 car / text 两个库：庐山派不是原作者那辆麦轮小车，没有
   car.screen / car.drive / car.touch_button / text.paragraph。
   开机文字、触摸按键、三画面显示全部删除（板子没有实体屏幕）。
2. 摄像头初始化按庐山派 K230 官方 CanMV API 重写：
       from media.sensor import *；Sensor(id=2)
       set_framesize(width=..., height=..., chn=CAM_CHN_ID_0)
       set_pixformat(Sensor.GRAYSCALE, chn=CAM_CHN_ID_0)
   OpenMV 那种 sensor.set_xxx() 模块式写法在 K230 上不能用。
3. 源码的 set_windowing(0,180,320,60) 是硬件裁切，K230 没有对应接口。
   改成「整幅 320x240 取图 + find_blobs 的 roi 只扫下方 60 行」，
   算法效果等价，扫描量也基本一致，且不依赖未验证的寄存器接口。
4. 源码锁定曝光 / 白平衡 / 对比度 / 饱和度（set_auto_exposure、
   set_contrast、set_saturation）在 K230 上未验证，本版一律不调用；
   稳定性靠「固定光照 + 实测阈值」保证。
5. pid.py 的 `from pyb import millis` 换成 time.ticks_ms() +
   ticks_diff()，防止时间戳回绕；积分限幅、微分一阶低通、reset_I
   逻辑原样保留。
6. drive.move(...) 换成 UART2 文本帧，STM32F103C8T6 负责麦轮逆解与
   电机闭环；PID 仍留在 K230 侧，发的是算完的执行量。

【上板前必做】
A. 用 CanMV IDE K230 的「工具 → 机器视觉 → 阈值编辑器」，对着实拍场地
   量出黑线灰度范围，把结果填到 THRESH_LO / THRESH_HI。
   源码的 [0,80] 是作者自己场地的标定值，木色地板上大概率不能用。
B. 量一下 18 mm 黑线在画面里占多少像素，重新定 WIDE_LO / WIDE_HI。
C. DEBUG_DISPLAY=True 时画面送到 IDE 帧缓冲区（Display.VIRT），
   庐山派没有实体屏幕也能预览；正式跑时关掉以省带宽。
D. 连着 IDE 时帧率会掉，测 fps 请存成 main.py 拔线脱机跑。
"""

import time
import os
from math import pi, isnan
from media.sensor import *
from media.display import *
from media.media import *
from machine import UART, FPIOA

# ============================================================
# 一、可调参数（上板前先改这一块）
# ============================================================

# --- 画面几何：沿用视频源码的 QVGA 320x240 与下方 60 行窗口 ---
IMG_W = 320
IMG_H = 240
WIN_X = 0
WIN_Y = 180          # 源码 set_windowing(0,180,320,60) 的 y 起点
WIN_W = 320
WIN_H = 60
SEG_N = 6
SEG_H = WIN_H // SEG_N   # 10
MIDPOINT = IMG_W // 2    # 160

# --- 镜头安装：3D 打印支架的初始建议值，需用实拍图确认 ---
# 建议装在车头、离地 12~15 cm、俯角 50~60 度向下，
# 让画面下方 60 行覆盖车前约 10~35 cm 的地面。
# 规则线宽 18 mm，拍一张图量它在画面里占多少像素，再回来改下面两个判据。

# --- 黑线灰度阈值（灰度图 find_blobs 用两元组 (lo, hi)）---
# 源码视频作者的值：起步 [0,80]，多目标就把上限每次 -5，减到 20 为止。
# ⚠️ 这是他场地的标定值，木色地板上大概率不能用！
# 用 CanMV IDE K230「工具 → 机器视觉 → 阈值编辑器」实量后改这里。
THRESH_LO = 0
THRESH_HI = 80
THRESH_MIN = 20
THRESH_STEP = 5
PIXELS_THRESHOLD = 50
X_STRIDE = 5
Y_STRIDE = 5

# --- 宽线加倍判据（源码：blob 宽在 120~280 px 时把偏差 *2）---
# ⚠️ 这个数按视频场地标定，18 mm 线在你镜头下可能只有几十像素，要重量。
WIDE_LO = MIDPOINT * 0.75     # 120
WIDE_HI = MIDPOINT * 1.75     # 280
WIDE_GAIN = 2

NO_LINE = -500               # 该段没找到线时的填充值

# --- PID / 速度：蓝本 视频中巡黑线程序.py 第 70~71 行，本版为宽车架过弯调整 ---
CMD_MAX = 100                  # 三个数的量程上限，对应 STM32 的 APP_CMD_MAX
                               # 必须与 FORWARD 分开：降前进时不能把转头上限一起砍掉
PID_X = (1.1, 0.8, 0.01, 40)   # p, i, d, imax —— 平移环
PID_T = (2.5, 0.2, 0.015, 25)  # 原 (1.6, 0, 0.015, 0)：补积分顶住持续弯道/直角
FORWARD = 60                   # 原 100：给转头腾空间，顺带降速

# --- 丢线保护：照搬源码 line_none / stop_count ---
MIN_VALID = 2                  # 至少几段有效才认为看到线（源码 line_none<5）
STOP_FRAMES = 20               # 连续多少帧无效后停车

# --- UART2 → STM32F103C8T6 ---
UART_TX_PIN = 11               # GH1.25 座子 T（GPIO11）
UART_RX_PIN = 12               # GH1.25 座子 R（GPIO12）
BAUDRATE = 115200
# 帧格式：帧头 M + 三个 ±100 整数 + 换行，逗号分隔；STM32 只认以 M 开头的行。
#   例 "M23,100,-7\n" → move_x=23，直行=100，move_turn=-7
#   全零 "M0,0,0\n" 表示停车；要更高精度把 {:d} 改成 {:.1f}。
FRAME_FMT = "M{:d},{:d},{:d}\n"

# --- 调试 ---
DEBUG_DISPLAY = False   # True：画面送 IDE 帧缓冲区（VIRT），无需实体屏幕
DEBUG_PRINT = True      # 每 PRINT_EVERY 帧打印一次状态
DEBUG_WIDTH = True      # True：额外打印每段色块框宽，用来量 CROSS_W / WIDE_LO~HI
                        # ⚠️ 量完自己镜头的线宽后改回 False，省串口刷屏
PRINT_EVERY = 10
FPS_EVERY = 30

SENSOR_ID = 2           # 官方颜色识别例程用 id=2；不出图可试 0 或 1

# ============================================================
# 二、PID 类：移植自 pid.py，只换时间源
# ============================================================
class PID:
    """原版用 `from pyb import millis`；K230 没有 pyb 模块，
    改成 time.ticks_ms() 并用 ticks_diff() 处理回绕。
    积分限幅、微分一阶低通、reset_I 全部原样保留。"""
    _kp = _ki = _kd = _integrator = _imax = 0
    _last_error = _last_derivative = _last_t = 0
    _RC = 1 / (2 * pi * 20)

    def __init__(self, p=0, i=0, d=0, imax=0):
        self._kp = float(p)
        self._ki = float(i)
        self._kd = float(d)
        self._imax = abs(imax)
        self._last_derivative = float('nan')
        self._last_t = None        # 原版是 0，用 None 判断首帧更稳

    def get_pid(self, error, scaler):
        tnow = time.ticks_ms()
        dt = 0 if self._last_t is None else time.ticks_diff(tnow, self._last_t)
        output = 0
        if self._last_t is None or dt > 1000:
            dt = 0
            self.reset_I()
        self._last_t = tnow
        delta_time = float(dt) / 1000.0

        output += error * self._kp
        if abs(self._kd) > 0 and dt > 0:
            if isnan(self._last_derivative):
                derivative = 0
                self._last_derivative = 0
            else:
                derivative = (error - self._last_error) / delta_time
            derivative = self._last_derivative + \
                ((delta_time / (self._RC + delta_time)) *
                 (derivative - self._last_derivative))
            self._last_error = error
            self._last_derivative = derivative
            output += self._kd * derivative
        output *= scaler
        if abs(self._ki) > 0 and dt > 0:
            self._integrator += (error * self._ki) * scaler * delta_time
            if self._integrator < -self._imax:
                self._integrator = -self._imax
            elif self._integrator > self._imax:
                self._integrator = self._imax
            output += self._integrator
        return output

    def reset_I(self):
        self._integrator = 0
        self._last_derivative = float('nan')


# ============================================================
# 三、视觉：分段找线 + 算偏差
# ============================================================
def find_blobs_in_segment(img, roi, thr_hi):
    """照搬源码的「自动收束阈值」：出现多个结果就把上限每次减 5，
    直到唯一解、或降到 THRESH_MIN 仍多目标就跳出（后面取面积最大）。
    返回 (blobs, 本段实际用的阈值上限)。"""
    while True:
        blobs = img.find_blobs(
            [(THRESH_LO, thr_hi)],
            roi=roi,
            x_stride=X_STRIDE,
            y_stride=Y_STRIDE,
            pixels_threshold=PIXELS_THRESHOLD,
        )
        if blobs:
            if len(blobs) > 1:
                if thr_hi > THRESH_MIN:
                    thr_hi -= THRESH_STEP
                    continue
                else:
                    break
            else:
                break
        else:
            break
    return blobs, thr_hi


def calc_error(line_point):
    """照搬源码第 140~150 行：
      move_x    = 从下往上第一个有效段的偏移（最靠近车的一段）
      move_turn = 各段偏移的递推加权（不是等权平均；从近到远递推，
                 最后加入的最远段权重最大，详见代码讲解文档）
      line_none = 无效段数
    """
    move_x = 0
    move_turn = 0
    line_none = 0
    for n in range(SEG_N - 1, -1, -1):
        if line_point[n] > NO_LINE:
            move_x = line_point[n]
            move_turn = line_point[n]
            break
    for n in range(SEG_N - 1, -1, -1):
        if line_point[n] > NO_LINE:
            move_turn = (move_turn + line_point[n]) / 2
        else:
            line_none += 1
    return move_x, move_turn, line_none


# ============================================================
# 四、主流程
# ============================================================
def main():
    # --- UART2 ---
    fpioa = FPIOA()
    fpioa.set_function(UART_TX_PIN, FPIOA.UART2_TXD)
    fpioa.set_function(UART_RX_PIN, FPIOA.UART2_RXD)
    uart = UART(UART.UART2, baudrate=BAUDRATE,
                bits=UART.EIGHTBITS, parity=UART.PARITY_NONE,
                stop=UART.STOPBITS_ONE)

    # --- 摄像头 ---
    sensor = Sensor(id=SENSOR_ID)
    sensor.reset()
    sensor.set_framesize(width=IMG_W, height=IMG_H, chn=CAM_CHN_ID_0)
    sensor.set_pixformat(Sensor.GRAYSCALE, chn=CAM_CHN_ID_0)

    if DEBUG_DISPLAY:
        # VIRT = IDE 帧缓冲区虚拟显示，没有实体屏幕也能预览、调阈值
        Display.init(Display.VIRT, width=IMG_W, height=IMG_H, to_ide=True)
    MediaManager.init()
    sensor.run()

    pid_x = PID(*PID_X)
    pid_turn = PID(*PID_T)

    line_point = [NO_LINE] * SEG_N
    line_area = [None] * SEG_N
    line_candidates = [[] for _ in range(SEG_N)]  # 预留：交叉点选分支时用
    seg_thr = [THRESH_HI] * SEG_N
    stop_count = 0
    last_mt = 0                # 上一次算出的转头量，丢线期间沿用
    frame = 0
    fps_t0 = time.ticks_ms()

    print("[INFO] K230 巡线启动 | {}x{} | ROI y={}..{} | THRESH=({},{})".format(
        IMG_W, IMG_H, WIN_Y, WIN_Y + WIN_H, THRESH_LO, THRESH_HI))
    print("[INFO] UART2 GPIO{}/{} @ {} 8N1 -> STM32 | PID 在本板".format(
        UART_TX_PIN, UART_RX_PIN, BAUDRATE))

    try:
        while True:
            os.exitpoint()
            img = sensor.snapshot(chn=CAM_CHN_ID_0)

            # ---------- 6 段找线 ----------
            for n in range(SEG_N):
                roi = (WIN_X, WIN_Y + n * SEG_H, WIN_W, SEG_H)
                blobs, used_thr = find_blobs_in_segment(img, roi, THRESH_HI)
                seg_thr[n] = used_thr
                if blobs:
                    # 源码用 blob.pixels() 取面积最大；blob[4] 是同一含义的索引写法
                    # 官方 wiki 明确：blob[0:4]=[x,y,w,h]，blob[5]=cx，blob[6]=cy
                    blob = max(blobs, key=lambda b: b[4])
                    line_area[n] = blob[0:4]
                    line_point[n] = blob[5] - MIDPOINT      # 离中线偏了多少
                    if WIDE_LO < blob[2] < WIDE_HI:         # 大弯 / 直角时的宽线
                        line_point[n] *= WIDE_GAIN
                    # 预留：本段所有候选都存下来，将来交叉点判断分支要用
                    line_candidates[n] = [(b[5], b[2], b[4], b[0:4]) for b in blobs]
                    if DEBUG_DISPLAY:
                        img.draw_rectangle(blob[0:4])
                else:
                    line_area[n] = None
                    line_point[n] = NO_LINE
                    line_candidates[n] = []

            # ---------- 算偏差 ----------
            move_x, move_turn, line_none = calc_error(line_point)
            valid = SEG_N - line_none

            # ---------- 执行 ----------
            if valid >= MIN_VALID:
                stop_count = 0
                mx = pid_x.get_pid(move_x, 1)
                mt = pid_turn.get_pid(move_turn, 1)
                last_mt = mt
                uart.write(FRAME_FMT.format(
                    max(-CMD_MAX, min(CMD_MAX, int(mx))),
                    FORWARD,
                    max(-CMD_MAX, min(CMD_MAX, int(mt)))))
            else:
                stop_count += 1
                if stop_count <= STOP_FRAMES:
                    # 丢线期间必须继续发帧：STM32 有 200ms 丢线超时，不发帧 = 自动刹停，
                    # 会形成「转不过来 → 丢线 → 急刹 → 更转不过来」的死循环。
                    # 沿用上一次的转头方向、前进只给 20，让车原地慢转找线。
                    # ⚠️ 若方向反了会一直转反：把 keep_turn 改成 0 即退回急停。
                    keep_turn = max(-CMD_MAX, min(CMD_MAX, int(last_mt)))
                    uart.write(FRAME_FMT.format(0, 20, keep_turn))
                else:
                    uart.write(FRAME_FMT.format(0, 0, 0))
                    pid_x.reset_I()
                    pid_turn.reset_I()

            # ---------- 调试输出 ----------
            frame += 1
            if DEBUG_PRINT and frame % PRINT_EVERY == 0:
                print("pts={} thr={} mx={:.1f} mt={:.1f} valid={}".format(
                    line_point, seg_thr,
                    mx if valid >= MIN_VALID else 0,
                    mt if valid >= MIN_VALID else 0, valid))
            if DEBUG_WIDTH and frame % PRINT_EVERY == 0:
                # 量线宽用：all = 每段所有候选色块的框宽 b[2]（像素）
                #           picked = 程序按面积最大真正选中那块的框宽，-1 = 这段没线
                # 用法：车不动，依次对着 直黑线 / 最斜的弯线 / 十字横线 各停两秒，
                #       抄下三种情况的 max，CROSS_W 取「斜线最宽」与「横线最窄」的中间值。
                widths = [[c[1] for c in line_candidates[n]] for n in range(SEG_N)]
                picked = [line_area[n][2] if line_area[n] else -1 for n in range(SEG_N)]
                flat = [w for seg in widths for w in seg]
                print("WIDTH all={} picked={} max={} min={}".format(
                    widths, picked, max(flat) if flat else 0, min(flat) if flat else 0))
            if frame % FPS_EVERY == 0:
                now = time.ticks_ms()
                dt_ms = max(1, time.ticks_diff(now, fps_t0))
                print("fps={:.1f}".format(FPS_EVERY * 1000.0 / dt_ms))
                fps_t0 = now
            if DEBUG_DISPLAY:
                Display.show_image(img)

    except KeyboardInterrupt:
        print("[INFO] 用户停止")
    except BaseException as e:
        print("[ERROR] {}".format(e))
    finally:
        uart.write(FRAME_FMT.format(0, 0, 0))   # 退出前务必让车停下
        if isinstance(sensor, Sensor):
            sensor.stop()
        if DEBUG_DISPLAY:
            Display.deinit()
        uart.deinit()
        os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
        time.sleep_ms(100)
        MediaManager.deinit()
        print("[INFO] 资源已释放")


main()
