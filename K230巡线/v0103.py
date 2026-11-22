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
7. 加了四套可调的行为处理：直角定角 / 直道死区与斜坡 / 丢线限角 /
   交点挑窄块。参数全在「一·B」，每套有独立开关，出问题可单独关掉回退。
   跑车时按「现象 → 改哪个数」的对照表调，不要一次改好几个。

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
WIDE_GAIN = 1                  # 原 2；斜线框宽一大就把偏差翻倍，是直角突然斜冲的元凶之一
                               # 1 = 关掉加倍；确认过弯够力之前别调回 2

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

# ============================================================
# 一·B、行为调参（跑车只看这一块；现象 → 改哪个数见对话里的对照表）
# 四套机制各有独立总开关，出问题可以单独关掉回退
# ============================================================
USE_TURN_STATE = True          # 直角弯「一次定角」
USE_DEAD_RAMP  = True          # 直道死区 + 输出斜坡 + 弯前降速
USE_LOST_FIX   = True          # 丢线不再无限沿用旧转头
CROSS_FILTER   = True          # 交点（横竖线相交）挑窄块

# --- 直道蛇形 / 过弯突然斜冲 ---
DEAD_X    = 8                  # 平移偏差小于它：当成在正中，不纠也不攒积分
DEAD_T    = 12                 # 转头偏差小于它：同上
RAMP_CMD  = 15                 # 每帧横移 mx 最多变化多少；转头 mt 不压，否则小弯转不动
MX_MAX    = 25                 # 横移量上限，压住「只平移不转弯」
FWD_MIN   = 20                 # 弯前最低前进量
FWD_K     = 0.4                # 远端每偏 1px 减多少前进量

# --- 直角弯：认出来 → 一次定角 → 看线摆正就收手 ---
TURN_ENTER_X   = 55            # 近段偏移超过它 = 直角来了（用 pts 打印微调）
TURN_MAX_VALID = 4             # 同时有效段数不高于它（远段已丢）才认直角
TURN_CMD       = 80            # 固定转头量，不现算 PID
TURN_SIGN      = 1             # 直角往反方向转就改成 -1（不用动代码逻辑）
TURN_FWD       = 12            # 转弯期间前进量；0 = 原地转
TURN_OK_X      = 18            # 线回到中心多近算摆正
TURN_OK_VALID  = 4             # 退出时至少几段有线（线重新竖着穿过视野）
TURN_OK_FRAMES = 3             # 连续几帧摆正才收手
TURN_MAX_DEG   = 110           # 一个弯最多累计转多少度，超了强制收手
TURN_COOLDOWN  = 30            # 收手后多少帧内不再认直角，防反复触发
DPS_AT_100     = 250.0         # cmd=100 时实测每秒转多少度（角度上限靠它换算，要标定）

# --- 丢线：慢转找线，但转够就停，不绕圈 ---
LOST_FWD       = 20            # 丢线期间前进量
LOST_TURN      = 60            # 丢线期间固定慢转量（不再沿用上一帧 mt）
LOST_MAX_DEG   = 180           # 累计转过多少度就停车，防「绕完一圈再绕一圈」

# --- 交点：同一段有多个块时挑最窄的（竖线），别挑面积最大的横线 ---
CROSS_RATIO     = 2.5          # 单块框宽超过「本帧中位宽 × 它」就当横线丢掉
CROSS_DROP_WIDE = True         # False = 只挑窄块、不丢段，更保守

# --- 现象 → 改哪个数（速查；一次只改一个，改完跑一圈再看）---
#  直角还是扭好几下 / 压根没触发定角 → TURN_ENTER_X 调小(55→40)，或 TURN_MAX_VALID 调大(4→5)
#  直角往反方向转                    → TURN_SIGN = -1
#  直角转不够、还压着外侧            → TURN_CMD 加大(80→95)、TURN_MAX_DEG 加大(110→140)
#  直角转过头 / 转完又来一圈          → TURN_MAX_DEG 调小、TURN_COOLDOWN 加大(30→50)
#  弯道突然斜着窜出去                → MX_MAX 调小(25→15)、FWD_K 加大(0.4→0.6)、WIDE_GAIN 保持 1
#  小弯转不动、贴外侧走              → DEAD_T 调小(12→6)，或 USE_DEAD_RAMP = False
#  直道还是左动动右动动              → DEAD_X / DEAD_T 加大(8→14 / 12→20)
#  丢线后绕圈不停                    → LOST_MAX_DEG 调小(180→120)
#  丢线一直往反方向找线              → LOST_TURN = -60
#  走完直角不动了                    → LOST_FWD 加大(20→30)、LOST_MAX_DEG 加大
#  交点乱转 / 十字口冲出去           → CROSS_DROP_WIDE=False，再不行 CROSS_FILTER=False
#  角度上限老提前收手 / 老转过        → 标定 DPS_AT_100（发 M0,0,100 数几秒转多少度）
#  整组回退                          → 把对应 USE_* / CROSS_FILTER 改成 False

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
DEBUG_WIDTH = True      # True：额外打印每段色块框宽，用来重标 WIDE_LO~HI、看交点宽块
                        # 交点判据已改成「本帧中位宽」相对值，不再依赖 CROSS_W 实测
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
    last_mt = 0                # 上一次算出的转头量（USE_LOST_FIX 关掉时才用）
    frame = 0
    fps_t0 = time.ticks_ms()

    # --- 行为状态（每帧更新，打印里也能看到）---
    turn_state = 0             # 0=正常巡线，1=直角定角转弯中
    turn_dir = 1               # 转弯方向 +1 / -1
    turn_deg = 0.0             # 本次定角已累计转过多少度
    lost_deg = 0.0             # 本次丢线已累计转过多少度
    ok_count = 0               # 连续「摆正」帧数
    cool = 0                   # 收手后的冷却帧数
    last_mx = 0.0              # 上一帧横移输出，做斜坡用
    last_tick = time.ticks_ms()

    print("[INFO] K230 巡线启动 | {}x{} | ROI y={}..{} | THRESH=({},{})".format(
        IMG_W, IMG_H, WIN_Y, WIN_Y + WIN_H, THRESH_LO, THRESH_HI))
    print("[INFO] UART2 GPIO{}/{} @ {} 8N1 -> STM32 | PID 在本板".format(
        UART_TX_PIN, UART_RX_PIN, BAUDRATE))

    try:
        while True:
            os.exitpoint()
            img = sensor.snapshot(chn=CAM_CHN_ID_0)

            # ---------- 6 段找线（两遍：先收全部候选，再按交点规则挑块）----------
            all_blobs = []
            for n in range(SEG_N):
                roi = (WIN_X, WIN_Y + n * SEG_H, WIN_W, SEG_H)
                blobs, used_thr = find_blobs_in_segment(img, roi, THRESH_HI)
                seg_thr[n] = used_thr
                # 官方 wiki：blob[0:4]=[x,y,w,h]，blob[4]=pixels，blob[5]=cx
                # 存成 (中心x, 框宽, 面积, 框)，后面挑块只看这些
                all_blobs.append([(b[5], b[2], b[4], b[0:4]) for b in blobs])

            frame_w = sorted(c[1] for seg in all_blobs for c in seg)
            median_w = frame_w[len(frame_w) // 2] if frame_w else 0

            for n in range(SEG_N):
                items = all_blobs[n]
                line_candidates[n] = items
                # 交点规则：同段多块时挑最窄的（竖线），别挑面积最大的横线
                if CROSS_FILTER and len(items) > 1:
                    pick = min(items, key=lambda c: c[1])
                else:
                    pick = max(items, key=lambda c: c[2]) if items else None
                # 单块却特别宽 → 横穿画面的横线，不参与算偏差
                if (CROSS_FILTER and CROSS_DROP_WIDE and pick is not None
                        and median_w > 0 and pick[1] > CROSS_RATIO * median_w):
                    pick = None
                if pick is None:
                    line_area[n] = None
                    line_point[n] = NO_LINE
                else:
                    line_area[n] = pick[3]
                    line_point[n] = pick[0] - MIDPOINT      # 离中线偏了多少
                    if WIDE_LO < pick[1] < WIDE_HI:         # 大弯 / 直角时的宽线
                        line_point[n] *= WIDE_GAIN
                    if DEBUG_DISPLAY:
                        img.draw_rectangle(pick[3])

            # ---------- 算偏差 ----------
            move_x, move_turn, line_none = calc_error(line_point)
            valid = SEG_N - line_none

            # ---------- 执行 ----------
            mx = mt = fwd_cmd = 0.0        # 打印要用，先兜个底
            now = time.ticks_ms()
            dt_ms = max(1, time.ticks_diff(now, last_tick))
            last_tick = now
            dt_s = dt_ms / 1000.0
            if cool > 0:
                cool -= 1

            # 最远有效段的偏差：弯还没到就先减速用
            far_err = 0
            for n in range(SEG_N):
                if line_point[n] > NO_LINE:
                    far_err = line_point[n]
                    break

            # ① 认直角：近段大幅偏 + 远段丢得差不多
            if (USE_TURN_STATE and turn_state == 0 and cool == 0
                    and valid >= MIN_VALID and abs(move_x) > TURN_ENTER_X
                    and valid <= TURN_MAX_VALID):
                turn_state, turn_dir, turn_deg, ok_count = 1, TURN_SIGN * (1 if move_x > 0 else -1), 0.0, 0
                pid_x.reset_I()
                pid_turn.reset_I()

            if turn_state == 1:
                # ② 一次定角：固定转头量，不现算 PID；退出靠看线，不靠掐秒表
                cmd_t = turn_dir * TURN_CMD
                turn_deg += DPS_AT_100 * abs(cmd_t) / 100.0 * dt_s
                ok_count = ok_count + 1 if (valid >= TURN_OK_VALID and abs(move_x) < TURN_OK_X) else 0
                if ok_count >= TURN_OK_FRAMES or turn_deg >= TURN_MAX_DEG:
                    turn_state, cool = 0, TURN_COOLDOWN
                    pid_x.reset_I()
                    pid_turn.reset_I()
                    last_mx = 0.0
                    uart.write(FRAME_FMT.format(0, FWD_MIN, 0))   # 平滑交回巡线
                else:
                    uart.write(FRAME_FMT.format(0, TURN_FWD, int(cmd_t)))
                    mx, mt, fwd_cmd = 0.0, float(cmd_t), TURN_FWD
            elif valid >= MIN_VALID:
                # ③ 正常巡线：死区 → PID → 限幅 → 斜坡 → 弯前降速
                stop_count = 0
                lost_deg = 0.0
                ex = 0 if (USE_DEAD_RAMP and abs(move_x) < DEAD_X) else move_x
                et = 0 if (USE_DEAD_RAMP and abs(move_turn) < DEAD_T) else move_turn
                if USE_DEAD_RAMP and ex == 0 and et == 0:
                    pid_x.reset_I()        # 别让积分慢慢攒着又推一下（直道蛇形）
                    pid_turn.reset_I()
                mx = pid_x.get_pid(ex, 1)
                mt = pid_turn.get_pid(et, 1)
                last_mt = mt
                if USE_DEAD_RAMP:
                    mx = max(-MX_MAX, min(MX_MAX, mx))
                    mt = max(-CMD_MAX, min(CMD_MAX, mt))
                    mx = max(last_mx - RAMP_CMD, min(last_mx + RAMP_CMD, mx))
                fwd_cmd = max(FWD_MIN, FORWARD - FWD_K * abs(far_err)) if USE_DEAD_RAMP else FORWARD
                last_mx = mx
                uart.write(FRAME_FMT.format(
                    max(-CMD_MAX, min(CMD_MAX, int(mx))),
                    max(-CMD_MAX, min(CMD_MAX, int(fwd_cmd))),
                    max(-CMD_MAX, min(CMD_MAX, int(mt)))))
            elif USE_LOST_FIX:
                # ④ 丢线：固定慢转找线，转够角度就停；线一回来自动走上面的正常分支
                #    必须持续发帧，STM32 有 200ms 超时，不发帧 = 急刹 → 更转不过来
                lost_deg += DPS_AT_100 * abs(LOST_TURN) / 100.0 * dt_s
                stop_count += 1
                cmd_t = (1 if last_mt >= 0 else -1) * LOST_TURN
                if lost_deg >= LOST_MAX_DEG or stop_count > STOP_FRAMES * 3:
                    uart.write(FRAME_FMT.format(0, 0, 0))
                    pid_x.reset_I()
                    pid_turn.reset_I()
                else:
                    uart.write(FRAME_FMT.format(0, LOST_FWD, int(cmd_t)))
                    mt, fwd_cmd = float(cmd_t), LOST_FWD
            else:
                # ⑤ 老丢线分支（USE_LOST_FIX=False 时回退用）
                stop_count += 1
                if stop_count <= STOP_FRAMES:
                    keep_turn = max(-CMD_MAX, min(CMD_MAX, int(last_mt)))
                    uart.write(FRAME_FMT.format(0, 20, keep_turn))
                else:
                    uart.write(FRAME_FMT.format(0, 0, 0))
                    pid_x.reset_I()
                    pid_turn.reset_I()

            # ---------- 调试输出 ----------
            frame += 1
            if DEBUG_PRINT and frame % PRINT_EVERY == 0:
                # st=1 表示正在定角转弯；deg=定角累计/丢线累计；lost=连续丢线帧数
                print(("pts={} mx={:.1f} mt={:.1f} fwd={:.0f} valid={} "
                       "st={} deg={:.0f}/{:.0f} lost={}").format(
                    line_point, mx, mt, fwd_cmd, valid,
                    turn_state, turn_deg, lost_deg, stop_count))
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
