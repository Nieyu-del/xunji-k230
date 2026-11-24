# -*- coding: utf-8 -*-
"""
庐山派 K230 / CanMV 巡线主程序
====================================================================
蓝本：B站 BV1ZT4y1D716 配套「视频中巡黑线程序.py」（165 行）。
本文件保持蓝本的三段结构 —— 分段找线 → 双 PID → 发帧 —— 只做平台适配 + 五件事：

1. 找线仍分 6 段，但把蓝本「帧内反复收紧阈值重扫」改成「一帧一扫 + 帧间收敛」。
   脏地板上多目标一出现，蓝本会在同一个 ROI 里从 78 一路试到 15，最多 13 轮 × 6 段，
   帧率断崖 → 延迟 → 摆。现在每帧只扫一次，阈值由主循环逐帧往下收。
2. 选块用「跟着上一帧走 + 宽度评分」。蓝本的「挑面积最大」会被横线抢走，
   「挑最窄」会选中反光/纸屑——它们都比黑线窄。
3. 算偏差前先剔「段间跳变不合理」的误选块（reject_outlier_segments）。
   move_x 取画面最下面那一行，那一行一个脏块就能让车满舵往反方向打，
   这是「一会左一会右」的真正来源，调 PID 永远调不掉。
4. 出口只有一个 shape_out()，它保证**四个轮子的目标值永不反号**。
5. 前进量和转向额度都不许跳变：fwd 由平滑后的曲率 mc 连续调度（不再由「最远一段」
   单点决定），并且只许缓慢上升（FWD_UP_STEP）。丢线急停后重新找到线时，
   fwd 用 8 帧爬回 92，不会一帧从 0 弹到 92 —— 那一下就是「转弯时突然窜出去」。

【为什么删掉了直角定角 / 丢线慢转找线】
它们都是「fwd 压到很小 + mt 给满」，麦轮逆解 fwd − mt 必然是负数，
也就是内侧轮真的在倒转 —— 车原地拧一下、顿一下再走。只要不允许反转，
这两种动作在数学上就不存在。现在全程一条控制律：
偏差大 → 减速多、转向额度给满 → 走一条更小的弧；丢线就直接停。
转向额度 = min(fwd − WHEEL_MIN, WHEEL_MAX − fwd)，跟着 fwd 走，不需要状态机切换。

【上板前必做】
A. CanMV IDE「工具 → 机器视觉 → 阈值编辑器」量黑线灰度，填 THRESH_LO / THRESH_HI。
B. 架空试跑再下地；调参时临时开 DEBUG_PRINT，看 pts / mx / mt / fwd 是否合理。
C. 连着 IDE 帧率会掉，测 fps 要存成 main.py 拔线脱机跑。
"""

import time
import os
from math import pi, isnan
from media.sensor import *
from media.display import *
from media.media import *
from machine import UART, FPIOA

# ============================================================
# 一、可调参数
# ============================================================

# --- 画面几何：QVGA 320x240，只扫下方 60 行（合蓝本的 set_windowing(0,180,320,60)）---
IMG_W = 320
IMG_H = 240
WIN_X = 0
WIN_Y = 180
WIN_W = 320
WIN_H = 60
SEG_N = 6
SEG_H = WIN_H // SEG_N          # 10
MIDPOINT = IMG_W // 2           # 160
NO_LINE = -500                  # 该段没找到线时的填充值

# --- 黑线灰度阈值 ---
# THRESH_HI 是每段自己状态的起点/回弹最高点；THRESH_MIN 是能收到底的下限。
# ⚠️ 78 是别人场地的值，必须用阈值编辑器实量。
THRESH_LO = 0
THRESH_HI = 78
THRESH_MIN = 15
THRESH_STEP = 5                 # 有干扰时每帧最多收紧多少
THRESH_RECOVER = 3              # 干净时每帧最多放开多少（故意比 STEP 小）
PIXELS_THRESHOLD = 30            # 一个框至少要有这么多像素才算线。线宽实测约 20px，
                                 # 所以这个数等于「线在本段里至少要占几行」：50 → 2.5 行，
                                 # 30 → 1.5 行。㉗ 之前 50 卡在直角横段的像素数边界上
                                 # （20px × 2~3 行 = 40~60），同一根线一帧过一帧不过，
                                 # 表现为直角时好时坏。别再往上加。
X_STRIDE = 5
Y_STRIDE = 5

# --- 选块 / 剔误选块 ---
TRACK_JUMP = 45                 # 「跟着上一帧走」的位置窗（px）
CROSS_RATIO = 2.5               # 框宽超过本帧中位宽 × 它 → 当横线丢掉。
                                # 只在「竖直线占多数」时有效：六段全是横线时中位数就是横线宽，
                                # 判据恒不成立，直角处正是这种情况 → 所以下面还要加宽高比判据
CROSS_W_MIN = 85                # ③ 框宽超过它就是横线，直接丢。只看绝对宽度，不看框高。
                                # 为什么不用宽高比：blob 的「高」只取决于本段采样了几行
                                # （y_stride=5 → 高≈6），而真弯的线也是斜的、框宽随段差变宽：
                                # 段差 10px → w≈25、段差 40px → w≈40。㉘ 用 w>4h 且 w>25，
                                # 实际门槛被 25 主导，于是段差 >10px 的弯整段全丢 → valid=0
                                # → 停车，弯道全废。宽高比的另一半（4h）从来没起过作用。
                                # 真线的宽度上界：线在 60 行窗口里横跨整幅时斜率 5.33px/行，
                                # 一段内采样 5 行 → 横跨 27 → w≈47（含 x_stride 量化 ≈52）。
                                # 横线在 320 宽的窗口里通常 200 以上。取 85：真线余量 33px。
SEG_GAP_MAX = 45               # 相邻两段中心允许的最大跳变（px），超了就是误选块。
                               # 实际判据是 SEG_GAP_MAX × 两段之间跨过的段数（丢了中间段时放大）
SEG_DROP_MAX = 2                # 一帧最多剔几段，剔多了宁可留着

# --- PID 与速度 ---
CMD_MAX = 100                   # 三个数的量程，对应 STM32 的 APP_CMD_MAX
# 两个环的 P 相加才是转向总增益（mx 与 mt 同号叠加在同一侧）。
# PID_X 的 imax 必须远小于 MX_MAX，否则积分单独就能打满、P 被淹没，控制器退化成纯积分。
PID_X = (1.1, 0.15, 0.01, 4)    # 横移环 p,i,d,imax —— Ti=7.3s，只补稳态误差
PID_T = (3.0, 0.23, 0.015, 8)   # 转头环。【㉚】P 1.3→3.0，i 0.10→0.23（Ti 仍≈13s）。
                                # 为什么：mt = P × move_turn × mc。缓弯 move_turn 顶天 20、
                                # mc 在缓弯里 0~0.6，原 P 下 mt ≤ 15.6，而 cap=62 ——
                                # 转向额度只用了 25%。要跑 R=3b 需要 mt=fwd/R=29，差一半，
                                # 所以「过圆环半径不够」不是几何极限，是 P 太小。
                                # 抬 P 对直角零影响：move_turn≈50 时 P=1.3 已经给 65、
                                # 被 cap 截在 62；P=3.0 给 150，还是截在 62，慢轮仍保底 25 不反转。
                                # i 必须同步按比例提，Ti=Kp/Ki 从 13.0s 变 13.04s 基本不变；
                                # 只提 P 会让积分相对变弱、稳态纠偏变慢（只提 P 不提 i 是错的）。
FORWARD = 92                    # 直道基础前进量
FWD_MIN = 87                    # 弯前最低前进量。87.5 是零反转的几何最优点：
                                # 额度 cap = min(fwd-WHEEL_MIN, WHEEL_MAX-fwd)，两条线在
                                # fwd=87.5 相交、cap=62.5 最大 → 转弯半径 R = b*fwd/cap 最小
                                # （1.40b）。80 时 cap=55、R=1.45b；92 时 cap=58、R=1.59b。
                                # 注意方向和直觉相反：在零反转约束下「减速」换不来更小的弯，
                                # 反而把额度一起减掉。要整体降速请改 STM32 的 SCALE_PCT。
FWD_K = 0.2                     # 远端每偏 1px 减多少前进量。可调量程只剩 5（92→87），
                                # 所以 (92-87)/0.2 = 25px 就减到底；弯里基本恒为 87
MX_MAX = 18                     # 横移上限
FWD_UP_STEP = 12                # 前进量每帧最多上升多少（下降不限，刹车越早越好）。
                                # 正常跑车时 fwd 每帧变化不超过 12（80↔92），这条限速
                                # 完全不生效；它只在「丢线急停 → 又看到线」时起作用，
                                # 把 0→92 摊成 8 帧，而不是一帧弹射出去。
                                # 注：摊开的头 2 帧 fwd 只有 12、24，还没到 WHEEL_MIN，
                                # shape_out 的额度为 0 → 这两帧是「直着蠕一下」，60~120ms，
                                # 之后转向额度就回来了。

# --- 零反转约束（唯一出口 shape_out() 用，改之前先看那个函数的说明）---
WHEEL_MIN = 25                  # 慢轮下限：任一目标轮速不低于它，四个轮子永不同时反转。
                                # 它只卡弯道：直道额度由 WHEEL_MAX-fwd 那一侧决定，改它直道速度不变。
                                # 弯道额度 = fwd-WHEEL_MIN，㉕ 35→25 把 33 提到 43（转弯半径 -23%）。
WHEEL_MAX = 150                 # 轮速上限，必须等于 STM32 的 APP_WHEEL_CMD_MAX
#
# 慢轮转不转得起来看「占空比」，不看这个数本身（STM32 侧 STEP 1 垫死区后按比例分）：
#     占空比 = 10% + (WHEEL_MIN × APP_SPEED_SCALE_PCT/100 ÷ 150) × 90%
# 历史注释「25 仍在电机死区里」是 scale=50 时测的（25→17.5%）。现在 scale=80，25→22.0%，
# 比当年实测能转的 35（20.5%）还高，所以这次敢用 25。再往下先算这张表：
#     35→26.8%   25→22.0%   20→19.6%   15→17.2%   （死区 10% ≈ 1.11V，门限 1.05V）

# --- 弯道增益调度：直道只平移、不转头 ---
# 判据 curv = |move_turn| - |move_x|（必须带方向）。直道两者相等 → 0；近段被脏块顶偏时
# |move_x| > |move_turn| → 负值，同样归零。只缩 mt 不缩 mx：mx 相位 0 直接改横移，
# mt 要先改车身角、再由 fwd×sinθ 变成位移（相位 -180°），反相通道驱动同一误差就是振荡。
#
# 两个阈值的物理含义：窗口只有 60 行高，真实弯道在这 60 行里的段差普遍只有 10~20px。
#   CURV_DEAD = 6    以下当直道/噪声，mt 一律不给（堵住远段偶发扰动放出转头）
#   CURV_REF  = 16   以上全放（真弯）
# ㉗ 之前 CURV_REF=40、无死区：段差要 40px 才全放，而 40px 的段差在 60 行窗口里根本
# 不出现 → 缓中带急的弯只拿到 25~50% 转向（实测 mt 13.7~20.6、R 4~6 倍半轮距），
# 转不过去就丢线。而丢线那一帧偏偏因为 curv 冲高把 mt 放到 44，于是「偶尔又能过」。
CURV_REF = 16
CURV_DEAD = 6.0
CURV_MIN = 0.0

# mc 的平滑系数 —— 只用在「收」的方向，放开的方向不平滑。
# 为什么不对称：直角线索在每个 10 行段里只停留 1~2 帧（60 行窗口只覆盖车前 25cm，
# 0.5m/s 时一段才 83ms），进弯再等 3 帧，那一段已经走完了。
# 【㉚】0.45 → 0.7。原注释说慢收是为了防「出弯 fwd 从 80 弹回 92 的突然加速」；
# 但 FWD_MIN 抬到 87 之后，fwd = 92 - 5×max(mc, far_term)，**全部可变范围只剩 5**，
# 怎么收都冲不起来 —— 那个理由已经不存在了。慢收只剩副作用：
# mc 从 1 按 0.45 逐帧乘 0.55 收到 0 要 4 帧（250ms），这 250ms 里 mt 还挂着进弯时的值，
# 车已经出弯了还在往弯里拐，再被偏差拉回来 —— 就是「直线转弯不顺滑」的那一下摆头。
# 0.7 时 1→0.30→0.09，2 帧（125ms）收完。注意方向：α 越小越慢，别以为降 α 是加快。
MC_ALPHA = 0.7

# 段数低于它就不许按直道处理。真直道的线是竖直的、每段占满 10 行，一定 6 段全可见；
# 丢两段说明正处在拐角/横线区/脏地板。那时 curv 小只代表「测不到弯」，不代表「没有弯」：
# 直角处新方向的横线顶掉近段之后，curv 掉进死区 → mt=0 且 far_err 被清零 → fwd 回 92，
# 车不转身、满速横着冲出去。（这是没有这个门限时的样子。）
# 有门限时 mc 保持 1：转向全放、fwd 按 mc 压到 FWD_MIN，丢段时才是真的「保留转向 + 减速」。
STRAIGHT_VALID = 5              # 6 段里最多丢 1 段

MIN_VALID = 2                   # 至少几段有效才认为看到线
LOST_RESET = 2                  # 连续这么多帧无效，才把前进量的爬坡状态清零。
                                # 单帧丢线（16fps 下 62ms，车根本没停）不重置：直角处
                                # 丢一帧后要立刻回到原速，而不是从 12 爬 6 帧（那 0.37s
                                # 里转向额度只有一半，直角就废在这一下）。
CAM_LOCK = True                 # 锁定曝光/增益：跑车途中自动曝光一变，黑线灰度就漂

# --- UART2 → STM32F103C8T6 ---
UART_TX_PIN = 11
UART_RX_PIN = 12
BAUDRATE = 115200
FRAME_FMT = "M{:d},{:d},{:d}\n"   # M{mx},{fwd},{mt}，各 ±100；全零 = 停车

# --- 调试 ---
DEBUG_DISPLAY = False
DEBUG_PRINT = False             # 跑车必须 False：每帧构造含列表的字符串会吃掉帧率
DEBUG_WIDTH = False             # 额外打印每段框宽，量线宽时才开
PRINT_EVERY = 10
FPS_EVERY = 30
SENSOR_ID = 2

# --- 现象 → 改哪个数 ---
#  直道一左一右 / 每秒拐一下  → 先看打印 rj：非空就是有误选块（已自动剔，但常剔说明那片地板有固定干扰）
#                              rj=[] 还摆 → 确认 CURV_MIN=0，别先动 P（P 一动弯道也软）
#  弯道转不动、贴外侧走        → FWD_MIN 已经在 87（cap=62 的几何顶点，R=1.40b），没有余量了。
#                              先看打印的 mt 有没有接近 cap(62)：差得远就是 PID_T 的 P 不够
#                              （㉚ 已 1.3→3.0）；再看是不是 mx 抢了额度（|mx|+|mt| 共享 cap，
#                              mx 最高能占 18，mt 就只剩 44，R 从 1.40b 变 1.98b）
#  出弯后还要多拐一下 / 摆头    → MC_ALPHA 调大（0.7→0.85），别调小：α 越小收得越慢
#  弯道半径还不够小            → 已经到零反转极限：87 时起约束的是「150-fwd」而不是 WHEEL_MIN，
#                              降 WHEEL_MIN 只把 cap 从 62 变 63。再小只能让内侧轮停/反转
#  整体太快 / 太慢             → 改 STM32 的 APP_SPEED_SCALE_PCT，别动 FORWARD：
#                              FORWARD 和转向额度是同一个预算，降它等于一起砍
#  直道走不直但摆得很慢        → 积分在慢慢攒：PID_X 的 imax 再调小(4→3)，不要只降 P
#  直角弯拐不过去              → 先分清「没识别」还是「转不动」：开 DEBUG_PRINT 看直角处的 mt。
#                              mt<8 是识别问题（横线被 CROSS_W_MIN 删了，见那条注释）；
#                              mt 满额还过不去才是半径问题，零反转极限 R=1.40b，再小只能反内侧轮
#  直角处拐一点后满速冲出去    → 横线被当成线了。开 DEBUG_WIDTH 看 picked 宽度：
#                              若某些段 100+ 而线宽只有 20，把 CROSS_W_MIN 调小(85→70) 更狠地丢横线；
#                              代价是更急的弯会被误杀，调小后必须重跑一圈缓弯。别再回宽高比
#                              同时确认 STRAIGHT_VALID=5（丢段时不许当直道）
#  交点乱转 / 十字口冲出去      → CROSS_RATIO 调小(2.5→2.0) 更狠地丢横线
#  地板反光被当成线            → TRACK_JUMP 调小(45→35)，SEG_GAP_MAX 调小(45→35)，
#                              或把 PIXELS_THRESHOLD 加回来（30→40，但直角横段会先被切掉）


# ============================================================
# 二、PID 类：移植自 pid.py，只把 pyb.millis 换成 time.ticks_ms
#    积分限幅、微分一阶低通、reset_I 与蓝本完全一致
# ============================================================
class PID:
    _kp = _ki = _kd = _integrator = _imax = 0
    _last_error = _last_derivative = _last_t = 0
    _RC = 1 / (2 * pi * 20)

    def __init__(self, p=0, i=0, d=0, imax=0):
        self._kp = float(p)
        self._ki = float(i)
        self._kd = float(d)
        self._imax = abs(imax)
        self._last_derivative = float('nan')
        self._last_t = None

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
# 三、算偏差（照搬蓝本 140~150 行）
# ============================================================
def calc_error(line_point):
    """move_x    = 从近往远第一个有效段的偏移（最靠近车的那一段）
       move_turn = 各段偏移的递推加权：从最近段起每加一段就和前面的对半平摊，
                  所以 6 段全有效时权重是 1/2, 1/4, 1/8, 1/16, 1/32, 1/32，
                  最近两段同权（最近段先当初值、循环第一轮又算了一次）。
       line_none = 无效段数"""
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


def reject_outlier_segments(line_point):
    """剔除「段间跳变不合理」的误选块，返回 (处理后的列表, 被剔的段号)。

    同一根线在相邻 10px 高的行里，中心不可能跳 SEG_GAP_MAX 以上。
    一个真误选块会让前后**两处**跳变同时超限，所以「被两处超限跳变共同指向的
    那一段」就是它；只有单侧超限且位于首/末段时，才算端点自己坏了（端点只有一个邻段）。
    不用中位数（弯道上偏差本来就跨几十像素，会误伤），也不用邻段线性预测
    （端点外推会被脏值放大，让端点嫌疑分和真脏块同分，结果剔错人）。

    为什么必须在算偏差之前做：move_x 取画面最下面那一行，那一行只要有一个脏块，
    move_x 就直接等于它、P 项立刻满舵往反方向打。实车 pts=[-3,20,22,22,10,-135]
    打出 mx=-25 而线的主流在 +22，下一帧线就翻到 -21 —— 这就是「一会左一会右」。
    """
    v = list(line_point)
    dropped = []
    while len(dropped) < SEG_DROP_MAX:
        ok = [n for n in range(SEG_N) if v[n] > NO_LINE]
        if len(ok) < 3:
            break                      # 只剩两段，凑不出「两侧投票」，不判
        cnt = [0] * SEG_N              # 该段牵涉几处超限跳变
        mgap = [0.0] * SEG_N           # 其中最大的一处跳多少
        for i in range(len(ok) - 1):
            a, b = ok[i], ok[i + 1]    # 相邻的两个有效段（中间可能夹着丢段）
            g = abs(v[b] - v[a])
            # 阈值随「跨过几段」放大：a、b 是相邻的**有效**段，中间可能夹着丢段。
            # 用固定 45 的话，急弯里只要中间某段丢了，跨过去比较的两段差就被放大成 2~3 倍
            # （实测 [180,-,115,80,50,25] 的 0↔2 差 65 → 误剔真弯的远段）。
            # 剔掉真弯的前瞻段 → move_turn 缩水 → 更转不过来 → 更容易丢段，正反馈。
            if g > SEG_GAP_MAX * (b - a):
                cnt[a] += 1
                cnt[b] += 1
                if g > mgap[a]:
                    mgap[a] = g
                if g > mgap[b]:
                    mgap[b] = g
        bad_n, bad_score = -1, None
        for n in ok:
            if cnt[n] >= 2:
                score = (2, mgap[n])
            elif cnt[n] == 1 and (n == 0 or n == SEG_N - 1):
                score = (1, mgap[n])
            else:
                continue
            if bad_score is None or score > bad_score:
                bad_n, bad_score = n, score
        if bad_n < 0 or len(ok) - 1 < MIN_VALID:
            break                      # 没找到，或者剔了就不够段数了
        v[bad_n] = NO_LINE
        dropped.append(bad_n)
    return v, dropped


def shape_out(mx, mt, fwd):
    """唯一出口：保证四个轮子的目标值永不反号、永不超上限。

    麦轮逆解 四轮 = fwd ± mx ± mt，两条硬约束：
        慢轮 fwd - |mx| - |mt| >= WHEEL_MIN   （否则那一列目标为负 = 倒转 = 车原地拧）
        快轮 fwd + |mx| + |mt| <= WHEEL_MAX   （否则撞 STM32 量程，差速被吃掉）
    所以转向量上限 cap = min(fwd - WHEEL_MIN, WHEEL_MAX - fwd)，超了就等比缩放。

    为什么用等比缩放不用「mt 优先、mx 归零」：后者会在偏差大时把 mx 硬清零，
    而 PID_X 的积分照旧累积，偏差一回落整股爆出 → 车左右横冲。
    凡是「某一路被裁掉」的地方，都要问一句：它的积分器知不知道？不知道就会攒着等你放开。

    为什么不抬 fwd 去保转向：抬 fwd 确实能放大 cap，但车会在弯道里自己加速，
    正是「整体太快、一边猛转一边停」的来源。宁可弯道少转一点，靠减速把弯走完。
    """
    mx = max(-MX_MAX, min(MX_MAX, mx))
    mt = max(-CMD_MAX, min(CMD_MAX, mt))
    cap = min(max(0.0, fwd - WHEEL_MIN), max(0.0, WHEEL_MAX - fwd))
    steer = abs(mx) + abs(mt)
    if steer > cap:
        if cap <= 0.0:                 # fwd 贴着 WHEEL_MIN：额度为零，只能直着走
            return 0.0, 0.0
        k = cap / steer
        mx *= k
        mt *= k
    return mx, mt


_mc_f = [0.0]                   # control_step 的跨帧状态：平滑后的 mc（单元素列表代替 global）
_fwd_f = [0.0]                  # 同上：上一帧实际发出去的前进量，供「只许慢慢加」用


def control_step(move_x, move_turn, valid, far_err, pid_x, pid_turn):
    """一帧的控制律，唯一一条：双 PID → 直道只平移 → 减速 → 零反转整形。

    mx 与 mt 并联出（麦轮逆解 fwd ± mx ± mt），没有「先转头再走」的中间态。
    """
    # 线在弯道里「近小远大」：最近段的偏差一定不会超过加权值 move_turn。
    # 反过来 |move_x| > |move_turn| 只剩一种可能——最近段被单个块（反光/脏块）顶偏了。
    # 实车 pts=[5,5,5,5,5,30] 会让 move_x=30 而 move_turn=5.8，P 项立刻把 mx 打到 18，
    # 慢轮掉到 74（45% 占空比），看着就是「一侧轮子停了」。改用平滑值纠偏，冲量就没了。
    near_dirty = valid >= 3 and abs(move_x) > abs(move_turn)

    mx = pid_x.get_pid(move_turn if near_dirty else move_x, 1)
    mt = pid_turn.get_pid(move_turn, 1)

    # 直道只平移不转头。mc 几乎为 0 时把转头环积分清掉：否则 mt 一直被乘成 0，
    # 积分却在背地里攒到 imax，一进弯整股爆出来。
    # curv 必须带方向：只有「远段比近段偏得多」才是弯。取绝对值的话，近段脏块
    # 造成的 |move_turn-move_x|=24 会被当成半个弯、把 mt 放出 60%，和 mx 同向叠在
    # 同一侧 —— 这是「单侧轮子停」的另一半原因。（近大远小只会出现在过冲回收期，
    # 那时本来就该收手，mc=0 是对的。）
    #
    # 判定的前提是「段数齐」：curv 小只有在 5 段以上可靠时才能读成「直道」。
    # 段数不足时 curv 小是测不到弯，不是没有弯 —— 直角处横线顶掉近段就是这个样子，
    # 判成直道就会 mt=0 + fwd=92 满速冲出去。
    mc = 1.0
    if valid >= STRAIGHT_VALID:
        curv = abs(move_turn) - abs(move_x)
        mc = CURV_MIN + (1.0 - CURV_MIN) * min(
            1.0, max(0.0, (curv - CURV_DEAD) / (CURV_REF - CURV_DEAD)))
    if mc > _mc_f[0]:
        _mc_f[0] = mc                              # 放开：立刻到位（线索只有 1~2 帧）
    else:
        _mc_f[0] += (mc - _mc_f[0]) * MC_ALPHA     # 收回：慢慢来（冲刺来自这一侧）
    mc = _mc_f[0]
    if mc < 0.1:
        pid_turn.reset_I()
        mt = 0.0
        # 直道上的 far_err 不是「弯来了」，只是远段的残留噪声。让它参与减速，车就会
        # 在直道上一阵一阵地掉速（92→68 是 26%）。真弯来时 curv>0 会先放行。
        # 同样只在段数齐时才清：丢段时保留减速，别在拐角里偷偷加回 12 点占空比。
        far_err = 0.0
    else:
        mt *= mc

    # fwd 跟着「平滑后的曲率」走，不再由「最远那一段」单点决定。
    # 旧写法里 far_err 一旦塌陷（弯中远段跑出 ROI 被丢、或被 CROSS_W_MIN 判成横线），
    # fwd 一帧就从 80 弹回 92（+15%），而同一帧 valid 掉到 5 以下又让 mc 变 1 把转向
    # 放开 —— 两件事撞在同一帧，就是「转弯时突然加速冲出去」。
    # far_term 保留远段的前瞻减速；只要 mc 还没退出，它就不会归零，fwd 也回不到 92。
    # FWD_K 的口径没变：仍是「远端每偏 1px 减多少前进量」，60px 减到底。
    far_term = min(1.0, abs(far_err) * FWD_K / (FORWARD - FWD_MIN))
    fwd = FORWARD - (FORWARD - FWD_MIN) * max(mc, far_term)
    # 前进量只许慢慢加（下降不限）。必须放在 shape_out() **之前**：整形用的 fwd 和
    # 真正发出去的 fwd 必须是同一个数。若先整形再限速，爬坡的这几帧里「慢轮 >= WHEEL_MIN」
    # 就是假的——按 fwd=92 算出来的 mx/mt 配上 fwd=12 发出去，慢轮目标会变成负数，
    # 又回到内侧轮反转、车原地拧的老毛病。
    if fwd > _fwd_f[0] + FWD_UP_STEP:
        fwd = _fwd_f[0] + FWD_UP_STEP
    _fwd_f[0] = fwd
    mx, mt = shape_out(mx, mt, fwd)
    return mx, mt, fwd


# ============================================================
# 四、主流程
# ============================================================
def main():
    fpioa = FPIOA()
    fpioa.set_function(UART_TX_PIN, FPIOA.UART2_TXD)
    fpioa.set_function(UART_RX_PIN, FPIOA.UART2_RXD)
    uart = UART(UART.UART2, baudrate=BAUDRATE,
                bits=UART.EIGHTBITS, parity=UART.PARITY_NONE,
                stop=UART.STOPBITS_ONE)

    sensor = Sensor(id=SENSOR_ID)
    sensor.reset()
    sensor.set_framesize(width=IMG_W, height=IMG_H, chn=CAM_CHN_ID_0)
    sensor.set_pixformat(Sensor.GRAYSCALE, chn=CAM_CHN_ID_0)

    if DEBUG_DISPLAY:
        Display.init(Display.VIRT, width=IMG_W, height=IMG_H, to_ide=True)
    MediaManager.init()
    sensor.run()

    # 自动曝光会跟着车影/反光/灯光不断调整，黑线灰度跟着漂、THRESH_HI 就失准了。
    # 先让自动曝光跑几帧收敛，再锁死；固件不支持就直接跳过，不影响巡线。
    if CAM_LOCK:
        try:
            for _ in range(8):
                sensor.snapshot(chn=CAM_CHN_ID_0)
            sensor.set_auto_exposure(False)
            sensor.set_auto_gain(False)
            print("[INFO] 曝光/增益已锁定（要恢复自动：CAM_LOCK = False）")
        except Exception as e:
            print("[INFO] 锁定曝光失败，保持自动（不影响巡线）:", e)

    pid_x = PID(*PID_X)
    pid_turn = PID(*PID_T)

    line_point = [NO_LINE] * SEG_N
    line_area = [None] * SEG_N
    last_pick_xy = [None] * SEG_N      # 每段上一帧选中的 (中心x, 框宽)，供「跟着走」
    line_candidates = [[] for _ in range(SEG_N)]
    seg_thr = [THRESH_HI] * SEG_N
    frame = 0
    fps_t0 = time.ticks_ms()
    lost_n = 0                        # 连续丢线帧数：用来区分「单帧抖一下」和「真的停了」

    print("[INFO] K230 巡线启动 | {}x{} | ROI y={}..{} | THRESH=({},{})".format(
        IMG_W, IMG_H, WIN_Y, WIN_Y + WIN_H, THRESH_LO, THRESH_HI))
    print("[INFO] UART2 GPIO{}/{} @ {} 8N1 -> STM32 | PID 在本板".format(
        UART_TX_PIN, UART_RX_PIN, BAUDRATE))

    try:
        while True:
            os.exitpoint()
            img = sensor.snapshot(chn=CAM_CHN_ID_0)

            # ---------- 1. 六段找线：一帧一扫，阈值帧间收敛 ----------
            all_blobs = []
            for n in range(SEG_N):
                roi = (WIN_X, WIN_Y + n * SEG_H, WIN_W, SEG_H)
                blobs = img.find_blobs(
                    [(THRESH_LO, seg_thr[n])],
                    roi=roi,
                    x_stride=X_STRIDE,
                    y_stride=Y_STRIDE,
                    pixels_threshold=PIXELS_THRESHOLD,
                )
                # 多目标 → 下帧收紧；干净/丢段 → 下帧慢慢放开。
                # 收紧快、放开慢是故意的：收慢了会把反光当线，放快了会在反光区又放回去。
                # 回弹这半边不能省：只收不放，阈值会一路降到下限锁死，开到暗处就找不回来。
                if len(blobs) > 1:
                    seg_thr[n] = max(THRESH_MIN, seg_thr[n] - THRESH_STEP)
                else:
                    seg_thr[n] = min(THRESH_HI, seg_thr[n] + THRESH_RECOVER)
                # 官方 wiki：blob[0:4]=[x,y,w,h]，blob[4]=pixels，blob[5]=cx
                all_blobs.append([(b[5], b[2], b[4], b[0:4]) for b in blobs])

            # ---------- 2. 每段挑一个块 ----------
            ws = sorted(c[1] for seg in all_blobs for c in seg)
            median_w = ws[len(ws) // 2] if ws else 0

            for n in range(SEG_N):
                items = all_blobs[n]
                line_candidates[n] = items
                if not items:
                    line_area[n] = None
                    line_point[n] = NO_LINE
                    continue
                # 同段多块时「跟着上一帧走」：位置差 + 2×宽度差 最小的才算同一条线。
                # 宽度项是关键——噪声块通常又窄又随机，纯挑最窄永远选它。
                prev = last_pick_xy[n]
                if len(items) > 1 and prev is not None:
                    near = [c for c in items
                            if abs(c[0] - prev[0]) <= TRACK_JUMP]
                    pick = min(near if near else items,
                               key=lambda c: abs(c[0] - prev[0]) + 2.0 * abs(c[1] - prev[1]))
                elif len(items) > 1:
                    pick = min(items, key=lambda c: c[1])   # 该段第一帧，只能挑最窄
                else:
                    pick = items[0]
                # 横线不参与算偏差，三条判据任一命中就丢：
                #   ① 比本帧中位宽宽太多 —— 竖直线占多数时最灵
                #   ② 左右都顶到窗口边 —— 兜住「全帧都是相似宽横线」时①失效
                #   ③ 绝对宽度超过 CROSS_W_MIN —— 兜住「全帧都是横线」且横线没铺满全宽
                #      （直角处的实际形态）。横线在一段里的 blob 中心只是覆盖范围的中点，
                #      与车的位置无关，却拿到「远段 1/2 + 1/4」权重，会把 curv 拉负
                #      → 转头被关断、far_err 被清零 → 满速横着冲出去。
                #      这里只能看绝对宽度：blob 的高取决于本段采样了几行，而真弯的线也斜，
                #      拿宽高比会连真弯一起丢掉（㉘ 的教训，见 CROSS_W_MIN 的说明）。
                rect = pick[3]
                if ((median_w > 0 and pick[1] > CROSS_RATIO * median_w)
                        or (rect[0] <= WIN_X + 2
                            and rect[0] + rect[2] >= WIN_X + WIN_W - 2)
                        or pick[1] > CROSS_W_MIN):
                    line_area[n] = None
                    line_point[n] = NO_LINE
                    continue        # 不清 last_pick_xy：线回来时第一帧就能锁定
                last_pick_xy[n] = (pick[0], pick[1])
                line_area[n] = rect
                line_point[n] = pick[0] - MIDPOINT
                if DEBUG_DISPLAY:
                    img.draw_rectangle(rect)

            # ---------- 3. 剔误选块 + 算偏差 ----------
            ctrl_point, rejected = reject_outlier_segments(line_point)

            # 最远段孤点：它一个人偏得比紧邻段多一倍以上，而下一段就回到中心 —— 那是脏块不是弯。
            # 真弯的段间差是渐进的（[120,110,95,70,40,20] 相邻只差 10~30），不会一段之内摔下来。
            # 必须剔：move_turn 的最远段权重是 0.5（不是 1/32），一个假远点就能把 move_turn
            # 从 5 抬到 22.5，于是 curv>0 → mt 放出 14、far_err 假大 → fwd 92→84，
            # 直道上表现为「一侧轮子慢一下再换另一侧」。
            far_n = -1
            for n in range(SEG_N):
                if ctrl_point[n] > NO_LINE:
                    far_n = n
                    break
            if far_n >= 0 and far_n + 1 < SEG_N and ctrl_point[far_n + 1] > NO_LINE:
                if (abs(ctrl_point[far_n]) > 25
                        and abs(ctrl_point[far_n]) > 2.0 * abs(ctrl_point[far_n + 1])):
                    ctrl_point[far_n] = NO_LINE
                    rejected = rejected + [far_n]

            move_x, move_turn, line_none = calc_error(ctrl_point)
            valid = SEG_N - line_none

            # ---------- 4. 双 PID → 零反转整形 → 发帧 ----------
            if valid < MIN_VALID:
                # 线不可信就立即停：不沿用旧速度（蓝本靠驱动锁存，会带着旧速度冲出去），
                # 也不「慢转找线」——那必然是内侧反转。
                uart.write(FRAME_FMT.format(0, 0, 0))
                pid_x.reset_I()
                pid_turn.reset_I()
                mx = mt = fwd_cmd = 0.0
                lost_n += 1
                if lost_n >= LOST_RESET:
                    _fwd_f[0] = 0.0    # 连续丢帧 = 车真的停了：下次从 0 重新往上爬
            else:
                lost_n = 0
                # 最远有效段的偏差：弯还没到就先减速
                far_err = 0
                for n in range(SEG_N):
                    if ctrl_point[n] > NO_LINE:
                        far_err = ctrl_point[n]
                        break
                mx, mt, fwd_cmd = control_step(
                    move_x, move_turn, valid, far_err, pid_x, pid_turn)
                uart.write(FRAME_FMT.format(int(mx), int(fwd_cmd), int(mt)))

            # ---------- 调试输出 ----------
            frame += 1
            if DEBUG_PRINT and frame % PRINT_EVERY == 0:
                # rj=本帧被剔掉的误选段号（[] = 干净）
                print(("pts={} rj={} mx={:.1f} mt={:.1f} fwd={:.0f} valid={}").format(
                    line_point, rejected, mx, mt, fwd_cmd, valid))
            if DEBUG_WIDTH and frame % PRINT_EVERY == 0:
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
