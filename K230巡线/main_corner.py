# -*- coding: utf-8 -*-
"""
K230 巡线 · 原帖移植版
====================================================================
算法全部来自《智能视觉组麦轮+OpenMV循赛道》
（qidao123 论坛，thread-391510），逐条对应，不混入上一版的任何判据：

  原帖                                    →  本文件
  ------------------------------------------------------------------
  Way_Finding()：从最底行逐行往上爬线      →  find_line()
  每行找左右黑边界，(left+right)/2         →  _row_center()
  爬到中线是黑的就 break                   →  fill >= CROSS_FILL 时 break
  translation = midline[Row] - Col/2       →  rows[0]
  spin = sum(midline[Row..65])/(Row-k)-Col/2 →  sum(rows)/len(rows)  等权平均
  PID1 = straight + T + S                  →  mx / mt 直接乘系数（K230 端无 PID）
  straight = 300 - 1.4|S| - 0.7|T|         →  fwd = FORWARD - K_FWD_MT*|mt|
  if(|spin|<5) spin=0                      →  SPIN_DEAD
  if(spin>20)  T = -1.5|T| - 0.9|S|        →  DRIFT：mx 反打（往弯外甩）
  translation 超出 40..160 → 停车            →  |T| > MAX_TRANS 时停车
  没有线 → McNamm_Set(0,0,0)                →  没有底行 / 行数不够 → 停车

【与上一版 main.py 的根本区别】
上一版把 translation 和 spin 做成「同一个误差的两种加权」，再送进双位置 PID；
原帖是「底行偏差 = 位置」「全行平均偏差 = 航向」，两个量直接乘系数叠加。
这就是为什么原帖只有 62 行、没有积分、没有死区曲线，却不会振荡 ——
位置环根本不存在，稳态误差由 STM32 的速度环闭合。

【本文件只保留四处本地化，其余全部照抄】
1. 零反转 shape_out()。原帖允许轮子反转（target 可以为负），我们的实车不行。
   这是硬约束，不是可选项：慢轮 ≥ WHEEL_MIN，快轮 ≤ WHEEL_MAX，超了等比缩放。
2. fwd 的可调范围被压到 87~92。原帖 straight 从 300 一路降到 ~216（-28%），
   但零反转下 fwd 降 = 转向额度 cap 一起降（cap 顶点在 fwd=87.5），
   照抄会自我削弱：越飘 fwd 越低 → cap 越小 → mt 被截得越小 → 反而转不动。
3. 逐行扫描的窗口和步长。原帖 Col=160、爬 54 行；我们是 320 宽、60 行窗口，
   为了帧率只爬 LINE_ROWS 行、每行只在上一行中点 ±LINE_HALF 内扫。
   get_pixel 是 Python 层调用，全宽逐像素会把帧率打到个位数（见 LINE_STEP 注释）。
4. DRIFT_HEADING_MIN（默认 0 = 按原帖）。原帖的飘移在「直道平行偏出」时会误反打，
   这个参数是给实车留的出口，不开就等于没加。

【本文件在 main_origin.py 之上只加了一件事：直角状态机】

原帖没有直角。通读全文，TOC 只有「找路 / 循路 / 效果视频 / 飘移 / 画面裁切」，
"直角"、"十字"、"环岛" 一次都没出现 —— 它的赛道是连续弯道。
所以它的控制律在尖锐 90° 处的输出必然是 0：车正对直角时，底行中点 = 画面中心，
每行中点 = 画面中心，translation = spin = 0，两个量乘任何系数还是 0。

实测（合成 L 形胶带，线宽 20px，折角无过渡）：
  离折角 52 行 → mt = 0.0
  离折角  4 行 → mt = 7.0   （R = 13b，方向对但等于没转）
  满舵需要 58~62，差 8 倍。

所以加一个独立状态：
  触发  hit_cross 且横带只往一侧延伸 → 记住方向
  执行  两段：
        ① 盲转  mt = ±CORNER_MT，持续 CORNER_OPEN_MS —— 先快速离开原方向
        ② 放手  交回闭环。画面里还有线就完全按 spin/trans 走；
               线彻底出画（valid < MIN_ROWS）才用 CORNER_SOFT_MT 保底慢转
  退出  底行重新看到"竖直的"线（角度 < CORNER_EXIT_ANGLE）或超时 CORNER_MAX_MS
  冷却  退出后 CORNER_COOLDOWN_MS 内不再触发，防止残余横带把车转成螺旋

为什么不是「一路硬转到视觉判定竖直」（旧行为）：
  摄像头装在车头前十几厘米。画面底边 = 车头前约 15cm，所以「看到折角」到
  「车头到折角」只有 15cm 车程；硬转的后半程线已经滑出画面，ang 判据不可能
  成立，只能等 CORNER_MAX_MS 超时。而超时是按 90° 标定的，遇到「短台阶」
  （转 90°、走一小段、再折回来）就必然转过头或直接丢线。
  改成先盲转一段再放手：前段动作大、脱离原方向；后段动作小、由视觉收敛。

方向判据（在横线那一行做全宽扫描，比较交界左右的黑占比）实测：
  右折 L → 左 0.00 / 右 1.00        左折 L → 左 1.00 / 右 0.00
  T 形/十字 → 左 1.00 / 右 1.00 → 判不出 → 不进入状态，照原样直行
  左右两侧任一采样区宽度 < 20px（车贴边）→ 也判不出，不冒险

【上板前必做】
A. 阈值编辑器量黑线灰度，填 THRESH_HI。78 是别人场地的值。
B. **先测 fps**。这一版是逐行像素扫描，比上一版的 find_blobs 重。
   如果掉到 10fps 以下，先调 LINE_STEP 2→3，再调 LINE_HALF 40→30。
C. 架空试跑：手推车看 mx 方向对不对（线在右边应该 mx>0）。
D. 直角一定先低速试（STM32 的 APP_SPEED_SCALE_PCT 降到 50）。
   状态机是开环起手的，CORNER_MAX_MS 之前它不会自己收手。
E. **标定 CORNER_OPEN_MS**（两段式的分界点，默认 400ms 只是起点）：
   打开 DEBUG_PRINT，跑一次直角，看日志
       [CORNER] exit=vis dir=1 elapsed=640ms ang=0 rows=30
   ang 是退出时新线与竖直方向的夹角，所以车实际转过 ≈ 90 − ang；
   若中途多转了几帧还有额外延迟，用它反算 ω 再取 55~65° 重新折成毫秒。
   判据：exit=time 说明软转段一直没拿到干净的线，要么 OPEN_MS 太短，
   要么 CORNER_SOFT_MT 太小（转得慢，卡在横线里出不来）。
F. 摄像头的安装位置会改变弯道里的表现：它装在车头前 d 厘米处，
   转弯时摄像头的实际速度是 v 与 ω·d 的矢量和，会先于车头扫过折角。
   d 越大，「看到折角 → 车头到折角」的车程越短，盲转段就越不能省。
"""

import time
import os
import math
from media.sensor import *
from media.display import *
from media.media import *
from machine import UART, FPIOA

# ============================================================
# 一、可调参数
# ============================================================

# --- 画面几何 ---
IMG_W = 320
IMG_H = 240
WIN_X = 0
WIN_Y = 180                     # 只看下方 60 行（合原帖「只遍历 60 行」）
WIN_H = 60
MIDPOINT = IMG_W // 2           # 160，原帖的 Col/2

# --- 黑线灰度 ---
THRESH_HI = 78                  # ≤ 它算黑。⚠️ 必须用阈值编辑器实量
                                # 原帖用 Otsu 自动阈值；我们锁了曝光，固定阈值更稳，
                                # 但换场地/换灯光必须重量。

# --- 逐行爬线 ---
LINE_ROWS = 30                  # 最多爬多少行（原帖 54 行）。越多 spin 越平滑、越慢
LINE_STEP = 2                   # 每几行取一行。2 → 覆盖 60 行窗口的整幅
                                # ⚠️ 帧率不够就 3 或 4，代价是 spin 抖动变大
LINE_HALF = 40                  # 每行只在「上一行中点 ±40px」内找，而不是全宽 320。
                                # 线是连续的，相邻行偏移不会超过 40；超了说明是直角，
                                # 那一行返回 None → 停止爬线（跟原帖 break 同一个效果）。
                                # 调到 60 更耐偏但更慢；调到 25 更快但急弯会提前断
CROSS_FILL = 0.85               # 本行「搜索窗口内黑像素占比」超过它就是横线。
                                # 命中 = 原帖的「中线爬到黑色 → break」：这一行和更远的
                                # 行全部不算，spin 只用横线之内（下方）的行。
                                # 为什么不用「黑跨度 > 85px」：_row_center 只在上一行中点
                                # ±LINE_HALF 内扫，整行横线时量到的跨度上限就是 2×40=80，
                                # 永远够不到 85 → 判据恒不成立（自检抓到的 bug）。
                                # 改用占比：真线宽 20px 在 80px 窗口里只占 25%，
                                # 横线铺满窗口占 100%，余量极大。

# --- 原帖三量 → 指令（比例系数按 300:92 折算）---
# 原帖：translation = 3.1*(raw-100)、spin = 2.6*(raw-100)、straight = 300
# 折算：系数 × (FORWARD / 300)
K_SPIN = 0.80                   # 2.6 × 92/300 = 0.797。spin(px) → mt
K_TRANS = 0.45                  # 3.1 × 92/300 = 0.95，这里取 0.45。
                                # 为什么减半：原帖允许反转，mx 可以随便大；
                                # 我们 |mx|+|mt| ≤ cap(62)，mx 吃多了 mt 就没了。
                                # 实车若「贴内线不干脆」可加到 0.6，代价是半径变大
SPIN_DEAD = 3.0                 # 原帖 if(|spin指令|<5) spin=0，折算 ≈1.9px。
                                # 我们取 3：6 段→30 行的等权平均比原帖 54 行噪声大

# --- 飘移（原帖「四、飘移」）---
DRIFT_ON = True                 # 关掉就退回原帖第一版（贴内线走，不甩尾）
DRIFT_ENTER = 20.0              # |mt| 超过它才开始飘。原帖是 |spin指令|>20，
                                # 折算 ≈7.7px×K_SPIN=6.2；这里放大到 20，
                                # 因为零反转下 mt=20 才是「明显在转弯」，再小飘了会摆
DRIFT_K_TRANS = 0.46            # 1.5 × 92/300 = 0.46
DRIFT_K_SPIN = 0.28             # 0.9 × 92/300 = 0.28
                                # 反打量 = -(0.46|mx| + 0.28|mt|)
                                # mt=45、mx=14 → 反打 19，方向与 mt 相反 = 往弯外甩

# --- 前进量（原帖 straight = 300 - 1.4|spin| - 0.7|translation|）---
FORWARD = 92                    # 直道基础前进量
FWD_MIN = 87                    # 最低前进量。87.5 是零反转额度顶点：
                                # cap = min(fwd-25, 150-fwd)，fwd=87.5 时 cap=62.5 最大
                                # → R = b*fwd/cap 最小（1.40b）。再降 fwd 额度反而变小
K_FWD_MT = (FORWARD - FWD_MIN) / 60.0   # = 0.083。mt=60 时才降到底（92→87）。
                                # 原帖比例是 1.4×92/300=0.43（mt=60 时降 26），
                                # 照抄会让 fwd=66 → cap=41 → mt 被截到 41，自我削弱

# --- 零反转约束（shape_out 用）---
WHEEL_MIN = 25                  # 慢轮下限。占空比 = 10% + (cmd×scale/150)×90%，
                                # scale=80 时 25 → 22.0%（实测能转）
WHEEL_MAX = 150                 # 必须等于 STM32 的 APP_WHEEL_CMD_MAX
MX_MAX = 22                     # 横移上限。原帖没有这个限制，我们是拿它保住 mt 的额度
CMD_MAX = 100                   # 协议量程，对应 STM32 的 APP_CMD_MAX

# --- 停车判据（原帖：translation 超出 40..160 就 McNamm_Set(0,0,0)）---
MIN_ROWS = 4                    # 正常爬线时至少要爬到几行，低于它算「线丢了」。
                                # 30 行的 13%。原帖没有这个门限（它底行一定有值，
                                # 停车判据是偏差 >60px），我们加它是为了挡住「只爬到
                                # 1~2 行、全是大噪声却照样满舵」。
                                # 注意：因撞横线而停（hit_cross）不走这条，见主循环。
MAX_TRANS = 60                  # 原帖的「偏离赛道就停车」：moving[2]>=160 或 <=40，
                                # 换算成偏差就是 |translation| > 60px。
                                # 这条必须留：底行偏差大到 60px 说明车已经不在线上了，
                                # 这时候算出来的 spin 全是脏块，继续走就是乱冲。

# --- 直角状态机（原帖没有，见文件头）---
CORNER_ON = True                # 关掉 = 退回 main_origin.py 的行为（直角直冲）
CORNER_MT = 58                  # 硬转角速度。fwd=87 时 cap=62，58 留 4 点余量。
                                # mt=58 → 四轮 145/29/145/29，慢轮 29 > WHEEL_MIN(25)，不反转
CORNER_FWD = 87                 # 转弯时的前进量。87 是 cap 顶点（=62），不降：
                                # 零反转下 R = b·fwd/mt，降 fwd 会让 R 变大，越降越转不过来
CORNER_MIN_MS = 200             # 至少硬转这么久才允许退出。防"刚起步就被一帧旧竖线骗退出"
CORNER_OPEN_MS = 400            # ① 盲转段的时长。到点就交回闭环，不再一路硬转到底。
                                # 为什么需要它：摄像头在车头前十几厘米，硬转后半程线
                                # 早就滑出画面，视觉判据不可能成立 —— 只能等超时，
                                # 而超时按 90° 标定，台阶形（转 90° 后再折回来）必然转过头。
                                # 0 = 没有盲转段，全程走「闭环 / 保底」，动作更柔但更慢。
                                # ⚠️ 400ms 只是起点，必须用日志标定：
                                #   看 "[CORNER] exit=... elapsed=..ms ang=.."，
                                #   车实际转过的角度 ≈ 90 - ang（ang 是新线与竖直的夹角），
                                #   ω = (90 - ang) / elapsed，令 CORNER_OPEN_MS ≈ 目标角 / ω。
                                #   目标角建议 55~65°：剩下的交给闭环，不要开环吃掉全部 90°。
CORNER_SOFT_MT = 28             # ② 放手之后「线还不能用」时的保底转向量。
                                # 什么时候走保底：valid < MIN_ROWS（线出画）或
                                # hit_cross（看到的还是横线，find_line 已截断，
                                # rows 只剩折角下方几行，trans/spin 趋近 0，
                                # control() 会算出 mt=0 —— 车其实还没转够）。
                                # 28 → R = b·fwd/mt = 87/28 ≈ 3.1b，比盲转的 1.5b 柔一半，
                                # 但方向不丢。再小（24）就转不完台阶的后半段；
                                # 再大就失去「放手」的意义了。
CORNER_MAX_MS = 1400            # 整个直角状态的超时上限（含前面的盲转段）。
                                # 量级来自物理下限而不是拍脑袋：零反转下 R = b·fwd/mt，
                                #   mt=58 → R=1.5b，转 90° 弧长 2.36b；
                                #   mt=28 → R=3.1b，转 90° 弧长 4.86b。
                                # b=15cm、车速 40cm/s 时分别是 ~0.9s / ~1.8s，
                                # 所以「盲转 0.4s + 软转 1.0s」转不完 90° 是正常的 ——
                                # 它本来就不该转满 90°，线一竖直就提前退出了。
                                # 1400ms 只兜「线一直不给出可用形状」的底。
                                # ⚠️ 超时退出意味着可能转过头（ω 未知，无法补偿），
                                # 看到日志里 exit=time 就该查当时 rows/hit_cross 长什么样。
CORNER_EXIT_ANGLE = 15.0        # 退出判据用「角度」而不是绝对像素差。
                                # = 线在画面里与竖直方向的夹角 < 15° ⟺ 车已转过 75°。
                                # ⚠️ 原来是 slope = |rows[0]-rows[-1]| < 8，这个绝对值
                                # 的含义随爬到的行数变：valid=30（跨 58 行）时它等于
                                # 夹角 7.9° → 必须转到 82° 才成立，加 2 帧判断延迟
                                # （≈15~20°）必然超过 90°，**实车转过头就是这条**；
                                # valid=4（跨 6 行）时同一个 8 却等于夹角 53° → 判据恒成立。
                                # 改成纯角度后两个极端都消失，valid 多少都是同一个门槛。
CORNER_EXIT_TRANS = 95          # 退出时底行偏差上限（只防脏值，不要求居中）。
                                # 原来 55 太紧：硬转 90° 是沿 R≈1.5b 的弧走的，
                                # 转完车身本来就横偏出十几厘米，底行偏差轻易过 55
                                # → 永远不满足 → 只能等超时 → 转过头。放到 95
                                # （画面半宽 160 的 60%）只挡"线快出画"的极端脏值。
CORNER_EXIT_HOLD = 1            # 连续满足几帧才退出。2 帧 = 125ms，ω=100°/s 时
                                # 多转 12.5°，正好把 90° 顶成 102°。1 帧足够：
                                # 角度判据用的是跨 10+ 行的拟合，不是单点，不会闪。
CORNER_EXIT_MIN_ROWS = 6        # 至少爬到这么多行才敢用角度判据。valid<6 时跨不到
                                # 10 行，角度估计的噪声比 15° 本身还大。
CORNER_COOLDOWN_MS = 350        # 退出后多久不再触发。防残余横带把车转成螺旋。
                                # 原 600：台阶形（转90° → 走一小段 → 再折回来）的第二个
                                # 折角，车程常常短于 600ms，冷却没结束就不触发 → 直冲。
                                # 350ms 仍然够挡住「同一根横带跨帧重复触发」（那是 1~2 帧）。
CORNER_DIR_BIAS = 0.30          # 方向判据：左右黑占比之差超过它才认方向。
                                # 实测 L 形是 0.00 vs 1.00（差 1.0），T 形是 1.00 vs 1.00（差 0）
CORNER_DIR_MIN_PX = 20          # 交界某一侧的采样区窄于它就不判方向（车贴边时会退化）
CORNER_DIR_STRIDE = 4           # 方向扫描的像素步长。320/4 = 80 次 get_pixel，
                                # 只有撞横线时每帧做一次，不影响正常帧率
CORNER_TRIGGER_ROWS = 3         # 横线下方至少还剩这么多行才允许进入状态。
                                # 实测 valid=3 时方向判据仍然准（0.00 vs 1.00），
                                # 再少（0~2 行）就可能是车已经骑在胶带上了，那时左右
                                # 都是黑的、判不出方向 → 不进入，停车（安全但不优雅）
DRIFT_HEADING_MIN = 0.0         # 飘移的「航向门限」：|spin - translation| 小于它就不飘。
                                # 0.0 = 严格按原帖（只看 |mt|）。
                                # ⚠️ 原帖的已知缺陷（已实测确认）：车在直道上平行偏出
                                # 60px 时，translation 和 spin 都是 60 → |mt|=42>20
                                # → 触发反打 → mx=-19.5 往左，而车需要往右
                                # → 越偏越远。设成 8~12 可以挡住这种误触发
                                #（真弯的 spin - translation 一般 >15），代价是极缓的
                                # 弯不飘。先跑 0.0，真出现「直道跑偏反而偏出去」再改 10。

# --- UART2 → STM32F103 ---
UART_TX_PIN = 11
UART_RX_PIN = 12
BAUDRATE = 115200
FRAME_FMT = "M{:d},{:d},{:d}\n"   # M{mx},{fwd},{mt}，各 ±100；全零 = 停车

# --- 调试 ---
DEBUG_DISPLAY = False
DEBUG_PRINT = False             # 跑车必须 False
PRINT_EVERY = 10
FPS_EVERY = 30
SENSOR_ID = 2
CAM_LOCK = True


# ============================================================
# 二、零反转整形（本文件唯一的输出口）
# ============================================================
def shape_out(mx, mt, fwd):
    """把 (mx, mt, fwd) 压到「四个轮子目标值都不反号」的范围里。

    麦轮逆解：LF=y+x+z, RF=y-x-z, LR=y-x+z, RR=y+x-z（x=mx, y=fwd, z=mt）。
    最慢的轮子是 fwd-|mx|-|mt|，最快的轮子是 fwd+|mx|+|mt|，所以约束是
        fwd - (|mx|+|mt|) >= WHEEL_MIN     且     fwd + (|mx|+|mt|) <= WHEEL_MAX
    也就是 |mx|+|mt| <= min(fwd-WHEEL_MIN, WHEEL_MAX-fwd) = cap。

    超了只能等比缩放，不能截断：截断会把某一路清零而另一路照旧，
    下一帧误差还在、积分还在，一放开就是整股爆出来（实车表现是左右横冲）。
    """
    mx = max(-MX_MAX, min(MX_MAX, mx))
    mt = max(-CMD_MAX, min(CMD_MAX, mt))
    cap = min(max(0.0, fwd - WHEEL_MIN), max(0.0, WHEEL_MAX - fwd))
    s = abs(mx) + abs(mt)
    if s <= cap:
        return mx, mt
    if cap <= 0.0:
        return 0.0, 0.0
    k = cap / s
    return mx * k, mt * k


# ============================================================
# 三、找线：逐行爬线（原帖 Way_Finding 的单线版）
# ============================================================
def _find_seed(img, y):
    """底行找起点：从画面中心向左右交替扩展，取最近的黑色像素。

    原帖是「检查中心是否黑，不是就从 5 或 Col-5 开始」—— 它假设赛道是
    两条黑边线夹一条白路。我们是单条黑线，所以改成从中心找最近的黑。
    """
    if img.get_pixel(MIDPOINT, y) <= THRESH_HI:
        return MIDPOINT
    for d in range(2, MIDPOINT, 2):
        if img.get_pixel(MIDPOINT - d, y) <= THRESH_HI:
            return MIDPOINT - d
        if img.get_pixel(MIDPOINT + d, y) <= THRESH_HI:
            return MIDPOINT + d
    return None


def _row_center(img, y, start):
    """在 y 行、以 start 为中心的 ±LINE_HALF 内，返回 (中线偏移, 黑色占比)。

    中线偏移 = 本行所有黑像素 min/max 的中点 - MIDPOINT，跟原帖
    (leftline+rightline)/2 - Col/2 完全一致（原帖的 leftline/rightline 就是
    从当前中点往左右扫到的黑边界，等价于本行黑像素的 min/max）。

    黑色占比 = 命中的黑像素数 / 扫描宽度，用来判横线：真线 20px 宽在 80px
    窗口里占 25%，横线铺满占 100%。
    返回 (None, 0.0) 表示这一行在窗口内没找到黑。
    """
    lo = start - LINE_HALF
    if lo < 0:
        lo = 0
    hi = start + LINE_HALF
    if hi > IMG_W:
        hi = IMG_W
    if hi <= lo:
        return None, 0.0
    left = -1
    right = -1
    cnt = 0
    for x in range(lo, hi):
        if img.get_pixel(x, y) <= THRESH_HI:
            if left < 0:
                left = x
            right = x
            cnt += 1
    if left < 0:
        return None, 0.0
    return (left + right) // 2 - MIDPOINT, float(cnt) / (hi - lo)


def find_line(img):
    """从窗口最底行往上逐行爬。返回 (rows, hit_cross, cross_y, junction_x)。

    rows[0] 是最近的一行，值为该行中线相对画面中心的偏移（px），正值 = 线在右边。
    hit_cross 表示「是因为撞到横线才停的」（区别于「线真的没了」）—— 这两个在
    主循环里的处理不同：撞横线时车已经进路口了，必须继续走，不能停。
    cross_y / junction_x 只在 hit_cross 为真时有意义：横线所在的那一行，
    以及进入横线前最后一行的中线绝对 x（= 竖线与横线的交界）。

    横线处理严格对应原帖的 `if img[中线]==black: break`：
    一旦某行的黑色占比超过 CROSS_FILL，这一行以及它之上（更远）的所有行
    全部不算。spin 只用横线之内（下方）的行算 —— 跟原帖「爬到一个地方就
    不爬了，用已经爬到的那些行」是同一个语义。
    """
    rows = []
    y = WIN_Y + WIN_H - 1          # 239，窗口最底行
    seed = _find_seed(img, y)
    if seed is None:
        return rows, False, -1, MIDPOINT
    start = seed
    hit_cross = False
    for _ in range(LINE_ROWS):
        if y < WIN_Y:
            break
        c, fill = _row_center(img, y, start)
        if c is None:
            break                  # 这一行没线，更远的也不爬了
        if fill >= CROSS_FILL:
            hit_cross = True       # 横线 → 原帖的 break
            return rows, True, y, start
        rows.append(c)
        start = c + MIDPOINT       # 下一行以上一行的中点为起点（转回绝对坐标）
        y -= LINE_STEP
    return rows, hit_cross, -1, MIDPOINT


def cross_direction(img, y, junction_x):
    """在横线那一行做一次全宽扫描，判断胶带往哪一侧延伸。

    返回 -1 = 往左折、+1 = 往右折、0 = 判不出（T 形/十字/车贴边）。

    原理：尖锐 90° 的胶带只往一侧拐，横线那一行在交界左边是地板（白）、
    右边是胶带（黑），或反过来。T 形/十字两边都是黑的 → 判不出 → 不转。
    实测：右折 L 左 0.00/右 1.00，左折 L 左 1.00/右 0.00，T 形 1.00/1.00。
    """
    lo = junction_x - LINE_HALF
    hi = junction_x + LINE_HALF
    if lo < 0:
        lo = 0
    if hi > IMG_W:
        hi = IMG_W
    if lo < CORNER_DIR_MIN_PX or IMG_W - hi < CORNER_DIR_MIN_PX:
        return 0                   # 交界贴边，两侧采样区不对称，不冒险

    lc = 0
    ln = 0
    for x in range(0, lo, CORNER_DIR_STRIDE):
        ln += 1
        if img.get_pixel(x, y) <= THRESH_HI:
            lc += 1
    rc = 0
    rn = 0
    for x in range(hi, IMG_W, CORNER_DIR_STRIDE):
        rn += 1
        if img.get_pixel(x, y) <= THRESH_HI:
            rc += 1
    if ln == 0 or rn == 0:
        return 0
    lf = float(lc) / ln
    rf = float(rc) / rn
    if rf - lf > CORNER_DIR_BIAS:
        return 1
    if lf - rf > CORNER_DIR_BIAS:
        return -1
    return 0


# ============================================================
# 四、原帖三量：translation / spin
# ============================================================
def compute_error(rows):
    """translation = 底行偏差；spin = 所有行偏差的等权平均。

    这两个量在物理上是正交的，不是「同一个误差的两种加权」：
      直道上两者相等（都是线的横向偏移）
      斜着压线时两者不等，差值就是航向 —— 这正是原帖「translation 修平行偏差、
      spin 修角度」的由来。上一版把它们当成同一个量喂进双 PID，才会互相抵消。

    注意 spin 包含底行（原帖 range(Row,65,-1) 是从 Row 开始的），
    底行在 30 行里只占 1/30，影响可忽略，但保持与原文一致。
    """
    trans = rows[0]
    spin = float(sum(rows)) / len(rows)
    return trans, spin


# ============================================================
# 五、控制：原帖公式 + 飘移 + 零反转
# ============================================================
def control(trans_px, spin_px):
    """原帖三量 → (mx, mt, fwd)。全部是代数，没有积分、没有状态机。"""
    # 1. spin → mt，直道死区（原帖 if(|spin|<5) spin=0）
    if abs(spin_px) < SPIN_DEAD:
        mt = 0.0
    else:
        mt = spin_px * K_SPIN

    # 2. translation → mx（正常：往线的方向平移，贴着内线走）
    mx = trans_px * K_TRANS

    # 3. 飘移：原帖「四、飘移」——mt 够大时把 mx 反打到弯的外侧
    #    if(spin>20) translation = -1.5|T| - 0.9|S|
    #    符号：mt>0 是右转，反打就是往左（mx<0），车头朝内、车身往外 → 侧滑角
    heading = spin_px - trans_px    # 直道平行偏移时两者相等 → 0；真弯里远段偏得多 → 大
    if (DRIFT_ON and abs(mt) > DRIFT_ENTER
            and abs(heading) >= DRIFT_HEADING_MIN):
        s = 1.0 if mt > 0 else -1.0
        mx = -s * (DRIFT_K_TRANS * abs(mx) + DRIFT_K_SPIN * abs(mt))

    # 4. 前进量：原帖 straight = C - 1.4|S| - 0.7|T|，比例压到零反转能承受的 5 个点
    fwd = FORWARD - K_FWD_MT * abs(mt)
    if fwd < FWD_MIN:
        fwd = FWD_MIN

    # 5. 唯一出口
    mx, mt = shape_out(mx, mt, fwd)
    return mx, mt, fwd


# ============================================================
# 六、主流程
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

    # 自动曝光会让黑线灰度一路漂，THRESH_HI 就失准了。先跑几帧收敛再锁死。
    if CAM_LOCK:
        try:
            for _ in range(8):
                sensor.snapshot(chn=CAM_CHN_ID_0)
            sensor.set_auto_exposure(False)
            sensor.set_auto_gain(False)
            print("[INFO] 曝光/增益已锁定")
        except Exception as e:
            print("[INFO] 锁定曝光失败，保持自动:", e)

    frame = 0
    fps_t0 = time.ticks_ms()

    # 直角状态机的状态（跨帧保持）
    corner_dir = 0                  # -1 左转 / +1 右转 / 0 不在直角状态
    corner_t0 = 0                   # 进入状态的时刻
    corner_hold = 0                 # 退出判据连续满足了几帧
    corner_cool_t0 = -CORNER_COOLDOWN_MS - 1   # 上次退出的时刻（冷却用）

    print("[INFO] 原帖移植版 | {}x{} | 窗口 y={}..{} | 爬 {} 行/步长 {} | THRESH<={}".format(
        IMG_W, IMG_H, WIN_Y, WIN_Y + WIN_H, LINE_ROWS, LINE_STEP, THRESH_HI))
    print("[INFO] K_SPIN={} K_TRANS={} 飘移={} (进来 {} / 反打 {}·T+{}·S)".format(
        K_SPIN, K_TRANS, DRIFT_ON, DRIFT_ENTER, DRIFT_K_TRANS, DRIFT_K_SPIN))

    try:
        while True:
            os.exitpoint()
            img = sensor.snapshot(chn=CAM_CHN_ID_0)

            rows, hit_cross, cross_y, junction_x = find_line(img)
            valid = len(rows)
            now_ms = time.ticks_ms()

            # ---- 直角状态机（原帖没有，见文件头）----
            # 触发：撞横线 且 方向判得出来。冷却期内不触发，防止拐完被残余横带再拉进去。
            if (CORNER_ON and corner_dir == 0 and hit_cross
                    and valid >= CORNER_TRIGGER_ROWS
                    and time.ticks_diff(now_ms, corner_cool_t0) > CORNER_COOLDOWN_MS):
                d = cross_direction(img, cross_y, junction_x)
                if d != 0:
                    corner_dir = d
                    corner_t0 = now_ms
                    corner_hold = 0

            # 退出：车身转到位 = 画面里那条新边的「倾角」接近竖直。
            # 用角度而不是绝对像素差，原因见 CORNER_EXIT_ANGLE 的注释
            # （绝对值在 valid 大时太严、valid 小时太松，两头都错）。
            # 不看"居中"：硬转完通常横向偏出去十几厘米，要求居中会逼它转过头。
            if corner_dir != 0:
                elapsed = time.ticks_diff(now_ms, corner_t0)
                ang_deg = -1.0          # -1 = 这一帧没测到角度（打印诊断用）
                if elapsed >= CORNER_MIN_MS and (not hit_cross) and valid >= CORNER_EXIT_MIN_ROWS:
                    dy = (valid - 1) * LINE_STEP          # 这些行跨越的垂直距离
                    dx = abs(rows[0] - rows[-1])          # 首尾两行的横向差
                    ang_deg = math.degrees(math.atan2(dx, dy))   # 0=竖直(到位) 90=水平
                    t_exit, _ = compute_error(rows)
                    if ang_deg < CORNER_EXIT_ANGLE and abs(t_exit) < CORNER_EXIT_TRANS:
                        corner_hold += 1
                    else:
                        corner_hold = 0
                else:
                    corner_hold = 0
                if corner_hold >= CORNER_EXIT_HOLD or elapsed >= CORNER_MAX_MS:
                    # 退出原因决定下一步怎么调：
                    #   vis  = 视觉判定转到位（正常路径），看 ang 判断有没有转过头
                    #   time = 视觉一直没给判据（hit_cross 不退 / valid 不够 / 角度不降）
                    #          → 转弯中看不到新边，只能靠时间兜底
                    if DEBUG_PRINT:
                        print("[CORNER] exit={} dir={} elapsed={}ms ang={:.0f} rows={}".format(
                            "time" if elapsed >= CORNER_MAX_MS else "vis",
                            corner_dir, elapsed, ang_deg, valid))
                    corner_dir = 0
                    corner_cool_t0 = now_ms
                    corner_hold = 0

            trans = spin = 0.0
            mx = mt = fwd = 0.0
            state = "N"

            if corner_dir != 0:
                el = time.ticks_diff(now_ms, corner_t0)
                if el < CORNER_OPEN_MS:
                    # ① 盲转：不走比例/PID，不受 rows 噪声干扰
                    state = "R" if corner_dir > 0 else "L"
                    if valid:
                        trans, spin = compute_error(rows)   # 只为调试打印
                    mt = CORNER_MT * corner_dir
                    mx = 0.0
                    fwd = CORNER_FWD
                    mx, mt = shape_out(mx, mt, fwd)
                else:
                    # ② 放手：交回闭环，按线的实际位置收敛。
                    #    只有「画面里有一条干净、竖直方向的线」才完全信任 control()；
                    #    其它两种情况必须保底慢转，否则一放手就直冲：
                    #      a) valid 太少 —— 线出画了
                    #      b) hit_cross  —— 看到的还是那根横线，find_line 已被截断，
                    #                       rows 里只剩折角下方几行，trans/spin 都趋近 0，
                    #                       control() 会给出 mt=0。此时车其实还没转够。
                    state = "r" if corner_dir > 0 else "l"
                    if valid >= MIN_ROWS and not hit_cross:
                        trans, spin = compute_error(rows)
                        mx, mt, fwd = control(trans, spin)
                    else:
                        trans = spin = 0.0
                        mx = 0.0
                        mt = CORNER_SOFT_MT * corner_dir
                        fwd = CORNER_FWD
                        mx, mt = shape_out(mx, mt, fwd)
                uart.write(FRAME_FMT.format(int(mx), int(fwd), int(mt)))
            else:
                # 三种「不能走」的情形各自处理：
                #   ① rows 为空 —— 底行就没线（车真的偏出去了 / 整幅全黑）→ 停
                #   ② rows 太少且不是因为横线 —— 线丢了 → 停
                #   ③ rows 太少但是撞横线停的 —— 车已经进路口，必须继续走（原帖不停车）
                # ②③ 必须分开：合并就会退化成「直角处一撞横线就停死」的死锁。
                stop = (valid == 0) or (valid < MIN_ROWS and not hit_cross)
                if not stop:
                    trans, spin = compute_error(rows)
                    # ④ 原帖的「偏离赛道」判据：底行偏差超过 MAX_TRANS 就 McNamm_Set(0,0,0)
                    if abs(trans) > MAX_TRANS:
                        stop = True
                if stop:
                    state = "S"
                    uart.write(FRAME_FMT.format(0, 0, 0))
                else:
                    mx, mt, fwd = control(trans, spin)
                    uart.write(FRAME_FMT.format(int(mx), int(fwd), int(mt)))

            frame += 1
            if DEBUG_PRINT and frame % PRINT_EVERY == 0:
                # T=底行偏差 S=全行平均 mt/mx 是发出去的值 valid=爬到几行
                # st: N=正常 R/L=直角盲转 r/l=直角放手 S=停车
                print("st={} T={:.0f} S={:.0f} -> mx={:.1f} mt={:.1f} fwd={:.0f} rows={} cross={}".format(
                    state, trans, spin, mx, mt, fwd, valid, 1 if hit_cross else 0))
            if frame % FPS_EVERY == 0:
                now = time.ticks_ms()
                dt_ms = max(1, time.ticks_diff(now, fps_t0))
                print("fps={:.1f}".format(FPS_EVERY * 1000.0 / dt_ms))
                fps_t0 = now
            if DEBUG_DISPLAY:
                for k, r in enumerate(rows):
                    yy = WIN_Y + WIN_H - 1 - k * LINE_STEP
                    img.draw_cross(r + MIDPOINT, yy, color=(255, 0, 0), size=2)
                Display.show_image(img)

    except KeyboardInterrupt:
        print("[INFO] 用户停止")
    except BaseException as e:
        print("[ERROR] {}".format(e))
    finally:
        uart.write(FRAME_FMT.format(0, 0, 0))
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
