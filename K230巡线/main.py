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
# 这是「自适应收敛」的四个数，必须配套看：
#   THRESH_HI      = 起始上限，同时也是回弹的最高点。越小，一开始就只认更黑的像素。
#   THRESH_MIN     = 能降到的最低点。越小，有干扰时容忍收得越狠。
#   THRESH_STEP    = 有干扰时，每帧最多收紧多少（往下走）
#   THRESH_RECOVER = 干净时，每帧最多放开多少（往上回），故意比 STEP 小
# 关键：THRESH_HI 现在是「每段自己状态的起点」，不再是每帧重新刷新的常量。
# 地板反光/接缝被当成线时，两端一起收；只降 THRESH_HI 会照样降到下限、照样选中地板。
# ⚠️ 这是别人场地的值，最终要用 CanMV IDE「工具 → 机器视觉 → 阈值编辑器」实量。
THRESH_LO = 0
THRESH_HI = 78
THRESH_MIN = 15
THRESH_STEP = 5
# 自适应阈值现在按「帧间」收敛：每段记住自己上一帧收到哪儿，本帧只扫一次。
# 多目标 → 下帧收紧一格；干净 → 下帧放开 THRESH_RECOVER 格。
# 收紧快、放开慢是故意的：收慢了会把反光当线，放快了会刚好在反光区把阈值又放回去。
# 原来的写法是同一个 ROI 在帧内反复重扫（最多 13 轮 × 6 段），地板一脏帧率就断崖式掉。
THRESH_RECOVER = 3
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
# 两个环的 P 相加才是「转向总增益」：偏 1px 出 (P_x+P_t) 的转向量，两者同号叠加在同一侧。
# ⑫ 原值 2.4（1.1+1.3）。⑱ 抬 FORWARD 后额度 57 → 纯比例偏 24px 满舵（额度 45 时是 19px，
# 换句话说这次提速顺带把「偏一点就满舵」也松开了一点）。⑬ 曾砍到 0.9，但那是在老代码上凭
# 现象砍的（当时实际跑的是 boot.py，⑬ 从未真上车）；实测「车有点奇怪」= 太软，故退回 ⑫。
# 若退回后又出现直道每秒拐一下，说明增益确实偏高，那时再一档一档往下试，别一次砍到 0.9。
#
# ㉑ 实车数据（pts 打印）定案：e=10px 时 mx 已经是 25（打满），而 P 项只值 1.1*10 = 11，
# 另外 14 全部来自积分。imax=25 恰好等于 MX_MAX → 积分单独就能打满、P 被完全淹没，
# 控制器实际退化成「纯积分」。恒定 10px 偏置（摄像头装歪/线不直）1.75 秒即顶满，
# 之后 mx 恒为满舵，反向要泄 50 → 这就是「偏一点点就猛打、然后左右摆」的引擎。
# ㉑ 修法：imax 降到远小于 MX_MAX，Ti 从 1.38s 拉到 4.4s，让积分只消稳态误差、不参与动态纠偏。㉓ 再压 imax 10→4、i→0.15：平移回正「晃一下」是 windup（P 项被 MX_MAX=18 夹断期间积分照攒、0.9s 顶满 10，到中线 P 归零但残留 10 还在推）。过冲距离由 imax 决定，只降 i 无效（7.0→5.4px，imax=5 才 3.9px），抬 MX_MAX 反而更差。
PID_X = (1.1, 0.15, 0.01, 4)   # p, i, d, imax —— 平移环，Ti=7.3s。代价：积分能补的常值偏置 9px→3.6px，直道可能留几 px 稳态偏差
PID_T = (1.3, 0.10, 0.015, 8)  # 转头环，Ti=13s
FORWARD = 92                   # 直道基础前进量（⑱ 从 80 抬到 92，治「直道太慢」）。
                               # 转向额度 = min(FORWARD-WHEEL_MIN, WHEEL_MAX-FORWARD)，是 FORWARD 的
                               # 山形函数，顶点在 (35+150)/2 = 92.5。所以提速和转向额度这次同向：
                               # 80 时额度 45，92 时额度 57。92 时快轮上限 92+57=149 ≤ 150、
                               # 慢轮下限 92-57=35，两侧都刚好贴边用满，再往上就开始反过来压快轮了。

# --- 丢线保护：照搬源码 line_none / stop_count ---
MIN_VALID = 2                  # 至少几段有效才认为看到线（源码 line_none<5）
STOP_FRAMES = 20               # 连续多少帧无效后停车

# ============================================================
# 一·B、行为调参（跑车只看这一块；现象 → 改哪个数见对话里的对照表）
# 四套机制各有独立总开关，出问题可以单独关掉回退
# ============================================================
USE_TURN_STATE = True          # 直角弯「一次定角」
USE_DEAD_RAMP  = False         # 直道死区 + 输出斜坡。默认关：闭环仿真里 mt 斜坡
                               # 单独造成 7cm 级持续摆动（死区单独只有 2.5mm），拆掉后
                               # τ 0.04~0.14s、车速 70~90 全范围残余摆动都在 6mm 以内。
                               # 想复现「左右摆」或做对照实验再开回 True
USE_LOST_FIX   = True          # 丢线不再无限沿用旧转头
CROSS_FILTER   = True          # 交点（横竖线相交）挑窄块
USE_HEADING_TURN = False       # 转头误差源：True=远段-近段（倾角），False=move_turn（偏差加权）
                               # ⚠️ ⑭ 实测退回，保持 False。倾角写法直道确实不转头，但透视上
                               # 「车头歪」与「车平移」分不开：横移 2cm 与车头歪 10° 的 et 几乎相等
                               # （5.89 vs 5.67）。结果位置被 mx 拉回中线、车头偏角留着 → 斜着走；
                               # 弯道还容易转不停。真要解决得测姿态（轮速里程计），不是改这个开关。
# --- 弯道增益调度（⑰ 起，⑳ 改判据与作用对象）---
# 直道要软、弯道要硬，同一组 P 做不到：⑬ 的 0.9 直道不摆但弯道太肉，⑫ 的 2.4 弯道有劲但直道
# 一左一右。判据 ⑳ 起改用 |move_turn - move_x|（旧版是 6 段极差 max-min）：
#   直道：move_turn 由 6 段递推收敛到 move_x -> 差值≈0（且对每段独立噪声免疫）
#   弯道：move_turn 偏重远段、move_x 是最近段 -> 差值≈远段-近段，缓弯约 22、中等弯约 76
# 旧 max-min 的坑：每段独立噪声 σ 下极差期望≈2.5σ，噪声越大 curv 越大、增益越高，正反馈。
# ⚠️ CURV_MIN 现在只作用在**转头 mt** 上；横移 mx 不缩（mx 相位 0、mt 相位 -180°，
#    缩错那个等于让反相通道继续牵头）。
USE_CURV_GAIN = True           # False = 关掉调度，回到单一增益（对照用）
CURV_REF = 40                  # 差值到这个值（px）认为在弯道，mt 给满
CURV_MIN = 0.0                 # 直道时 mt 的系数（㉒ 0.3→0.0）；mx 不受它影响。
                               # 实车实测：直道上 curv 只有 0.8 / 2.2 / 1.8 / 1.7 / 2.4，
                               # 哪怕整体偏了 45px 也只有 2.2 —— 说明「平移不产生倾角差」，
                               # 这个判据在直道上是干净的。留着 0.3 的底，等于直道上
                               # 仍拿 30% 幅度的转头去修一个纯平移偏差：线一偏→转头→
                               # 车头歪→线在画面里反向偏→反向转头，这就是「一会左一会右」。
                               # 归零后直道只剩 mx 平移（相位 0，不会自激）；curv 一大
                               # （缓弯 22、中等弯 76）mt 立刻按比例恢复，弯道不受影响

# --- 直道蛇形 / 过弯突然斜冲 ---
# 死区与双斜坡：默认随 USE_DEAD_RAMP=False 停用，数值只在与原版做对照时才有意义
DEAD_X    = 8                  # 平移偏差小于它：当成在正中，不纠也不攒积分
DEAD_T    = 12                 # 转头偏差小于它：同上
RAMP_CMD, RAMP_T = 15, 12     # 每帧 mx / mt 最多变化多少。RAMP_T 是持续性摆动的直接来源
MX_MAX    = 18                 # 横移上限（㉑ 25→18）。原 25 时 e=43 就 mx+mt=47 撞额度把慢轮压到 35
FWD_MIN   = 68                 # 弯前最低前进量。这一项和预算强耦合：fwd 一降，
                               # 「慢轮 >= WHEEL_MIN」能分给转向的额度就跟着降（68-35=33）。
                               # 55 时只剩 20，急弯会直接转不动，所以抬到 68
FWD_K     = 0.4                # 远端每偏 1px 减多少前进量（⑲ 从 0.2 抬回来）。
                               # (92-68)/0.4 = 60px 到底，与基线 80/0.2 的 12/0.2 = 60px 完全一致：
                               # 直道拿 92 的速度、弯道减速曲线原样回基线。降它 = 把弯道一起改激进
WHEEL_MIN = 35                 # 正常巡线时任一目标轮速的下限。25（≈17% 占空比）实测仍在电机死区里，
                               # 慢侧根本不转，看着就是「两侧从来没有一起动」；35 对应约 23%
WHEEL_MAX = 150                # 轮速上限，必须等于 STM32 的 APP_WHEEL_CMD_MAX（改一边必须改另一边）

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
LOST_TURN      = 60            # 固定慢转量；转向符号沿用最近一次有效输出（含定角转弯）
LOST_MAX_DEG   = 180           # 累计转过多少度就停车，防「绕完一圈再绕一圈」

# --- 交点：同一段有多个块时挑最窄的（竖线），别挑面积最大的横线 ---
CROSS_RATIO     = 2.5          # 单块框宽超过「本帧中位宽 × 它」就当横线丢掉
CROSS_DROP_WIDE = True         # False = 只挑窄块、不丢段，更保守

# --- 视觉抗干扰 ---
TRACK_JUMP = 45                # 「跟着上一帧走」的位置窗（px）。多块时只考虑离上一帧该段
                               # 位置 ±TRACK_JUMP 内的候选；真线一帧不会横移这么多，
                               # 而地板反光/阴影/杂物产生的位置是随便跳的
SEG_GAP_MAX = 45               # 相邻两段（各 10px 高）之间允许的最大中心跳变（px）。
                               # 同一根线不可能在一行之内横跳 45px；超了就是误选块。
                               # ㉒ 新增：在算偏差之前先剔，别让最下面那一行的脏块直接决定 move_x
SEG_DROP_MAX = 2               # 一帧最多剔几段。剔多了说明视野本身乱了，宁可留着也别把线剔空
CAM_LOCK   = True              # 锁定曝光/增益。跑车途中自动曝光一变，黑线灰度就漂，
                               # 阈值跟着失准、地板反光冒出来——这是「干扰多」最隐蔽的一层

# --- 现象 → 改哪个数（速查；一次只改一个，改完跑一圈再看）---
#  直角还是扭好几下 / 压根没触发定角 → TURN_ENTER_X 调小(55→40)，或 TURN_MAX_VALID 调大(4→5)
#  直角往反方向转                    → TURN_SIGN = -1
#  直角转不够、还压着外侧            → TURN_CMD 加大(80→95)、TURN_MAX_DEG 加大(110→140)
#  直角转过头 / 转完又来一圈          → TURN_MAX_DEG 调小、TURN_COOLDOWN 加大(30→50)
#  弯道突然斜着窜出去                → MX_MAX 调小(25→15)、FWD_K 加大(0.4→0.6)、WIDE_GAIN 保持 1
#  整体太慢                          → 先抬 FORWARD(92→95 收益已很小，顶点在 92.5)。
#                                      还想更快就改 STM32 侧 APP_SPEED_SCALE_PCT(50→65)，别一直抬 FORWARD
#  整体太快                          → 优先改 STM32 的 APP_SPEED_SCALE_PCT(50→40)：只缩绝对速度、
#                                      不动转向额度。降 FORWARD 会连带砍额度（92→57、80→45、70→35）
#  慢侧轮子看着不转（两侧从不同时动）→ WHEEL_MIN 加大(35→45)，代价是转向额度变少
#  小弯转不动、贴外侧走              → FWD_MIN 加大(68→75)：它和转向额度是同一个预算
#  直道一左一右 / 每秒拐一下         → 先看打印里的 rj：非空就是有误选块（㉒ 已自动剔，
#                                      但若每帧都在剔，说明那一段位置有固定干扰，去看看地板）；
#                                      rj=[] 还摆，就确认 USE_CURV_GAIN=True、CURV_MIN=0，
#                                      别先动 P（P 一动弯道也软）
#  打印里 rj 一直非空、move_x 跟着跳   → SEG_GAP_MAX 调小(45→35) 更狠地剔；还是跳就查那片地板
#  直角弯开始漏判（该转不转）          → SEG_GAP_MAX 调大(45→60)：直角处相邻段本来就会大跳，
#                                      剔得太猛会把最近段剔掉、move_x 退到远段、|move_x| 不够 55
#  直道走不直但摆得很慢（几十秒一次）→ 是积分在慢慢攒：imax 调小(25→15)，不要只降 P
#  弯道转不动、贴外侧走              → CURV_REF 调小(40→30) 让增益更早拉满；还不够再抬 FWD_MIN(68→75)
#                                      老是「远段丢线就转不动」说明视野太短：抬俯角/抬装高，别加 P
#  丢线后绕圈不停                    → LOST_MAX_DEG 调小(180→120)
#  丢线一直往反方向找线              → LOST_TURN = -60
#  走完直角不动了                    → LOST_FWD 加大(20→30)、LOST_MAX_DEG 加大
#  交点乱转 / 十字口冲出去           → CROSS_DROP_WIDE=False，再不行 CROSS_FILTER=False
#  地板反光/阴影被当成线、偏差乱跳    → TRACK_JUMP 调小(45→35) 更严；CAM_LOCK 保持 True
#  急弯时线跟不上、老是丢段          → TRACK_JUMP 加大(45→60)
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
DEBUG_PRINT = False     # 每 PRINT_EVERY 帧打印一次状态。跑车时必须 False：print 在这块板上
                        # 不是免费的，每帧构造一次含列表的字符串会直接吃掉帧率。调参时临时打开
DEBUG_WIDTH = False     # True：额外打印每段色块框宽，用来重标 WIDE_LO~HI、看交点宽块
                        # 交点判据已改成「本帧中位宽」相对值，不再依赖 CROSS_W 实测
                        # 要量线宽时才开，量完立刻关（这条每帧要格式化 6 个完整列表，最贵）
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
    """本段只扫一次，返回 (blobs, 本帧实际用的阈值上限)。

    ⚠️ 这里相对原源码改了关键一点：不再于帧内反复重试。
    原写法多目标时会在同一个 ROI 里把上限每次 -5 重扫，从 THRESH_HI 一路试到
    THRESH_MIN，最多 13 轮；主循环 6 段叠加 = 最坏 78 次 find_blobs。
    而且这不是「最坏情况」而是脏地板上的常态——多目标一出现就必然跑满全程。
    于是形成一条恶性链：场地越脏 → 多目标越多 → 重扫越久 → 帧率越低 →
    延迟越大 → 越容易摆。这就是「一放到脏地板就抖」的根因，不是 PID 的事。

    现在：一帧一扫。多目标交给后面「跟上帧位置 ± TRACK_JUMP + 宽度评分」
    去挑（那套本来就比「收紧阈值躲噪声」更准），阈值改由主循环按帧下调。
    """
    blobs = img.find_blobs(
        [(THRESH_LO, thr_hi)],
        roi=roi,
        x_stride=X_STRIDE,
        y_stride=Y_STRIDE,
        pixels_threshold=PIXELS_THRESHOLD,
    )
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


def reject_outlier_segments(line_point):
    """㉒ 剔除「段间跳变不合理」的误选块，返回 (处理后的列表, 被剔的段号)。

    依据：同一根线在相邻 10px 高的行里，中心不可能跳 SEG_GAP_MAX 以上。
    一个真误选块会让前后**两处**跳变同时超限，所以「被两处超限跳变共同指向的
    那一段」就是它。只有单侧超限、且位于首/末段时，才认定是端点自己坏了
    （端点本来就只有一个邻段，没法用两侧投票）。

    为什么必须在算偏差之前做：move_x 取的是「最近的有效段」，也就是画面最下面
    那一行。那一行只要有一个脏块，move_x 就直接等于它，P 项立刻满舵。
    实车 pts=[-3,20,22,22,10,-135] 打出 mx=-25.0，而线的主流在 +22 —— 车往反方向
    猛打，下一帧线就翻到 -21，这就是「一会左一会右」。
    逐次只剔最差的一段、剔完重新统计，避免一个脏块把邻段也带下水。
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
            if g > SEG_GAP_MAX:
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

    # --- 锁定曝光 / 增益 ---
    # 自动曝光在跑车途中会因为车体阴影、反光、灯光变化而不断调整，
    # 黑线灰度跟着漂，THRESH_HI 就失准了（地板反光突然被算成线）。
    # 先让自动曝光跑几帧收敛到当前光照，再锁死。不同固件方法名可能不同，
    # 不支持就直接跳过；想恢复自动把 CAM_LOCK 改成 False。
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
    last_pick_xy = [None] * SEG_N  # 每段上一帧选中的 (中心x, 框宽)，用于「跟着走」抗干扰
    line_candidates = [[] for _ in range(SEG_N)]  # 预留：交叉点选分支时用
    seg_thr = [THRESH_HI] * SEG_N
    stop_count = 0
    last_mt = 0                # 上一次算出的转头量（USE_LOST_FIX 关掉时才用）
    ever_acquired = False      # 上电后是否可靠见过线；从未获线时不许盲找
    frame = 0
    fps_t0 = time.ticks_ms()

    # --- 行为状态（每帧更新，打印里也能看到）---
    turn_state = 0             # 0=正常巡线，1=直角定角转弯中
    turn_dir = 1               # 转弯方向 +1 / -1
    turn_deg = 0.0             # 本次定角已累计转过多少度
    lost_deg = 0.0             # 本次丢线已累计转过多少度
    ok_count = 0               # 连续「摆正」帧数
    cool = 0                   # 收手后的冷却帧数
    last_mx, last_out_t = 0.0, 0.0   # 上一帧 mx / mt 输出，各自做斜坡用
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
                # 阈值走「帧间收敛」：入参是本段上一帧收到了哪儿，而不是每帧从 THRESH_HI 重来。
                # 以前 seg_thr[n] 只写不读（这里传的是常量），等于每帧都把收敛代价重付一遍。
                blobs, used_thr = find_blobs_in_segment(img, roi, seg_thr[n])
                if len(blobs) > 1:
                    # 有干扰：下帧收紧。到底（THRESH_MIN）还多目标就停在原地，
                    # 不能再写 "and used_thr > THRESH_MIN"，否则阈值到 15 时会走 else
                    # 弹回 18、18>15 又收回 15，形成 15<->18 两帧周期的死循环，
                    # 阈值每帧跳一次 → blob 中心每帧跳一次 → 车一左一右。
                    seg_thr[n] = max(THRESH_MIN, used_thr - THRESH_STEP)
                else:
                    seg_thr[n] = min(THRESH_HI, used_thr + THRESH_RECOVER)  # 干净/丢段：慢慢放开
                    # 回弹这半边不能省：只收紧不放开，阈值会一路降到 THRESH_MIN 锁死，
                    # 等车开到暗处或远处线变浅时就再也找不回来了
                # 官方 wiki：blob[0:4]=[x,y,w,h]，blob[4]=pixels，blob[5]=cx
                # 存成 (中心x, 框宽, 面积, 框)，后面挑块只看这些
                all_blobs.append([(b[5], b[2], b[4], b[0:4]) for b in blobs])

            frame_w = sorted(c[1] for seg in all_blobs for c in seg)
            median_w = frame_w[len(frame_w) // 2] if frame_w else 0

            for n in range(SEG_N):
                items = all_blobs[n]
                line_candidates[n] = items
                # 同段多块时怎么挑？旧的「挑最窄」在噪声多的场地很危险：
                # 地板反光、阴影边缘、纸屑都能产生比真线更窄的块，于是每帧挑到不同的东西，
                # 偏差乱跳——这就是「干扰多」的主要来源。
                # 现在改成「跟着上一帧走」：位置差 + 2×宽度差 最小的那个才算同一条线。
                # 宽度项是关键——噪声块通常又窄又随机，纯挑最窄永远选它。
                if CROSS_FILTER and len(items) > 1:
                    prev = last_pick_xy[n]
                    if prev is None:
                        pick = min(items, key=lambda c: c[1])   # 该段第一帧，只能挑最窄
                    else:
                        near = [c for c in items
                                if abs(c[0] - prev[0]) <= TRACK_JUMP]
                        pool = near if near else items
                        pick = min(pool, key=lambda c:
                                   abs(c[0] - prev[0]) + 2.0 * abs(c[1] - prev[1]))
                else:
                    pick = max(items, key=lambda c: c[2]) if items else None
                # 相对中位数特别宽，或横向几乎铺满整个窗口 → 不参与算偏差。
                # 后者兜住「全帧都是相似宽横线」时中位数判据失效的情况。
                if CROSS_FILTER and CROSS_DROP_WIDE and pick is not None:
                    rect = pick[3]
                    relative_wide = (median_w > 0
                                     and pick[1] > CROSS_RATIO * median_w)
                    spans_window = (rect[0] <= WIN_X + 2
                                    and rect[0] + rect[2] >= WIN_X + WIN_W - 2)
                    if relative_wide or spans_window:
                        pick = None
                if pick is None:
                    line_area[n] = None
                    line_point[n] = NO_LINE
                    # 不清 last_pick_xy：这段只是本帧没线（横线/反光被丢），
                    # 保留旧位置能让线回来时第一帧就锁定，而不是重新乱挑
                else:
                    last_pick_xy[n] = (pick[0], pick[1])    # 供下一帧「跟着走」
                    line_area[n] = pick[3]
                    line_point[n] = pick[0] - MIDPOINT      # 离中线偏了多少
                    if WIDE_LO < pick[1] < WIDE_HI:         # 大弯 / 直角时的宽线
                        line_point[n] *= WIDE_GAIN
                    if DEBUG_DISPLAY:
                        img.draw_rectangle(pick[3])

            # ---------- 算偏差 ----------
            # ㉒ 先剔误选块再算偏差：move_x 取「最近的有效段」= 画面最下面那一行，
            #    那一行一个脏块就能让 move_x 变成 -135，P 立刻满舵往反方向打。
            #    这里必须用过滤后的 ctrl_point 做控制，line_point 原样留着给调试打印看。
            ctrl_point, rejected = reject_outlier_segments(line_point)
            move_x, move_turn, line_none = calc_error(ctrl_point)
            valid = SEG_N - line_none
            if valid >= MIN_VALID:
                ever_acquired = True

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
                if ctrl_point[n] > NO_LINE:
                    far_err = ctrl_point[n]
                    break

            # ① 认直角：近段大幅偏 + 远段丢得差不多
            if (USE_TURN_STATE and turn_state == 0 and cool == 0
                    and valid >= MIN_VALID and abs(move_x) > TURN_ENTER_X
                    and valid <= TURN_MAX_VALID):
                turn_state, turn_dir, turn_deg, ok_count = 1, TURN_SIGN * (1 if move_x > 0 else -1), 0.0, 0
                pid_x.reset_I(); pid_turn.reset_I()
                last_out_t, lost_deg, stop_count = 0.0, 0.0, 0  # 清丢线累计与斜坡状态

            if turn_state == 1:
                # ② 一次定角：固定转头量，不现算 PID；退出靠看线，不靠掐秒表
                cmd_t = turn_dir * TURN_CMD
                turn_deg += DPS_AT_100 * abs(cmd_t) / 100.0 * dt_s
                ok_count = ok_count + 1 if (valid >= TURN_OK_VALID and abs(move_x) < TURN_OK_X) else 0
                turn_ok = ok_count >= TURN_OK_FRAMES
                if turn_ok or turn_deg >= TURN_MAX_DEG:
                    turn_state, cool = 0, TURN_COOLDOWN
                    pid_x.reset_I(); pid_turn.reset_I()
                    last_mx, last_out_t = 0.0, 0.0
                    if turn_ok:
                        lost_deg, stop_count = 0.0, 0       # 成功出弯才重新计
                        mx, mt, fwd_cmd = 0.0, 0.0, FWD_MIN
                        uart.write(FRAME_FMT.format(0, FWD_MIN, 0))
                    else:
                        # 达到角度上限仍没摆正：锁在停车态，直到重新看到线。
                        # 不把直角预算清零后再白送一次 180° 丢线搜索。
                        lost_deg = LOST_MAX_DEG
                        stop_count = STOP_FRAMES * 3 + 1
                        last_mt = 0
                        mx = mt = fwd_cmd = 0.0
                        uart.write(FRAME_FMT.format(0, 0, 0))
                else:
                    uart.write(FRAME_FMT.format(0, TURN_FWD, int(cmd_t)))
                    mx, mt, fwd_cmd, last_mt = 0.0, float(cmd_t), TURN_FWD, float(cmd_t)  # 出弯丢线沿用本次转向
            elif valid >= MIN_VALID:
                # ③ 正常巡线：PID → 限幅 → 弯前降速 → 轮速预算（死区/斜坡默认关闭）
                stop_count = 0
                lost_deg = 0.0
                ex = 0 if (USE_DEAD_RAMP and abs(move_x) < DEAD_X) else move_x
                # 转头误差 et，由 USE_HEADING_TURN 选两种写法：
                #   False（当前默认）= move_turn，偏差递推加权。偏了就转头，标准负反馈，收敛。
                #     代价：直道上线整体平移也会转头 → 转头改变车身角 → 线反向偏 → 来回修，
                #     这是直道摆的来源，只能压增益限幅度。
                #   True（⑭ 试过，已退回）= far_err - move_x，线在画面里的倾角。
                #     直道理论上恒为 0、不转头，但透视上车横移 2cm 与车头歪 10° 的 et 几乎相等，
                #     分不开 → 位置被拉回、车头偏角留着，斜着走；弯道还容易转不停。
                # 符号约定（True 时）：远段比近段偏右 = 前方该往右走 = et > 0 = mt > 0。
                # 下面一行是唯一取值点，两种写法都从这里出。
                et = (far_err - move_x) if USE_HEADING_TURN else move_turn
                if USE_DEAD_RAMP and abs(et) < DEAD_T:
                    et = 0
                mx = pid_x.get_pid(ex, 1)
                mt = max(-CMD_MAX, min(CMD_MAX, pid_turn.get_pid(et, 1)))  # 限幅无条件
                # 死区 + 双斜坡整套默认关闭（USE_DEAD_RAMP=False）。
                # 闭环仿真：mt 斜坡单独就能造成 7cm 级持续摆动，而它换来的只是
                # 「一帧不快转」，在预算把 mt 压到 45（30% 占空比）后已经不需要。
                # 关掉后误差到轮子是纯线性通路，和原版结构一致；可随时开回对照。
                if USE_DEAD_RAMP:
                    if ex == 0:
                        pid_x.reset_I()
                    if et == 0:
                        pid_turn.reset_I()
                    mt = max(last_out_t - RAMP_T, min(last_out_t + RAMP_T, mt))
                    mx = max(last_mx - RAMP_CMD, min(last_mx + RAMP_CMD, mx))
                # ⑰/⑳ 弯道增益调度：直道按 CURV_MIN 缩、弯道放大到 1.0，中间线性过渡。
                # valid < 3 时不启用——远段丢失多是急弯，那时差值会被低估，必须保持全增益。
                # ⑳ 判据 max-min → |move_turn - move_x|：move_turn 是 6 段递推加权（自带平滑），
                #   直道上与 move_x 相等 → 差值≈0 且对每段独立噪声免疫；弯道上偏重远段 → 差值大。
                #   旧 max-min 在每段噪声 σ 下期望≈2.5σ，「地板越花→curv 越大→mc 越高→越抖」
                #   是正反馈；实测 σ=4px 时直道 mc 被顶到 0.52~0.70，调度等于白做。
                # ⑳ 只缩 mt 不缩 mx：mx 直接给横移（相位 0），mt 要经「车头角→位移」两层积分
                #   （相位 -180°），反相的两个通道驱动同一个误差就会振荡。仿真 fps10/d3：19.4→9.1px。
                if USE_CURV_GAIN and valid >= 3:
                    curv = abs(move_turn - move_x)
                    mc = CURV_MIN + (1.0 - CURV_MIN) * min(1.0, curv / CURV_REF)
                    mt *= mc
                # 以下三项独立于开关，始终生效
                mx = max(-MX_MAX, min(MX_MAX, mx))
                fwd_cmd = max(FWD_MIN, FORWARD - FWD_K * abs(far_err))
                # 麦轮逆解：四轮 = fwd ± mx ± mt。
                # 两条硬约束：慢轮 >= WHEEL_MIN（否则那一列目标速只剩个位数，PI 拖不动 = 一边停），
                #             快轮 <= WHEEL_MAX（否则撞 STM32 限幅，转向余量被吃掉）。
                # 所以转向量最多只能拿 min(fwd - WHEEL_MIN, WHEEL_MAX - fwd)。
                # 这里刻意**不抬 fwd 去保转向**：老做法会在弯道里自己加速，
                # 正是「整体太快、一边猛转一边停」的来源。宁可弯道少转一点，靠减速把弯走完。
                # 独立于 USE_DEAD_RAMP：即使关掉死区和斜坡，也不能让某一列被扣停。
                # 超预算就等比缩放。不用「mt 优先、mx 归零」的截断：那会让 mx 在偏差大时
                # 被硬清零，而 PID_X 的积分仍在累积，偏差一回落就整股爆出 → 车左右横冲。
                steer_mag = abs(mx) + abs(mt)
                budget = min(max(0.0, fwd_cmd - WHEEL_MIN),
                             max(0.0, WHEEL_MAX - fwd_cmd))
                if steer_mag > budget > 0.0:
                    k = budget / steer_mag
                    mx *= k
                    mt *= k
                # last_mt 取预算后的最终值，保证丢线方向 = 实际发帧方向
                last_mx, last_out_t, last_mt = mx, mt, mt
                uart.write(FRAME_FMT.format(
                    max(-CMD_MAX, min(CMD_MAX, int(mx))),
                    max(-CMD_MAX, min(CMD_MAX, int(fwd_cmd))),
                    max(-CMD_MAX, min(CMD_MAX, int(mt)))))
            elif USE_LOST_FIX:
                # ④ 丢线：只有曾获线且最近转向非零，才允许固定慢转找线。
                #    从未获线或方向不可信时保持停车，不再默认右转。
                stop_count += 1
                can_search = ever_acquired and last_mt != 0
                if can_search:
                    lost_deg += DPS_AT_100 * abs(LOST_TURN) / 100.0 * dt_s
                cmd_t = (1 if last_mt > 0 else -1) * LOST_TURN
                if (not can_search or lost_deg >= LOST_MAX_DEG
                        or stop_count > STOP_FRAMES * 3):
                    uart.write(FRAME_FMT.format(0, 0, 0))
                    pid_x.reset_I()
                    pid_turn.reset_I()
                else:
                    uart.write(FRAME_FMT.format(0, LOST_FWD, int(cmd_t)))
                    mt, fwd_cmd = float(cmd_t), LOST_FWD
            else:
                # ⑤ 老丢线分支（USE_LOST_FIX=False 时回退用）
                stop_count += 1
                if (stop_count <= STOP_FRAMES and ever_acquired
                        and last_mt != 0):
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
                # rj=本帧被剔掉的误选段号（[] = 干净），一直非空说明那段位置在漏干扰
                print(("pts={} rj={} mx={:.1f} mt={:.1f} fwd={:.0f} valid={} "
                       "st={} deg={:.0f}/{:.0f} lost={}").format(
                    line_point, rejected, mx, mt, fwd_cmd, valid,
                    turn_state, turn_deg, lost_deg, stop_count))
            if DEBUG_WIDTH and frame % PRINT_EVERY == 0:
                # 量线宽用：all = 每段所有候选色块的框宽 b[2]（像素）
                #           picked = 按交点规则最终选中那块的框宽，-1 = 这段没线
                # 用法：车不动，依次对着 直黑线 / 最斜的弯线 / 十字横线 各停两秒，
                #       抄 max/min 重标 WIDE_LO~HI 并核对 CROSS_RATIO 相对判据。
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
