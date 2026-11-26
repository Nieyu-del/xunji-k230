# -*- coding: utf-8 -*-
"""
K230 巡线 · 【实验版：放开零反转】
====================================================================
⚠️ 这不是主线版本。主线是 main_corner.py（桌面 main.py）。
   本文件只用来验证一件事：**允许内侧轮倒转，能不能把转弯半径压下来。**

结论（自检数据，1681 组全网格 0 死区 0 超限）：
  直道/缓弯   完全不变（115 / 102.4）
  中弯        R 3.02b → 2.59b，通过时间不变
  急弯        R 2.03b → 0.90b（-56%），通过时间 -12.4%
  极弯        R 1.79b → 2.06b（+15%，退步）

相对主线一共改了六处，缺一处就不成立：
  1. WHEEL_MIN  25 → -150      放开慢轮下限
  2. FWD_MIN    87 → 40        否则 B 区（反转区）够不到
  3. MX_MAX     22 → 30        撑开中间轮，见下
  4. DRIFT_K    0.46/0.28 → 1.50/0.90   放开后横移是队友不是敌人
  5. fwd 改二次曲线 + 可行域校正         只降急弯，且必须让 s 落在安全区
  6. shape_out 加死区校验（A 区/B 区/退回）

为什么改这么多：四轮的幅值只有 s=|mx|+|mt| 和 d=||mx|-|mt|| 两种偏移。
零反转时 s<=fwd-25 一石二鸟，顺带保证了 d<=fwd-25；放开之后这层保护没了，
必须单独保证「中间轮 fwd-d 不落死区」，于是 fwd 的可行域被夹成
        d+25 <= fwd <= s-25      （B 区，最慢轮明确反转）
这个区间非空的条件是 min(|mx|,|mt|) >= 25 —— 这就是 MX_MAX 和 DRIFT_K 必须一起
放大的原因。**放开反转之后，横移给得越大反而越安全**，和零反转下的直觉相反。

已知风险（实车前必须知道）：
  · 急弯 fwd=43.8，占空比 31%，前进速度只有主线的一半。半径小、时间快，
    但那是「慢慢拐小弯」，不是「高速漂移」。
  · 内侧轮 -35，会穿过死区做正反转切换。STM32 速度环有 PI，过零那几十毫秒
    输出与实际不符，可能有一下顿挫。这个只能实车看。
  · spin 45~48 之间有个断层：漂移开关（DRIFT_HEADING_MIN=8）在此翻转，
    mx 从 -30 跳到 +18，R 从 1.13b 跳到 2.19b。不是本文件引入的，
    是原帖「航向门限」的固有跳变，但放开反转后它作用在 fwd 上，更明显。
  · 极弯（spin>75，线快出画）退步 15%。

====================================================================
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
  translation 超出 40..160 → 停车            →  【已删除，理由见 MAX_TRANS 处】
  没有线 → McNamm_Set(0,0,0)                →  没有底行 / 行数不够 → 停车

【与上一版 main.py 的根本区别】
上一版把 translation 和 spin 做成「同一个误差的两种加权」，再送进双位置 PID；
原帖是「底行偏差 = 位置」「全行平均偏差 = 航向」，两个量直接乘系数叠加。
这就是为什么原帖只有 62 行、没有积分、没有死区曲线，却不会振荡 ——
位置环根本不存在，稳态误差由 STM32 的速度环闭合。

【本文件只保留四处本地化，其余全部照抄】
1. 【实验版】放开反转：shape_out() 允许轮子倒转（WHEEL_MIN=-150）。
   这是硬约束，不是可选项：慢轮 ≥ WHEEL_MIN，快轮 ≤ WHEEL_MAX，超了等比缩放。
2. fwd 的可调范围被压到 87~115。原帖 straight 从 300 一路降到 ~216（-28%），
   但零反转下 fwd 降 = 转向额度 cap 一起降（cap 顶点在 fwd=87.5），
   照抄会自我削弱：越飘 fwd 越低 → cap 越小 → mt 被截得越小 → 反而转不动。
   反过来，直道上 mt≈0 时 cap 用不到，所以直道可以把 fwd 抬到 115 换速度，
   等 mt 真的大起来再自动落回 87 —— 见 MT_PEAK / K_FWD_MT。
3. 逐行扫描的窗口和步长。原帖 Col=160、爬 54 行；我们是 320 宽、60 行窗口，
   为了帧率只爬 LINE_ROWS 行、每行只在上一行中点 ±LINE_HALF 内扫。
   get_pixel 是 Python 层调用，全宽逐像素会把帧率打到个位数（见 LINE_STEP 注释）。
4. DRIFT_HEADING_MIN（默认 0 = 按原帖）。原帖的飘移在「直道平行偏出」时会误反打，
   这个参数是给实车留的出口，不开就等于没加。

【本文件在 main_origin.py 之上加了三件事】

1. 直角状态机（两段式，见下）
2. 横线复核：fill 达标后再全宽验一次连续黑段，急弯不再被误截断
3. 失线续跑：valid<MIN_ROWS 时按最后方向降速走一小段，不当场停死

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
               线不够用（valid<CORNER_EXIT_MIN_ROWS 或还在撞横线）才用 CORNER_SOFT_MT 保底慢转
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

【摄像头前置 d ≈ 15cm：它影响的不是直角，是所有弯】

摄像头在车头前 d 厘米，画面底行 ≈ 车头前 15cm。于是每一个横向量的物理
含义都整体前移了，逐个说清楚：

  trans（底行偏差）= 车头前 ~15cm 处的偏差，不是车心的偏差。
    直道平行偏出：线上各点偏差相同，所以 trans 与车心偏差相等，无影响。
    弯道：车头前方的点已经偏进弯内。拿它直接驱动 mx，车就去追那个点
          → 提前打方向、走内圈、出弯被甩到外侧（内切）。LEAD_COMP 是折算开关。
    【MAX_TRANS 已删除】原帖那条判的是「舵机 PWM 打到底」，换成像素偏差后
          语义就不成立了（误差大 ≠ 控制量饱和）。实测：底行偏到 160px 线中点
          才贴到画面边缘，而它在 61px 就停车。更要命的是停车 → 画面冻结 →
          永远起不来。详见常量区 MAX_TRANS 处。

  spin（全行平均）= 车头前 15~35cm 的平均偏差，比车心航向更"远"。
    弯道里 spin > trans，mt = K_SPIN·spin 因此偏大 → 容易转过头。这是原帖
          拿远景做前瞻的本意，不改。
    spin − trans 的物理含义是「这 20cm 深度上的偏差变化量」，不是严格角度；
          DRIFT 的 heading 门限用的就是它，别当角度用。

  hit_cross 的触发时刻 = 折角刚进画面底行，此时车头离折角还有 15cm。
    直角转弯的起点比理想位置早 15cm → 弧线天然切内角。对策就是不追求开环
          吃满 90°（CORNER_OPEN_MS 只转 55~65°），剩下交给闭环。
    车越快、摄像头越靠前，CORNER_OPEN_MS 越要往下调，否则同样的毫秒数会
          转过更大的角度。

  转弯时摄像头的实际速度 = v 与 ω·d 的矢量和。
    v=40cm/s、ω=100°/s、d=15cm 时合速度 ≈48cm/s、方向偏 33°。这就是
    「动作幅度一大就丢线」的几何来源，也是 LOST_KEEP_MS 存在的原因。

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
G. **判断要不要开 LEAD_COMP**（默认 0 = 原帖语义）：
   直道上车居中正常，一进弯就明显贴内线、出弯被甩到外侧 —— 那是内切，改 1.5 再试。
   它的作用是把 mx 的控制点从「车头前 15cm」拉回「车心」，代价是
   同样的 trans 会给出更小的 mx（弯道里 trans_c 可能反号，方向是对的）。
H. 急弯里的额外成本：横线复核只在 fill 达标时才跑，直道/缓弯零成本；
   急弯每帧多扫 10~20 行，get_pixel 约 2.5×。若 [INFO] 打出的 fps 掉到
   15 以下，先 WIDE_STRIDE 2→4，再 LINE_STEP 2→3。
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
WIN_Y = 180                     # 只看下方 60 行（合原帖「只遍历 60 行」）
WIN_H = 60                      # 窗口横向是全宽 0..320，逐行扫描靠 start±LINE_HALF，
                                # 所以没有 WIN_X 这个参数（旧版留过一个，从没用上，已删）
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
CROSS_FILL = 0.85               # 本行「搜索窗口内黑像素占比」达到它 → 疑似横线。
                                # ⚠️ 它只能「报警」，不能单独定罪：80px 窗口太窄，
                                # 线宽 20px 只要斜到 73° 就填满 85%（实测 β=73 → 0.863），
                                # 而急弯远段本来就是 70~80°。单用它的后果：rows 被截断到
                                # 只剩下半段 → spin 塌到 10~20 → mt 只有满舵的 1/4，
                                # 车「转一半不转了」，然后顶着 fwd=90 直冲（因为
                                # hit_cross 绕过了 MIN_ROWS 的停车判据）。
                                # 实测 mt 损失：弯道横跨 122px 时 −53%，157px 时 −65%，
                                # 190px 时 −75%。所以后面还有一道 CROSS_WIDE 复核。
CROSS_WIDE = 130                # 疑似横线的复核：全宽扫这一行，最长连续黑段 ≥ 它才算
                                # 真横线。20px 线宽下：
                                #   β=73° → 68px（弯道远段，不算）
                                #   β=80° → 115px（还不算）
                                #   β=84° → 190px（算）
                                # 真 L 形横带是从交界一直铺到画面边缘，通常 150~250px。
                                # 代价：横段短于 130px 的直角会漏判（实测 arm=100 漏、
                                # arm=130 正常）。胶带折出来的横段一般够长。
                                # ⚠️ 只在 fill 达标时才复核，正常帧零成本；急弯里每帧
                                # 多扫 10~20 行，get_pixel 约 2.5×，必须重测 fps。
WIDE_STRIDE = 2                 # 复核扫描步长。2 → 160 次 get_pixel/行。
                                # 调到 4 可减半，跨度估计误差 ±4px，对 130 的门槛够用。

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

# --- 控制点折算（抵消摄像头前置带来的弯道内切）---
LEAD_COMP = 0.0                 # trans 折算回车心：trans_c = trans - LEAD_COMP*(spin-trans)
                                # 为什么需要：摄像头装在车头前十几厘米，画面底行 ≈ 车头
                                # 前 15cm，所以 trans 量的是「车头前方的点」，不是车心。
                                # 直道平行偏出时各点偏差相同 → 无影响；
                                # 弯道里车头前方的点已经偏进弯内，追它就会切内道
                                # （提前打方向、走内圈、出弯被甩到外侧）。
                                # 量级：LEAD_COMP = L0/L1，
                                #   L0 = 底行到车心的距离（≈ 摄像头前置 15cm + 底边 5cm ≈ 20cm）
                                #   L1 = spin 比 trans 多出来的深度（≈ 窗口中心 ≈ 11cm）
                                #   → 估 1.5~2.0
                                # 0 = 保持原帖语义（不改现有行为）。
                                # 怎么判断要不要开：直道上居中正常，一进弯就明显贴内线/
                                # 提前打方向、出弯又被甩到外侧 —— 那就是内切，调到 1.5 再试。
                                # ⚠️ 只作用于 mx，不作用于 mt。

# --- 飘移（原帖「四、飘移」）---
DRIFT_ON = True                 # 关掉就退回原帖第一版（贴内线走，不甩尾）
DRIFT_ENTER = 20.0              # |mt| 超过它才开始飘。原帖是 |spin指令|>20，
                                # 折算 ≈7.7px×K_SPIN=6.2；这里放大到 20，
                                # 因为零反转下 mt=20 才是「明显在转弯」，再小飘了会摆
DRIFT_K_TRANS = 1.50            # 【实验版】0.46 -> 1.50（原帖原值，不折算）
DRIFT_K_SPIN = 0.90             # 【实验版】0.28 -> 0.90（原帖原值，不折算）
                                # 为什么实验版反而要用原帖的大系数：
                                # 中间两个轮子 = fwd ± ||mx|-|mt||，要让它们躲开死区，
                                # 需要 |mx| 和 |mt| 接近。急弯 mt=48.8 时 mx 至少要 28.8。
                                # 折算后的小系数只给到 21.9 → d=26.9 落进死区 →
                                # shape_out 只能退回 A 区，mt 被砍到 13.8（比主版还差）。
                                # 这不是「用错系数」，是放开反转后对横移的**需求变了**：
                                # 零反转时 mx 是敌人（抢额度），放开后 mx 是队友（撑死区）。
                                # 反打量 = -(0.46|mx| + 0.28|mt|)
                                # mt=45、mx=14 → 反打 19，方向与 mt 相反 = 往弯外甩

# --- 前进量（原帖 straight = 300 - 1.4|spin| - 0.7|translation|）---
FORWARD = 115                   # 直道基础前进量。2026-11-25 从 92 提到 115。
                                # 理由：直道 mt≈0，cap(92)=58 那份转弯额度一点用不到，
                                # 白闲着。抬高 FORWARD 后，mt 小的时候直道跑 115，
                                # mt 变大时 fwd 自动落回 87，cap 仍是 62 一点没少。
                                # 占空比（scale=80）54.2% → 65.2%，直道 +20%。
                                # 代价：进弯落差从 2.4 个点变成 13.2 个点，会有减速感。
FWD_MIN = 60                    # 【混合版】50 -> 60。理由是一次全网格扫描：
                                #   大跳(|Δfwd|>20)总幅度：50 -> 9396，55 -> 8586，60 -> 7776
                                #   mt 保留：67.5% / 67.2% / 66.5%
                                #   均 R：3.48 / 3.54 / 3.59
                                # 60 是拐点：幅度再降 17%，mt 只掉 1%，R 只涨 3%。
                                # 再往上到 65 就直接禁用反转了（B 区永远空，见下），
                                # mt 保留断崖到 59.2%、均 R 涨到 3.86 —— 等于退回零反转。
                                #
                                # ⚠️ B 区可行要求 d+WD <= min(s-WD, 150-s)，而右端的
                                # 最大值是 (150-WD)/2 = 64。所以 **FWD_MIN > 64 时 B 区
                                # 恒空**，反转彻底失效。64 是硬上限，不是可调范围。
                                #
                                # 历史（50 之前的演进）：45 -> 40 -> 30 -> 50。
                                # 30 那版实车症状：弯里"站着转"——fwd=30 时四轮
                                # (32,28,92,-32)，两个轮子只有 21% 速度、一个反转，
                                # 车几乎不前进；线不往画面里推进 → spin 降不下来 →
                                # fwd 一直低 → 卡在弯里。等 spin 抖回 36 又弹回 85 猛冲。
                                #
                                # 为什么 30 会那么低：B 区（内侧轮反转）取下界，
                                # b_lo=max(FWD_MIN,d+WD)，d 小时就压到 FWD_MIN。
                                # 而 fwd=30 的可行域和 fwd=85 之间隔着一整条死区带，
                                # 物理上不能连续（见 control 第 4 步注释）。
                                # 抬到 50 后跳变幅度 68 -> 36，弯道车速 20% -> 31%。
                                #
                                # 代价：R = fwd/mt 同步变大（spin=60 时 0.83b -> 1.04b）。
                                # 仍远小于零反转版的 1.72b，弯道能力有富余。
                                # 直道不受影响（二次曲线在 mt 小时给 FORWARD=115）。
                                #
                                # 零反转下 fwd 有最优值 87.5（cap 顶点），放开反转后
                                # 符号翻转：cap = min(fwd+150, 150-fwd) = 150-fwd，
                                # fwd 越低 cap 越大、R 越小。所以"降速"从负和变正和 ——
                                # 但正和也要有下限，低于"车还能往前走"就没意义了。
MT_PEAK = K_SPIN * 61.0         # 48.8 = **正常弯道**里 mt 能达到的量级。spin 是 30 行
                                # 等权平均，正常巡线时最多推到 61 左右（线整体偏出画面
                                # 时能到 160，但那种情况本来就该减速，fwd 早就在下限了）。
                                # 它只用来标定 K_FWD_MT 的斜率：让「mt 到 48.8」正好对应
                                # 「fwd 降到 FWD_MIN」。**不是 mt 的硬上限**，超过 48.8
                                # 也照常工作，只是 fwd 停在下限不再往下掉。
                                # 旧版分母写死 60 是个漏洞：正常弯道 mt 到不了 60，fwd 就
                                # 永远落不回 FWD_MIN（实测 mt=48.8 时 fwd 还有 87.9），
                                # 等于这条减速根本没启用。
K_FWD_MT = (FORWARD - FWD_MIN) / MT_PEAK   # = 1.434。只在二次曲线里当斜率用，见 control()。
                                # 二次而非线性：线性会让缓弯也掉 9%（原帖 straight 的
                                # 线性是舵机车需求，我们放开反转后缓弯完全不需要降速）。
                                # 二次曲线把降速集中在急弯：
                                #   mt=20 -> fwd 103.2（原 103.5，几乎不变）
                                #   mt=32 -> fwd  84.9（原  96.6）
                                #   mt=48.8 -> fwd  45.0（原 87.0）

# --- 【实验版】放开零反转 ---
WHEEL_MIN = -150                # 【实验版】慢轮下限 25 -> -150，等于放开反转。
                                # ⚠️ 这不是「删掉约束」，而是把下限搬到负半轴。
                                # 快轮 150 那条必须留 —— 删掉它四轮一起饱和 = 失控。
                                # 真正的约束变成了「带孔区间」：
                                #   最慢轮 = fwd - s，s = |mx|+|mt|
                                #   s ∈ [0, fwd-25]  最慢轮正转，正常
                                #   s ∈ (fwd-25, fwd+25)  最慢轮落进死区，指令无效
                                #   s ∈ [fwd+25, 150-fwd] 最慢轮明确反转，可用
                                # 中间那段是新的禁区，比原来的单一上限麻烦得多。
WHEEL_MAX = 150                 # 必须等于 STM32 的 APP_WHEEL_CMD_MAX（快轮上限，保留）
WHEEL_DEAD = 22                 # 死区半径：【实验版】25 -> 22。
                                # 实测 ccr% = 10 + 0.48×|cmd|（scale=80）：
                                #   cmd=25 -> 22.0%  稳转
                                #   cmd=22 -> 20.6%  临界
                                #   cmd=20 -> 19.6%  在死区里
                                # 取 22 = 临界偏安全。⚠️ 代价：约 44% 的帧有轮子落在
                                # (20,22) 这段边缘；试车若出现「某个角持续歪」就改回 25。
                                # 放开反转后必须用它校验「有没有轮子停在孔里」
MX_MAX = 30                     # 【实验版】横移上限 22 -> 30。
                                # 理由：要进反转区需要 s >= fwd+25 = 70，
                                # 而 mt 上限 48.8，所以 mx 至少 21.2。
                                # 但四轮里的次慢轮是 fwd-|mt|+|mx|（符号组合），
                                # 取 22 时它 = 45-48.8+22 = 18.2，掉进死区。
                                # 要让它 >= 25 需要 mx >= 28.8，所以取 30。
CMD_MAX = 150                   # 协议量程，必须等于 STM32 的 APP_CMD_MAX。
                                # 2026-11-25 从 100 提到 150：FORWARD=115 超过 100，
                                # 会被 STM32 的 clamp_cmd() 静默夹回 100（实测直道
                                # 占空比只有 58.0% 而不是 65.2%，提速白做一大半）。

# --- 【混合版】零反转的容量上限 ---
S_ZERO = (WHEEL_MAX - WHEEL_DEAD) * 0.5     # 64
                                # 全正转要求：慢轮 fwd-s >= WD 且 快轮 fwd+s <= 150
                                # 两式相加得 2s <= 150-WD = 128，即 s <= 64。
                                # 这正好是「fwd = 150-s」与「fwd = s+WD」的交点：
                                #   s=64 -> fwd=86，慢轮 22（边界），快轮 150（满载）。
                                # s 超过 64 就别无选择，只能让内侧轮反转。
                                # 两边必须同时改，只改一边等于没改。
                                # 实际用量：mx<=MX_MAX(22)、fwd∈[87,115]、mt<=128，
                                # 150 只是外框；真正的约束仍是下面的 WHEEL_MIN/MAX。

# --- 停车判据（原帖：translation 超出 40..160 就 McNamm_Set(0,0,0)）---
MIN_ROWS = 4                    # 正常爬线时至少要爬到几行，低于它算「线丢了」。
                                # 30 行的 13%。原帖没有这个门限（它底行一定有值），
                                # 我们加它是为了挡住「只爬到 1~2 行、全是大噪声却照样满舵」。
                                # 注意：因撞横线而停（hit_cross）不走这条，见主循环。
# 【已删除】MAX_TRANS = 60
# 原帖 `moving[2]>=160 or <=40 → 停车` 判的是**舵机 PWM 打到底**（40~160 是舵机
# 行程，中心 100），语义是「没有纠偏余量了，再走只会更偏」。搬过来时被换成了
# 「|translation| > 60px」，这两个不是一回事：
#   · 实测 trans=140 时 mt 只有 50.8，而 cap=62 —— 控制量还剩 18% 余量，没饱和；
#   · 实测底行偏差要到 160px，线中点才贴到画面边缘；60px 只占画面宽 18.75%，
#     线在 69% 的位置、valid=30、_find_seed 照常找得到种子；
#   · 所以它在自己的设计场景（线快出画）里一次都没触发过，只在弯道里误伤 ——
#     直道 trans 到不了 60，弯道里车身滞后会一路爬上去。
# 最致命的是：停车在我们车上是**死锁**。舵机车停下是终态，人是可以推的；我们是
# 增量控制，停车 → 车不动 → 画面不变 → 下一帧 trans 还是那个值 → 永远停。
# 连跑 12 帧模拟全是 S，没有任何自救出口。
# 「线真的没了」已由 valid==0 和 valid<MIN_ROWS 两条覆盖，不需要第三道保护。
LOST_KEEP_MS = 700              # 线彻底消失（valid<MIN_ROWS）后，按「最后一次的转向」
                                # 降速续跑多久。为什么不能一丢就停：车停住 → 视野不变 →
                                # 下一帧还是没线 → 永远停。转弯时线滑出画面是常态，
                                # 这个死锁会把所有弯都变成「转一半不动」。
                                # 原帖没这个问题是因为它是差速车，原地能转；
                                # 我们零反转 + 麦轮，停下就只能等人推。
                                # 350ms 只能转 ~21°（fwd=62 约 30cm/s、R≈1.9b），
                                # 常常不够把线扫回画面；700ms 约 45°，多数弯够用。
                                # 再大就等于「丢线后一直原地绕」，冲到场地外也不停。
LOST_FWD = 62                   # 续跑时的前进量。必须和 LOST_MT 一起满足零反转：
                                # fwd=62 → cap = min(62-25, 150-62) = 37，
                                # 所以 LOST_MT 必须 <= 37，否则会被 shape_out 等比缩掉。
                                # 62 相对 92 是 67%，一两个车身内能收住。
LOST_MT = 32                    # 续跑时的转向量（沿用最后一次的符号）。
                                # 32 → R = 62/32 ≈ 1.9b，比盲转柔、比软转硬。
                                # 目的不是「转过这个弯」，是「别停在原地，让线重新进画面」。
                                # 34 也能跑，但 37 的 cap 只留 3 点余量，取 32 稳一点。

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
                                # 什么时候走保底：valid < CORNER_EXIT_MIN_ROWS 或
                                # hit_cross（看到的还是横线，find_line 已截断，
                                # rows 只剩折角下方几行，trans/spin 趋近 0，
                                # control() 会算出 mt=0 —— 车其实还没转够）。
                                # ⚠️ 这里的行数门槛必须是 CORNER_EXIT_MIN_ROWS(6)，
                                #    不能用 MIN_ROWS(4)。用 4 的话 valid=4~5 会落进
                                #    「信任 control 但永不满足退出判据」的空档：
                                #    实测线正好居中时 control 给 mt=0 + fwd=115，
                                #    车停转直冲，还要等 1400ms 超时才退出，
                                #    期间 corner_dir 不清零 → 台阶的第二折角也进不来。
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
CORNER_EXIT_MIN_ROWS = 6        # ⚠️ 一个值管两处，必须保持一致：
                                #   ① 软转段「信不信 control()」的门槛（主循环里）
                                #   ② 退出判据「测不测角度」的门槛（主循环里）
                                # 两处用不同值就会出现空档：valid=4~5 走 control
                                # 却永远退不出，只能等 CORNER_MAX_MS 超时。
                                # 为什么是 6：valid<6 时跨不到 10 行，角度估计的
                                # 噪声比 15° 本身还大（实测真值 10° 时读数 5.7°）。
CORNER_COOLDOWN_MS = 350        # 退出后多久不再触发。防残余横带把车转成螺旋。
                                # 原 600：台阶形（转90° → 走一小段 → 再折回来）的第二个
                                # 折角，车程常常短于 600ms，冷却没结束就不触发 → 直冲。
                                # 350ms 仍然够挡住「同一根横带跨帧重复触发」（那是 1~2 帧）。
# 【已删除】CORNER_RELAX_MS = 400
# 它存在的唯一理由就是给 MAX_TRANS(60) 开免判窗口：直角退出判据允许
# |trans| 到 CORNER_EXIT_TRANS(95)，而 MAX_TRANS 在 60 就停，所以拐完那一帧
# 立刻 M0,0,0。MAX_TRANS 删掉后这个矛盾从根上消失，定时器也没有意义了。
# 顺带纠正上一版的判断：当时把 400ms 宽限当成「修好了拐完立刻停」，其实只是
# 把停车推迟 400ms —— 自检日志「第 27 帧（1080ms）才停」正是它一到期就停的证据。
CORNER_DIR_BIAS = 0.30          # 方向判据：左右黑占比之差超过它才认方向。
                                # 实测 L 形是 0.00 vs 1.00（差 1.0），T 形是 1.00 vs 1.00（差 0）
CORNER_DIR_MIN_PX = 40          # 交界某一侧的采样区窄于它就不判方向（车贴边时会退化）。
                                # 原 20：只挡住 lo<20，而 lo=20 时 stride=4 只剩 5 个
                                # 采样点 —— 拿 5 个点判 90° 折角方向等于掷硬币，
                                # 判反就是朝错误方向硬转。40px = 10 个点，是能用的下限。
                                # 实测：junction=60 时左侧只有 5 点（旧值放行，危险）；
                                #       junction=80 时 10 点（新值刚好放行）。
                                # 代价：车贴到画面边缘 40px 以内时不判方向 → 不触发
                                # 直角，按横线继续走（安全，但那个角得靠闭环慢慢磨）。
CORNER_DIR_STRIDE = 4           # 方向扫描的像素步长。320/4 = 80 次 get_pixel，
                                # 只有撞横线时每帧做一次，不影响正常帧率
CORNER_TRIGGER_ROWS = 3         # 横线下方至少还剩这么多行才允许进入状态。
                                # 实测 valid=3 时方向判据仍然准（0.00 vs 1.00），
                                # 再少（0~2 行）就可能是车已经骑在胶带上了，那时左右
                                # 都是黑的、判不出方向 → 不进入，停车（安全但不优雅）
DRIFT_HEADING_MIN = 8.0         # 飘移的「航向门限」：|spin - translation| 小于它就不飘。
                                # 0.0 = 严格按原帖（只看 |mt|），但原帖这条在单线巡线
                                # 上是**确定会误触发**的：车在直道上平行偏出 60px 时，
                                # translation 和 spin 都是 60（线上各点偏差相同）
                                # → |mt|=48>20 → 反打 mx=-22 往左，而车需要往右
                                # → 越偏越远，一路偏到线出画（valid=0）才被拦下。
                                # 这和「转一半停死」是同一个表象，容易被误判成转弯问题。
                                # 8 的量级：直道平行偏出 heading=0（不飘）；
                                # 真弯 b=40、k=0.03 时 heading≈25~40（照飘）。
                                # 极缓的弯（heading<8）会不飘，那本来也不需要飘。

# --- UART2 → STM32F103 ---
UART_TX_PIN = 11
UART_RX_PIN = 12
BAUDRATE = 115200
FRAME_FMT = "M{:d},{:d},{:d}\n"   # M{mx},{fwd},{mt}，各 ±150（CMD_MAX）；全零 = 停车

# --- 调试 ---
DEBUG_DISPLAY = False
DEBUG_PRINT = False             # 跑车必须 False
PRINT_EVERY = 10
FPS_EVERY = 30
SENSOR_ID = 2
CAM_LOCK = True


# ============================================================
# 二、轮速整形（本文件唯一的输出口）
# ============================================================
def shape_out(mx, mt, fwd):
    """【实验版】放开反转后的整形：快轮守 150，四个轮子都要躲开死区。

    麦轮逆解：LF=y+x+z, RF=y-x-z, LR=y-x+z, RR=y+x-z（x=mx, y=fwd, z=mt）。
    四个轮子只有三种幅值：
        最快 = fwd + s      s = |mx|+|mt|
        最慢 = fwd - s
        中间 = fwd ± d      d = ||mx|-|mt||     （两个轮子共用 d）

    约束一（硬）：最快 ≤ WHEEL_MAX = 150      → s ≤ 150-fwd
    约束二（硬）：三个幅值都不能落在死区里，即 |·| ≥ WHEEL_DEAD
        · 最慢 fwd-s：因为 s ≤ 150-fwd 且 fwd < 150，fwd-s 可能为负，
          只要够负（≤ -25）反而是「明确反转」，可用。真正不能用的是 (-25, 25)。
        · 中间 fwd-d：同理，d ≤ fwd-25 时中间轮 ≥ 25；d ≥ fwd+25 时 ≤ -25。

    ⚠️ 关键：旧版零反转的 s ≤ fwd-25 一石二鸟，顺带保证了 d ≤ s ≤ fwd-25，
    所以中间轮自动安全。放开之后这层保护没了，必须单独查 d ——
    实测急弯 mx=18、mt=48.8、fwd=45 时中间轮 = 45-30.8 = 14.2，正好掉进死区。
    而 mx=-30（漂移反打）时 d 只有 18.8，中间轮 26.2，安全。
    也就是说：**放开反转之后，「横移给得够大」反而变成了安全条件**。

    超了仍然等比缩放，不截断（理由见主版本注释）。
    """
    mx = max(-MX_MAX, min(MX_MAX, mx))
    mt = max(-CMD_MAX, min(CMD_MAX, mt))
    cap = min(max(0.0, fwd - WHEEL_MIN), max(0.0, WHEEL_MAX - fwd))
    if cap <= 0.0:
        return 0.0, 0.0
    s = abs(mx) + abs(mt)
    if s > cap:
        k = cap / s
        mx *= k
        mt *= k
        s = cap

    # 死区校验。四个轮子的幅值只有两种偏移：s 和 d。
    #   A 区（全正转）：s <= fwd-25 时 d <= s 也自动 ≤ fwd-25，两个都安全
    #   B 区（明确反转）：s >= fwd+25，此时 d 仍需单独看
    # 都不满足就退回 A 区。退回会让转弯变弱，但绝不会把轮子停在死区里。
    d = abs(abs(mx) - abs(mt))
    lim = fwd - WHEEL_DEAD
    d_ok = (d <= lim) or (d >= fwd + WHEEL_DEAD)
    safe_a = s <= lim
    safe_b = (s >= fwd + WHEEL_DEAD) and d_ok
    # C 区（慢轮停在死区里）：fwd - s 落在 ±WHEEL_DEAD 之间时，慢轮本来
    # 就只剩十几点指令，物理上转不动。旧版为了「不许停」会把 s 压到
    # fwd-WHEEL_DEAD，连带把 mt 砍掉 15~20%，换来的是 fwd 从 86 掉到 60
    # 的阶跃 —— 慢轮从 +22 直接换向到 -22，这才是「转弯一顿一顿」的根。
    # 既然这段无论怎么取都躲不开死区，就承认它停着，只要求中间轮安全。
    safe_c = (-WHEEL_DEAD < (fwd - s) < WHEEL_DEAD) and d_ok
    if not (safe_a or safe_b or safe_c):
        if lim <= 1e-6:
            return 0.0, 0.0
        k = lim / s
        mx *= k
        mt *= k
    return mx, mt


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


def _row_wide(img, y, stride=None):
    """全宽扫一行，返回 (最长连续黑段长度, 该段中点相对画面中心的偏移)。

    只用来复核「fill 达标的那一行到底是真横线，还是斜得厉害的弯道远段」。
    真横线的黑带从交界一路铺到画面边缘（150~250px）；
    弯道远段再斜也只是线宽 20px 的水平截距 20/cosθ —— 到 84° 才 190px。

    用「连续」而不是「总黑像素数」：后者在两条线同时出现在一行时会虚高。
    """
    if stride is None:
        stride = WIDE_STRIDE
    best = 0
    best_c = 0
    left = -1
    for x in range(0, IMG_W, stride):
        if img.get_pixel(x, y) <= THRESH_HI:
            if left < 0:
                left = x
            run = x - left + stride
            if run > best:
                best = run
                best_c = (left + x) // 2 - MIDPOINT
        else:
            left = -1
    return best, best_c


def find_line(img):
    """从窗口最底行往上逐行爬。返回 (rows, hit_cross, cross_y, junction_x)。

    rows[0] 是最近的一行，值为该行中线相对画面中心的偏移（px），正值 = 线在右边。
    hit_cross 表示「是因为撞到横线才停的」（区别于「线真的没了」）—— 这两个在
    主循环里的处理不同：撞横线时车已经进路口了，必须继续走，不能停。
    cross_y / junction_x 只在 hit_cross 为真时有意义：横线所在的那一行，
    以及进入横线前最后一行的中线绝对 x（= 竖线与横线的交界）。

    横线处理对应原帖的 `if img[中线]==black: break`，但多了一道复核：
    某行 fill 达标只说明「这个 80px 窗口被填满了」，不等于「线真的横过来」——
    线宽 20px 斜到 73° 就能填满。所以要再用 _row_wide 全宽扫一次：
      连续黑段 >= CROSS_WIDE → 真横线，这一行和更远的行全部不算；
      否则                  → 弯道远段，用全宽中点继续往上爬。
    漏掉这道复核的后果是急弯里 spin 被截断到只剩近段，mt 掉到满舵的 1/4。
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
            span, wc = _row_wide(img, y)
            if span >= CROSS_WIDE:
                hit_cross = True   # 真横线 → 原帖的 break
                return rows, True, y, start
            c = wc                 # 只是斜：换成全宽中点，继续爬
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
        # 交界贴边：某一侧采样区不到 40px（= 10 个采样点），方向的统计量
        # 只剩不到 10 个样本，噪声能轻易盖过 0.30 的判据 → 判反就朝反方向
        # 硬转 90°，比不转更糟。这里宁可放弃。
        return 0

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

    ⚠️ 这两个量的物理含义都带着摄像头的安装位置：
      trans = 车头前 ~15cm（画面底行）处的横向偏差
      spin  = 车头前 ~15~35cm（整个窗口）的平均偏差
    所以它们不是「车心」的偏差。直道上平行偏出时三者相同，没有区别；
    弯道上车头前方的点已经偏进弯内，直接拿 trans 去驱动 mx 就会切内道。
    LEAD_COMP 就是做这个折算的（默认 0 = 不折算，保持原帖语义）。
    """
    trans = rows[0]
    spin = float(sum(rows)) / len(rows)
    if LEAD_COMP:
        # 沿「trans → spin」这条梯度把控制点从底行拉回车心
        trans = trans - LEAD_COMP * (spin - trans)
    return trans, spin


def _pick_fwd(mx, mt, s_est, d_est):
    """无解区（s>64 且 A/B 两个解析区都空）的三个候选，试算取 mt 保留最多的。

    为什么必须试算：shape_out 的 cap 会按 fwd 把 s 等比压缩，压完 d 也跟着缩，
    中间轮落不落死区取决于**缩后**的 d。缩前估不准，而且三个候选各对应一种
    不同的「缩法」，没有统一解析式。

    三候选（对应三条物理路径，缺一就会出现「明明能转却腰斩」）：
      c1 中间轮缩后明确反转 —— R 最小，急弯首选
         条件 d·s'/s >= FWD_MIN+WD（s' = min(s, 150-FWD_MIN) = 120）
      c2 中间轮正转侧的最低 fwd —— 解 f - d(150-f)/s = WD+1
         适用 s+d > 127（会缩 s）；s+d <= 127 时不缩，此式偏大但安全
      c3 A 区靠 cap 缩 s：令 150-f = f-WD 得 f = (150+WD)/2 = 86
         mx 小、mt 中等时只有这条路（中间轮既不敢反转、正转又够不着）
    """
    avail = WHEEL_MAX - FWD_MIN
    s_c = s_est if s_est < avail else avail
    c1 = FWD_MIN if d_est * s_c >= (FWD_MIN + WHEEL_DEAD) * s_est else -1.0
    c2 = ((WHEEL_DEAD + 1.0) * s_est + WHEEL_MAX * d_est) / (s_est + d_est)
    # c2 必须 <= (150-WD)/2 = 64：cap 缩完后最慢轮 = 2f-150，
    # 要求它 <= -WD → f <= 64。超过 64 就掉进「最慢轮死区」那条带（64,86）。
    c2 = min(c2, (WHEEL_MAX - WHEEL_DEAD) * 0.5)
    c3 = (WHEEL_MAX + WHEEL_DEAD) * 0.5

    best_key = -1.0
    best_f = FWD_MIN
    for c in (c1, c2, c3):
        if c < 0.0:
            continue
        if c < FWD_MIN:
            c = FWD_MIN
        elif c > FORWARD:
            c = FORWARD
        _, t2 = shape_out(mx, mt, c)
        if abs(t2) > best_key:
            best_key = abs(t2)
            best_f = c
    return best_f


# ============================================================
# 五、控制：原帖公式 + 飘移 + 零反转优先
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

    # 4. 前进量：【混合版】零反转匀速优先，撑不住才放开反转
    #
    #    和 main_reverse 的根本差别：这一版在 s <= 64 的整个区间里**不让 fwd 掉**。
    #    旧版用二次曲线 fwd = FORWARD-(FORWARD-FWD_MIN)*r^2，弯一深就往下掉，
    #    掉到 A 区下界 s+WD 才停；而「掉」本身没有任何好处 —— cap = 150-fwd，
    #    fwd 掉多少 cap 就涨多少，但 s 根本没变，属于白让速度。
    #
    #    新规则只有一句：**让快轮刚好顶到 150**。
    #      fwd = min(FORWARD, WHEEL_MAX - s)
    #    s <= 35 时它等于 FORWARD（直道不减速）；s 从 35 涨到 64 时 fwd 从 115
    #    线性滑到 86，正好是零反转的 cap 顶点（此时 cap = 150-fwd = s，不多不少）。
    #    连续、无分段、无跳变，弯里唯一在动的是 mt。
    #
    #    四轮只有三种幅值：最快 fwd+s、最慢 fwd-s、中间 fwd±d
    #    （s=|mx|+|mt|，d=||mx|-|mt||）。fwd 的可行域是两个**不相连**的区间：
    #
    #      A 区（全正转）：最慢轮 fwd-s >= WD  →  fwd >= s+WD
    #                      快轮   fwd+s <= 150 →  fwd <= 150-s
    #                      可行当且仅当 s+WD <= 150-s，即 s <= (150-WD)/2 = 64
    #      B 区（明确反转）：最慢轮 fwd-s <= -WD →  fwd <= s-WD
    #                        快轮   fwd+s <= 150 →  fwd <= 150-s   ← 四个约束缺一不可
    #                        中间轮 fwd-d >= WD  →  fwd >= d+WD
    #                        可行当且仅当 d+WD <= min(s-WD, 150-s)
    #
    #    B 区优先（R = fwd/mt，B 区能把 fwd 压到最低），并且**取 B 区下界
    #    而不是上界**：上界 fwd=s-WD 会让死区越小 R 越大（实测 WD 25->20 时
    #    R 从 1.14 涨到 1.22），取下界才是真正的最小 R。
    #    A 区只当 fallback，但必须守住快轮上界 150-s，否则 cap 会把 mt 砍掉。
    #
    #    已修的 bug（2026-11-25）：
    #      ① 最后一句 max(FWD_MIN, ...) 会把刚算好的上界顶破 → 最慢轮落死区
    #         → shape_out 救场把 s 缩到 fwd-WD → mt 腰斩（|spin| 40~59 平均砍 73%）
    #      ② A 区只写了下界 s+WD、没写上界 150-s → fwd=115 配 s=62 算出 177，
    #         超量程后由 cap 强压，表现为「直道突然被砍 mt」
    #      ③ B 区取上界 → 死区越小 fwd 越高、R 越大，方向反了
    #      ④ **B 区漏了快轮上界**（最要命的一条）：极弯 |spin|=160 时 s=158、d=98，
    #         b_lo=120 <= b_hi=136 判定「可行」，于是 fwd=120。可 cap=150-120=30，
    #         s 被强压到 30，mt 从 128 砍到 24 —— 表现为「快到弯心反而满速直冲」。
    #         补上 fwd <= 150-s 之后 b_hi=-8 < b_lo，正确地判成不可行。
    #
    #    无解区（s > 64 且 B 区也空）：交给 _pick_fwd 的三候选试算。s>64 就说明
    #    「转弯需求超过全正转能力」，必须靠内侧轮反转；而反转的可行域被快轮 150
    #    卡成一条窄缝，缝在哪跟 fwd 非线性耦合（cap 缩 s → d 跟着缩 → 中间轮
    #    落不落死区又变了）。解析式在缝边上必错，所以三个候选各试一次。
    #    混合版（2026-11-26）的分支顺序变了：
    #      ① s <= 64：零反转，fwd = min(FORWARD, 150-s)。**不再走二次曲线**，
    #         也不再走 A 区投影 —— 这两条都会把 fwd 往下拽，且拽完 cap 还是不够。
    #      ② s > 64 且 B 区可行：走 B 区，fwd = d+WD（R 最小）。
    #      ③ s > 64 且 B 区空（s 在 64~82 那条孔里）：沿用 _pick_fwd 的三候选。
    #         孔里 fwd 的合法区间只有 [d+WD, s-WD]，FWD_MIN=60 常常比 s-WD 还大，
    #         所以实际结果基本都是退回 A 区、让 cap 把 s 压到 64 —— 代价是 mt 掉
    #         5~15%。我试过把下限降到 d+WD（"避开死区就行"），结果 fwd 掉到 38.9、
    #         占空比 28.7%，反而更像"站着转"，所以退回来了。
    mx_c = max(-MX_MAX, min(MX_MAX, mx))
    mt_c = max(-CMD_MAX, min(CMD_MAX, mt))
    s_est = abs(mx_c) + abs(mt_c)
    d_est = abs(abs(mx_c) - abs(mt_c))

    if s_est <= S_ZERO:
        fwd = min(FORWARD, WHEEL_MAX - s_est)   # 零反转：快轮满载，慢轮 2f-150
    else:
        b_lo = max(FWD_MIN, d_est + WHEEL_DEAD)
        b_hi = min(s_est - WHEEL_DEAD, WHEEL_MAX - s_est)
        if b_lo <= b_hi:
            fwd = b_lo                          # B 区：压到最低，R 最小
        else:
            # 孔区（s 在 64~90 之间）：慢轮必然落进死区，怎么取都躲不开。
            # 既然躲不开，就选「不砍 mt」的那个 —— fwd = WHEEL_MAX - s 让
            # cap 恰好等于 s，shape_out 不必缩，mt 全留、fwd 随 s 连续下降。
            # 代价是慢轮停转（四驱变三驱）；换来主弯道那处 26 点阶跃变 8 点、
            # 且 RR 轮不再换向。降不到 FWD_MIN 以下时仍退回三候选。
            _fill = WHEEL_MAX - s_est
            fwd = _fill if _fill >= FWD_MIN else _pick_fwd(mx, mt, s_est, d_est)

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

    # 失线续跑的状态（valid==0 时的死锁解，见 LOST_KEEP_MS）
    lost_t0 = -LOST_KEEP_MS - 1     # 最后一次「有线并且发出了非零转向」的时刻
    last_mt = 0.0                   # 最后一次的转向指令，续跑沿用它的符号

    print("[INFO] 原帖移植版 | {}x{} | 窗口 y={}..{} | 爬 {} 行/步长 {} | THRESH<={}".format(
        IMG_W, IMG_H, WIN_Y, WIN_Y + WIN_H, LINE_ROWS, LINE_STEP, THRESH_HI))
    print("[INFO] K_SPIN={} K_TRANS={} 飘移={} (进来 {} / 反打 {}·T+{}·S)".format(
        K_SPIN, K_TRANS, DRIFT_ON, DRIFT_ENTER, DRIFT_K_TRANS, DRIFT_K_SPIN))
    print("[INFO] 直角: 盲转 {}ms(mt={}) -> 软转 mt={} 上限 {}ms | 冷却 {}ms".format(
        CORNER_OPEN_MS, CORNER_MT, CORNER_SOFT_MT, CORNER_MAX_MS,
        CORNER_COOLDOWN_MS))
    print("[INFO] 横线: fill>={} 且 全宽连续段>={}px | 失线续跑 {}ms fwd={} mt={} | LEAD_COMP={}".format(
        CROSS_FILL, CROSS_WIDE, LOST_KEEP_MS, LOST_FWD, LOST_MT, LEAD_COMP))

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
                    #      a) valid 不够 —— 线出画了，或者只剩几行（< 6 行时
                    #         control() 拿 4~5 个采样点算出的 trans/spin 不可信。
                    #         实测：线正好居中时它给 mt=0 + fwd=115，车停转直冲，
                    #         而且退出判据要 valid>=6，这段时间还退不出去，
                    #         只能等 CORNER_MAX_MS 超时。详见 CORNER_SOFT_MT 注释）
                    #      b) hit_cross  —— 看到的还是那根横线，find_line 已被截断，
                    #                       rows 里只剩折角下方几行，trans/spin 都趋近 0，
                    #                       control() 会给出 mt=0。此时车其实还没转够。
                    #    a 的门槛必须和退出判据同一个值（CORNER_EXIT_MIN_ROWS），
                    #    否则 valid=4~5 会落进「走 control 但退不出」的空档。
                    state = "r" if corner_dir > 0 else "l"
                    if valid >= CORNER_EXIT_MIN_ROWS and not hit_cross:
                        trans, spin = compute_error(rows)
                        mx, mt, fwd = control(trans, spin)
                    else:
                        trans = spin = 0.0
                        mx = 0.0
                        mt = CORNER_SOFT_MT * corner_dir
                        fwd = CORNER_FWD
                        mx, mt = shape_out(mx, mt, fwd)
                uart.write(FRAME_FMT.format(int(mx), int(fwd), int(mt)))
                # 注意这里不看 valid：直角软转时画面里常常一行线都没有，
                # 但 mt 仍然是有方向的。lost_t0 记的是「最后一次有方向的时刻」，
                # 不是「最后一次看到线的时刻」—— 写成后者的话，直角一丢线
                # lost_t0 就冻在转弯开始前，退出后续跑条件永远不成立。
                if abs(mt) > 1.0:
                    lost_t0 = now_ms
                    last_mt = mt
            else:
                # 三种「不能走」的情形各自处理：
                #   ① rows 为空 —— 底行就没线（车真的偏出去了 / 整幅全黑）
                #   ② rows 太少且不是因为横线 —— 线丢了
                #   ③ rows 太少但是撞横线停的 —— 车已经进路口，必须继续走（原帖不停车）
                # ②③ 必须分开：合并就会退化成「直角处一撞横线就停死」的死锁。
                #
                # 但 ③ 的「进了路口」不能只看 hit_cross：valid=1~2 时横线几乎
                # 占满下方，cross_direction 的左右采样区全落在黑里（lf=rf=1.0）
                # 判不出方向 → 进不了直角状态，这时若还放行 control()，就是拿
                # 单行数据算满舵（实测 valid=1、底行偏 40px → 发 mt=32）。
                # 所以要求横线下方至少留 CORNER_TRIGGER_ROWS 行 —— 和直角
                # 触发判据用同一个数，两处语义才一致。
                #
                # 停车现在只剩两条原因：线完全没了（valid==0）、线太少
                # （valid<MIN_ROWS 且没到「进路口」的标准）。原来还有第三条
                # 「底行偏差 > MAX_TRANS」，已删除 —— 它量的是误差不是控制量
                # 饱和，而且停车即死锁。理由写在常量区「已删除 MAX_TRANS」那段。
                cross_ok = hit_cross and valid >= CORNER_TRIGGER_ROWS
                stop = (valid == 0) or (valid < MIN_ROWS and not cross_ok)
                if not stop:
                    trans, spin = compute_error(rows)   # 只为调试打印，控制见 control()
                if stop:
                    # ⑤ 死锁解：车停住 → 视野不变 → 下一帧还是没线 → 永远停。
                    #    所以只要「上一次确实在转」，就按那个方向降速续跑一小段，
                    #    让车自己把线重新扫进画面。走到这里的一定是「看不到线」
                    #    （另一条停车路已删），续跑不会把车带偏到更远。
                    lost_line = (valid < MIN_ROWS)
                    if (lost_line and abs(last_mt) > 1.0
                            and time.ticks_diff(now_ms, lost_t0) <= LOST_KEEP_MS):
                        state = "L"
                        mx = 0.0
                        mt = LOST_MT * (1.0 if last_mt > 0 else -1.0)
                        fwd = LOST_FWD
                        mx, mt = shape_out(mx, mt, fwd)
                    else:
                        state = "S"
                        mx = mt = fwd = 0.0
                    uart.write(FRAME_FMT.format(int(mx), int(fwd), int(mt)))
                else:
                    mx, mt, fwd = control(trans, spin)
                    uart.write(FRAME_FMT.format(int(mx), int(fwd), int(mt)))
                    if abs(mt) > 1.0:
                        lost_t0 = now_ms
                        last_mt = mt

            frame += 1
            if DEBUG_PRINT and frame % PRINT_EVERY == 0:
                # T=底行偏差 S=全行平均 mt/mx 是发出去的值 valid=爬到几行
                # st: N=正常 R/L=直角盲转 r/l=直角放手 L=失线续跑 S=停车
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
