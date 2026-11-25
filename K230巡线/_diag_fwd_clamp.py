# -*- coding: utf-8 -*-
"""验证 FORWARD=115 在 STM32 侧被 clamp_cmd 夹到 APP_CMD_MAX=100 之后的真实行为。

STM32 侧 frame.c:
    static int16_t clamp_cmd(int32_t v)
    {
        if (v >  APP_CMD_MAX) return  APP_CMD_MAX;   // APP_CMD_MAX = 100
        if (v < -APP_CMD_MAX) return -APP_CMD_MAX;
        return (int16_t)v;
    }
三个数（vx, vy, w）都过这一层。K230 的 fwd 走的就是 vy。

本脚本用「真 control() + 真 shape_out()」，只把最后一环换成 STM32 的行为，
对比「K230 以为的」和「轮子实际拿到的」。
"""
import sys, types, math

for n in ('media', 'media.sensor', 'media.display', 'media.media'):
    sys.modules[n] = types.ModuleType(n)
mc = types.ModuleType('machine')


class U:
    UART2 = 2; EIGHTBITS = 8; PARITY_NONE = 0; STOPBITS_ONE = 1

    def __init__(self, *a, **k): pass
    def write(self, b): pass


class F:
    UART2_TXD = 1; UART2_RXD = 2
    def set_function(self, *a): pass


mc.UART = U; mc.FPIOA = F
sys.modules['machine'] = mc

SRC = open('main_corner.py', encoding='utf-8').read().rstrip()
SRC = SRC[:-len('main()')]
G = {'__name__': 't'}
exec(compile(SRC, 'main_corner.py', 'exec'), G)

control = G['control']
shape_out = G['shape_out']
FRAME = G['FRAME_FMT']
APP_CMD_MAX = 150          # STM32 侧 app_config.h 已同步改成 150
WHEEL_MIN = G['WHEEL_MIN']
WHEEL_MAX = G['WHEEL_MAX']
WHEEL_CMD_MAX = G['WHEEL_MAX']


def duty(cmd):
    """scale=80、DEAD=10 时的占空比，和 motor.c 的补偿公式一致。"""
    return 10.0 + abs(cmd) * 0.8 / 150.0 * 90.0


def wheels(mx, fwd, mt):
    """STM32 侧：先夹 ±100，再逆解，再按 OUT_MAX 夹。"""
    vy = max(-APP_CMD_MAX, min(APP_CMD_MAX, int(fwd)))
    vx = max(-APP_CMD_MAX, min(APP_CMD_MAX, int(mx)))
    w = max(-APP_CMD_MAX, min(APP_CMD_MAX, int(mt)))
    lf = vy + vx + w
    rf = vy - vx - w
    lr = vy - vx + w
    rr = vy + vx - w
    out = []
    for v in (lf, rf, lr, rr):
        v = max(-WHEEL_CMD_MAX, min(WHEEL_CMD_MAX, v))
        out.append(v)
    return vy, out


print("=" * 78)
print("A. 直道/缓弯：K230 算出来的 fwd > 100，被 STM32 夹到 100")
print("=" * 78)
print("{:<22} {:>28} {:>26}".format(
    "场景", "K230 发出", "STM32 实收 / 真实占空比"))
print("-" * 78)
cases = [
    ("直道 (0,0)", 0, 0),
    ("直道偏 20px (20,0)", 20, 0),
    ("直道偏 60px (60,0)", 60, 0),
    ("缓弯 (20,25)", 20, 25),
    ("缓弯 (40,20)", 40, 20),
    ("中弯 (40,40)", 40, 40),
    ("急弯 (40,61)", 40, 61),
    ("极弯 (60,100)", 60, 100),
]
for name, t, s in cases:
    mx, mt, fwd = control(t, s)
    frame = FRAME.format(int(mx), int(fwd), int(mt)).strip()
    vy, wh = wheels(mx, fwd, mt)
    d_k230 = duty(fwd)
    d_real = duty(vy)
    flag = "  <<< 被夹" if int(fwd) != vy else ""
    print("{:<20} {:>16} fwd={:>3} 占空比 {:4.1f}%  ->  vy={:>3} 占空比 {:4.1f}%{}".format(
        name, frame, int(fwd), d_k230, vy, d_real, flag))
    print("{:<20} 轮子 LF/RF/LR/RR = {}".format("", wh))

print()
print("=" * 78)
print("B. 提速到底拿到了多少（直道，相对旧版 FORWARD=92）")
print("=" * 78)
old_fwd = 92
_mx0, _mt0, new_fwd_k230 = control(0, 0)
new_fwd_real, _w0 = wheels(_mx0, new_fwd_k230, _mt0)
print("  旧版 FORWARD=92        ：占空比 {:.1f}%  （scale=80，未被夹）".format(duty(old_fwd)))
print("  新版 K230 以为的 115   ：占空比 {:.1f}%  （+{:.0f}%）".format(
    duty(new_fwd_k230), (duty(new_fwd_k230) / duty(old_fwd) - 1) * 100))
print("  新版 实际拿到的 {}     ：占空比 {:.1f}%  （+{:.0f}%）".format(
    new_fwd_real, duty(new_fwd_real), (duty(new_fwd_real) / duty(old_fwd) - 1) * 100))
print()
print("  结论：设计 +20%，实际 +{:.0f}%。".format(
    (duty(new_fwd_real) / duty(old_fwd) - 1) * 100))

print()
print("=" * 78)
print("C. K230 的 cap 模型 vs 执行器真实 cap（fwd 被夹后）")
print("=" * 78)
print("{:<10} {:>8} {:>10} {:>10} {:>10} {:>10}".format(
    "|mt|", "K230 fwd", "K230 cap", "真实 fwd", "真实 cap", "差额"))
print("-" * 78)
for mt_abs in (0, 10, 20, 26, 30, 40, 48.8):
    # 反解：mt = spin*K_SPIN，先给一个让它成立的 spin
    spin = mt_abs / G['K_SPIN']
    mx, mt, fwd = control(0.0, spin)
    cap_k = min(max(0, fwd - WHEEL_MIN), max(0, WHEEL_MAX - fwd))
    real_fwd = max(-APP_CMD_MAX, min(APP_CMD_MAX, int(fwd)))
    cap_r = min(max(0, real_fwd - WHEEL_MIN), max(0, WHEEL_MAX - real_fwd))
    print("{:<10.1f} {:>8.1f} {:>10.1f} {:>10d} {:>10.1f} {:>10.1f}".format(
        abs(mt), fwd, cap_k, real_fwd, cap_r, cap_r - cap_k))
print()
print("  cap 差额 > 0 表示 K230 以为额度更紧 → mx/mt 会被多缩一刀。")

print()
print("=" * 78)
print("D. 这个差额会不会真的触发额外缩放（mx 取直道最大值 22）")
print("=" * 78)
print("{:<8} {:>8} {:>8} {:>10} {:>12} {:>14}".format(
    "|mt|", "|mx|", "s", "K230 cap", "K230 缩放", "真实会不会缩"))
print("-" * 78)
MX_MAX = G['MX_MAX']
for mt_abs in (0, 10, 20, 26, 30, 40, 48.8):
    spin = mt_abs / G['K_SPIN']
    _, mt, fwd = control(0.0, spin)
    s = MX_MAX + abs(mt)
    cap_k = min(max(0, fwd - WHEEL_MIN), max(0, WHEEL_MAX - fwd))
    real_fwd = max(-APP_CMD_MAX, min(APP_CMD_MAX, int(fwd)))
    cap_r = min(max(0, real_fwd - WHEEL_MIN), max(0, WHEEL_MAX - real_fwd))
    k_k = 1.0 if s <= cap_k else cap_k / s
    need = s > cap_r
    print("{:<8.1f} {:>8.0f} {:>8.1f} {:>10.1f} {:>12.3f} {:>14}".format(
        abs(mt), MX_MAX, s, cap_k, k_k, "会(>cap {:.0f})".format(cap_r) if need else "不会"))

print()
print("=" * 78)
print("E. 零反转终检（真实 fwd，全部走 STM32 的夹紧 + 逆解）")
print("=" * 78)
bad = 0
worst = 999
worst_case = None
for t in range(-160, 161, 4):
    for s in range(-110, 111, 5):
        mx, mt, fwd = control(t, s)
        vy, wh = wheels(mx, fwd, mt)
        mn = min(wh)
        if mn < WHEEL_MIN - 0.51:
            bad += 1
            if mn < worst:
                worst = mn
                worst_case = (t, s, mx, mt, fwd, vy, wh)
        if mn < worst:
            worst = mn
print("  组合 {} 组，慢轮 < WHEEL_MIN({}) 的有 {} 组".format(
    81 * 45, WHEEL_MIN, bad))
if worst_case:
    print("  最坏：trans={} spin={} -> mx={:.1f} mt={:.1f} fwd={:.1f} vy={} 轮子={}".format(
        *worst_case))
# 再扫一遍只记录全局最慢轮
worst = 999
wc = None
for t in range(-160, 161, 4):
    for s in range(-110, 111, 5):
        mx, mt, fwd = control(t, s)
        vy, wh = wheels(mx, fwd, mt)
        if min(wh) < worst:
            worst = min(wh)
            wc = (t, s, mx, mt, fwd, vy, wh)
print("  全局最慢轮 = {}  （trans={} spin={}）".format(worst, wc[0], wc[1]))
print("  最慢轮那个点：mx={:.1f} mt={:.1f} fwd={:.1f} vy={} 轮子={}".format(
    wc[2], wc[3], wc[4], wc[5], wc[6]))
