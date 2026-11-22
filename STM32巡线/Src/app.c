#include <stdio.h>
#include "app.h"
#include "app_config.h"
#include "frame.h"
#include "mecanum.h"
#include "motor.h"
#include "encoder.h"
#include "speed_pid.h"

/* 串口中断接收用的单字节缓冲，回调里会重新武装下一次接收 */
volatile uint8_t g_app_rx_byte;

static PI_t     s_pi[4];
static int16_t  s_wheel_cmd[4];      /* K230 三个数逆解后的四个轮子目标 */
static volatile uint8_t s_stopped = 1;  /* 上电默认停车，没收到指令不许动 */

/* --------------------------------------------------------------------------
 * 共享数据的临界区
 *
 * 同时被「主循环 App_Tick」和「TIM4 中断 App_SpeedTick」碰到的有：
 *   s_wheel_cmd[4]  主循环写(逆解/停车)  中断读(算速度环目标)
 *   s_pi[4]         主循环写(PI_Reset)   中断读写(PI_Update)
 *   s_dbg_*[4]      中断写               主循环读(调试打印/快照)
 * 另外 Frame_Take 读的三个数由串口中断写入，Encoder_TakePulses 里的 last
 * 也会被两个上下文同时改。单核 M3 上靠「短暂关中断」保证一次读/写完整。
 *
 * 用保存/恢复 PRIMASK 的写法，而不是裸 __disable_irq()/__enable_irq()：
 * 万一以后在已关中断的地方嵌套调用，不会误把中断打开。
 * CMSIS 的 __disable_irq() 自带 "memory" 屏障，编译器不会把数组访问
 * 重排到临界区之外，所以这些数组不必再加 volatile。
 *
 * 关中断只包住「拷几个数」；snprintf、GPIO 写这些慢活一律放外面。
 * 115200 一个字节约 87us，几微秒的关断不会丢字节。
 * -------------------------------------------------------------------------- */
static uint32_t app_irq_save(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static void app_irq_restore(uint32_t primask)
{
    __set_PRIMASK(primask);
}

/* 调试快照：标定时在调试器 Watch 窗口看这几个数 */
static int16_t  s_dbg_target[4];
static int32_t  s_dbg_pulses[4];
static float    s_dbg_out[4];

#if APP_DEBUG_PRINT
static uint32_t s_dbg_next_ms;
#endif

static void force_stop(void)
{
    uint8_t i;
    uint32_t irq = app_irq_save();

    s_stopped = 1;                          /* 先立标志：中断下一拍就会一直刹车 */
    for (i = 0; i < 4; i++) {
        s_wheel_cmd[i] = 0;
        PI_Reset(&s_pi[i]);                 /* 清掉攒的旧账，恢复时不会猛冲 */
        (void)Encoder_TakePulses(i);        /* 清掉进入停车前已经积累的脉冲 */
    }
    app_irq_restore(irq);

    /* 慢活放临界区外。s_stopped 已是 1，中断里的 App_SpeedTick 不会
     * 再调 Motor_Set 把刹车覆盖掉，所以这里不用担心交错。 */
    Motor_AllBrake();
}

void App_Init(void)
{
    uint8_t i;

    Frame_Init();
    Encoder_Init();
    Motor_Init();                        /* 启动四路 PWM + 拉高 STBY */
    for (i = 0; i < 4; i++) {
        PI_Init(&s_pi[i], APP_PI_KP, APP_PI_KI, APP_PI_IMAX);
    }
    force_stop();

    /* 单字节中断接收：来一个字节进一次回调，比按行阻塞可靠 */
    HAL_UART_Receive_IT(APP_UART, (uint8_t *)&g_app_rx_byte, 1);

    /* TIM4 更新中断 = 速度环节拍，CubeMX 里配成 5ms */
    HAL_TIM_Base_Start_IT(APP_TICK_TIM);
}

void App_OnUartByte(uint8_t b)
{
    Frame_FeedByte(b, HAL_GetTick());
}

void App_OnExti(uint16_t gpio_pin)
{
    Encoder_OnExti(gpio_pin);
}

void App_Tick(void)
{
    int16_t vx, vy, w;
    uint32_t irq, last_ok, now;
    int got;

    /* Frame_Take 读的三个数由串口中断写入，关中断取一帧完整快照 */
    irq = app_irq_save();
    got = Frame_Take(&vx, &vy, &w);
    app_irq_restore(irq);

    if (got) {
        if (vx == 0 && vy == 0 && w == 0) {
            force_stop();                /* K230 明确发了停车帧 */
            return;
        }
        irq = app_irq_save();
        s_stopped = 0;
        Mecanum_Split(vx, vy, w, s_wheel_cmd);
        app_irq_restore(irq);
    }

    /* 协议第③条：K230 丢线期间什么都不发，下位机必须自己兜底。
     * 200ms 没收到合法整行就停车，别一直保持上一条指令往前冲。 */
    irq = app_irq_save();
    last_ok = Frame_LastOkMs();
    app_irq_restore(irq);
    now = HAL_GetTick();
    if ((now - last_ok) > APP_FRAME_TIMEOUT_MS) {
        if (!s_stopped) force_stop();
    }

#if APP_DEBUG_PRINT
    if (HAL_GetTick() >= s_dbg_next_ms) {
        char line[112];
        int16_t t[4];
        int32_t p[4];
        float o[4];
        int n;
        uint8_t i;

        /* s_dbg_* 由 5ms 中断写入，先拷一份完整快照，别在关中断时做格式化 */
        irq = app_irq_save();
        for (i = 0; i < 4; i++) {
            t[i] = s_dbg_target[i];
            p[i] = s_dbg_pulses[i];
            o[i] = s_dbg_out[i];
        }
        app_irq_restore(irq);

        n = snprintf(line, sizeof(line),
                     "T=%d,%d,%d,%d P=%ld,%ld,%ld,%ld O=%d,%d,%d,%d\r\n",
                     t[0], t[1], t[2], t[3],
                     (long)p[0], (long)p[1], (long)p[2], (long)p[3],
                     (int)o[0], (int)o[1], (int)o[2], (int)o[3]);
        /* 借用 USART2 的 TX（PA2）。K230 只发不收，不会理这行字；
         * 把 USB-TTL 的 RX 并在 PA2 上，电脑串口助手就能看到。 */
        if (n > 0) HAL_UART_Transmit(APP_UART, (uint8_t *)line, (uint16_t)n, 10);
        s_dbg_next_ms = HAL_GetTick() + 200;
    }
#endif
}

void App_SpeedTick(void)
{
    uint8_t i;

    if (s_stopped) {
        /* 停车时也持续读走惯性或外力产生的脉冲，恢复后首拍才不会把
         * 整段停车期间的计数当成一个 5ms 周期的速度。 */
        for (i = 0; i < 4; i++) (void)Encoder_TakePulses(i);
        Motor_AllBrake();
        return;
    }

    for (i = 0; i < 4; i++) {
        int32_t measured = Encoder_TakePulses(i);
        float out;

#if APP_OPEN_LOOP
        /* 开环调试：不跑 PI，直接把逆解目标送电机。
         * 用来验四个轮子的转向，以及实测「满速时每 5ms 数到几个脉冲」。 */
        (void)measured;
        out = (float)s_wheel_cmd[i];
#else
        /* 目标：把 ±300 的轮子目标，换算成「这 5ms 该数到多少脉冲」。
         * APP_FULL_PULSES_PER_TICK 必须实测定，见 README。 */
        float target = (float)s_wheel_cmd[i]
                     * APP_FULL_PULSES_PER_TICK / (float)APP_WHEEL_CMD_MAX;
        out = PI_Update(&s_pi[i], target, (float)measured);
#endif

        s_dbg_target[i] = s_wheel_cmd[i];
        s_dbg_pulses[i] = measured;
        s_dbg_out[i]    = out;

        Motor_Set(i, (int16_t)out);
    }
}

void App_DebugSnapshot(int16_t target[4], int32_t pulses[4], float out[4])
{
    uint8_t i;
    uint32_t irq = app_irq_save();
    for (i = 0; i < 4; i++) {
        target[i] = s_dbg_target[i];
        pulses[i] = s_dbg_pulses[i];
        out[i]    = s_dbg_out[i];
    }
    app_irq_restore(irq);
}
