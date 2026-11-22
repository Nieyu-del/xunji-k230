#ifndef __APP_CONFIG_H
#define __APP_CONFIG_H

#ifdef __cplusplus
extern "C" {
#endif

/* ==========================================================================
 * 巡线小车 STM32 侧 · 总配置文件
 * 板子：STM32F103C8T6（LQFP48）  HAL 库 + CMake
 * 所有「以后要调的数」都放这里，别散落在各个 .c 里。
 * ========================================================================== */

#include <stdint.h>
#include "stm32f1xx_hal.h"

/* --------------------------------------------------------------------------
 * 1. CubeMX 生成的句柄
 *    这三个名字是 CubeMX 默认命名。若你在 CubeMX 里改了名字，改这三行即可。
 *    huart2 = 串口2（收 K230）
 *    htim3  = 四路 PWM（TIM3 的 CH1~CH4）
 *    htim4  = 速度环的 5ms 节拍（TIM4 更新中断）
 * -------------------------------------------------------------------------- */
extern UART_HandleTypeDef huart2;
extern TIM_HandleTypeDef  htim3;
extern TIM_HandleTypeDef  htim4;

#define APP_UART            (&huart2)
#define APP_PWM_TIM         (&htim3)
#define APP_TICK_TIM        (&htim4)

/* --------------------------------------------------------------------------
 * 2. 串口协议（与 K230 侧 main.py 的约定，2026-11-12 定稿）
 *    一帧长这样：  M23,100,-7\n
 *    三个数都是 ±100 的整数，0 表示不动，M0,0,0 表示停车。
 *    K230 约 16fps，即每 62ms 一行；200ms 收不到就当通信断了。
 * -------------------------------------------------------------------------- */
#define APP_CMD_MAX            100      /* 每个数的量程上限 */
#define APP_FRAME_TIMEOUT_MS   200u     /* 超时自行停车，别等 K230 发停车帧 */
#define APP_FRAME_BUF_LEN      32       /* 一行最长字节数，够用 */

/* --------------------------------------------------------------------------
 * 3. 麦轮逆解
 *    K230 发来的三个「执行量」各 ±100，逆解后每个轮子的目标最大到 ±300。
 *    电机顺序：0=左前  1=右前  2=左后  3=右后
 *    麦轮 X 型 / O 型装法、电机线接反，都会让方向不对。
 *    不用改代码，把下面对应开关改成 1 就能整组翻符号（架空试一次就知道）。
 * -------------------------------------------------------------------------- */
#define APP_WHEEL_CMD_MAX      300
#define APP_FLIP_VX            0        /* 横移方向反了改 1 */
#define APP_FLIP_VY            0        /* 前进方向反了改 1 */
#define APP_FLIP_W             0        /* 转向方向反了改 1 */
#define APP_FLIP_ALL_WHEELS    0        /* 四个轮子整体反了改 1 */

/* --------------------------------------------------------------------------
 * 4. PWM 与方向脚（TIM3 四个通道，指南建议 1kHz）
 *    真值表（来自 TB6612 四驱模块使用指南）：
 *      IN1=0, IN2=1  正转
 *      IN1=1, IN2=0  反转
 *      IN1=0, IN2=0  制动      1,1 也是制动
 *    STBY 必须拉高，否则芯片一直待机、电机一动不动。
 *    用 APP_ 前缀是为了不和 CubeMX 生成的 main.h 里的宏重名。
 * -------------------------------------------------------------------------- */
#define APP_AIN1_PORT   GPIOA
#define APP_AIN1_PIN    GPIO_PIN_4
#define APP_AIN2_PORT   GPIOA
#define APP_AIN2_PIN    GPIO_PIN_5

#define APP_BIN1_PORT   GPIOB
#define APP_BIN1_PIN    GPIO_PIN_10
#define APP_BIN2_PORT   GPIOB
#define APP_BIN2_PIN    GPIO_PIN_11

#define APP_CIN1_PORT   GPIOB
#define APP_CIN1_PIN    GPIO_PIN_12
#define APP_CIN2_PORT   GPIOB
#define APP_CIN2_PIN    GPIO_PIN_13

#define APP_DIN1_PORT   GPIOB
#define APP_DIN1_PIN    GPIO_PIN_14
#define APP_DIN2_PORT   GPIOB
#define APP_DIN2_PIN    GPIO_PIN_15

/* PCB 已把 STBY 默认接高，MCU 不再驱动该脚（2026-11-16 同步自 Keil 版） */
//#define APP_STBY_PORT   GPIOA
//#define APP_STBY_PIN    GPIO_PIN_8

/* --------------------------------------------------------------------------
 * 5. 编码器（方案②：外部中断数脉冲，定时器全留给 PWM）
 *
 *    ⚠️ 最重要的约束：F103 的 EXTI 线是按「引脚号」分的，
 *       PA0 和 PB0 共用 EXTI0，PA9 和 PB9 共用 EXTI9 ……
 *       所以四个 A 相必须落在【四个互不相同的引脚号】上，
 *       否则两路编码器会抢同一条中断线、永远只数到一路。
 *
 *    下面默认 A 相用 PA0 / PA1 / PA9 / PA10，引脚号 0/1/9/10，互不重复。
 *    B 相只读电平定方向，用普通输入即可，不走中断。
 *    A 相在 CubeMX 里配成 GPIO_MODE_IT_RISING_FALLING（上下沿都触发 = 2 倍分辨率）。
 *
 *    注意：PA9/PA10 是 USART1 的脚，本项目不用 USART1，可以当普通 IO。
 *          如果 USART1 被占用，就换引脚，但依然要保证四个 A 相引脚号互不相同。
 * -------------------------------------------------------------------------- */
#define APP_ENC_A1_PORT   GPIOA
#define APP_ENC_A1_PIN    GPIO_PIN_0
#define APP_ENC_B1_PORT   GPIOB
#define APP_ENC_B1_PIN    GPIO_PIN_5

#define APP_ENC_A2_PORT   GPIOA
#define APP_ENC_A2_PIN    GPIO_PIN_1
#define APP_ENC_B2_PORT   GPIOB
#define APP_ENC_B2_PIN    GPIO_PIN_6

#define APP_ENC_A3_PORT   GPIOA
#define APP_ENC_A3_PIN    GPIO_PIN_9
#define APP_ENC_B3_PORT   GPIOB
#define APP_ENC_B3_PIN    GPIO_PIN_7

#define APP_ENC_A4_PORT   GPIOA
#define APP_ENC_A4_PIN    GPIO_PIN_10
#define APP_ENC_B4_PORT   GPIOB
#define APP_ENC_B4_PIN    GPIO_PIN_8

/* 编码器方向反了，把对应这一路改成 1 */
#define APP_ENC_FLIP_1     0
#define APP_ENC_FLIP_2     0
#define APP_ENC_FLIP_3     0
#define APP_ENC_FLIP_4     0

/* --------------------------------------------------------------------------
 * 6. 四个 PI 速度环
 *    速度环每 5ms 算一次（TIM4），K230 位置环约 62ms 一次，
 *    里层比外层快十来倍，节奏才不会撞。
 *
 *    APP_FULL_PULSES_PER_TICK 是唯一必须实测标定的数：
 *      「轮子按满速 cmd=300 转时，每 5ms 应该数到多少个脉冲」。
 *    标定方法见 README：架空、发 M0,100,0、看串口打印的实测脉冲数。
 *    这里给 12.0 只是让程序能跑起来的起点，不是标定值。
 * -------------------------------------------------------------------------- */
#define APP_SPEED_TICK_MS           5
#define APP_FULL_PULSES_PER_TICK   12.0f
#define APP_PI_KP                  1.0f
#define APP_PI_KI                  0.05f
#define APP_PI_IMAX                300.0f
#define APP_PI_OUT_MAX             300.0f

/* 调试开关：1 = 绕过四个速度环，直接把逆解结果送给电机（开环）。
 * 只在「验电机方向」和「标定 APP_FULL_PULSES_PER_TICK」时打开，
 * 正式跑车必须改回 0，否则四个轮子快慢不一是没人管的。 */
#define APP_OPEN_LOOP               0

/* 调试打印：1=每 200ms 从 USART1/其它串口打印一次四个轮子的目标与实测。
 * 第一版先设 0，等要标定时再打开，打印会占 CPU。 */
#define APP_DEBUG_PRINT             0

#ifdef __cplusplus
}
#endif

#endif /* __APP_CONFIG_H */
