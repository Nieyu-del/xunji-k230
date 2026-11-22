#ifndef __APP_H
#define __APP_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ==========================================================================
 * 应用层总入口。CubeMX 生成的 main.c 里只需要加两句：
 *
 *   #include "app.h"
 *   ...
 *   App_Init();                  // 在 MX_xxx_Init() 全部完成之后
 *   while (1) { App_Tick(); }   // 主循环
 *
 * 剩下的事（收串口、算逆解、跑速度环、出 PWM）都在中断和应用层里完成。
 * ========================================================================== */

void App_Init(void);
void App_Tick(void);                 /* 主循环里反复调用 */
void App_SpeedTick(void);            /* TIM4 的 5ms 中断里调用 */
void App_OnUartByte(uint8_t b);      /* 串口收到一个字节 */
void App_OnExti(uint16_t gpio_pin);  /* 编码器 A 相跳变 */

/* 标定时用：把最近一次速度环的三个数拷出来，在调试器里看 */
void App_DebugSnapshot(int16_t target[4], int32_t pulses[4], float out[4]);

#ifdef __cplusplus
}
#endif

#endif /* __APP_H */
