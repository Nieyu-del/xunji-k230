#ifndef __ENCODER_H
#define __ENCODER_H

#include <stdint.h>
#include "stm32f1xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ==========================================================================
 * 四路编码器：A 相走外部中断数脉冲，B 相只读电平判断方向。
 * 这样 TIM1~TIM4 全部空出来，TIM3 专心出四路 PWM，TIM4 做 5ms 节拍。
 *
 * 解码倍率：A 相上下沿都触发 → 一个完整脉冲数两次（2 倍分辨率）。
 * 想要 4 倍就把 B 相也接到 EXTI，但那样要占 16 条中断线，第一版不这么做。
 * ========================================================================== */

void    Encoder_Init(void);
void    Encoder_OnExti(uint16_t gpio_pin);   /* 在 HAL_GPIO_EXTI_Callback 里调用 */
int32_t Encoder_TakePulses(uint8_t idx);     /* 取走本周期脉冲数（带符号），并清零计数差 */

#ifdef __cplusplus
}
#endif

#endif /* __ENCODER_H */
