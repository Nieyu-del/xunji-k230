#ifndef __MOTOR_H
#define __MOTOR_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ==========================================================================
 * 四路 PWM + 八个方向脚 + STBY，驱动两颗 TB6612FNG
 * 只认「轮子目标值」：±APP_WHEEL_CMD_MAX，正数正转、负数反转、0 制动。
 * ========================================================================== */

void Motor_Init(void);                     /* 启动 TIM3 四个 PWM 通道、拉高 STBY */
void Motor_Set(uint8_t idx, int16_t cmd);  /* idx 0~3：左前/右前/左后/右后 */
void Motor_AllBrake(void);                 /* 四轮同时制动，用于停车/超时 */
/* PCB 已把 STBY 默认接高，停用待机控制（2026-11-16 同步自 Keil 版） */
//void Motor_Standby(uint8_t on);            /* 1=待机(不输出) 0=工作 */

#ifdef __cplusplus
}
#endif

#endif /* __MOTOR_H */
