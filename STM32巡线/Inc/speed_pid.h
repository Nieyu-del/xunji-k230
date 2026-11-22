#ifndef __SPEED_PID_H
#define __SPEED_PID_H

#ifdef __cplusplus
extern "C" {
#endif

/* ==========================================================================
 * 四个轮子的 PI 速度环（只用 P 和 I，不加 D）
 * 原因：编码器数出来的脉冲本身就是一格一格的，加 D 会把这个抖动放大。
 * 输入 = 「这个 5ms 周期本该数到多少脉冲」和「实际数到多少脉冲」
 * 输出 = 修正后的轮子目标值，范围 ±APP_PI_OUT_MAX
 * ========================================================================== */

typedef struct {
    float kp;
    float ki;
    float imax;
    float integral;   /* 攒下来的旧账 */
    float out;
} PI_t;

void  PI_Init(PI_t *p, float kp, float ki, float imax);
void  PI_Reset(PI_t *p);              /* 停车 / 超时 / 切换状态时清掉旧账 */
float PI_Update(PI_t *p, float target, float measured);

#ifdef __cplusplus
}
#endif

#endif /* __SPEED_PID_H */
