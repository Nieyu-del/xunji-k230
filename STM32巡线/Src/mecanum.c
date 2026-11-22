#include "mecanum.h"
#include "app_config.h"

/* ==========================================================================
 * 四轮麦轮（X 型常见装法）的归一化逆解。
 *
 *   why 是「往前」，vx 是「往右横移」，w 是「顺时针转头」。
 *   四个轮子的目标 = 前进量 ± 横移量 ± 转向量。
 *   因为三个输入各 ±100，最坏情况加起来会到 ±300，
 *   后面 Motor_Set 会按 APP_WHEEL_CMD_MAX 归一到 PWM 占空比，不会溢出。
 *
 * ⚠️ 这组正负号只对一种装法成立。麦轮有 X 型 / O 型，
 *    电机线也可能接反，所以方向不对时不要改公式，
 *    去 app_config.h 把 APP_FLIP_xxx 改成 1，一次翻一整组符号。
 * ========================================================================== */

static int16_t flip(int16_t v, int on)
{
    return on ? (int16_t)(-v) : v;
}

void Mecanum_Split(int16_t vx, int16_t vy, int16_t w, int16_t out[4])
{
    int32_t x = flip(vx, APP_FLIP_VX);
    int32_t y = flip(vy, APP_FLIP_VY);
    int32_t z = flip(w,  APP_FLIP_W);

    out[0] = (int16_t)( y + x + z );   /* 左前 */
    out[1] = (int16_t)( y - x - z );   /* 右前 */
    out[2] = (int16_t)( y - x + z );   /* 左后 */
    out[3] = (int16_t)( y + x - z );   /* 右后 */

    if (APP_FLIP_ALL_WHEELS) {
        uint8_t i;
        for (i = 0; i < 4; i++) out[i] = (int16_t)(-out[i]);
    }
}
