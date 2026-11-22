#ifndef __MECANUM_H
#define __MECANUM_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ==========================================================================
 * 麦轮逆解：把「横移 / 前进 / 转头」三个数，拆成四个轮子各该转多快。
 * 纯数学，不碰硬件，可以在电脑上单独测。
 * ========================================================================== */

/* out[0]=左前  out[1]=右前  out[2]=左后  out[3]=右后
 * 返回值范围约 ±300（见 app_config.h 的 APP_WHEEL_CMD_MAX）。 */
void Mecanum_Split(int16_t vx, int16_t vy, int16_t w, int16_t out[4]);

#ifdef __cplusplus
}
#endif

#endif /* __MECANUM_H */
