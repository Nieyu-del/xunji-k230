#ifndef __FRAME_H
#define __FRAME_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ==========================================================================
 * 串口帧解析
 * 一帧： M23,100,-7\n
 * 逐字节喂进来，凑满一行才解析。不认 M 开头的整行直接丢掉。
 * 这个文件不碰 HAL，方便在电脑上单独测试。
 * ========================================================================== */

typedef struct {
    int16_t  vx;            /* 横移执行量，±100 */
    int16_t  vy;            /* 固定前进值，正常恒为 100，停车为 0 */
    int16_t  w;             /* 转向执行量，±100 */
    uint32_t good_frames;   /* 成功解析的行数 */
    uint32_t bad_frames;    /* 丢掉的行数（帧头错、格式错、超长） */
} Frame_Info_t;

void     Frame_Init(void);
void     Frame_FeedByte(uint8_t b, uint32_t now_ms);
int      Frame_Take(int16_t *vx, int16_t *vy, int16_t *w);
uint32_t Frame_LastOkMs(void);
const Frame_Info_t *Frame_GetInfo(void);

#ifdef __cplusplus
}
#endif

#endif /* __FRAME_H */
