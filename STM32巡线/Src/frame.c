#include "frame.h"
#include "app_config.h"

/* ==========================================================================
 * 逐字节收，凑满一行再解析。
 * 为什么不用 sscanf：嵌入式上它又大又慢，而且遇到半帧容易解析出奇怪的数。
 * 这里手写一个只认 "M数字,数字,数字" 的小解析器，错一个字符就整行丢掉。
 * ========================================================================== */

static char     s_buf[APP_FRAME_BUF_LEN];
static uint8_t  s_len;
static uint8_t  s_discarding;  /* 超长行：一直丢到下一个换行，防止后缀重新组帧 */
static volatile uint8_t s_new;       /* 1 = 有一帧新数据没被取走 */
static Frame_Info_t     s_info;
static uint32_t         s_last_ok_ms;

/* 把一个十进制整数读出来，顺便告诉调用方读到哪儿了。
 * 返回 0 = 一个数字都没读到（非法）；1 = 成功。
 * 顺手挡掉过长的数字，避免 int32 溢出绕回一个看起来合法的数。 */
static int parse_int(const char *s, const char **end, int32_t *out)
{
    int32_t v = 0;
    int negative = 0;

    if (*s == '-') { negative = 1; s++; }
    else if (*s == '+') { s++; }

    if (*s < '0' || *s > '9') { *end = s; return 0; }

    while (*s >= '0' && *s <= '9') {
        v = v * 10 + (*s - '0');
        if (v > 10000000L) { *end = s; return 0; }
        s++;
    }
    *end = s;
    *out = negative ? -v : v;
    return 1;
}

static int16_t clamp_cmd(int32_t v)
{
    if (v >  APP_CMD_MAX) return  APP_CMD_MAX;
    if (v < -APP_CMD_MAX) return -APP_CMD_MAX;
    return (int16_t)v;
}

static void parse_line(uint32_t now_ms)
{
    const char *p;
    const char *e;
    int32_t a, b, c;

    /* 最短合法行： M0,0,0  → 6 个字符 */
    if (s_len < 6 || s_buf[0] != 'M') { s_info.bad_frames++; return; }

    p = s_buf + 1;                       /* 跳过帧头 M */
    if (!parse_int(p, &e, &a) || *e != ',') { s_info.bad_frames++; return; }
    p = e + 1;
    if (!parse_int(p, &e, &b) || *e != ',') { s_info.bad_frames++; return; }
    p = e + 1;
    if (!parse_int(p, &e, &c) || *e != '\0') { s_info.bad_frames++; return; }

    /* 三个数统一限到 ±100。K230 侧已经限过一次，这里再兜一层，
     * 防止传输错字节导致轮子突然满速。 */
    s_info.vx = clamp_cmd(a);
    s_info.vy = clamp_cmd(b);
    s_info.w  = clamp_cmd(c);

    s_new = 1;
    s_last_ok_ms = now_ms;
    s_info.good_frames++;
}

void Frame_Init(void)
{
    s_len = 0;
    s_discarding = 0;
    s_new = 0;
    s_last_ok_ms = 0;
    s_info.vx = 0;
    s_info.vy = 0;
    s_info.w  = 0;
    s_info.good_frames = 0;
    s_info.bad_frames  = 0;
    s_buf[0] = '\0';
}

void Frame_FeedByte(uint8_t b, uint32_t now_ms)
{
    if (s_discarding) {
        if (b == '\n') {
            s_discarding = 0;
            s_len = 0;
        }
        return;
    }

    if (b == '\n') {
        s_buf[s_len] = '\0';
        parse_line(now_ms);
        s_len = 0;
        return;
    }
    if (b == '\r') return;               /* 忽略回车，只认换行当行尾 */

    if (s_len < APP_FRAME_BUF_LEN - 1) {
        s_buf[s_len++] = (char)b;
    } else {
        /* 一行太长 = 半帧粘一起或线路干扰，整行丢掉等下一个换行 */
        s_len = 0;
        s_discarding = 1;
        s_info.bad_frames++;
    }
}

int Frame_Take(int16_t *vx, int16_t *vy, int16_t *w)
{
    if (!s_new) return 0;
    *vx = s_info.vx;
    *vy = s_info.vy;
    *w  = s_info.w;
    s_new = 0;
    return 1;
}

uint32_t Frame_LastOkMs(void)
{
    return s_last_ok_ms;
}

const Frame_Info_t *Frame_GetInfo(void)
{
    return &s_info;
}
