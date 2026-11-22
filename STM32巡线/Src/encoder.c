#include "encoder.h"
#include "app_config.h"

typedef struct {
    GPIO_TypeDef *a_port;
    uint16_t      a_pin;      /* 走 EXTI，四个必须互不相同 */
    GPIO_TypeDef *b_port;
    uint16_t      b_pin;      /* 普通输入，只读电平 */
    uint8_t       flip;       /* 方向反了置 1 */
    volatile int32_t acc;     /* 累计脉冲，中断里改 */
    int32_t       last;       /* 上次速度环读走时的值 */
} Enc_t;

static Enc_t s_enc[4] = {
    { APP_ENC_A1_PORT, APP_ENC_A1_PIN, APP_ENC_B1_PORT, APP_ENC_B1_PIN, APP_ENC_FLIP_1, 0, 0 },
    { APP_ENC_A2_PORT, APP_ENC_A2_PIN, APP_ENC_B2_PORT, APP_ENC_B2_PIN, APP_ENC_FLIP_2, 0, 0 },
    { APP_ENC_A3_PORT, APP_ENC_A3_PIN, APP_ENC_B3_PORT, APP_ENC_B3_PIN, APP_ENC_FLIP_3, 0, 0 },
    { APP_ENC_A4_PORT, APP_ENC_A4_PIN, APP_ENC_B4_PORT, APP_ENC_B4_PIN, APP_ENC_FLIP_4, 0, 0 },
};

void Encoder_Init(void)
{
    uint8_t i;
    for (i = 0; i < 4; i++) {
        s_enc[i].acc  = 0;
        s_enc[i].last = 0;
    }
    /* GPIO / EXTI 的初始化由 CubeMX 生成的 MX_GPIO_Init() 完成，
     * 记得把四个 A 相配成 GPIO_MODE_IT_RISING_FALLING 并勾上对应 NVIC 中断。 */
}

/* --------------------------------------------------------------------------
 * HAL 的 EXTI 回调只给「引脚号」，不给端口。
 * 这正是 app_config.h 里要求四个 A 相引脚号互不相同的原因：
 * 只要不重复，光看 GPIO_Pin 就能唯一确定是哪一路编码器。
 * -------------------------------------------------------------------------- */
void Encoder_OnExti(uint16_t gpio_pin)
{
    uint8_t i;
    for (i = 0; i < 4; i++) {
        if (s_enc[i].a_pin != gpio_pin) continue;

        /* A 相上下沿都触发时，必须同时读 A/B：
         * 正转两个边沿都是 A != B，反转两个边沿都是 A == B。
         * 只读 B 会让同一周期的两个边沿一正一负，净计数抵消。
         * 具体谁正谁负取决于电机线怎么接，反了就把 APP_ENC_FLIP_x 改 1。 */
        GPIO_PinState a = HAL_GPIO_ReadPin(s_enc[i].a_port, s_enc[i].a_pin);
        GPIO_PinState b = HAL_GPIO_ReadPin(s_enc[i].b_port, s_enc[i].b_pin);
        int32_t step = (a == b) ? -1 : 1;
        if (s_enc[i].flip) step = -step;
        s_enc[i].acc += step;
        return;
    }
}

int32_t Encoder_TakePulses(uint8_t idx)
{
    int32_t now, delta;
    if (idx >= 4) return 0;

    now   = s_enc[idx].acc;
    delta = now - s_enc[idx].last;
    s_enc[idx].last = now;
    return delta;
}
