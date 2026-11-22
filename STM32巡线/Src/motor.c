#include "motor.h"
#include "app_config.h"

/* 每个轮子的两根方向脚 */
typedef struct {
    GPIO_TypeDef *p1;
    uint16_t      i1;
    GPIO_TypeDef *p2;
    uint16_t      i2;
} DirPin_t;

static const DirPin_t s_dir[4] = {
    { APP_AIN1_PORT, APP_AIN1_PIN, APP_AIN2_PORT, APP_AIN2_PIN },
    { APP_BIN1_PORT, APP_BIN1_PIN, APP_BIN2_PORT, APP_BIN2_PIN },
    { APP_CIN1_PORT, APP_CIN1_PIN, APP_CIN2_PORT, APP_CIN2_PIN },
    { APP_DIN1_PORT, APP_DIN1_PIN, APP_DIN2_PORT, APP_DIN2_PIN },
};

static const uint32_t s_channel[4] = {
    TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3, TIM_CHANNEL_4
};

static void set_dir(uint8_t idx, uint8_t in1, uint8_t in2)
{
    HAL_GPIO_WritePin(s_dir[idx].p1, s_dir[idx].i1,
                      in1 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(s_dir[idx].p2, s_dir[idx].i2,
                      in2 ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void Motor_Init(void)
{
    HAL_TIM_PWM_Start(APP_PWM_TIM, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(APP_PWM_TIM, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(APP_PWM_TIM, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(APP_PWM_TIM, TIM_CHANNEL_4);

    /* STBY 不拉高，TB6612 会一直待机、电机不动。
     * 本车 PCB 已把 STBY 默认接高，无需 MCU 拉高，下面这行先注释掉。
     * 换了没有默认上拉的驱动板时，恢复它并解注释 app_config.h 里两个宏。 */
    // HAL_GPIO_WritePin(APP_STBY_PORT, APP_STBY_PIN, GPIO_PIN_SET);

    Motor_AllBrake();
}

//void Motor_Standby(uint8_t on)      /* 已停用：STBY 由 PCB 默认拉高 */
//{
//    HAL_GPIO_WritePin(APP_STBY_PORT, APP_STBY_PIN,
//                      on ? GPIO_PIN_RESET : GPIO_PIN_SET);
//}

void Motor_AllBrake(void)
{
    uint8_t i;
    for (i = 0; i < 4; i++) {
        __HAL_TIM_SET_COMPARE(APP_PWM_TIM, s_channel[i], 0);
        set_dir(i, 0, 0);              /* IN1=0, IN2=0 → 制动 */
    }
}

void Motor_Set(uint8_t idx, int16_t cmd)
{
    int32_t c = cmd;
    uint32_t arr;
    uint32_t ccr;

    if (idx >= 4) return;

    if (c >  APP_WHEEL_CMD_MAX) c =  APP_WHEEL_CMD_MAX;
    if (c < -APP_WHEEL_CMD_MAX) c = -APP_WHEEL_CMD_MAX;

    /* 目标值 ±300 映射到 PWM 占空比 0 ~ ARR。
     * 用运行时读 ARR，CubeMX 里改 PWM 频率不用回来改代码。 */
    arr = APP_PWM_TIM->Instance->ARR;
    ccr = (uint32_t)((c < 0 ? -c : c) * (int32_t)arr / APP_WHEEL_CMD_MAX);
    __HAL_TIM_SET_COMPARE(APP_PWM_TIM, s_channel[idx], ccr);

    if (c > 0)       set_dir(idx, 0, 1);   /* 正转 */
    else if (c < 0)  set_dir(idx, 1, 0);   /* 反转 */
    else             set_dir(idx, 0, 0);   /* 制动 */
}
