#include "app.h"
#include "app_config.h"

/* ==========================================================================
 * HAL 的中断回调都放在这一个文件里。
 * HAL 库里的这几个函数是 __weak（弱定义），我们重新定义就会自动覆盖，
 * 不需要去改 CubeMX 生成的 stm32f1xx_it.c。
 *
 * 但 CubeMX 生成的 stm32f1xx_it.c 里，对应 IRQHandler 必须调用：
 *   HAL_UART_IRQHandler(&huart2);                    // USART2_IRQn
 *   HAL_TIM_IRQHandler(&htim4);                     // TIM4_IRQn
 *   HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_0/1/9/10);    // EXTI0/1/EXTI9_5/EXTI15_10
 * 并且在 NVIC 里勾选这六个中断、给它们合适的抢占优先级。
 * ========================================================================== */

extern volatile uint8_t g_app_rx_byte;

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
        App_OnUartByte(g_app_rx_byte);
        /* 单字节接收不会自动续上，这里必须重新武装下一次 */
        HAL_UART_Receive_IT(APP_UART, (uint8_t *)&g_app_rx_byte, 1);
    }
}

/* 串口溢出 / 噪声错误会让 HAL 停止接收，不重新武装的话车就再也不听话了 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
        HAL_UART_Receive_IT(APP_UART, (uint8_t *)&g_app_rx_byte, 1);
    }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    App_OnExti(GPIO_Pin);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM4) {
        App_SpeedTick();          /* 5ms 一次，四个速度环 */
    }
}
