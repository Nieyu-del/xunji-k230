/* ============================================================================
 * Src/main_template.c  ——  CubeMX 生成之后，照着这里把应用层接进去
 *
 * ⚠️⚠️ 这个文件【不参与编译】，绝对不要加进 CMakeLists.txt 的源文件列表。
 *    下面 #if 0 里有一份示意用的 main()，真编译进去会和 CubeMX 生成的
 *    main() 重复定义。CMakeLists.txt 的 APP_SOURCES 是显式列表，已故意
 *    不含本文件；它存在的意义只是「复制粘贴时有个准的样板」。
 *
 * 为什么不直接给一份完整能编译的 main.c：
 *    HAL_Init() / SystemClock_Config() / MX_GPIO_Init() /
 *    MX_USART2_UART_Init() / MX_TIM3_Init() / MX_TIM4_Init()
 *    这些函数体由 CubeMX 按你在图形界面里配的时钟树和引脚生成。
 *    手写一份会跟它冲突，而且分频数、引脚模式极易配错。
 *    所以这里只列「CubeMX 生成完以后，你还要手动补的那几行」。
 *
 * 关键规矩：所有补丁都必须写进 [USER CODE BEGIN ...] / [USER CODE END ...]
 * 之间。写在区外的内容，下次点 GENERATE CODE 会被 CubeMX 覆盖掉。
 * ============================================================================ */

/* 万一有人误把它加进编译，也保证这是一个合法的（空）翻译单元，
 * 且不会引入 main() 或依赖 app.h 的头文件路径。 */
typedef int app_main_template_dummy_t;

#if 0   /* ↓↓↓ 从这里往下全是示意，复制时按需摘取 ↓↓↓ */

/* ---------------------------------------------------------------------------
 * [补丁 1]  Core/Src/main.c 的头文件区
 * --------------------------------------------------------------------------- */
/* USER CODE BEGIN Includes */
#include "app.h"
/* USER CODE END Includes */


/* ---------------------------------------------------------------------------
 * [补丁 2]  main() 里，所有 MX_xxx_Init() 都跑完之后
 *
 * ⚠️ 顺序是硬要求：App_Init() 里面要用 huart2 / htim3 / htim4，
 *    还会调 HAL_UART_Receive_IT() 和 HAL_TIM_Base_Start_IT()。
 *    放在 MX_USART2_UART_Init() 之前，串口句柄还没填好，必挂。
 * --------------------------------------------------------------------------- */
int main(void)
{
    /* USER CODE BEGIN 1 */
    /* USER CODE END 1 */

    HAL_Init();                          /* CubeMX 生成，别动 */
    SystemClock_Config();                /* CubeMX 生成：SYSCLK 必须是 72MHz */
    MX_GPIO_Init();                      /* CubeMX 生成：方向脚 / STBY / 编码器 */
    MX_USART2_UART_Init();               /* CubeMX 生成：115200 8N1，PA2/PA3 */
    MX_TIM3_Init();                      /* CubeMX 生成：四路 PWM，1kHz */
    MX_TIM4_Init();                      /* CubeMX 生成：5ms 更新中断 */

    /* USER CODE BEGIN 2 */
    App_Init();                          /* ← 补这一句，位置就在这些 Init 之后 */
    /* USER CODE END 2 */

    /* USER CODE BEGIN WHILE */
    while (1)
    {
        App_Tick();                      /* ← 补这一句：查新帧 / 查超时 / 打印 */
        /* USER CODE END WHILE */
        /* USER CODE BEGIN 3 */
    }
    /* USER CODE END 3 */
}


/* ---------------------------------------------------------------------------
 * [补丁 3]  Core/Src/stm32f1xx_it.c 的六个中断入口
 *
 * 光在 CubeMX 的 NVIC 里打勾还不够：勾了会生成 IRQHandler 的空壳，
 * 但它得调用 HAL 的派发函数，HAL 才会回调到我们 app_callbacks.c 里
 * 那几个 HAL_UART_RxCpltCallback / HAL_GPIO_EXTI_Callback /
 * HAL_TIM_PeriodElapsedCallback。
 *
 * CubeMX 通常会自动生成这几行，逐个核对一遍，缺哪个补哪个：
 * --------------------------------------------------------------------------- */
void USART2_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart2);
}

void TIM4_IRQHandler(void)
{
    HAL_TIM_IRQHandler(&htim4);
}

void EXTI0_IRQHandler(void)
{
    HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_0);       /* 左前 A 相 */
}

void EXTI1_IRQHandler(void)
{
    HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_1);       /* 右前 A 相 */
}

void EXTI9_5_IRQHandler(void)
{
    HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_9);       /* 左后 A 相 */
    /* 若这一组还有别的 EXTI 在用，按实际引脚逐个补 */
}

void EXTI15_10_IRQHandler(void)
{
    HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_10);      /* 右后 A 相 */
    /* 同上 */
}

/* 注意：这两个「共用中断」里，HAL 会遍历所有挂起的线。
 * 如果同组还有别的引脚也触发了，却没在这里传给它，
 * 那条线的中断标志可能不会被清掉，表现为中断反复进入、主循环卡死。 */

#endif  /* ↑↑↑ 示意结束 ↑↑↑ */


/* ============================================================================
 * 生成完代码之后的核对清单（照着念一遍，一条都别跳）
 * ============================================================================
 *
 * [ ] 1. CubeMX 的 Project Manager → Toolchain/IDE 选的是 CMake
 * [ ] 2. 勾了「Generate peripheral initialization as a pair of '.c/.h' files
 *        per peripheral」，所以有 gpio.c / usart.c / tim.c
 * [ ] 3. Core/Inc 里有 stm32f1xx_hal_conf.h，Core/Src 里有 main.c
 * [ ] 4. 工程根目录里有 startup_stm32f103xb.s 和一个 .ld 链接脚本
 * [ ] 5. 时钟树 SYSCLK = 72MHz（TIM3/TIM4 的分频数按这个算的）
 * [ ] 6. NVIC 勾了：USART2、TIM4、EXTI0、EXTI1、EXTI9_5、EXTI15_10
 * [ ] 7. 四个 A 相配成 GPIO_MODE_IT_RISING_FALLING，B 相 GPIO_Input，都上拉
 * [ ] 8. PA8（STBY）初值 High
 * [ ] 9. [补丁 1][补丁 2] 都写进了 USER CODE 区内
 * [ ] 10. [补丁 3] 六个 IRQHandler 都有 HAL 派发调用
 * [ ] 11. CMakeLists.txt 里 CUBEMX_DIR 指向这个新工程的根目录
 * [ ] 12. STM32CUBE_F1_PATH 指向固件包（里面有 Drivers/）
 *
 * 最容易白调一晚上的三个错：
 *   - App_Init() 放到了 MX_USART2_UART_Init() 前面 → 串口句柄是空的
 *   - NVIC 忘了勾 TIM4 → 速度环一拍都不跑，车完全不动
 *   - STBY 没拉高 → TB6612 一直待机，PWM 有输出但电机不转
 *
 * 如果之后又点了一次 GENERATE CODE：USER CODE 区内的东西会保留，
 * 区外的手动改动会被覆盖。所以别在区外改任何一行。
 * ============================================================================ */
