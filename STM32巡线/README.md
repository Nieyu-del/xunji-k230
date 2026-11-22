# 巡线小车 · STM32 侧（F103C8T6 + HAL + CMake）

配套 `K230巡线/main.py`。K230 只负责看图、算三个执行量，从串口发过来；这块板子负责**把三个数拆成四个轮子的转速，并让轮子真的转到那个速度**。

协议（2026-11-12 定稿，两边必须一致）：

```
一帧： M23,100,-7\n
       ↑  ↑   ↑   ↑
      帧头 横移 前进 转向（都是 ±100 整数，0 = 不动）

M0,0,0  = 停车
200 ms 没收到合法整行 = 下位机自己停车（K230 丢线期间什么都不发）
```

---

## 一、文件清单

| 文件 | 干什么 |
| --- | --- |
| `Inc/app_config.h` | **所有可调参数都在这**：引脚、量程、翻转开关、PI 参数、调试开关 |
| `Inc/frame.h` / `Src/frame.c` | 逐字节收串口、只认 `M` 开头的整行、限幅 ±100 |
| `Inc/mecanum.h` / `Src/mecanum.c` | 麦轮逆解：3 个数 → 4 个轮子目标 |
| `Inc/motor.h` / `Src/motor.c` | 四路 PWM + 八个方向脚 + STBY，驱动两颗 TB6612 |
| `Inc/encoder.h` / `Src/encoder.c` | 编码器 A 相走外部中断数脉冲，B 相读电平定方向 |
| `Inc/speed_pid.h` / `Src/speed_pid.c` | 四个 PI 速度环（不加 D） |
| `Inc/app.h` / `Src/app.c` | 总调度：超时保护、停车、5ms 速度环节拍、调试快照 |
| `Src/app_callbacks.c` | HAL 的三个中断回调（串口 / EXTI / TIM4） |
| `Src/main_template.c` | **不参与编译**：CubeMX 生成后照着它改 `main.c` / `it.c` 的对照样板 |
| `CMakeLists.txt` | 交叉编译、产出 `.elf` / `.hex` / `.bin` |
| `cmake/arm-none-eabi.cmake` | 工具链文件 |

`frame.c`、`mecanum.c`、`speed_pid.c` 是纯逻辑，不碰硬件，可以单独在电脑上编译测试。

> ⚠️ `main_template.c` 里有示意用的 `main()`，**绝对不要加进任何源文件列表**。整个示意段用 `#if 0` 包住了，即使被误收进去也不会产生符号，但别赌。`CMakeLists.txt` 的 `APP_SOURCES` 是显式列表，已经故意不含它。

---

## 二、准备环境

1. **arm-none-eabi-gcc**（GNU Arm Embedded Toolchain，装完确保命令行能跑 `arm-none-eabi-gcc --version`）
2. **STM32CubeF1 固件包**（CubeMX 会自动下载，目录里要有 `Drivers/`）
3. **STM32CubeMX**：用它生成一个 **CMake 工具链** 的基础工程（选 `CMake` 作为 Toolchain/IDE）
4. **Ninja** 或 MinGW Make（给 `cmake -G` 用）
5. 一块 **STM32F103C8T6**、ST-Link 或串口下载工具

---

## 三、CubeMX 配置清单（照着勾，一个都不能漏）

### 3.1 系统

| 项 | 设成 |
| --- | --- |
| SYS → Debug | **Serial Wire**（保留 SWD 下载调试） |
| RCC → HSE | 外部晶振 8 MHz |
| 时钟树 | **SYSCLK = 72 MHz**，APB1/APB2 的 TIM 时钟按 CubeMX 自动值 |

> 下面 TIM 的分频数是按 72 MHz 算的。时钟树没配到 72 MHz，PWM 频率和速度环节拍都会不准。

### 3.2 串口（收 K230）

| 项 | 设成 |
| --- | --- |
| USART2 | Asynchronous，**115200 / 8 数据位 / 无校验 / 1 停止位** |
| USART2_TX | **PA2** |
| USART2_RX | **PA3** |
| NVIC | 勾 **USART2 global interrupt** |

### 3.3 PWM（四路）

TIM3 → 勾 `Internal Clock`，四个通道全设成 `PWM Generation CHx`：

| 通道 | 引脚 | 接到驱动板 |
| --- | --- | --- |
| TIM3_CH1 | PA6 | PWMA |
| TIM3_CH2 | PA7 | PWMB |
| TIM3_CH3 | PB0 | PWMC |
| TIM3_CH4 | PB1 | PWMD |

参数：**Prescaler = 71，Counter Period(ARR) = 999** → 72 MHz / 72 / 1000 = **1 kHz**（指南建议值）。

### 3.4 速度环节拍

TIM4 → `Internal Clock`，**Prescaler = 71，Counter Period = 4999** → 72 MHz / 72 / 5000 = **200 Hz = 5 ms**。
NVIC 勾 **TIM4 global interrupt**。

> 里层 5 ms、外层 K230 约 62 ms，里层比外层快十来倍，两层节奏不会撞。

### 3.5 方向脚与 STBY（普通输出）

| 引脚 | CubeMX 模式 | 接到驱动板 |
| --- | --- | --- |
| PA4 / PA5 | GPIO_Output | AIN1 / AIN2 |
| PB10 / PB11 | GPIO_Output | BIN1 / BIN2 |
| PB12 / PB13 | GPIO_Output | CIN1 / CIN2 |
| PB14 / PB15 | GPIO_Output | DIN1 / DIN2 |
| PA8 | GPIO_Output，**初值 High** | **STBY** |

> ⚠️ STBY 不拉高，TB6612 一直待机，电机一动不动。指南正文没写，但原理图把它引出来了。

**这些引脚不要设 User Label**，避免 CubeMX 生成的 `main.h` 里出现同名宏（我们的宏都带 `APP_` 前缀，本来就是为了躲开它）。

### 3.6 编码器（方案②：外部中断数脉冲）

**A 相 = 外部中断，B 相 = 普通输入，都要上拉。**

| 电机 | A 相（EXTI，上下沿都触发） | B 相（GPIO_Input） |
| --- | --- | --- |
| 1 左前 | **PA0** | PB5 |
| 2 右前 | **PA1** | PB6 |
| 3 左后 | **PA9** | PB7 |
| 4 右后 | **PA10** | PB8 |

> ⚠️ **四个 A 相的引脚号必须互不相同**（这里是 0 / 1 / 9 / 10）。F103 的 EXTI 线按引脚号分配，PA0 和 PB0 共用 EXTI0，重复了就永远只数到一路。HAL 的回调只给引脚号、不给端口，代码靠这个唯一性区分是哪一路。

A 相模式选 **`GPIO_MODE_IT_RISING_FALLING`**（上下沿都触发 = 2 倍分辨率），GPIO 上拉。

NVIC 必须勾这四个：

- `EXTI line0 interrupt`
- `EXTI line1 interrupt`
- `EXTI line[9:5] interrupts`（管 PA9）
- `EXTI line[15:10] interrupts`（管 PA10）

优先级建议（数字越小越优先）：USART2 = 0，四个 EXTI = 1，TIM4 = 2。

> PA9 / PA10 是 USART1 的脚，本项目不用 USART1。若你占用了 USART1，换别的引脚，但**仍要保证四个 A 相引脚号互不相同**，并同步改 `app_config.h`。

### 3.7 生成之后，在 CubeMX 的 `main.c` 里加两句

> 完整对照样板见 **`Src/main_template.c`**（含 `it.c` 的六个中断入口、12 条核对清单、三个最容易白调一晚上的错）。下面是最简版。

**位置是硬要求**：`App_Init()` 必须在 `MX_USART2_UART_Init()` / `MX_TIM3_Init()` / `MX_TIM4_Init()` **全部之后**，因为它要用 `huart2` / `htim3` / `htim4` 三个句柄。补丁一律写进 `USER CODE BEGIN/END` 区里，写在区外的内容下次 GENERATE CODE 会被覆盖。

```c
/* USER CODE BEGIN Includes */
#include "app.h"
/* USER CODE END Includes */

/* ... MX_GPIO_Init(); MX_USART2_UART_Init(); MX_TIM3_Init(); MX_TIM4_Init(); 之后 ... */
/* USER CODE BEGIN 2 */
App_Init();
/* USER CODE END 2 */

/* USER CODE BEGIN WHILE */
while (1)
{
    App_Tick();
    /* USER CODE END WHILE */
    /* USER CODE BEGIN 3 */
}
```

CubeMX 生成的 `stm32f1xx_it.c` 里，对应中断必须调用 HAL 的派发函数（勾选 NVIC 后 CubeMX 一般会自动生成，检查一下）：

```c
HAL_UART_IRQHandler(&huart2);                       // USART2_IRQHandler
HAL_TIM_IRQHandler(&htim4);                        // TIM4_IRQHandler
HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_0);               // EXTI0_IRQHandler
HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_1);               // EXTI1_IRQHandler
HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_9);               // EXTI9_5_IRQHandler
HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_10);              // EXTI15_10_IRQHandler
```

---

## 四、编译

```bash
cmake -S . -B build -G Ninja \
  -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi.cmake \
  -DSTM32CUBE_F1_PATH="D:/STM32Cube/Repository/STM32Cube_FW_F1_V1.8.6" \
  -DCUBEMX_DIR="D:/projects/xunji_cube"

cmake --build build
```

产物在 `build/`：`xunji_stm32.elf` / `.hex` / `.bin`，以及 `.map`。

两个变量的含义：

- `STM32CUBE_F1_PATH`：CubeMX 下载的固件包根目录（里面有 `Drivers/`）
- `CUBEMX_DIR`：CubeMX 生成的 CMake 基础工程根目录（里面有 `Core/`、`startup_stm32f103xb.s`、`*.ld`）

没装 Ninja 就把 `-G Ninja` 换成 `-G "MinGW Makefiles"`。

**也可以用 CubeMX 自己生成的 CMakeLists.txt**，只要把本目录 `Src/*.c` 全部加进它的源文件列表、`Inc/` 加进 include 路径即可，二选一别混用。

---

## 五、接线

### K230 ↔ STM32（三根 + 共地）

| K230 丝印 2 座 | STM32 | 说明 |
| --- | --- | --- |
| `T`（GPIO11 发） | **PA3**（USART2_RX） | 发的接对方的收 |
| `R`（GPIO12 收） | **PA2**（USART2_TX） | 反过来 |
| `G` | **GND** | 必须共地 |
| `V` | **不接** | 5V 双向电源脚，K230 已由 Type-C 供电 |

信号电平 **3.3V**，两边一致，直连即可。若临时用 USB-TTL 监视，务必确认它是 3.3V 电平（官方 FAQ 说超过一半的主控损坏来自外部工具 IO 电平过高）。

### STM32 ↔ 驱动板

按 3.3 / 3.5 / 3.6 三张表接。另外：

- 驱动板的 **5V / GND 排针**给 STM32 供电（若核心板吃 5V）
- 编码电机的 6P 线接板上 U38~U41 四个 XH2.54 座（PH2.0 6P → XH2.54 6P **同向**线材，指南原话）
- 电源输入 **DC005 圆孔 或 KF301 绿端子二选一**，指南用四个感叹号警告别两个都接电源

**所有 GND 汇到电池负极一点**，电机大电流不许从 K230 的地线回流。

---

## 六、上电与调试顺序（别跳）

1. **只接 STM32 + K230 的 T/R/G，不接驱动板电源、不接电机。** 烧程序，K230 发 `M23,100,-7`；在调试器里看 `Frame_GetInfo()->good_frames` 有没有涨。不涨就是串口方向接反或波特率不对。
2. 接驱动板**控制脚 + STBY**，电机**架空**。
3. 把 `app_config.h` 的 `APP_OPEN_LOOP` 改 **1**、`APP_DEBUG_PRINT` 改 **1**，重新编译。
4. 发 `M0,100,0`（四轮同速前进），看四个轮子**转向是否符合麦轮直觉**。不对就翻 `APP_FLIP_VY` / `APP_FLIP_ALL_WHEELS` / 单个 `APP_ENC_FLIP_x`，一次只改一个。
5. **标定 `APP_FULL_PULSES_PER_TICK`**：开环状态下看调试打印里的 `P=`（每 5ms 数到的脉冲）。`vy=100` 时四轮 cmd 都是 100，实际脉冲数是 `FULL/3`，所以 **FULL ≈ P × 3**。填回去，把 `APP_OPEN_LOOP` 改回 **0**。
6. **调 PI**：架空单轮，`APP_PI_KP` 从 0.5 起加到「追得快但刚开始哆嗦」就退一点；再加一点 `APP_PI_KI` 消掉「总差一点点」。四个轮子逐个看，落地带载再复调一遍。
7. 落地低速，按你定的验收顺序：**直线不脱线 → 圆弧 → S 弯**。交叉点、终点停车、避障都还封存着。

调试打印打开时，文本走 USART2 的 TX（PA2）。K230 只发不收，不会理这行字；把 USB-TTL 的 RX 并在 PA2 上，电脑串口助手设 115200 就能看到：

```
T=100,100,100,100 P=4,4,3,4 O=98,97,95,99
 ↑ 四轮目标        ↑ 实测脉冲  ↑ PI 输出
```

---

## 七、可调参数速查（全在 `app_config.h`）

| 参数 | 默认 | 什么时候动 |
| --- | --- | --- |
| `APP_FRAME_TIMEOUT_MS` | 200 | 与 K230 约定，别单独改 |
| `APP_FLIP_VX/VY/W/ALL_WHEELS` | 0 | 方向不对，架空试出来 |
| `APP_ENC_FLIP_1~4` | 0 | 某一路编码器数反了 |
| `APP_FULL_PULSES_PER_TICK` | 12.0 | **必须实测标定**，见第六节 |
| `APP_PI_KP / KI / IMAX` | 1.0 / 0.05 / 300 | 调速度环，一次只改一个 |
| `APP_OPEN_LOOP` | 0 | 只在验方向、标脉冲时开 1 |
| `APP_DEBUG_PRINT` | 0 | 要看打印时开 1 |

---

## 八、已知风险 / 这一版没做的事

### 已经处理掉的

- **主循环与 5ms 中断的共享数据竞态**：`s_wheel_cmd` / `s_pi` / `s_dbg_*` 同时被 `App_Tick` 和 `App_SpeedTick` 读写，`Frame_Take` 读的帧数据由串口中断写入，`Encoder_TakePulses` 里的 `last` 也会被两个上下文改。`app.c` 现在用「保存并恢复 PRIMASK 的短临界区」包住这些读写：可嵌套、带编译器内存屏障，关断时间只有拷几个数的量级，`snprintf` 和 GPIO 操作一律在区外。`frame.c` / `mecanum.c` / `speed_pid.c` 保持纯逻辑，没引入 CMSIS 依赖，仍可单独在 PC 上测。
- **`STM32F103C8T6` 定时器不够的问题**：按你选的方案②，四个编码器 A 相走外部中断，TIM1~TIM4 全留给 PWM 和速度环节拍，不用换 F103VET6。

### 还欠着的

- **K230 侧 A 级 4 条仍按你要求没动**：丢线期间它什么都不发，靠这里的 200ms 超时兜住；`main.py` 里 PID 输出虽已限幅 ±100，注释里 `move_x/move_turn` 与执行量的说法仍不一致，写协议时按本文件为准。
- **PWM 死区没做**：给电机的劲太小时轮子可能压根不转，落地发现「低速不动」再在 `Motor_Set` 里加最小占空比。
- **编码器是 2 倍解码**（A 相上下沿）。要 4 倍得把 B 相也接 EXTI，但那样要占 16 条中断线，第一版不做。
- **没有独立的急停 / 看门狗**。正式上赛道前建议加独立看门狗和物理急停开关。
- **PI 用 float**，F103 没有硬件浮点，是软件算的；5ms 跑 4 个环开销很小，但若以后把周期压到 1ms 要重新算账。
- **没有回读给 K230**（无 ACK）。K230 只管发，STM32 收到就执行，K230 不知道电机有没有真的动。
- 麦轮逆解是**归一化**的，没用真实轮距 / 轮半径。K230 发的三个数是 ±100 的执行量，不是物理量，所以先不含量纲；以后要精确里程再加几何量。

---

## 九、出问题先查这几条

| 现象 | 先查 |
| --- | --- |
| 电机一动不动 | STBY 有没有拉高；驱动板电源输入只接了一个吗；电池电压够不够 12V |
| 串口一个数都收不到 | T/R 有没有交叉；有没有共地；波特率 115200；NVIC 里 USART2 中断勾没勾 |
| 只有一路编码器有数 | 四个 A 相引脚号是不是重复了；四个 EXTI NVIC 是不是都勾了 |
| 车往反方向越修越偏 | 翻 `APP_FLIP_*`；K230 侧方向也要一起验 |
| 轮子时快时慢、一顿一顿 | TIM4 是不是 5ms；`APP_FULL_PULSES_PER_TICK` 标定对不对；PI 的 P 是不是太大 |
| 通信断线后车还往前冲 | `APP_FRAME_TIMEOUT_MS` 有没有被改大；`Frame_LastOkMs()` 有没有在正常帧里刷新 |
| 编译报找不到 `stm32f1xx_hal_conf.h` | `CUBEMX_DIR` 指错，或 CubeMX 没勾 CMake 工具链 |

---

## 十、变更记录

### 2026-11-14

| 文件 | 改了什么 |
| --- | --- |
| `Src/app.c` | 补完上次被打断的并发加固：新增 `app_irq_save/restore`，`force_stop()`、`App_Tick()` 的取帧/逆解/超时判断、调试打印快照、`App_DebugSnapshot()` 全部进临界区；原来的注释只写了「要关中断」但代码没做，现在对齐了 |
| `Src/main_template.c` | **新增**，不参与编译。CubeMX 生成后 `main.c` / `stm32f1xx_it.c` 的集成对照样板，含 12 条核对清单 |
| `README.md` | 文件清单、3.7 节指向样板、第八节补「已处理 / 还欠着」、本节 |

工程目录结构不变：应用源码留在 `STM32巡线\`，CubeMX 生成的基础工程单独放纯英文路径（如 `C:\Users\Test\Desktop\xunji_cube`），靠 `CMakeLists.txt` 的 `CUBEMX_DIR` 关联。两者不要混进同一个目录。
