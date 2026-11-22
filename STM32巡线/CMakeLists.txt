cmake_minimum_required(VERSION 3.16)

# ============================================================================
# 巡线小车 STM32 侧 · HAL + CMake 构建
#
# 用法（在 PowerShell 或 Git Bash 里）：
#   cmake -S . -B build -G Ninja ^
#     -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi.cmake ^
#     -DSTM32CUBE_F1_PATH="D:/STM32Cube/Repository/STM32Cube_FW_F1_V1.8.6" ^
#     -DCUBEMX_DIR="D:/projects/xunji_cube"
#   cmake --build build
#
# STM32CUBE_F1_PATH : STM32CubeF1 固件包根目录（里面要有 Drivers/）
# CUBEMX_DIR        : CubeMX 用 CMake 工具链生成的基础工程目录
#                     （里面要有 Core/Inc、Core/Src、startup_*.s、*.ld）
# ============================================================================

project(xunji_stm32 C ASM)

set(STM32CUBE_F1_PATH "" CACHE PATH "STM32CubeF1 firmware package root")
set(CUBEMX_DIR        "" CACHE PATH "CubeMX generated project root")

if(NOT STM32CUBE_F1_PATH OR NOT CUBEMX_DIR)
  message(FATAL_ERROR
    "请同时指定 -DSTM32CUBE_F1_PATH=... 和 -DCUBEMX_DIR=...\n"
    "详细说明见本目录 README.md 的「编译」一节")
endif()

set(HAL_DIR     "${STM32CUBE_F1_PATH}/Drivers/STM32F1xx_HAL_Driver")
set(CMSIS_DIR   "${STM32CUBE_F1_PATH}/Drivers/CMSIS")
set(CUBE_CORE   "${CUBEMX_DIR}/Core")

# ---- 我们自己写的应用层 ----
# 注意：Src/main_template.c 是 CubeMX 之后的对照样板，里面有示意用的 main()，
#       故意不列在这里。整个示意段用 #if 0 包住，但别把它加进编译。
set(APP_SOURCES
  Src/frame.c
  Src/mecanum.c
  Src/speed_pid.c
  Src/motor.c
  Src/encoder.c
  Src/app.c
  Src/app_callbacks.c
)

# ---- CubeMX 生成的基础层 ----
set(CUBE_SOURCES
  ${CUBE_CORE}/Src/main.c
  ${CUBE_CORE}/Src/gpio.c
  ${CUBE_CORE}/Src/usart.c
  ${CUBE_CORE}/Src/tim.c
  ${CUBE_CORE}/Src/stm32f1xx_it.c
  ${CUBE_CORE}/Src/stm32f1xx_hal_msp.c
  ${STM32CUBE_F1_PATH}/Drivers/CMSIS/Device/ST/STM32F1xx/Source/Templates/system_stm32f1xx.c
)

# ---- HAL 驱动里本项目真正用到的模块 ----
set(HAL_SOURCES
  ${HAL_DIR}/Src/stm32f1xx_hal.c
  ${HAL_DIR}/Src/stm32f1xx_hal_rcc.c
  ${HAL_DIR}/Src/stm32f1xx_hal_rcc_ex.c
  ${HAL_DIR}/Src/stm32f1xx_hal_gpio.c
  ${HAL_DIR}/Src/stm32f1xx_hal_gpio_ex.c
  ${HAL_DIR}/Src/stm32f1xx_hal_cortex.c
  ${HAL_DIR}/Src/stm32f1xx_hal_dma.c
  ${HAL_DIR}/Src/stm32f1xx_hal_uart.c
  ${HAL_DIR}/Src/stm32f1xx_hal_tim.c
  ${HAL_DIR}/Src/stm32f1xx_hal_tim_ex.c
  ${HAL_DIR}/Src/stm32f1xx_hal_pwr.c
  ${HAL_DIR}/Src/stm32f1xx_hal_flash.c
  ${HAL_DIR}/Src/stm32f1xx_hal_flash_ex.c
)

# ---- 启动文件与链接脚本（CubeMX 生成，文件名按实际改）----
file(GLOB STARTUP_ASM "${CUBEMX_DIR}/startup_stm32f103xb.s")
file(GLOB LINKER_LD   "${CUBEMX_DIR}/*.ld")
if(NOT STARTUP_ASM OR NOT LINKER_LD)
  message(FATAL_ERROR "在 CUBEMX_DIR 里没找到 startup_stm32f103xb.s 或 .ld 链接脚本")
endif()
# 只认第一个 .ld，避免多个链接脚本被拼成分号列表传给 -T
list(GET LINKER_LD 0 LINKER_LD)

add_executable(${PROJECT_NAME}.elf
  ${APP_SOURCES}
  ${CUBE_SOURCES}
  ${HAL_SOURCES}
  ${STARTUP_ASM}
)

target_include_directories(${PROJECT_NAME}.elf PRIVATE
  Inc
  ${CUBE_CORE}/Inc
  ${HAL_DIR}/Inc
  ${HAL_DIR}/Inc/Legacy
  ${CMSIS_DIR}/Device/ST/STM32F1xx/Include
  ${CMSIS_DIR}/Include
)

target_compile_definitions(${PROJECT_NAME}.elf PRIVATE
  STM32F103xB
  USE_HAL_DRIVER
)

target_compile_options(${PROJECT_NAME}.elf PRIVATE
  -mcpu=cortex-m3
  -mthumb
  -mfloat-abi=soft
  -ffunction-sections
  -fdata-sections
  -fno-common
  -Wall
  -Wextra
  $<$<CONFIG:Debug>:-O0>
  $<$<CONFIG:Debug>:-g3>
  $<$<CONFIG:Release>:-O2>
  $<$<CONFIG:Release>:-g>
)

target_link_options(${PROJECT_NAME}.elf PRIVATE
  -mcpu=cortex-m3
  -mthumb
  -mfloat-abi=soft
  -T${LINKER_LD}
  -Wl,--gc-sections
  -Wl,-Map=${PROJECT_BINARY_DIR}/${PROJECT_NAME}.map
  -specs=nano.specs
  -specs=nosys.specs
)

# 顺便产出 .hex 和 .bin，方便用 ST-Link / 串口下载
add_custom_command(TARGET ${PROJECT_NAME}.elf POST_BUILD
  COMMAND ${CMAKE_OBJCOPY} -O ihex   $<TARGET_FILE:${PROJECT_NAME}.elf> ${PROJECT_BINARY_DIR}/${PROJECT_NAME}.hex
  COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${PROJECT_NAME}.elf> ${PROJECT_BINARY_DIR}/${PROJECT_NAME}.bin
  COMMAND ${ARM_SIZE} $<TARGET_FILE:${PROJECT_NAME}.elf>
  COMMENT "生成 hex / bin 并打印体积"
)
