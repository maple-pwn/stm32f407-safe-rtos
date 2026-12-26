# ==============================================================================
# @file    CMakeLists.txt
# @brief   野火霸天虎 STM32F407ZGT6 安全隔离多任务触控中台主构建脚本
# @details 支持 Debug (-O0 -g3, 禁 WDT) 与 MinSizeRel (-Os -flto -nostdlib,
#          全安全机制 + CCMRAM 栈迁出) 双模式构建，并在构建后自动执行
#          硬件同构 CRC32 签名回填 (.flash_crc) 与 HEX/BIN/体积报告生成。
# ==============================================================================
cmake_minimum_required(VERSION 3.22)

# 指定 ARM GCC 交叉编译工具链文件（必须在 project() 之前设置）
set(CMAKE_TOOLCHAIN_FILE "${CMAKE_CURRENT_SOURCE_DIR}/cmake/arm-none-eabi-gcc.cmake")
# 导出 compile_commands.json 供 IDE 索引与静态分析使用
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# 仅启用 C 与汇编语言（零 C++ 运行时开销）
project(stm32f407_marquee LANGUAGES C ASM)

# 输出产物与链接脚本路径定义
set(TARGET_NAME ${PROJECT_NAME})
set(ELF_FILE "${CMAKE_BINARY_DIR}/${TARGET_NAME}.elf")
set(HEX_FILE "${CMAKE_BINARY_DIR}/${TARGET_NAME}.hex")
set(BIN_FILE "${CMAKE_BINARY_DIR}/${TARGET_NAME}.bin")
set(MAP_FILE "${CMAKE_BINARY_DIR}/${TARGET_NAME}.map")
set(LINKER_SCRIPT "${CMAKE_CURRENT_SOURCE_DIR}/cmake/STM32F407ZGTx_FLASH.ld")

# Cortex-M4F 目标架构参数：Thumb-2 指令集 + 单精度硬件 FPU + 硬浮点 ABI
set(MCU_FLAGS
    -mcpu=cortex-m4
    -mthumb
    -mfpu=fpv4-sp-d16
    -mfloat-abi=hard
)

# 固件源文件清单（按启动 -> 底层运行时 -> 内核 -> 安全 -> 驱动 -> 业务 UI 层次组织）
add_executable(${TARGET_NAME}.elf
    src/startup_stm32f407xx.s
    src/system_stm32f407.c
    src/syscalls.c
    src/rtos.c
    src/mini_fmt.c
    src/drv_buzzer.c
    src/data_unit.c
    src/safety_sec.c
    src/lcd_ili9806g.c
    src/touch_gt9xx.c
    src/periph_labs.c
    src/ui_app.c
    src/main.c
)

# 私有头文件搜索目录
target_include_directories(${TARGET_NAME}.elf PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/inc
)

# 全局编译宏：主芯片型号、外部高速晶振频率 (25 MHz) 以及联动 app_conf.h 的 Debug 开关
target_compile_definitions(${TARGET_NAME}.elf PRIVATE
    STM32F407xx
    HSE_VALUE=25000000UL
    $<$<CONFIG:Debug>:APP_BUILD_DEBUG=1>
    $<$<NOT:$<CONFIG:Debug>>:APP_BUILD_DEBUG=0>
)

# 编译选项：按函数/数据独立分段以配合 --gc-sections 裁剪；开启严格告警 -Wall -Wextra
# MinSizeRel 开启 -Os 与单分区全程序链接时优化 (-flto -flto-partition=one)
target_compile_options(${TARGET_NAME}.elf PRIVATE
    ${MCU_FLAGS}
    -ffunction-sections
    -fdata-sections
    -Wall
    -Wextra
    $<$<COMPILE_LANGUAGE:C>:-std=c11>
    $<$<CONFIG:Debug>:-O0 -g3>
    $<$<CONFIG:Release>:-O2 -g>
    $<$<CONFIG:RelWithDebInfo>:-O2 -g>
    $<$<CONFIG:MinSizeRel>:-Oz -g -flto -flto-partition=one -fno-unwind-tables -fno-asynchronous-unwind-tables -fomit-frame-pointer>
)

# 关键约束：syscalls.c 实现 -nostdlib 下的独立 memcpy/memmove/memset/strlen
# 必须关闭 LTO、内建函数替换与循环模式识别，防止 -Os 把手写循环优化成自递归调用
set_source_files_properties(src/syscalls.c PROPERTIES
    COMPILE_OPTIONS "-fno-lto;-fno-builtin;-fno-tree-loop-distribute-patterns"
)

# 链接选项：指定自定义链接脚本、禁用标准库/crt0 (-nostdlib)、回收未引用段并打印内存占用
target_link_options(${TARGET_NAME}.elf PRIVATE
    ${MCU_FLAGS}
    -T${LINKER_SCRIPT}
    -nostdlib
    -Wl,--gc-sections
    -Wl,-Map=${MAP_FILE},--cref
    -Wl,--print-memory-usage
    $<$<CONFIG:MinSizeRel>:-Oz -flto -flto-partition=one>
)

# 仅链接 libgcc 以提供 64 位整数除模等 Cortex-M 底层辅助例程
target_link_libraries(${TARGET_NAME}.elf PRIVATE gcc)

# 链接脚本变动时自动触发重新链接
set_target_properties(${TARGET_NAME}.elf PROPERTIES
    LINK_DEPENDS "${LINKER_SCRIPT}"
)

# 构建后步骤：1) 导出初始 BIN -> 2) 计算硬件同构 CRC32 并回填 ELF .flash_crc
#             3) 基于已签名 ELF 重新生成最终 HEX/BIN -> 4) 输出 Berkeley 格式体积汇总
add_custom_command(TARGET ${TARGET_NAME}.elf POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${TARGET_NAME}.elf> "${BIN_FILE}"
    COMMAND uv run --no-project python "${CMAKE_CURRENT_SOURCE_DIR}/tools/patch_flash_crc.py" $<TARGET_FILE:${TARGET_NAME}.elf> "${BIN_FILE}"
    COMMAND ${CMAKE_OBJCOPY} -O ihex   $<TARGET_FILE:${TARGET_NAME}.elf> "${HEX_FILE}"
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${TARGET_NAME}.elf> "${BIN_FILE}"
    COMMAND ${CMAKE_SIZE} --format=berkeley $<TARGET_FILE:${TARGET_NAME}.elf>
    COMMENT "Signing Flash CRC32, generating HEX/BIN firmware images and printing size summary"
)

# OpenOCD + ST-LINK/V2 烧录并复位运行目标
add_custom_target(flash
    DEPENDS ${TARGET_NAME}.elf
    COMMAND openocd -f interface/stlink.cfg -f target/stm32f4x.cfg -c "program ${ELF_FILE} verify reset exit"
    COMMENT "Flashing ${TARGET_NAME}.elf to STM32F407 via OpenOCD + ST-LINK/V2"
    USES_TERMINAL
)

# st-flash 备用烧录目标（直接烧写签名后的 BIN 到 Flash 起始地址 0x08000000）
add_custom_target(flash-stlink
    DEPENDS ${TARGET_NAME}.elf
    COMMAND st-flash --reset write "${BIN_FILE}" 0x08000000
    COMMENT "Flashing ${TARGET_NAME}.bin to STM32F407 via st-flash"
    USES_TERMINAL
)
