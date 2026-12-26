# ==============================================================================
# @file    arm-none-eabi-gcc.cmake
# @brief   STM32F407 裸机 / 轻量 RTOS ARM GCC 交叉编译工具链描述文件
# ==============================================================================
# 声明目标为无操作系统的通用嵌入式 ARM 平台
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)

# 编译器探测阶段只编译静态库，避免在无链接脚本时因缺失 _start 报错
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

# GNU Arm Embedded Toolchain 工具前缀
set(TOOLCHAIN_PREFIX arm-none-eabi-)

# 绑定交叉编译器与 binutils 二进制工具
set(CMAKE_C_COMPILER   ${TOOLCHAIN_PREFIX}gcc)
set(CMAKE_CXX_COMPILER ${TOOLCHAIN_PREFIX}g++)
set(CMAKE_ASM_COMPILER ${TOOLCHAIN_PREFIX}gcc)
set(CMAKE_AR           ${TOOLCHAIN_PREFIX}ar)
set(CMAKE_OBJCOPY      ${TOOLCHAIN_PREFIX}objcopy)
set(CMAKE_OBJDUMP      ${TOOLCHAIN_PREFIX}objdump)
set(CMAKE_SIZE         ${TOOLCHAIN_PREFIX}size)

# 隔离主机与目标查找路径：可执行程序从主机找，库/头文件/包仅从目标根找
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)
