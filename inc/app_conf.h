/**
 * @file    app_conf.h
 * @brief   嵌入式系统综合实验集中编译开关与系统参数配置（仿 stm32f4xx_hal_conf.h 风格）
 * @details 统一管理外设模块裁剪开关、Debug/Release 模式自动策略（WDT/CCMRAM/优化）、
 *          容错机制、抗干扰寄存器周期刷新及抗攻击安全特性开关。
 */
#ifndef APP_CONF_H
#define APP_CONF_H

/* ==================== 1. 编译模式判定 (由 CMake 注入 APP_BUILD_DEBUG) ==================== */
#ifndef APP_BUILD_DEBUG
  #define APP_BUILD_DEBUG               0U
#endif

/**
 * Debug 模式 (-O0 -g3):
 *   - 自动关闭独立看门狗 (APP_ENABLE_WDT = 0)，防止单步调试时误复位
 *   - 任务栈保留在主 SRAM (APP_ENABLE_CCMRAM_STACKS = 0)，便于对比空间优化前后差异
 * Release / MinSizeRel 模式 (-Os):
 *   - 自动开启独立看门狗 (APP_ENABLE_WDT = 1) 并配置 DBGMCU 调试暂停冻结
 *   - 将 RTOS 任务栈与高频缓冲迁移至 64KB CCMRAM (APP_ENABLE_CCMRAM_STACKS = 1)
 */
#if (APP_BUILD_DEBUG == 1)
  #define APP_ENABLE_WDT                0U
  #define APP_ENABLE_WWDG               0U
  #define APP_ENABLE_CCMRAM_STACKS      0U
#else
  #define APP_ENABLE_WDT                1U
  #define APP_ENABLE_WWDG               1U
  #define APP_ENABLE_CCMRAM_STACKS      1U
#endif

/* ==================== 2. 板载外设与功能模块编译开关 ==================== */
#define APP_MODULE_LCD_ENABLED          1U  /* FSMC 4.5寸 ILI9806G 彩屏 */
#define APP_MODULE_TOUCH_ENABLED        1U  /* Soft-I2C GT5688 五点电容触摸 */
#define APP_MODULE_LED_ENABLED          1U  /* PF6/PF7/PF8 RGB 三色指示灯 */
#define APP_MODULE_BUZZER_ENABLED       1U  /* PG7 有源蜂鸣器 (非阻塞 DRV_Buzzer) */
#define APP_MUTE_BUZZER_HW              1U  /* 1=开发/HIL测试物理静音(PG7恒拉低), 0=验收演示正常发声 */
#define APP_MODULE_UART_ENABLED         1U  /* USART1 (PA9/PA10 115200) */
#define APP_MODULE_ADC_ENABLED          1U  /* ADC1 (PB0电位器/PB1光敏/片内温度/VREF) */
#define APP_MODULE_MOTOR_ENABLED        1U  /* PA6/PA7 直流电机 TIM3 20kHz PWM */
#define APP_MODULE_SERVO_ENABLED        1U  /* PB6 舵机 TIM4 50Hz PWM */
#define APP_MODULE_STEPPER_ENABLED      1U  /* PC6~PC9 四相八拍步进电机 */
#define APP_MODULE_RELAY_ENABLED        1U  /* PA4 继电器控制 */
#define APP_MODULE_IR_PHOTO_ENABLED     1U  /* PB9 红外 NEC + PB8 光电开关 EXTI */
#define APP_MODULE_RTOS_ENABLED         1U  /* Cortex-M4F 抢占式多任务内核 */

/* ==================== 3. 容错、抗干扰与抗攻击机制开关 ==================== */
#define APP_ENABLE_TMR_DATA_UNIT        1U  /* 三模冗余 (TMR) 数据单元与动态掩码保护 */
#define APP_ENABLE_REG_REFRESH          1U  /* 周期性外设关键寄存器刷新（消除只执行一次代码） */
#define APP_ENABLE_ANTI_ATTACK          1U  /* 硬件 RNG、随机延时抖动、哑操作与 CFI 校验 */
#define APP_ENABLE_MPU                  1U  /* Cortex-M4 MPU 空指针禁访问/Flash只读/SRAM W^X */
#define APP_ENABLE_CSS                  1U  /* RCC 时钟安全系统 (HSE 掉振回退 HSI) */
#define APP_ENABLE_STACK_SENTINEL       1U  /* 任务栈底 0xA5A55A5A 哨兵运行时监测 */
#define APP_ENABLE_UART_AUTH            1U  /* 串口特权指令认证与错误限速锁定 */
#define APP_ENABLE_UNPRIV_TASKS         1U  /* 业务/UI 任务运行于 Cortex-M4 非特权模式 (CONTROL=0x03) */
#define APP_ENABLE_HW_CRC               1U  /* STM32F407 硬件 CRC32 + 96-bit 芯片 UID 绑定 */
#define APP_ENABLE_ADC_DMA              1U  /* DMA2 Stream0 循环扫描 ADC1 零轮询 */
#define APP_ENABLE_UART_TX_IRQ          1U  /* TXEIE 零阻塞中断驱动串口发送 */
#define APP_ENABLE_TOUCH_INT_OPT        1U  /* PG8 空闲检测 + 50ms 心跳降频软 I2C 轮询 */
#define APP_ENABLE_UI_DIRTY_OPT         1U  /* UI 局部脏哈希重绘 + 字模 RLE 批绘制 */
#define APP_ENABLE_TMR_SCRUB            1U  /* TMR 后台轮询擦洗 */
#define APP_ENABLE_TASK_WDG             1U  /* 任务存活看门狗监控 */

/* ==================== 4. 关键时序与安全参数 ==================== */
#define APP_COLD_BOOT_DELAY_MS          300U  /* 冷启动上电稳定延时 (ms) */
#define APP_HW_SYNC_PERIOD_MS           5U    /* 唯一硬件同步入口 hw_io_sync_step() 节拍 */
#define APP_REG_REFRESH_PERIOD_MS       100U  /* 寄存器安全重刷周期 (ms) */
#define APP_IWDG_TIMEOUT_MS             2000U /* IWDG 独立看门狗超时 (~2.0s) */
#define APP_UART_AUTH_PIN               "4070"
#define APP_UART_AUTH_MAX_FAIL          3U    /* 连续认证失败 3 次锁定 */
#define APP_UART_LOCKOUT_MS             30000U

/* 高安全电子密码控制器 (VaultGuard F407) 参数 */
#define APP_VAULT_AUTO_RELOCK_MS        30000U /* 开锁后 30 s 无操作自动回锁 */
#define APP_VAULT_INPUT_TIMEOUT_MS      15000U /* 键盘输密 15 s 无操作自动清空防残留 */
#define APP_VAULT_DEFAULT_TEMP_THR      450    /* 默认散热/高温预警阈值 (45.0 ℃, 0.1℃/LSB) */

/* 空间放置属性宏：
 *   APP_KPRIV_BSS      -> CCMRAM 起始 3 KB 内核私有段（MPU Region 5: 特权 RW / 非特权 RO）
 *   APP_STACK_SECTION  -> 任务栈：MinSizeRel 迁入 32B 对齐 CCMRAM，Debug 留在主 SRAM 便于对比
 *   APP_CCM_BSS        -> CPU 专用高频清零数据（严禁放置 DMA2 缓冲区）
 *   APP_NOINIT_SECTION -> 主 SRAM 持久区，跨热复位保留，启动不清零且 March C- 跳过 */
#define APP_KPRIV_BSS        __attribute__((section(".kpriv"), aligned(4)))

#if (APP_ENABLE_CCMRAM_STACKS == 1)
  #define APP_STACK_SECTION  __attribute__((section(".ccmbss"), aligned(32)))
  #define APP_CCM_BSS        __attribute__((section(".ccmbss")))
#else
  #define APP_STACK_SECTION  __attribute__((aligned(32)))
  #define APP_CCM_BSS
#endif

#define APP_NOINIT_SECTION   __attribute__((section(".noinit"), aligned(4)))

#endif /* APP_CONF_H */
