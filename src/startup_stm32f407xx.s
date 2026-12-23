/* ============================================================================
 * @file    startup_stm32f407xx.s
 * @brief   STM32F407ZGT6 无 crt0 极简汇编启动文件与上电纯寄存器 RAM March C- 自检
 * @details 启动流：MSP 初始化 -> 纯寄存器 March C- (SRAM & CCMRAM, 保留 .noinit)
 *          -> .data/.ccmram 拷贝 -> .kpriv/.ccmbss/.bss 清零 -> MSP 水位染色
 *          -> 写 g_ram_march_ok -> SystemInit -> main()（跳过 __libc_init_array）
 * ============================================================================ */
  .syntax unified
  .cpu cortex-m4
  .fpu fpv4-sp-d16
  .thumb

.global g_pfnVectors
.global Default_Handler

.word _sidata
.word _sdata
.word _edata
.word _siccmram
.word _sccmram
.word _eccmram
.word _skpriv
.word _ekpriv
.word _sccmbss
.word _eccmbss
.word _smsp_bottom
.word _sbss
.word _ebss

  .section .text.Reset_Handler
  .weak Reset_Handler
  .type Reset_Handler, %function
Reset_Handler:
  /* 1. 加载 CCMRAM 顶部作为特权主栈顶 MSP */
  ldr   sp, =_estack

  /* 2. IEC 60730 Class B 上电 RAM March C- 自检（纯寄存器，避开 .noinit 与 MSP 顶部） */
  ldr   r0, =0x20000000
  ldr   r1, =_snoinit
  bl    ram_march_c_range
  mov   r8, r0

  ldr   r0, =0x10000000
  ldr   r1, =_smsp_bottom
  bl    ram_march_c_range
  and   r8, r8, r0

  /* Copy initialized data from Flash (_sidata) to SRAM (_sdata.._edata) */
  ldr   r0, =_sdata
  ldr   r1, =_edata
  ldr   r2, =_sidata
  movs  r3, #0
  b     LoopCopyDataInit

CopyDataInit:
  ldr   r4, [r2, r3]
  str   r4, [r0, r3]
  adds  r3, r3, #4

LoopCopyDataInit:
  adds  r4, r0, r3
  cmp   r4, r1
  bcc   CopyDataInit

  /* Copy initialized .ccmram from Flash (_siccmram) to CCMRAM (_sccmram.._eccmram) */
  ldr   r0, =_sccmram
  ldr   r1, =_eccmram
  ldr   r2, =_siccmram
  movs  r3, #0
  b     LoopCopyCcmInit

CopyCcmInit:
  ldr   r4, [r2, r3]
  str   r4, [r0, r3]
  adds  r3, r3, #4

LoopCopyCcmInit:
  adds  r4, r0, r3
  cmp   r4, r1
  bcc   CopyCcmInit

  /* Zero-fill .kpriv segment in CCMRAM (_skpriv.._ekpriv) */
  ldr   r2, =_skpriv
  ldr   r4, =_ekpriv
  movs  r3, #0
  b     LoopFillZeroKpriv

FillZeroKpriv:
  str   r3, [r2]
  adds  r2, r2, #4

LoopFillZeroKpriv:
  cmp   r2, r4
  bcc   FillZeroKpriv

  /* Zero-fill .ccmbss segment in CCMRAM (_sccmbss.._eccmbss) */
  ldr   r2, =_sccmbss
  ldr   r4, =_eccmbss
  movs  r3, #0
  b     LoopFillZeroCcmbss

FillZeroCcmbss:
  str   r3, [r2]
  adds  r2, r2, #4

LoopFillZeroCcmbss:
  cmp   r2, r4
  bcc   FillZeroCcmbss

  /* Zero-fill .bss segment in SRAM (_sbss.._ebss; .noinit is intentionally preserved) */
  ldr   r2, =_sbss
  ldr   r4, =_ebss
  movs  r3, #0
  b     LoopFillZerobss

FillZerobss:
  str   r3, [r2]
  adds  r2, r2, #4

LoopFillZerobss:
  cmp   r2, r4
  bcc   FillZerobss

  /* Paint MSP region (_smsp_bottom .. _estack - 16) with 0xA5A55A5A for watermark probing */
  ldr   r2, =_smsp_bottom
  ldr   r4, =_estack
  subs  r4, r4, #16
  ldr   r3, =0xA5A55A5A
  b     LoopPaintMsp

PaintMsp:
  str   r3, [r2]
  adds  r2, r2, #4

LoopPaintMsp:
  cmp   r2, r4
  bcc   PaintMsp

  /* Store boot RAM March C- result into .bss global after zero-fill */
  ldr   r0, =g_ram_march_ok
  str   r8, [r0]

  /* Early system initialization (FPU + VTOR) */
  bl    SystemInit
  /* Application entry point */
  bl    main
  bx    lr
.size Reset_Handler, .-Reset_Handler

  /* 纯寄存器版 March C- 六遍读写耦合检测 [r0=起始, r1=结束) -> r0=1 通过 / 0 失败 */
  .section .text.ram_march_c_range
  .type ram_march_c_range, %function
ram_march_c_range:
  cmp   r0, r1
  bcs   march_pass
  movs  r4, #0                /* 全 0 测试图形 */
  mvn   r5, #0                /* 全 1 测试图形 (0xFFFFFFFF) */

  /* M0: 升序写 0 */
  mov   r2, r0
m_w0:
  str   r4, [r2], #4
  cmp   r2, r1
  bcc   m_w0

  /* M1: 升序读 0 并写 0xFFFFFFFF */
  mov   r2, r0
m_r0w1:
  ldr   r3, [r2]
  cmp   r3, r4
  bne   march_fail
  str   r5, [r2], #4
  cmp   r2, r1
  bcc   m_r0w1

  /* M2: 升序读 0xFFFFFFFF 并写 0 */
  mov   r2, r0
m_r1w0:
  ldr   r3, [r2]
  cmp   r3, r5
  bne   march_fail
  str   r4, [r2], #4
  cmp   r2, r1
  bcc   m_r1w0

  /* M3: 降序读 0 并写 0xFFFFFFFF */
  mov   r2, r1
m_dr0w1:
  subs  r2, r2, #4
  ldr   r3, [r2]
  cmp   r3, r4
  bne   march_fail
  str   r5, [r2]
  cmp   r2, r0
  bhi   m_dr0w1

  /* M4: 降序读 0xFFFFFFFF 并写 0 */
  mov   r2, r1
m_dr1w0:
  subs  r2, r2, #4
  ldr   r3, [r2]
  cmp   r3, r5
  bne   march_fail
  str   r4, [r2]
  cmp   r2, r0
  bhi   m_dr1w0

  /* M5: 升序读 0（核验全部单元复位归零） */
  mov   r2, r0
m_r0:
  ldr   r3, [r2], #4
  cmp   r3, r4
  bne   march_fail
  cmp   r2, r1
  bcc   m_r0

march_pass:
  movs  r0, #1
  bx    lr
march_fail:
  movs  r0, #0
  bx    lr
.size ram_march_c_range, .-ram_march_c_range

  /* 未实现中断的默认捕获死循环（防跑飞） */
  .section .text.Default_Handler,"ax",%progbits
Default_Handler:
Infinite_Loop:
  b     Infinite_Loop
.size Default_Handler, .-Default_Handler

  /* Cortex-M4 与 STM32F407 中断向量表（链接至 0x08000000） */
  .section .isr_vector,"a",%progbits
  .type g_pfnVectors, %object

g_pfnVectors:
  .word _estack
  .word Reset_Handler
  .word NMI_Handler
  .word HardFault_Handler
  .word MemManage_Handler
  .word BusFault_Handler
  .word UsageFault_Handler
  .word 0
  .word 0
  .word 0
  .word 0
  .word SVC_Handler
  .word DebugMon_Handler
  .word 0
  .word PendSV_Handler
  .word SysTick_Handler

  /* STM32F407xx External Interrupts (IRQ 0..81) */
  .word WWDG_IRQHandler                   /* 0: Window WatchDog */
  .word PVD_IRQHandler                    /* 1: PVD through EXTI Line detection */
  .word TAMP_STAMP_IRQHandler             /* 2: Tamper and TimeStamps */
  .word RTC_WKUP_IRQHandler               /* 3: RTC Wakeup */
  .word FLASH_IRQHandler                  /* 4: FLASH */
  .word RCC_IRQHandler                    /* 5: RCC */
  .word EXTI0_IRQHandler                  /* 6: EXTI Line0 */
  .word EXTI1_IRQHandler                  /* 7: EXTI Line1 */
  .word EXTI2_IRQHandler                  /* 8: EXTI Line2 */
  .word EXTI3_IRQHandler                  /* 9: EXTI Line3 */
  .word EXTI4_IRQHandler                  /* 10: EXTI Line4 */
  .word DMA1_Stream0_IRQHandler           /* 11: DMA1 Stream 0 */
  .word DMA1_Stream1_IRQHandler           /* 12: DMA1 Stream 1 */
  .word DMA1_Stream2_IRQHandler           /* 13: DMA1 Stream 2 */
  .word DMA1_Stream3_IRQHandler           /* 14: DMA1 Stream 3 */
  .word DMA1_Stream4_IRQHandler           /* 15: DMA1 Stream 4 */
  .word DMA1_Stream5_IRQHandler           /* 16: DMA1 Stream 5 */
  .word DMA1_Stream6_IRQHandler           /* 17: DMA1 Stream 6 */
  .word ADC_IRQHandler                    /* 18: ADC1, ADC2 and ADC3 */
  .word CAN1_TX_IRQHandler                /* 19: CAN1 TX */
  .word CAN1_RX0_IRQHandler               /* 20: CAN1 RX0 */
  .word CAN1_RX1_IRQHandler               /* 21: CAN1 RX1 */
  .word CAN1_SCE_IRQHandler               /* 22: CAN1 SCE */
  .word EXTI9_5_IRQHandler                /* 23: External Line[9:5] */
  .word TIM1_BRK_TIM9_IRQHandler          /* 24: TIM1 Break and TIM9 */
  .word TIM1_UP_TIM10_IRQHandler          /* 25: TIM1 Update and TIM10 */
  .word TIM1_TRG_COM_TIM11_IRQHandler     /* 26: TIM1 Trigger and Commutation and TIM11 */
  .word TIM1_CC_IRQHandler                /* 27: TIM1 Capture Compare */
  .word TIM2_IRQHandler                   /* 28: TIM2 */
  .word TIM3_IRQHandler                   /* 29: TIM3 */
  .word TIM4_IRQHandler                   /* 30: TIM4 */
  .word I2C1_EV_IRQHandler                /* 31: I2C1 Event */
  .word I2C1_ER_IRQHandler                /* 32: I2C1 Error */
  .word I2C2_EV_IRQHandler                /* 33: I2C2 Event */
  .word I2C2_ER_IRQHandler                /* 34: I2C2 Error */
  .word SPI1_IRQHandler                   /* 35: SPI1 */
  .word SPI2_IRQHandler                   /* 36: SPI2 */
  .word USART1_IRQHandler                 /* 37: USART1 */
  .word USART2_IRQHandler                 /* 38: USART2 */
  .word USART3_IRQHandler                 /* 39: USART3 */
  .word EXTI15_10_IRQHandler              /* 40: External Line[15:10] */
  .word RTC_Alarm_IRQHandler              /* 41: RTC Alarm */
  .word OTG_FS_WKUP_IRQHandler            /* 42: USB OTG FS Wakeup */
  .word TIM8_BRK_TIM12_IRQHandler         /* 43: TIM8 Break and TIM12 */
  .word TIM8_UP_TIM13_IRQHandler          /* 44: TIM8 Update and TIM13 */
  .word TIM8_TRG_COM_TIM14_IRQHandler     /* 45: TIM8 Trigger and Commutation and TIM14 */
  .word TIM8_CC_IRQHandler                /* 46: TIM8 Capture Compare */
  .word DMA1_Stream7_IRQHandler           /* 47: DMA1 Stream7 */
  .word FSMC_IRQHandler                   /* 48: FSMC */
  .word SDIO_IRQHandler                   /* 49: SDIO */
  .word TIM5_IRQHandler                   /* 50: TIM5 */
  .word SPI3_IRQHandler                   /* 51: SPI3 */
  .word UART4_IRQHandler                  /* 52: UART4 */
  .word UART5_IRQHandler                  /* 53: UART5 */
  .word TIM6_DAC_IRQHandler               /* 54: TIM6 and DAC1&2 underrun */
  .word TIM7_IRQHandler                   /* 55: TIM7 */
  .word DMA2_Stream0_IRQHandler           /* 56: DMA2 Stream 0 */
  .word DMA2_Stream1_IRQHandler           /* 57: DMA2 Stream 1 */
  .word DMA2_Stream2_IRQHandler           /* 58: DMA2 Stream 2 */
  .word DMA2_Stream3_IRQHandler           /* 59: DMA2 Stream 3 */
  .word DMA2_Stream4_IRQHandler           /* 60: DMA2 Stream 4 */
  .word ETH_IRQHandler                    /* 61: Ethernet */
  .word ETH_WKUP_IRQHandler               /* 62: Ethernet Wakeup */
  .word CAN2_TX_IRQHandler                /* 63: CAN2 TX */
  .word CAN2_RX0_IRQHandler               /* 64: CAN2 RX0 */
  .word CAN2_RX1_IRQHandler               /* 65: CAN2 RX1 */
  .word CAN2_SCE_IRQHandler               /* 66: CAN2 SCE */
  .word OTG_FS_IRQHandler                 /* 67: USB OTG FS */
  .word DMA2_Stream5_IRQHandler           /* 68: DMA2 Stream 5 */
  .word DMA2_Stream6_IRQHandler           /* 69: DMA2 Stream 6 */
  .word DMA2_Stream7_IRQHandler           /* 70: DMA2 Stream 7 */
  .word USART6_IRQHandler                 /* 71: USART6 */
  .word I2C3_EV_IRQHandler                /* 72: I2C3 Event */
  .word I2C3_ER_IRQHandler                /* 73: I2C3 Error */
  .word OTG_HS_EP1_OUT_IRQHandler         /* 74: USB OTG HS End Point 1 Out */
  .word OTG_HS_EP1_IN_IRQHandler          /* 75: USB OTG HS End Point 1 In */
  .word OTG_HS_WKUP_IRQHandler            /* 76: USB OTG HS Wakeup */
  .word OTG_HS_IRQHandler                 /* 77: USB OTG HS */
  .word DCMI_IRQHandler                   /* 78: DCMI */
  .word 0                                 /* 79: Reserved (CRYP on F417) */
  .word HASH_RNG_IRQHandler               /* 80: Hash and Rng */
  .word FPU_IRQHandler                    /* 81: FPU */

.size g_pfnVectors, .-g_pfnVectors

  .macro DEF_IRQ name
    .weak \name
    .thumb_set \name, Default_Handler
  .endm

  DEF_IRQ NMI_Handler
  DEF_IRQ HardFault_Handler
  DEF_IRQ MemManage_Handler
  DEF_IRQ BusFault_Handler
  DEF_IRQ UsageFault_Handler
  DEF_IRQ SVC_Handler
  DEF_IRQ DebugMon_Handler
  DEF_IRQ PendSV_Handler
  DEF_IRQ SysTick_Handler
  DEF_IRQ WWDG_IRQHandler
  DEF_IRQ PVD_IRQHandler
  DEF_IRQ TAMP_STAMP_IRQHandler
  DEF_IRQ RTC_WKUP_IRQHandler
  DEF_IRQ FLASH_IRQHandler
  DEF_IRQ RCC_IRQHandler
  DEF_IRQ EXTI0_IRQHandler
  DEF_IRQ EXTI1_IRQHandler
  DEF_IRQ EXTI2_IRQHandler
  DEF_IRQ EXTI3_IRQHandler
  DEF_IRQ EXTI4_IRQHandler
  DEF_IRQ DMA1_Stream0_IRQHandler
  DEF_IRQ DMA1_Stream1_IRQHandler
  DEF_IRQ DMA1_Stream2_IRQHandler
  DEF_IRQ DMA1_Stream3_IRQHandler
  DEF_IRQ DMA1_Stream4_IRQHandler
  DEF_IRQ DMA1_Stream5_IRQHandler
  DEF_IRQ DMA1_Stream6_IRQHandler
  DEF_IRQ ADC_IRQHandler
  DEF_IRQ CAN1_TX_IRQHandler
  DEF_IRQ CAN1_RX0_IRQHandler
  DEF_IRQ CAN1_RX1_IRQHandler
  DEF_IRQ CAN1_SCE_IRQHandler
  DEF_IRQ EXTI9_5_IRQHandler
  DEF_IRQ TIM1_BRK_TIM9_IRQHandler
  DEF_IRQ TIM1_UP_TIM10_IRQHandler
  DEF_IRQ TIM1_TRG_COM_TIM11_IRQHandler
  DEF_IRQ TIM1_CC_IRQHandler
  DEF_IRQ TIM2_IRQHandler
  DEF_IRQ TIM3_IRQHandler
  DEF_IRQ TIM4_IRQHandler
  DEF_IRQ I2C1_EV_IRQHandler
  DEF_IRQ I2C1_ER_IRQHandler
  DEF_IRQ I2C2_EV_IRQHandler
  DEF_IRQ I2C2_ER_IRQHandler
  DEF_IRQ SPI1_IRQHandler
  DEF_IRQ SPI2_IRQHandler
  DEF_IRQ USART1_IRQHandler
  DEF_IRQ USART2_IRQHandler
  DEF_IRQ USART3_IRQHandler
  DEF_IRQ EXTI15_10_IRQHandler
  DEF_IRQ RTC_Alarm_IRQHandler
  DEF_IRQ OTG_FS_WKUP_IRQHandler
  DEF_IRQ TIM8_BRK_TIM12_IRQHandler
  DEF_IRQ TIM8_UP_TIM13_IRQHandler
  DEF_IRQ TIM8_TRG_COM_TIM14_IRQHandler
  DEF_IRQ TIM8_CC_IRQHandler
  DEF_IRQ DMA1_Stream7_IRQHandler
  DEF_IRQ FSMC_IRQHandler
  DEF_IRQ SDIO_IRQHandler
  DEF_IRQ TIM5_IRQHandler
  DEF_IRQ SPI3_IRQHandler
  DEF_IRQ UART4_IRQHandler
  DEF_IRQ UART5_IRQHandler
  DEF_IRQ TIM6_DAC_IRQHandler
  DEF_IRQ TIM7_IRQHandler
  DEF_IRQ DMA2_Stream0_IRQHandler
  DEF_IRQ DMA2_Stream1_IRQHandler
  DEF_IRQ DMA2_Stream2_IRQHandler
  DEF_IRQ DMA2_Stream3_IRQHandler
  DEF_IRQ DMA2_Stream4_IRQHandler
  DEF_IRQ ETH_IRQHandler
  DEF_IRQ ETH_WKUP_IRQHandler
  DEF_IRQ CAN2_TX_IRQHandler
  DEF_IRQ CAN2_RX0_IRQHandler
  DEF_IRQ CAN2_RX1_IRQHandler
  DEF_IRQ CAN2_SCE_IRQHandler
  DEF_IRQ OTG_FS_IRQHandler
  DEF_IRQ DMA2_Stream5_IRQHandler
  DEF_IRQ DMA2_Stream6_IRQHandler
  DEF_IRQ DMA2_Stream7_IRQHandler
  DEF_IRQ USART6_IRQHandler
  DEF_IRQ I2C3_EV_IRQHandler
  DEF_IRQ I2C3_ER_IRQHandler
  DEF_IRQ OTG_HS_EP1_OUT_IRQHandler
  DEF_IRQ OTG_HS_EP1_IN_IRQHandler
  DEF_IRQ OTG_HS_WKUP_IRQHandler
  DEF_IRQ OTG_HS_IRQHandler
  DEF_IRQ DCMI_IRQHandler
  DEF_IRQ HASH_RNG_IRQHandler
  DEF_IRQ FPU_IRQHandler
