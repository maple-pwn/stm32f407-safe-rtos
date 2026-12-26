/**
 * @file    stm32f407xx_min.h
 * @brief   STM32F407ZGT6 零 HAL 极简寄存器映射、位域宏与 GPIO/NVIC 内联辅助库
 * @details 依据 ST 官方 RM0090 参考手册手工整理，仅保留本工程实际用到的片上外设与
 *          Cortex-M4 内核外设定义，消除 STM32 HAL 库带来的体积膨胀。
 */
#ifndef STM32F407XX_MIN_H
#define STM32F407XX_MIN_H

#include <stdint.h>

#define __IO volatile /* 易失性寄存器限定符，禁止编译器缓存或重排读写 */

/* ==================== 存储器与外设基地址 (RM0090 Table 1) ==================== */
#define FLASH_BASE            0x08000000UL             /* 片内主 Flash 起始地址 (1 MB) */
#define PERIPH_BASE           0x40000000UL             /* 片上外设总基址 */
#define APB1PERIPH_BASE       (PERIPH_BASE + 0x00000000UL) /* APB1 低速外设总线 (最高 42 MHz) */
#define APB2PERIPH_BASE       (PERIPH_BASE + 0x00010000UL) /* APB2 高速外设总线 (最高 84 MHz) */
#define AHB1PERIPH_BASE       (PERIPH_BASE + 0x00020000UL) /* AHB1 外设总线 (最高 168 MHz) */

#define TIM2_BASE             (APB1PERIPH_BASE + 0x0000UL)
#define TIM3_BASE             (APB1PERIPH_BASE + 0x0400UL)
#define TIM4_BASE             (APB1PERIPH_BASE + 0x0800UL)
#define TIM5_BASE             (APB1PERIPH_BASE + 0x0C00UL)
#define TIM14_BASE            (APB1PERIPH_BASE + 0x2000UL)
#define WWDG_BASE             (APB1PERIPH_BASE + 0x2C00UL)
#define IWDG_BASE             (APB1PERIPH_BASE + 0x3000UL)
#define PWR_BASE              (APB1PERIPH_BASE + 0x7000UL)

#define USART1_BASE           (APB2PERIPH_BASE + 0x1000UL)
#define ADC1_BASE             (APB2PERIPH_BASE + 0x2000UL)
#define ADC_COMMON_BASE       (APB2PERIPH_BASE + 0x2300UL)
#define SYSCFG_BASE           (APB2PERIPH_BASE + 0x3800UL)
#define EXTI_BASE             (APB2PERIPH_BASE + 0x3C00UL)

#define GPIOA_BASE            (AHB1PERIPH_BASE + 0x0000UL)
#define GPIOB_BASE            (AHB1PERIPH_BASE + 0x0400UL)
#define GPIOC_BASE            (AHB1PERIPH_BASE + 0x0800UL)
#define GPIOD_BASE            (AHB1PERIPH_BASE + 0x0C00UL)
#define GPIOE_BASE            (AHB1PERIPH_BASE + 0x1000UL)
#define GPIOF_BASE            (AHB1PERIPH_BASE + 0x1400UL)
#define GPIOG_BASE            (AHB1PERIPH_BASE + 0x1800UL)
#define GPIOH_BASE            (AHB1PERIPH_BASE + 0x1C00UL)
#define GPIOI_BASE            (AHB1PERIPH_BASE + 0x2000UL)

#define CRC_BASE              (AHB1PERIPH_BASE + 0x3000UL)
#define RCC_BASE              (AHB1PERIPH_BASE + 0x3800UL)
#define FLASH_R_BASE          (AHB1PERIPH_BASE + 0x3C00UL)
#define DMA2_BASE             (AHB1PERIPH_BASE + 0x6400UL)
#define DMA2_Stream0_BASE     (DMA2_BASE + 0x010UL)
#define DMA2_Stream6_BASE     (DMA2_BASE + 0x0A0UL)

#define CHIP_UID_BASE         0x1FFF7A10UL /* 芯片出厂 96-bit 唯一序列号 UID 首址（用于 CRC 绑定与挑战码） */
#define RNG_BASE              0x50060800UL /* AHB2 硬件真随机数发生器基址 */
#define FSMC_Bank1_R_BASE     0xA0000000UL /* FSMC Bank1 控制/通用时序寄存器基址 (BTCR) */
#define FSMC_Bank1E_R_BASE    0xA0000104UL /* FSMC Bank1 扩展写时序寄存器基址 (BWTR) */

/* Cortex-M4 内核私有外设基地址 (PPB: 0xE0000000..0xE00FFFFF) */
#define SYSTICK_BASE          0xE000E010UL /* SysTick 24-bit 滴答定时器 */
#define NVIC_BASE             0xE000E100UL /* 嵌套向量中断控制器 */
#define SCB_BASE              0xE000ED00UL /* 系统控制块 (CPUID/VTOR/SHP/SHCSR/CFSR) */
#define MPU_BASE              0xE000ED90UL /* 8 区域内存保护单元 */
#define DBGMCU_BASE           0xE0042000UL /* 调试冻结与低功耗调试控制 */
#define COREDEBUG_DHCSR       (*(__IO uint32_t *)0xE000EDF0UL) /* 调试停机控制/状态寄存器 */
#define COREDEBUG_DEMCR       (*(__IO uint32_t *)0xE000EDFCUL) /* 调试异常与监视使能 (TRCENA=bit24) */
#define DWT_CTRL              (*(__IO uint32_t *)0xE0001000UL) /* DWT 控制寄存器 (CYCCNTENA=bit0) */
#define DWT_CYCCNT            (*(__IO uint32_t *)0xE0001004UL) /* 32-bit 周期计数器 (168MHz, ~5.95ns/tick) */

/* ==================== 外设寄存器结构体定义 ==================== */
/* GPIO 通用输入输出端口 */
typedef struct {
    __IO uint32_t MODER;
    __IO uint32_t OTYPER;
    __IO uint32_t OSPEEDR;
    __IO uint32_t PUPDR;
    __IO uint32_t IDR;
    __IO uint32_t ODR;
    __IO uint32_t BSRR;
    __IO uint32_t LCKR;
    __IO uint32_t AFR[2];
} GPIO_TypeDef;

typedef struct {
    __IO uint32_t CR;            /* 0x00 */
    __IO uint32_t PLLCFGR;       /* 0x04 */
    __IO uint32_t CFGR;          /* 0x08 */
    __IO uint32_t CIR;           /* 0x0C */
    __IO uint32_t AHB1RSTR;      /* 0x10 */
    __IO uint32_t AHB2RSTR;      /* 0x14 */
    __IO uint32_t AHB3RSTR;      /* 0x18 */
    uint32_t      RESERVED0;     /* 0x1C */
    __IO uint32_t APB1RSTR;      /* 0x20 */
    __IO uint32_t APB2RSTR;      /* 0x24 */
    uint32_t      RESERVED1[2];  /* 0x28..0x2C */
    __IO uint32_t AHB1ENR;       /* 0x30 */
    __IO uint32_t AHB2ENR;       /* 0x34 */
    __IO uint32_t AHB3ENR;       /* 0x38 */
    uint32_t      RESERVED2;     /* 0x3C */
    __IO uint32_t APB1ENR;       /* 0x40 */
    __IO uint32_t APB2ENR;       /* 0x44 */
    uint32_t      RESERVED3[2];  /* 0x48..0x4C */
    __IO uint32_t AHB1LPENR;     /* 0x50 */
    __IO uint32_t AHB2LPENR;     /* 0x54 */
    __IO uint32_t AHB3LPENR;     /* 0x58 */
    uint32_t      RESERVED4;     /* 0x5C */
    __IO uint32_t APB1LPENR;     /* 0x60 */
    __IO uint32_t APB2LPENR;     /* 0x64 */
    uint32_t      RESERVED5[2];  /* 0x68..0x6C */
    __IO uint32_t BDCR;          /* 0x70 */
    __IO uint32_t CSR;           /* 0x74 */
} RCC_TypeDef;

typedef struct {
    __IO uint32_t CR;
    __IO uint32_t CFR;
    __IO uint32_t SR;
} WWDG_TypeDef;

typedef struct {
    __IO uint32_t KR;
    __IO uint32_t PR;
    __IO uint32_t RLR;
    __IO uint32_t SR;
} IWDG_TypeDef;

typedef struct {
    __IO uint32_t DR;
    __IO uint8_t  IDR;
    uint8_t       RESERVED0;
    uint16_t      RESERVED1;
    __IO uint32_t CR;
} CRC_TypeDef;

typedef struct {
    __IO uint32_t LISR;
    __IO uint32_t HISR;
    __IO uint32_t LIFCR;
    __IO uint32_t HIFCR;
} DMA_TypeDef;

typedef struct {
    __IO uint32_t CR;
    __IO uint32_t NDTR;
    __IO uint32_t PAR;
    __IO uint32_t M0AR;
    __IO uint32_t M1AR;
    __IO uint32_t FCR;
} DMA_Stream_TypeDef;

typedef struct {
    __IO uint32_t CR;
    __IO uint32_t SR;
    __IO uint32_t DR;
} RNG_TypeDef;

typedef struct {
    __IO uint32_t TYPE;
    __IO uint32_t CTRL;
    __IO uint32_t RNR;
    __IO uint32_t RBAR;
    __IO uint32_t RASR;
} MPU_Type;

typedef struct {
    __IO uint32_t IDCODE;
    __IO uint32_t CR;
    __IO uint32_t APB1_FZ;
    __IO uint32_t APB2_FZ;
} DBGMCU_TypeDef;

typedef struct {
    __IO uint32_t ACR;
    __IO uint32_t KEYR;
    __IO uint32_t OPTKEYR;
    __IO uint32_t SR;
    __IO uint32_t CR;
    __IO uint32_t OPTCR;
} FLASH_TypeDef;

typedef struct {
    __IO uint32_t CR;
    __IO uint32_t CSR;
} PWR_TypeDef;

typedef struct {
    __IO uint32_t BTCR[8];
} FSMC_Bank1_TypeDef;

typedef struct {
    __IO uint32_t BWTR[7];
} FSMC_Bank1E_TypeDef;

typedef struct {
    __IO uint32_t SR;
    __IO uint32_t DR;
    __IO uint32_t BRR;
    __IO uint32_t CR1;
    __IO uint32_t CR2;
    __IO uint32_t CR3;
    __IO uint32_t GTPR;
} USART_TypeDef;

typedef struct {
    __IO uint32_t SR;
    __IO uint32_t CR1;
    __IO uint32_t CR2;
    __IO uint32_t SMPR1;
    __IO uint32_t SMPR2;
    __IO uint32_t JOFR1;
    __IO uint32_t JOFR2;
    __IO uint32_t JOFR3;
    __IO uint32_t JOFR4;
    __IO uint32_t HTR;
    __IO uint32_t LTR;
    __IO uint32_t SQR1;
    __IO uint32_t SQR2;
    __IO uint32_t SQR3;
    __IO uint32_t JSQR;
    __IO uint32_t JDR1;
    __IO uint32_t JDR2;
    __IO uint32_t JDR3;
    __IO uint32_t JDR4;
    __IO uint32_t DR;
} ADC_TypeDef;

typedef struct {
    __IO uint32_t CSR;
    __IO uint32_t CCR;
    __IO uint32_t CDR;
} ADC_Common_TypeDef;

typedef struct {
    __IO uint32_t CR1;
    __IO uint32_t CR2;
    __IO uint32_t SMCR;
    __IO uint32_t DIER;
    __IO uint32_t SR;
    __IO uint32_t EGR;
    __IO uint32_t CCMR1;
    __IO uint32_t CCMR2;
    __IO uint32_t CCER;
    __IO uint32_t CNT;
    __IO uint32_t PSC;
    __IO uint32_t ARR;
    __IO uint32_t RCR;
    __IO uint32_t CCR1;
    __IO uint32_t CCR2;
    __IO uint32_t CCR3;
    __IO uint32_t CCR4;
    __IO uint32_t BDTR;
    __IO uint32_t DCR;
    __IO uint32_t DMAR;
} TIM_TypeDef;

typedef struct {
    __IO uint32_t MEMRMP;
    __IO uint32_t PMC;
    __IO uint32_t EXTICR[4];
    uint32_t      RESERVED[2];
    __IO uint32_t CMPCR;
} SYSCFG_TypeDef;

typedef struct {
    __IO uint32_t IMR;
    __IO uint32_t EMR;
    __IO uint32_t RTSR;
    __IO uint32_t FTSR;
    __IO uint32_t SWIER;
    __IO uint32_t PR;
} EXTI_TypeDef;

typedef struct {
    __IO uint32_t CTRL;
    __IO uint32_t LOAD;
    __IO uint32_t VAL;
    __IO uint32_t CALIB;
} SysTick_Type;

typedef struct {
    __IO uint32_t ISER[8];
    uint32_t      RESERVED0[24];
    __IO uint32_t ICER[8];
    uint32_t      RESERVED1[24];
    __IO uint32_t ISPR[8];
    uint32_t      RESERVED2[24];
    __IO uint32_t ICPR[8];
    uint32_t      RESERVED3[24];
    __IO uint32_t IABR[8];
    uint32_t      RESERVED4[56];
    __IO uint8_t  IP[240];
} NVIC_Type;

typedef struct {
    __IO uint32_t CPUID;
    __IO uint32_t ICSR;
    __IO uint32_t VTOR;
    __IO uint32_t AIRCR;
    __IO uint32_t SCR;
    __IO uint32_t CCR;
    __IO uint8_t  SHP[12];
    __IO uint32_t SHCSR;
    __IO uint32_t CFSR;
    __IO uint32_t HFSR;
    __IO uint32_t DFSR;
    __IO uint32_t MMFAR;
    __IO uint32_t BFAR;
    __IO uint32_t AFSR;
    __IO uint32_t PFR[2];
    __IO uint32_t DFR;
    __IO uint32_t ADR;
    __IO uint32_t MMFR[4];
    __IO uint32_t ISAR[5];
    uint32_t      RESERVED0[5];
    __IO uint32_t CPACR;
} SCB_Type;

/* ==================== Peripheral Instances ==================== */
#define GPIOA       ((GPIO_TypeDef *)GPIOA_BASE)
#define GPIOB       ((GPIO_TypeDef *)GPIOB_BASE)
#define GPIOC       ((GPIO_TypeDef *)GPIOC_BASE)
#define GPIOD       ((GPIO_TypeDef *)GPIOD_BASE)
#define GPIOE       ((GPIO_TypeDef *)GPIOE_BASE)
#define GPIOF       ((GPIO_TypeDef *)GPIOF_BASE)
#define GPIOG       ((GPIO_TypeDef *)GPIOG_BASE)
#define GPIOH       ((GPIO_TypeDef *)GPIOH_BASE)
#define GPIOI       ((GPIO_TypeDef *)GPIOI_BASE)

#define RCC         ((RCC_TypeDef *)RCC_BASE)
#define CRC         ((CRC_TypeDef *)CRC_BASE)
#define DMA2        ((DMA_TypeDef *)DMA2_BASE)
#define DMA2_Stream0 ((DMA_Stream_TypeDef *)DMA2_Stream0_BASE)
#define DMA2_Stream6 ((DMA_Stream_TypeDef *)DMA2_Stream6_BASE)
#define FLASH       ((FLASH_TypeDef *)FLASH_R_BASE)
#define PWR         ((PWR_TypeDef *)PWR_BASE)
#define WWDG        ((WWDG_TypeDef *)WWDG_BASE)
#define IWDG        ((IWDG_TypeDef *)IWDG_BASE)
#define RNG         ((RNG_TypeDef *)RNG_BASE)
#define FSMC_Bank1  ((FSMC_Bank1_TypeDef *)FSMC_Bank1_R_BASE)
#define FSMC_Bank1E ((FSMC_Bank1E_TypeDef *)FSMC_Bank1E_R_BASE)
#define USART1      ((USART_TypeDef *)USART1_BASE)
#define ADC1        ((ADC_TypeDef *)ADC1_BASE)
#define ADC_COMMON  ((ADC_Common_TypeDef *)ADC_COMMON_BASE)
#define TIM2        ((TIM_TypeDef *)TIM2_BASE)
#define TIM3        ((TIM_TypeDef *)TIM3_BASE)
#define TIM4        ((TIM_TypeDef *)TIM4_BASE)
#define TIM5        ((TIM_TypeDef *)TIM5_BASE)
#define TIM14       ((TIM_TypeDef *)TIM14_BASE)
#define SYSCFG      ((SYSCFG_TypeDef *)SYSCFG_BASE)
#define EXTI        ((EXTI_TypeDef *)EXTI_BASE)
#define SysTick     ((SysTick_Type *)SYSTICK_BASE)
#define NVIC        ((NVIC_Type *)NVIC_BASE)
#define SCB         ((SCB_Type *)SCB_BASE)
#define MPU         ((MPU_Type *)MPU_BASE)
#define DBGMCU      ((DBGMCU_TypeDef *)DBGMCU_BASE)

/* ==================== Bit Definitions ==================== */
/* RCC_CR */
#define RCC_CR_HSION            (1UL << 0)
#define RCC_CR_HSIRDY           (1UL << 1)
#define RCC_CR_HSEON            (1UL << 16)
#define RCC_CR_HSERDY           (1UL << 17)
#define RCC_CR_CSSON            (1UL << 19)
#define RCC_CR_PLLON            (1UL << 24)
#define RCC_CR_PLLRDY           (1UL << 25)

/* RCC_CIR */
#define RCC_CIR_CSSF            (1UL << 7)
#define RCC_CIR_CSSC            (1UL << 23)

/* RCC_CSR */
#define RCC_CSR_LSION           (1UL << 0)
#define RCC_CSR_LSIRDY          (1UL << 1)
#define RCC_CSR_RMVF            (1UL << 24)
#define RCC_CSR_BORRSTF         (1UL << 25)
#define RCC_CSR_PINRSTF         (1UL << 26)
#define RCC_CSR_PORRSTF         (1UL << 27)
#define RCC_CSR_SFTRSTF         (1UL << 28)
#define RCC_CSR_IWDGRSTF        (1UL << 29)
#define RCC_CSR_WWDGRSTF        (1UL << 30)
#define RCC_CSR_LPWRRSTF        (1UL << 31)

/* RCC_PLLCFGR */
#define RCC_PLLCFGR_PLLSRC_HSE  (1UL << 22)

/* RCC_CFGR */
#define RCC_CFGR_SW_Msk         (0x3UL << 0)
#define RCC_CFGR_SW_HSI         (0x0UL << 0)
#define RCC_CFGR_SW_HSE         (0x1UL << 0)
#define RCC_CFGR_SW_PLL         (0x2UL << 0)
#define RCC_CFGR_SWS_Msk        (0x3UL << 2)
#define RCC_CFGR_SWS_PLL        (0x2UL << 2)
#define RCC_CFGR_HPRE_DIV1      (0x0UL << 4)
#define RCC_CFGR_PPRE1_DIV4     (0x5UL << 10)
#define RCC_CFGR_PPRE2_DIV2     (0x4UL << 13)

/* RCC_AHB1ENR */
#define RCC_AHB1ENR_GPIOAEN     (1UL << 0)
#define RCC_AHB1ENR_GPIOBEN     (1UL << 1)
#define RCC_AHB1ENR_GPIOCEN     (1UL << 2)
#define RCC_AHB1ENR_GPIODEN     (1UL << 3)
#define RCC_AHB1ENR_GPIOEEN     (1UL << 4)
#define RCC_AHB1ENR_GPIOFEN     (1UL << 5)
#define RCC_AHB1ENR_GPIOGEN     (1UL << 6)
#define RCC_AHB1ENR_GPIOHEN     (1UL << 7)
#define RCC_AHB1ENR_GPIOIEN     (1UL << 8)
#define RCC_AHB1ENR_CRCEN       (1UL << 12)
#define RCC_AHB1ENR_DMA2EN      (1UL << 22)

/* RCC_AHB2ENR */
#define RCC_AHB2ENR_RNGEN       (1UL << 6)

/* RCC_AHB3ENR */
#define RCC_AHB3ENR_FSMCEN      (1UL << 0)

/* RCC_APB1ENR */
#define RCC_APB1ENR_TIM2EN      (1UL << 0)
#define RCC_APB1ENR_TIM3EN      (1UL << 1)
#define RCC_APB1ENR_TIM4EN      (1UL << 2)
#define RCC_APB1ENR_TIM5EN      (1UL << 3)
#define RCC_APB1ENR_TIM14EN     (1UL << 8)
#define RCC_APB1ENR_WWDGEN      (1UL << 11)
#define RCC_APB1ENR_PWREN       (1UL << 28)

/* RCC_APB2ENR */
#define RCC_APB2ENR_USART1EN    (1UL << 4)
#define RCC_APB2ENR_ADC1EN      (1UL << 8)
#define RCC_APB2ENR_SYSCFGEN    (1UL << 14)

/* PWR_CR & PWR_CSR */
#define PWR_CR_PVDE             (1UL << 4)
#define PWR_CR_PLS_2V9          (7UL << 5)
#define PWR_CR_VOS              (1UL << 14)
#define PWR_CSR_PVDO            (1UL << 2)

/* FLASH_ACR */
#define FLASH_ACR_LATENCY_5WS   (5UL << 0)
#define FLASH_ACR_PRFTEN        (1UL << 8)
#define FLASH_ACR_ICEN          (1UL << 9)
#define FLASH_ACR_DCEN          (1UL << 10)

/* SysTick_CTRL */
#define SYSTICK_CTRL_ENABLE     (1UL << 0)
#define SYSTICK_CTRL_TICKINT    (1UL << 1)
#define SYSTICK_CTRL_CLKSOURCE  (1UL << 2)

/* SCB_ICSR */
#define SCB_ICSR_PENDSVSET      (1UL << 28)

/* SCB_SHCSR */
#define SCB_SHCSR_MEMFAULTENA   (1UL << 16)
#define SCB_SHCSR_BUSFAULTENA   (1UL << 17)
#define SCB_SHCSR_USGFAULTENA   (1UL << 18)

/* RNG */
#define RNG_CR_RNGEN            (1UL << 2)
#define RNG_SR_DRDY             (1UL << 0)
#define RNG_SR_CECS             (1UL << 1)
#define RNG_SR_SECS             (1UL << 2)
#define RNG_SR_CEIS             (1UL << 5)
#define RNG_SR_SEIS             (1UL << 6)

/* DBGMCU */
#define DBGMCU_APB1_FZ_WWDG_STOP (1UL << 11)
#define DBGMCU_APB1_FZ_IWDG_STOP (1UL << 12)

/* USART */
#define USART_SR_RXNE           (1UL << 5)
#define USART_SR_TC             (1UL << 6)
#define USART_SR_TXE            (1UL << 7)
#define USART_CR1_RE            (1UL << 2)
#define USART_CR1_TE            (1UL << 3)
#define USART_CR1_RXNEIE        (1UL << 5)
#define USART_CR1_TXEIE         (1UL << 7)
#define USART_CR1_UE            (1UL << 13)

/* ADC */
#define ADC_SR_EOC              (1UL << 1)
#define ADC_SR_OVR              (1UL << 5)
#define ADC_CR1_SCAN            (1UL << 8)
#define ADC_CR2_ADON            (1UL << 0)
#define ADC_CR2_CONT            (1UL << 1)
#define ADC_CR2_DMA             (1UL << 8)
#define ADC_CR2_DDS             (1UL << 9)
#define ADC_CR2_SWSTART         (1UL << 30)
#define ADC_CCR_ADCPRE_DIV4     (1UL << 16)
#define ADC_CCR_TSVREFE         (1UL << 23)

/* NVIC 中断号 (对应 startup_stm32f407xx.s 向量表 IRQ 编号) */
#define PVD_IRQn                1U  /* 电源电压监控 PVD (EXTI Line 16) */
#define EXTI9_5_IRQn            23U /* 外部中断线 5~9 (本工程用于 PB8 光电 / PB9 红外) */
#define USART1_IRQn             37U /* 串口 1 全局中断 (RXNEIE/TXEIE) */
#define DMA2_Stream6_IRQn       69U /* DMA2 Stream6 中断 (LCD 异步填充完成) */

/* 使能指定外部 IRQ 中断线 */
static inline void nvic_enable_irq(uint32_t irqn)
{
    NVIC->ISER[irqn >> 5] = (1UL << (irqn & 0x1FU));
}

/* 设置指定 IRQ 抢占优先级 (STM32F407 仅高 4 bit 有效，0 最高，15 最低) */
static inline void nvic_set_priority(uint32_t irqn, uint8_t prio_4bit)
{
    NVIC->IP[irqn] = (uint8_t)(prio_4bit << 4);
}

/* 触发内核系统软件复位 (写 VECTKEY=0x5FA 与 SYSRESETREQ=bit2，保留 PRIGROUP) */
static inline void nvic_system_reset(void)
{
    __asm volatile ("dsb" ::: "memory");
    SCB->AIRCR = (0x5FAUL << 16) | (SCB->AIRCR & (7UL << 8)) | (1UL << 2);
    __asm volatile ("dsb" ::: "memory");
    for (;;) {
        __asm volatile ("nop");
    }
}

/* 配置 GPIO 引脚为复用功能 (AF0..AF15，推挽模式) */
static inline void gpio_set_af(GPIO_TypeDef *port, uint8_t pin, uint8_t af, uint8_t speed, uint8_t pupd)
{
    uint32_t shift2 = (uint32_t)pin * 2U;
    uint32_t af_idx = pin >> 3;
    uint32_t af_sh  = ((uint32_t)pin & 7U) * 4U;

    port->MODER   = (port->MODER   & ~(0x3UL << shift2)) | (0x2UL << shift2);
    port->OTYPER &= ~(1UL << pin);
    port->OSPEEDR = (port->OSPEEDR & ~(0x3UL << shift2)) | ((uint32_t)speed << shift2);
    port->PUPDR   = (port->PUPDR   & ~(0x3UL << shift2)) | ((uint32_t)pupd  << shift2);
    port->AFR[af_idx] = (port->AFR[af_idx] & ~(0xFUL << af_sh)) | ((uint32_t)af << af_sh);
}

/* 配置 GPIO 引脚为通用输出 (otype: 0=推挽, 1=开漏) */
static inline void gpio_set_output(GPIO_TypeDef *port, uint8_t pin, uint8_t otype, uint8_t speed, uint8_t pupd)
{
    uint32_t shift2 = (uint32_t)pin * 2U;
    port->MODER   = (port->MODER   & ~(0x3UL << shift2)) | (0x1UL << shift2);
    if (otype) { port->OTYPER |= (1UL << pin); } else { port->OTYPER &= ~(1UL << pin); }
    port->OSPEEDR = (port->OSPEEDR & ~(0x3UL << shift2)) | ((uint32_t)speed << shift2);
    port->PUPDR   = (port->PUPDR   & ~(0x3UL << shift2)) | ((uint32_t)pupd  << shift2);
}

/* 配置 GPIO 引脚为通用输入 (pupd: 0=浮空, 1=上拉, 2=下拉) */
static inline void gpio_set_input(GPIO_TypeDef *port, uint8_t pin, uint8_t pupd)
{
    uint32_t shift2 = (uint32_t)pin * 2U;
    port->MODER &= ~(0x3UL << shift2);
    port->PUPDR  = (port->PUPDR & ~(0x3UL << shift2)) | ((uint32_t)pupd << shift2);
}

/* 配置 GPIO 引脚为模拟输入无上下拉（用于 ADC 通道与未用引脚低功耗防漏电） */
static inline void gpio_set_analog(GPIO_TypeDef *port, uint8_t pin)
{
    uint32_t shift2 = (uint32_t)pin * 2U;
    port->MODER |= (0x3UL << shift2);
    port->PUPDR &= ~(0x3UL << shift2);
}

/* 系统时钟与延时接口（由 system_stm32f407.c 实现） */
extern uint32_t SystemCoreClock;
extern volatile uint32_t g_sys_ticks;
extern volatile uint32_t g_clock_source_hse;

void SystemInit(void);
void SystemClock_Config(void);
void SystemClock_FallbackHSI(void);
uint32_t millis(void);
void delay_us(uint32_t us);
void delay_ms(uint32_t ms);

#endif /* STM32F407XX_MIN_H */
