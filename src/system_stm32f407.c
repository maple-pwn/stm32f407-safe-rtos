/**
 * @file    system_stm32f407.c
 * @brief   STM32F407 时钟树配置 (25MHz HSE -> 168MHz PLL)、CSS 回退、DWT 与 WFI 休眠延时
 * @details 1. 启动 FPU 与 Flash 5WS 指令/数据缓存；
 *          2. 使能 RCC 时钟安全系统 (CSS)，外部晶振掉振时无缝回退 HSI 重锁 168 MHz；
 *          3. 配置 SysTick 1 ms、DBG_SLEEP 调试保活及系统异常优先级 (SVC 13 > SysTick 14 > PendSV 15)；
 *          4. 启动前/裸机期 delay_ms() 执行 __asm("wfi") 休眠以躲避干扰并降低功耗。
 */
#include "stm32f407xx_min.h"
#include "app_conf.h"

APP_KPRIV_BSS uint32_t SystemCoreClock;              /* 当前 SYSCLK 频率 (Hz)，锁定 PLL 后为 168000000 */
APP_KPRIV_BSS volatile uint32_t g_sys_ticks;         /* 1 ms 系统滴答计数（SysTick_Handler 递增） */
APP_KPRIV_BSS volatile uint32_t g_clock_source_hse;  /* 时钟源标记：1=25MHz HSE，0=16MHz HSI 回退 */

/* 弱符号钩子：分别由 rtos.c 与 drv_buzzer.c 覆盖实现 */
__attribute__((weak)) void rtos_systick_hook(void) {}
__attribute__((weak)) void drv_buzzer_systick_hook(void) {}
__attribute__((weak)) void rtos_delay_ms(uint32_t ms)
{
    uint32_t start = g_sys_ticks;
    while ((uint32_t)(g_sys_ticks - start) < ms) {
        __asm volatile ("nop");
    }
}
__attribute__((weak)) uint8_t rtos_is_running(void) { return 0U; }

/* 早期系统初始化：开放 CP10/CP11 硬件 FPU 访问权限并将向量表重定位至 Flash 0x08000000 */
__attribute__((used)) void SystemInit(void)
{
    SystemCoreClock = 16000000UL;
    SCB->CPACR |= (0xFUL << 20);
    __asm volatile ("dsb\nisb" ::: "memory");
    SCB->VTOR = FLASH_BASE;
}

/* 使能 Cortex-M4 DWT 周期计数器（168 MHz，用于微秒延时与性能测量） */
static void dwt_init(void)
{
    COREDEBUG_DEMCR |= (1UL << 24); /* TRCENA */
    DWT_CYCCNT = 0UL;
    DWT_CTRL  |= 1UL;               /* CYCCNTENA */
}

/* 主时钟树初始化：25 MHz HSE -> 168 MHz PLL (AHB=168 / APB1=42 / APB2=84 / RNG=48 MHz) */
void SystemClock_Config(void)
{
    /* 1. 切换稳压器至 Scale 1 高性能模式以支持 168 MHz */
    RCC->APB1ENR |= RCC_APB1ENR_PWREN;
    (void)RCC->APB1ENR;
    PWR->CR |= PWR_CR_VOS;

    /* 2. 安全切回 HSI 并关闭 PLL，避免重配时产生毛刺 */
    RCC->CR |= RCC_CR_HSION;
    while ((RCC->CR & RCC_CR_HSIRDY) == 0U) {}
    RCC->CFGR &= ~RCC_CFGR_SW_Msk;
    while ((RCC->CFGR & RCC_CFGR_SWS_Msk) != 0U) {}
    RCC->CR &= ~RCC_CR_PLLON;
    while ((RCC->CR & RCC_CR_PLLRDY) != 0U) {}

    /* 3. 起振霸天虎板载 25 MHz HSE 并启用 CSS；若超时则安全回退 16 MHz HSI */
    RCC->CR |= RCC_CR_HSEON;
    uint32_t timeout = 0x50000UL;
    while (((RCC->CR & RCC_CR_HSERDY) == 0U) && (timeout > 0U)) {
        timeout--;
    }

    uint32_t pll_m;
    uint32_t pll_src;
    if ((RCC->CR & RCC_CR_HSERDY) != 0U) {
        pll_m = 25U;
        pll_src = RCC_PLLCFGR_PLLSRC_HSE;
        g_clock_source_hse = 1U;
#if (APP_ENABLE_CSS == 1)
        /* 开启时钟安全系统 CSS：HSE 掉振自动切 HSI 并触发 NMI */
        RCC->CR |= RCC_CR_CSSON;
#endif
    } else {
        RCC->CR &= ~RCC_CR_HSEON;
        pll_m = 16U;
        pll_src = 0U;
        g_clock_source_hse = 0U;
    }

    /* PLL: VCO_IN=1MHz, N=336 -> VCO=336MHz, P=/2 -> 168MHz SYSCLK, Q=/7 -> 48MHz RNG */
    RCC->PLLCFGR = (pll_m << 0)
                 | (336UL << 6)
                 | (0UL << 16)
                 | pll_src
                 | (7UL << 24);

    /* 4. 配置 Flash 5 等待周期并打开预取指与 I/D-Cache */
    FLASH->ACR = FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN | FLASH_ACR_LATENCY_5WS;

    /* 5. 启动 PLL 并等待锁定 */
    RCC->CR |= RCC_CR_PLLON;
    while ((RCC->CR & RCC_CR_PLLRDY) == 0U) {}

    /* 6. 配置总线分频：AHB=/1 (168MHz), APB1=/4 (42MHz), APB2=/2 (84MHz) */
    RCC->CFGR = (RCC->CFGR & ~((0xFUL << 4) | (0x7UL << 10) | (0x7UL << 13)))
              | RCC_CFGR_HPRE_DIV1
              | RCC_CFGR_PPRE1_DIV4
              | RCC_CFGR_PPRE2_DIV2;

    /* 7. 切换 SYSCLK 到 PLL */
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW_Msk) | RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS_Msk) != RCC_CFGR_SWS_PLL) {}

    SystemCoreClock = 168000000UL;

    /* 8. 启动 DWT 并在 WFI Sleep 模式下保持 SWD 调试不断链 (DBG_SLEEP=bit0) */
    dwt_init();
    DBGMCU->CR |= 0x01UL;

    /* 9. 配置 SysTick 1 ms 及异常优先级：SVCall(13) > SysTick(14) > PendSV(15) */
    SCB->SHP[7]  = (uint8_t)(13U << 4); /* SVCall */
    SCB->SHP[10] = (uint8_t)(15U << 4); /* PendSV */
    SCB->SHP[11] = (uint8_t)(14U << 4); /* SysTick */

    SysTick->LOAD = (SystemCoreClock / 1000UL) - 1UL;
    SysTick->VAL  = 0UL;
    SysTick->CTRL = SYSTICK_CTRL_CLKSOURCE | SYSTICK_CTRL_TICKINT | SYSTICK_CTRL_ENABLE;
}

/* HSE 掉振后由 NMI 调用的安全回退函数：改用 16 MHz HSI 重锁 168 MHz PLL */
void SystemClock_FallbackHSI(void)
{
    /* Safe recovery to 168 MHz PLL clocked from 16 MHz HSI after HSE CSS failure */
    RCC->CR |= RCC_CR_HSION;
    while ((RCC->CR & RCC_CR_HSIRDY) == 0U) {}

    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW_Msk) | RCC_CFGR_SW_HSI;
    while ((RCC->CFGR & RCC_CFGR_SWS_Msk) != 0U) {}

    RCC->CR &= ~(RCC_CR_PLLON | RCC_CR_HSEON | RCC_CR_CSSON);
    while ((RCC->CR & RCC_CR_PLLRDY) != 0U) {}

    RCC->PLLCFGR = (16UL << 0)
                 | (336UL << 6)
                 | (0UL << 16)
                 | (7UL << 24);

    FLASH->ACR = FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN | FLASH_ACR_LATENCY_5WS;
    RCC->CR |= RCC_CR_PLLON;
    while ((RCC->CR & RCC_CR_PLLRDY) == 0U) {}

    RCC->CFGR = (RCC->CFGR & ~((0xFUL << 4) | (0x7UL << 10) | (0x7UL << 13)))
              | RCC_CFGR_HPRE_DIV1
              | RCC_CFGR_PPRE1_DIV4
              | RCC_CFGR_PPRE2_DIV2;
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW_Msk) | RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS_Msk) != RCC_CFGR_SWS_PLL) {}

    SystemCoreClock = 168000000UL;
    g_clock_source_hse = 0U;
}

/* SysTick 1 ms 中断服务函数：推进全局毫秒计数、非阻塞蜂鸣状态机与 RTOS 调度 */
__attribute__((used)) void SysTick_Handler(void)
{
    g_sys_ticks++;
    drv_buzzer_systick_hook();
    rtos_systick_hook();
}

/* 获取系统启动以来的毫秒时间戳 (1 ms 分辨率) */
uint32_t millis(void)
{
    return g_sys_ticks;
}

/* 基于 DWT 周期计数器的微秒级精确定时（仅限特权态调用，避免非特权访问触发 BusFault） */
void delay_us(uint32_t us)
{
    uint32_t cycles = us * (SystemCoreClock / 1000000UL);
    uint32_t start = DWT_CYCCNT;
    while ((uint32_t)(DWT_CYCCNT - start) < cycles) {
        __asm volatile ("nop");
    }
}

/* 毫秒级延时：RTOS 运行期挂起任务让出 CPU；裸机/冷启动期执行 wfi 休眠抗扰 */
void delay_ms(uint32_t ms)
{
    if (rtos_is_running()) {
        rtos_delay_ms(ms);
    } else {
        uint32_t start = g_sys_ticks;
        while ((uint32_t)(g_sys_ticks - start) < ms) {
            __asm volatile ("wfi");
        }
    }
}
