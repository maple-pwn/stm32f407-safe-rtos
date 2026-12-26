/**
 * @file    safety_sec.c
 * @brief   冷热启动、8 区域 MPU、IWDG+WWDG 双看门狗、随机化抗攻击、8 分片寄存器刷新与 Class B 自检
 * @details 对应验收自查第 3/4/5/6/8/9 项及 IEC 60730 Class B 安全要求：
 *          - 硬件 RNG + xorshift32 混合熵源、Fisher-Yates 乱序执行、双份等价实现随机切换；
 *          - 8 区 MPU (R5 启用 SRD=0xC0 保护 3 KB .kpriv, R6 FSMC 强序, R7 动态 32B 栈底护栏)；
 *          - IWDG + WWDG 双看门狗与四阶段 CFI 签名校验门控；
 *          - 8 分片表驱动巡检 (含 RCC LPENR、PVD、MPU、SHCSR、SysTick 与未用脚模拟化)；
 *          - 后台分片 Flash HW-CRC32 完整性检测 (const volatile 防 LTO 折叠) 与 PVD 2.9V 急停。
 */
#include "safety_sec.h"
#include "app_conf.h"
#include "stm32f407xx_min.h"
#include "board_batianhu_f407.h"
#include "drv_buzzer.h"
#include "rtos.h"

APP_KPRIV_BSS static uint32_t s_prng_fallback;          /* 硬件 RNG 故障/不可用时的软件 xorshift32 状态 */
APP_KPRIV_BSS static volatile uint32_t s_dummy_sink;    /* 哑运算结果汇点，防止编译器优化消除 */
APP_KPRIV_BSS static volatile uint8_t  s_wdt_starve_mode; /* 看门狗测试模式：0=正常, 1=停喂IWDG, 2=WWDG早喂违例 */
APP_KPRIV_BSS static uint8_t  s_reg_slice_idx;            /* 8 分片寄存器刷新当前索引 (0..7) */
APP_KPRIV_BSS static uint32_t s_slice_repair_acc;         /* 本轮 8 分片累计修复项数 */

/* Class B 自检与随机执行观测变量（安全关键计数迁入 .kpriv，随机计数放 CCMRAM，零主 SRAM 增量） */
APP_KPRIV_BSS __attribute__((used)) volatile uint32_t g_ram_march_ok;       /* 上电汇编 RAM March C- 结果 (1=通过) */
APP_KPRIV_BSS __attribute__((used)) volatile uint32_t g_flash_crc_passes;   /* Flash HW-CRC32 巡检通过轮数 */
APP_KPRIV_BSS __attribute__((used)) volatile uint32_t g_flash_crc_fails;    /* Flash HW-CRC32 校验失败次数 */
APP_KPRIV_BSS __attribute__((used)) volatile uint32_t g_pvd_events;         /* PVD 2.9V 掉电事件计数 */
APP_CCM_BSS __attribute__((used)) volatile uint32_t g_sec_rand_seq_ops; /* 乱序洗牌累计执行次数 */
APP_CCM_BSS __attribute__((used)) volatile uint32_t g_sec_rand_eq_a;    /* 随机等价实现路径 A 命中次数 */
APP_CCM_BSS __attribute__((used)) volatile uint32_t g_sec_rand_eq_b;    /* 随机等价实现路径 B 命中次数 */
APP_CCM_BSS __attribute__((used)) volatile uint32_t g_boot_rcc_csr;     /* 最近一次启动采集的原始 RCC->CSR */
APP_KPRIV_BSS static volatile uint32_t s_flash_crc_tamper;              /* 单次 Flash CRC 翻转故障注入标志 */

typedef struct {
    uint32_t magic;
    uint32_t length_words;
    uint32_t crc32;
} FlashCrcHeader;

/* .flash_crc 签名头：必须声明 const volatile 防止 -flto -flto-partition=one 常量折叠未签名占位魔数 */
__attribute__((section(".flash_crc"), used))
const volatile FlashCrcHeader g_flash_crc_hdr = { 0x43524330UL, 0U, 0U };

extern volatile uint32_t g_crc_hw_epoch;

/* ==================== 硬件 RNG 与混合熵 ==================== */
static uint32_t xorshift32_mix(uint32_t extra)
{
    uint32_t x = s_prng_fallback ^ extra ^ DWT_CYCCNT;
    if (x == 0U) x = 0x9E3779B9UL;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    s_prng_fallback = x;
    return x;
}

void sec_rng_init(void)
{
    const volatile uint32_t *uid = (const volatile uint32_t *)CHIP_UID_BASE;
    s_prng_fallback = uid[0] ^ uid[1] ^ uid[2] ^ DWT_CYCCNT ^ 0xA55A5A5AUL;

#if (APP_ENABLE_ANTI_ATTACK == 1)
    RCC->AHB2ENR |= RCC_AHB2ENR_RNGEN;
    (void)RCC->AHB2ENR;
    RNG->CR = RNG_CR_RNGEN;
    uint32_t guard = 50000UL;
    while (((RNG->SR & RNG_SR_DRDY) == 0U) && (guard > 0U)) {
        guard--;
    }
    if (RNG->SR & RNG_SR_DRDY) {
        (void)RNG->DR;
    }
#endif
}

uint32_t sec_rng_u32(void)
{
#if (APP_ENABLE_ANTI_ATTACK == 1)
    uint8_t fallback = 0U;
    uint32_t val = 0U;

    if (RNG->SR & (RNG_SR_SEIS | RNG_SR_CEIS)) {
        RNG->SR &= ~(RNG_SR_SEIS | RNG_SR_CEIS);
        RNG->CR &= ~RNG_CR_RNGEN;
        RNG->CR |= RNG_CR_RNGEN;
    }

    uint32_t guard = 20000UL;
    while (((RNG->SR & RNG_SR_DRDY) == 0U) && (guard > 0U)) {
        guard--;
    }

    if ((RNG->SR & RNG_SR_DRDY) && ((RNG->SR & (RNG_SR_SECS | RNG_SR_CECS)) == 0U)) {
        val = RNG->DR;
        if (val == 0U || val == 0xFFFFFFFFUL) {
            fallback = 1U;
            val = xorshift32_mix(ADC1->DR);
        }
    } else {
        fallback = 1U;
        val = xorshift32_mix(ADC1->DR);
    }

    du_record_rng_sample(val, fallback);
    return val;
#else
    return xorshift32_mix(0U);
#endif
}

void sec_random_jitter_us(uint8_t max_us)
{
#if (APP_ENABLE_ANTI_ATTACK == 1)
    if (max_us == 0U) return;
    uint32_t r  = sec_rng_u32();
    uint16_t us = (uint16_t)((r % max_us) + 1U);
    delay_us(us);
    du_record_jitter_op(us);
#else
    (void)max_us;
#endif
}

void sec_dummy_ops(void)
{
#if (APP_ENABLE_ANTI_ATTACK == 1)
    uint32_t r = xorshift32_mix(RNG->DR);
    uint32_t loops = (r & 0x07U) + 1U;
    uint32_t acc = r ^ 0x5A5AA5A5UL;
    for (uint32_t i = 0U; i < loops; ++i) {
        acc = (acc << 3) ^ (acc >> 5) ^ (i * 0x9E3779B9UL);
    }
    s_dummy_sink = acc;
#endif
}

uint32_t sec_fast_rand_u32(void)
{
    uint32_t entropy = DWT_CYCCNT;
#if (APP_ENABLE_ANTI_ATTACK == 1)
    if (RNG->SR & RNG_SR_DRDY) {
        entropy ^= RNG->DR;
    }
#endif
    return xorshift32_mix(entropy);
}

/* Fisher-Yates 洗牌算法生成 0..3 随机执行序列（入口校验空指针防异常） */
void sec_shuffle4(uint8_t ord[4])
{
    if (!ord) {
        du_inc_cfi_fail();
        return;
    }
    ord[0] = 0U;
    ord[1] = 1U;
    ord[2] = 2U;
    ord[3] = 3U;
#if (APP_ENABLE_ANTI_ATTACK == 1)
    uint32_t r = sec_fast_rand_u32();
    for (uint8_t i = 3U; i > 0U; --i) {
        uint8_t j = (uint8_t)(r % (uint32_t)(i + 1U));
        r = (r >> 4) ^ (r << 13);
        uint8_t tmp = ord[i];
        ord[i] = ord[j];
        ord[j] = tmp;
    }
    g_sec_rand_seq_ops++;
#endif
}

uint8_t sec_mode_is_operational_double_check(void)
{
    SecModeState m1 = du_read_sec_mode();
    uint8_t ok1 = 0U;
    uint8_t ok2 = 0U;
    SecModeState m2 = SEC_MODE_LOCKED;

    if ((sec_fast_rand_u32() & 1UL) == 0UL) {
        /* 等价实现 A：直接枚举值比较 */
        g_sec_rand_eq_a++;
        ok1 = (m1 == SEC_MODE_NORMAL || m1 == SEC_MODE_DIAG_TEST) ? 1U : 0U;
        if (!ok1) return 0U;
        sec_dummy_ops();
        m2 = du_read_sec_mode();
        ok2 = (m2 == SEC_MODE_NORMAL || m2 == SEC_MODE_DIAG_TEST) ? 1U : 0U;
    } else {
        /* 等价实现 B：位反码 / 异或恒等核验 */
        g_sec_rand_eq_b++;
        uint16_t inv1 = (uint16_t)(m1 ^ 0xFFFFU);
        ok1 = (inv1 == (uint16_t)(SEC_MODE_NORMAL ^ 0xFFFFU) ||
               (uint16_t)(m1 ^ SEC_MODE_DIAG_TEST) == 0U) ? 1U : 0U;
        if (!ok1) return 0U;
        sec_dummy_ops();
        m2 = du_read_sec_mode();
        uint16_t inv2 = (uint16_t)(m2 ^ 0xFFFFU);
        ok2 = (inv2 == (uint16_t)(SEC_MODE_NORMAL ^ 0xFFFFU) ||
               (uint16_t)(m2 ^ SEC_MODE_DIAG_TEST) == 0U) ? 1U : 0U;
    }
    return (ok2 && ((uint16_t)(m1 ^ m2) == 0U)) ? 1U : 0U;
}

uint8_t sec_const_time_pin_eq(const char *input, const char *expected, uint32_t exp_len)
{
    if (!input || !expected || exp_len == 0U || exp_len > 15U) {
        return 0U;
    }
    sec_random_jitter_us(5U);

    uint8_t norm_in[16] = { 0U };
    uint32_t in_ended = 0U;
    uint32_t in_len   = 0U;
    for (uint32_t i = 0U; i < 16U; ++i) {
        if (!in_ended) {
            uint8_t ch = (uint8_t)input[i];
            if (ch == 0U) {
                in_ended = 1U;
            } else {
                norm_in[i] = ch;
                in_len++;
            }
        }
    }

    /* 固定 16 轮无提前退出扫描，并在两种等价下标置换实现间随机切换 */
    volatile uint32_t diff = 0U;
    if ((sec_fast_rand_u32() & 1UL) == 0UL) {
        g_sec_rand_eq_a++;
        for (uint32_t i = 0U; i < 16U; ++i) {
            uint8_t c_exp = (i < exp_len) ? (uint8_t)expected[i] : 0U;
            diff |= (uint32_t)(norm_in[i] ^ c_exp);
        }
    } else {
        g_sec_rand_eq_b++;
        for (uint32_t i = 0U; i < 16U; ++i) {
            uint32_t idx = (i * 7U + 3U) & 15U;
            uint8_t c_exp = (idx < exp_len) ? (uint8_t)expected[idx] : 0U;
            diff |= (uint32_t)(norm_in[idx] ^ c_exp);
        }
    }
    diff |= (in_len ^ exp_len);
    sec_dummy_ops();
    return (diff == 0U) ? 1U : 0U;
}

/* ==================== 控制流签名校验 (CFI) ==================== */
void cfi_begin(CfiContext *ctx, uint32_t seed)
{
    ctx->acc = seed;
}

void cfi_step(CfiContext *ctx, uint32_t step_tag)
{
    ctx->acc = ((ctx->acc << 5) | (ctx->acc >> 27)) ^ step_tag;
}

uint8_t cfi_verify(const CfiContext *ctx, uint32_t expected_sig)
{
    if (ctx->acc != expected_sig) {
        du_inc_cfi_fail();
        return 0U;
    }
    return 1U;
}

/* ==================== 冷热启动识别与 .noinit 恢复 ==================== */
void safety_boot_init(void)
{
    uint32_t csr = RCC->CSR;
    g_boot_rcc_csr = csr;
    RCC->CSR |= RCC_CSR_RMVF;

    sec_rng_init();

    SystemPersistData restored;
    uint8_t persist_ok = du_persist_try_restore(&restored);

    uint8_t is_por_bor = (csr & (RCC_CSR_PORRSTF | RCC_CSR_BORRSTF)) ? 1U : 0U;
    uint8_t is_warm_flag = (csr & (RCC_CSR_IWDGRSTF | RCC_CSR_WWDGRSTF | RCC_CSR_SFTRSTF | RCC_CSR_PINRSTF)) ? 1U : 0U;

    if (!is_por_bor && is_warm_flag && persist_ok) {
        du_system_init_defaults(restored.dyn_mask);

        BootResetCause cause = RESET_CAUSE_WARM_PIN;
        uint8_t keep_safe = 0U;
        uint32_t fault_rec = restored.fault_recover_cnt;

        if ((restored.last_fault_type & 0x80U) != 0U) {
            cause = RESET_CAUSE_WARM_FAULT;
            keep_safe = 1U;
            fault_rec++;
        } else if (csr & RCC_CSR_WWDGRSTF) {
            cause = RESET_CAUSE_WARM_WWDG;
            keep_safe = 1U;
            fault_rec++;
        } else if (csr & RCC_CSR_IWDGRSTF) {
            cause = RESET_CAUSE_WARM_IWDG;
            keep_safe = 1U;
            fault_rec++;
        } else if (csr & RCC_CSR_SFTRSTF) {
            cause = RESET_CAUSE_WARM_SFT;
        } else {
            cause = RESET_CAUSE_WARM_PIN;
        }

        du_apply_restored_state(&restored, keep_safe);
        du_set_boot_info(1U, cause, restored.cold_boot_cnt, restored.warm_boot_cnt + 1U, fault_rec);
        (void)sec_rng_u32();
        du_persist_save_now();
        du_req_beep_sound(BEEP_SND_LIFE_RESET);
    } else {
        delay_ms(APP_COLD_BOOT_DELAY_MS);

        uint32_t cold_mask = 0U;
        for (int i = 0; i < 4; ++i) {
            if (RNG->SR & RNG_SR_DRDY) {
                cold_mask ^= RNG->DR;
            }
            delay_us(20U);
        }
        if (cold_mask == 0U) {
            cold_mask = xorshift32_mix(csr);
        }

        uint32_t prev_cold = persist_ok ? restored.cold_boot_cnt : 0U;
        BootResetCause cause = (!is_por_bor && !persist_ok) ? RESET_CAUSE_COLD_CORRUPT : RESET_CAUSE_COLD_POR;

        du_system_init_defaults(cold_mask);
        du_set_boot_info(0U, cause, prev_cold + 1U, 0U, 0U);
        (void)sec_rng_u32();
        du_persist_save_now();
        du_req_beep_sound(BEEP_SND_POWER_ON);
    }
    safety_pvd_init();
}

/* ==================== Cortex-M4 8 区域 MPU 内存与外设硬件隔离 ==================== */
static void mpu_set_region(uint8_t rnr, uint32_t base, uint32_t size_enc, uint32_t xn,
                           uint32_t ap, uint32_t tex, uint32_t s, uint32_t c, uint32_t b, uint8_t srd)
{
    MPU->RNR  = rnr;
    MPU->RBAR = base & ~0x1FUL;
    MPU->RASR = ((xn  & 1UL)   << 28)
              | ((ap  & 7UL)   << 24)
              | ((tex & 7UL)   << 19)
              | ((s   & 1UL)   << 18)
              | ((c   & 1UL)   << 17)
              | ((b   & 1UL)   << 16)
              | (((uint32_t)srd & 0xFFUL) << 8)
              | ((size_enc & 0x1FUL) << 1)
              | 1UL;
}

void safety_mpu_init(void)
{
    SCB->SHCSR |= SCB_SHCSR_MEMFAULTENA | SCB_SHCSR_BUSFAULTENA | SCB_SHCSR_USGFAULTENA;

#if (APP_ENABLE_MPU == 1)
    if ((MPU->TYPE & 0xFF00UL) == 0U) {
        return;
    }
    __asm volatile ("dsb" ::: "memory");
    MPU->CTRL = 0UL;

    /* Region 0: 0x00000000 (64 KB) 禁止任何访问 -> 空指针陷阱 */
    mpu_set_region(0U, 0x00000000UL, 15U, 1U, 0U, 0U, 0U, 0U, 0U, 0x00U);
    /* Region 1: 0x08000000 (1 MB Flash) 全模式只读可执行 */
    mpu_set_region(1U, 0x08000000UL, 19U, 0U, 6U, 0U, 0U, 1U, 0U, 0x00U);
    /* Region 2: 0x20000000 (128 KB 主 SRAM) 全模式 RW, 禁执行 W^X */
    mpu_set_region(2U, 0x20000000UL, 16U, 1U, 3U, 0U, 1U, 1U, 0U, 0x00U);
    /* Region 3: 0x10000000 (64 KB CCMRAM) 全模式 RW, 禁执行 W^X */
    mpu_set_region(3U, 0x10000000UL, 15U, 1U, 3U, 0U, 0U, 1U, 0U, 0x00U);
    /* Region 4: 0x40000000 (512 MB APB/AHB1/AHB2 外设) 仅特权 RW (AP=1), 非特权写直接 MemManage */
    mpu_set_region(4U, 0x40000000UL, 28U, 1U, 1U, 0U, 1U, 0U, 1U, 0x00U);
    /* Region 5: 0x10000000 (4 KB 启用 SRD=0xE0 禁用高 3×512B 子区 -> 2.5 KB .kpriv) 特权 RW / 非特权 RO */
    mpu_set_region(5U, 0x10000000UL, 11U, 1U, 2U, 0U, 0U, 1U, 0U, 0xE0U);
    /* Region 6: 0x60000000 (256 MB FSMC 彩屏总线) 全模式 RW, Strongly-Ordered 强序 */
    mpu_set_region(6U, 0x60000000UL, 27U, 1U, 3U, 0U, 0U, 0U, 0U, 0x00U);
    /* Region 7: 动态任务栈底 32B Guard，由 PendSV 切换时写入，初始化阶段先禁用 */
    MPU->RNR  = 7U;
    MPU->RBAR = 0UL;
    MPU->RASR = 0UL;

    MPU->CTRL = (1UL << 2) | (1UL << 0); /* PRIVDEFENA | ENABLE */
    __asm volatile ("dsb\nisb" ::: "memory");
#endif
}

/* ==================== IWDG + WWDG 双看门狗协同 ==================== */
void safety_wdt_init(void)
{
#if (APP_ENABLE_WDT == 1)
    DBGMCU->APB1_FZ |= DBGMCU_APB1_FZ_IWDG_STOP | DBGMCU_APB1_FZ_WWDG_STOP;

    RCC->CSR |= RCC_CSR_LSION;
    uint32_t guard = 50000UL;
    while (((RCC->CSR & RCC_CSR_LSIRDY) == 0U) && (guard > 0U)) {
        guard--;
    }

    /* IWDG: PR=4 (/64 -> 500 Hz), RLR=1000 -> ~2.0 s 下限与独立时钟保护 */
    IWDG->KR  = 0x5555UL;
    IWDG->PR  = 4UL;
    IWDG->RLR = 1000UL;
    IWDG->KR  = 0xAAAAUL;
    IWDG->KR  = 0xCCCCUL;
#endif

#if (APP_ENABLE_WWDG == 1)
    /* WWDG: APB1=42MHz / 4096 / 8 = 1281.7Hz (0.78ms/tick), W=125 (1.56ms开窗), 超时=49.9ms */
    RCC->APB1ENR |= RCC_APB1ENR_WWDGEN;
    (void)RCC->APB1ENR;
    WWDG->CFR = (3UL << 7) | 125UL;
    WWDG->SR  = 0UL;
    WWDG->CR  = 0x80UL | 127UL; /* WDGA=1, T=127 */
#endif
}

void safety_wwdg_kick_safe(void)
{
#if (APP_ENABLE_WWDG == 1)
    if (s_wdt_starve_mode != 2U && (WWDG->CR & 0x80UL)) {
        uint32_t cnt = WWDG->CR & 0x7FUL;
        if (cnt <= 125U) {
            WWDG->CR = 0x7FUL;
        }
    }
#endif
}

void safety_wdt_feed(void)
{
#if (APP_ENABLE_WDT == 1)
    if (s_wdt_starve_mode != 1U) {
        IWDG->KR = 0xAAAAUL;
    }
#endif
#if (APP_ENABLE_WWDG == 1)
    if (s_wdt_starve_mode == 2U) {
        /* 故意在 T > 125 窗口禁止期连续喂狗，立即触发 WWDG 窗口复位 */
        WWDG->CR = 0x7FUL;
        WWDG->CR = 0x7FUL;
    } else {
        safety_wwdg_kick_safe();
    }
#endif
}

uint8_t safety_wdt_trigger_test(uint8_t mode)
{
    if (mode == 1U) {
#if (APP_ENABLE_WDT == 1)
        du_persist_save_now();
        s_wdt_starve_mode = 1U;
        return 1U;
#else
        return 0U;
#endif
    } else if (mode == 2U) {
#if (APP_ENABLE_WWDG == 1)
        du_persist_save_now();
        s_wdt_starve_mode = 2U;
        return 1U;
#else
        return 0U;
#endif
    }
    du_inc_cfi_fail();
    return 0U;
}

/* ==================== 抗干扰：8 分片表驱动整端口寄存器刷新与修复 ==================== */
#define PIN_CFG(port_i, pin, mode, otype, speed, pupd, af) \
    (((uint32_t)(port_i) & 0x7UL) | (((uint32_t)(pin) & 0xFUL) << 3) | \
     (((uint32_t)(mode) & 0x3UL) << 7) | (((uint32_t)(otype) & 0x1UL) << 9) | \
     (((uint32_t)(speed) & 0x3UL) << 10) | (((uint32_t)(pupd) & 0x3UL) << 12) | \
     (((uint32_t)(af) & 0xFUL) << 14))

static const uint32_t s_pin_cfg_tbl[] = {
    /* Port A (0) */
    PIN_CFG(0,  0, 0, 0, 0, 0,  0), /* KEY1 */
    PIN_CFG(0,  4, 1, 0, 1, 0,  0), /* RELAY */
    PIN_CFG(0,  6, 2, 0, 2, 0,  2), /* DCMOTOR_PWM */
    PIN_CFG(0,  7, 1, 0, 1, 0,  0), /* DCMOTOR_DIR */
    PIN_CFG(0,  9, 2, 0, 2, 1,  7), /* USART1_TX */
    PIN_CFG(0, 10, 2, 0, 2, 1,  7), /* USART1_RX */
    /* Port B (1) */
    PIN_CFG(1,  0, 3, 0, 0, 0,  0), /* ADC_POT */
    PIN_CFG(1,  1, 3, 0, 0, 0,  0), /* ADC_AUX */
    PIN_CFG(1,  6, 2, 0, 2, 0,  2), /* SERVO_PWM */
    PIN_CFG(1,  8, 0, 0, 0, 1,  0), /* PHOTO_SW */
    PIN_CFG(1,  9, 0, 0, 0, 1,  0), /* IR_RECV */
    /* Port C (2) */
    PIN_CFG(2,  6, 1, 0, 1, 0,  0), /* STEPPER_A */
    PIN_CFG(2,  7, 1, 0, 1, 0,  0), /* STEPPER_B */
    PIN_CFG(2,  8, 1, 0, 1, 0,  0), /* STEPPER_C */
    PIN_CFG(2,  9, 1, 0, 1, 0,  0), /* STEPPER_D */
    PIN_CFG(2, 13, 0, 0, 0, 0,  0), /* KEY2 */
    /* Port D (3) */
    PIN_CFG(3,  0, 2, 0, 3, 1, 12), /* FSMC_D2 */
    PIN_CFG(3,  1, 2, 0, 3, 1, 12), /* FSMC_D3 */
    PIN_CFG(3,  3, 1, 1, 2, 1,  0), /* GTP_SDA */
    PIN_CFG(3,  4, 2, 0, 3, 1, 12), /* FSMC_NOE */
    PIN_CFG(3,  5, 2, 0, 3, 1, 12), /* FSMC_NWE */
    PIN_CFG(3,  6, 1, 0, 2, 0,  0), /* GTP_RST */
    PIN_CFG(3,  7, 1, 1, 2, 1,  0), /* GTP_SCL */
    PIN_CFG(3,  8, 2, 0, 3, 1, 12), /* FSMC_D13 */
    PIN_CFG(3,  9, 2, 0, 3, 1, 12), /* FSMC_D14 */
    PIN_CFG(3, 10, 2, 0, 3, 1, 12), /* FSMC_D15 */
    PIN_CFG(3, 14, 2, 0, 3, 1, 12), /* FSMC_D0 */
    PIN_CFG(3, 15, 2, 0, 3, 1, 12), /* FSMC_D1 */
    /* Port E (4) */
    PIN_CFG(4,  7, 2, 0, 3, 1, 12), /* FSMC_D4 */
    PIN_CFG(4,  8, 2, 0, 3, 1, 12), /* FSMC_D5 */
    PIN_CFG(4,  9, 2, 0, 3, 1, 12), /* FSMC_D6 */
    PIN_CFG(4, 10, 2, 0, 3, 1, 12), /* FSMC_D7 */
    PIN_CFG(4, 11, 2, 0, 3, 1, 12), /* FSMC_D8 */
    PIN_CFG(4, 12, 2, 0, 3, 1, 12), /* FSMC_D9 */
    PIN_CFG(4, 13, 2, 0, 3, 1, 12), /* FSMC_D10 */
    PIN_CFG(4, 14, 2, 0, 3, 1, 12), /* FSMC_D11 */
    PIN_CFG(4, 15, 2, 0, 3, 1, 12), /* FSMC_D12 */
    /* Port F (5) */
    PIN_CFG(5,  0, 2, 0, 3, 1, 12), /* LCD_DC (A0) */
    PIN_CFG(5,  6, 1, 0, 0, 0,  0), /* LED_R */
    PIN_CFG(5,  7, 1, 0, 0, 0,  0), /* LED_G */
    PIN_CFG(5,  8, 1, 0, 0, 0,  0), /* LED_B */
    PIN_CFG(5,  9, 2, 0, 2, 0,  9), /* LCD_BK (TIM14_CH1 AF9) */
    PIN_CFG(5, 11, 1, 0, 2, 1,  0), /* LCD_RST */
    /* Port G (6) */
    PIN_CFG(6,  7, 1, 0, 1, 0,  0), /* BEEP */
    PIN_CFG(6,  8, 0, 0, 0, 0,  0), /* GTP_INT */
    PIN_CFG(6, 10, 2, 0, 3, 1, 12), /* LCD_CS (NE3) */
};

static GPIO_TypeDef * const s_gpio_ports[7] = {
    GPIOA, GPIOB, GPIOC, GPIOD, GPIOE, GPIOF, GPIOG
};

static uint32_t refresh_gpio_port(uint8_t port_idx)
{
    uint32_t m_mod = 0U, v_mod = 0U;
    uint32_t m_oty = 0U, v_oty = 0U;
    uint32_t m_spd = 0U, v_spd = 0U;
    uint32_t m_pup = 0U, v_pup = 0U;
    uint32_t m_af[2] = { 0U, 0U }, v_af[2] = { 0U, 0U };
    uint16_t used_mask = 0U;

    for (uint32_t i = 0U; i < (sizeof(s_pin_cfg_tbl) / sizeof(s_pin_cfg_tbl[0])); ++i) {
        uint32_t cfg = s_pin_cfg_tbl[i];
        if ((cfg & 0x7UL) != port_idx) continue;
        uint32_t pin   = (cfg >> 3)  & 0xFUL;
        uint32_t mode  = (cfg >> 7)  & 0x3UL;
        uint32_t otype = (cfg >> 9)  & 0x1UL;
        uint32_t speed = (cfg >> 10) & 0x3UL;
        uint32_t pupd  = (cfg >> 12) & 0x3UL;
        uint32_t af    = (cfg >> 14) & 0xFUL;

        used_mask |= (uint16_t)(1U << pin);
        uint32_t s2 = pin * 2U;
        m_mod |= (0x3UL << s2);
        v_mod |= (mode  << s2);
        m_pup |= (0x3UL << s2);
        v_pup |= (pupd  << s2);
        if (mode == 1U || mode == 2U) {
            m_oty |= (1UL << pin);
            v_oty |= (otype << pin);
            m_spd |= (0x3UL << s2);
            v_spd |= (speed << s2);
        }
        if (mode == 2U) {
            uint32_t afi = pin >> 3;
            uint32_t afs = (pin & 7U) * 4U;
            m_af[afi] |= (0xFUL << afs);
            v_af[afi] |= (af    << afs);
        }
    }

    /* D4: 未使用引脚统一配置为模拟输入无上下拉；严格保护 PA13(SWDIO)/PA14(SWCLK) */
    uint16_t skip_mask = used_mask;
    if (port_idx == 0U) {
        skip_mask |= (1U << 13U) | (1U << 14U);
    }
    for (uint32_t p = 0U; p < 16U; ++p) {
        if ((skip_mask & (1U << p)) == 0U) {
            uint32_t s2 = p * 2U;
            m_mod |= (0x3UL << s2);
            v_mod |= (0x3UL << s2); /* Analog = 0b11 */
            m_pup |= (0x3UL << s2); /* No-pull = 0b00 */
        }
    }

    GPIO_TypeDef *port = s_gpio_ports[port_idx];
    uint32_t rep = 0U;
    uint32_t old_basepri, val_basepri = (8U << 4);
    __asm volatile ("mrs %0, basepri\nmsr basepri, %1" : "=r"(old_basepri) : "r"(val_basepri) : "memory");

    if ((port->MODER & m_mod) != v_mod) {
        port->MODER = (port->MODER & ~m_mod) | v_mod; rep++;
    }
    if (m_oty && (port->OTYPER & m_oty) != v_oty) {
        port->OTYPER = (port->OTYPER & ~m_oty) | v_oty; rep++;
    }
    if (m_spd && (port->OSPEEDR & m_spd) != v_spd) {
        port->OSPEEDR = (port->OSPEEDR & ~m_spd) | v_spd; rep++;
    }
    if ((port->PUPDR & m_pup) != v_pup) {
        port->PUPDR = (port->PUPDR & ~m_pup) | v_pup; rep++;
    }
    for (uint8_t k = 0U; k < 2U; ++k) {
        if (m_af[k] && (port->AFR[k] & m_af[k]) != v_af[k]) {
            port->AFR[k] = (port->AFR[k] & ~m_af[k]) | v_af[k]; rep++;
        }
    }

    __asm volatile ("msr basepri, %0" :: "r"(old_basepri) : "memory");
    return rep;
}

uint32_t safety_refresh_registers_slice(void)
{
#if (APP_ENABLE_REG_REFRESH == 0)
    return 0U;
#else
    uint32_t rep = 0U;

    switch (s_reg_slice_idx) {
        case 0U: {
            uint32_t req_ahb1 = RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN
                              | RCC_AHB1ENR_GPIODEN | RCC_AHB1ENR_GPIOEEN | RCC_AHB1ENR_GPIOFEN
                              | RCC_AHB1ENR_GPIOGEN
#if (APP_ENABLE_HW_CRC == 1)
                              | RCC_AHB1ENR_CRCEN
#endif
#if (APP_ENABLE_ADC_DMA == 1)
                              | RCC_AHB1ENR_DMA2EN
#endif
                              ;
            if ((RCC->AHB1ENR & req_ahb1) != req_ahb1) { RCC->AHB1ENR |= req_ahb1; rep++; }
#if (APP_ENABLE_ANTI_ATTACK == 1)
            if ((RCC->AHB2ENR & RCC_AHB2ENR_RNGEN) == 0U) { RCC->AHB2ENR |= RCC_AHB2ENR_RNGEN; rep++; }
#endif
            if ((RCC->AHB3ENR & RCC_AHB3ENR_FSMCEN) == 0U) { RCC->AHB3ENR |= RCC_AHB3ENR_FSMCEN; rep++; }
            uint32_t req_apb1 = RCC_APB1ENR_TIM2EN | RCC_APB1ENR_TIM3EN | RCC_APB1ENR_TIM4EN
                              | RCC_APB1ENR_TIM14EN | RCC_APB1ENR_PWREN
#if (APP_ENABLE_WWDG == 1)
                              | RCC_APB1ENR_WWDGEN
#endif
                              ;
            if ((RCC->APB1ENR & req_apb1) != req_apb1) { RCC->APB1ENR |= req_apb1; rep++; }
            uint32_t req_apb2 = RCC_APB2ENR_USART1EN | RCC_APB2ENR_ADC1EN | RCC_APB2ENR_SYSCFGEN;
            if ((RCC->APB2ENR & req_apb2) != req_apb2) { RCC->APB2ENR |= req_apb2; rep++; }

            /* 巡检 RCC LPENR 睡眠时钟门控，消除仅初始化一次 */
            uint32_t ahb1_lp = (1UL << 15) | (1UL << 16) | (1UL << 17)
                             | RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN
                             | RCC_AHB1ENR_GPIODEN | RCC_AHB1ENR_GPIOEEN | RCC_AHB1ENR_GPIOFEN
                             | RCC_AHB1ENR_GPIOGEN | RCC_AHB1ENR_CRCEN   | RCC_AHB1ENR_DMA2EN;
            uint32_t ahb2_lp = RCC_AHB2ENR_RNGEN;
            uint32_t ahb3_lp = RCC_AHB3ENR_FSMCEN;
            uint32_t apb1_lp = RCC_APB1ENR_TIM2EN | RCC_APB1ENR_TIM3EN | RCC_APB1ENR_TIM4EN
                             | RCC_APB1ENR_TIM14EN | RCC_APB1ENR_WWDGEN | RCC_APB1ENR_PWREN;
            uint32_t apb2_lp = RCC_APB2ENR_USART1EN | RCC_APB2ENR_ADC1EN | RCC_APB2ENR_SYSCFGEN;
            if (RCC->AHB1LPENR != ahb1_lp || RCC->AHB2LPENR != ahb2_lp || RCC->AHB3LPENR != ahb3_lp ||
                RCC->APB1LPENR != apb1_lp || RCC->APB2LPENR != apb2_lp) {
                RCC->AHB1LPENR = ahb1_lp;
                RCC->AHB2LPENR = ahb2_lp;
                RCC->AHB3LPENR = ahb3_lp;
                RCC->APB1LPENR = apb1_lp;
                RCC->APB2LPENR = apb2_lp;
                rep++;
            }

            /* 巡检 FSMC BTCR/BWTR 分离读写时序寄存器与 PLL 倍频系数 */
            if (FSMC_Bank1->BTCR[4] != 0x00005059UL || FSMC_Bank1->BTCR[5] != 0x10000F06UL ||
                FSMC_Bank1E->BWTR[4] != 0x10000703UL) {
                FSMC_Bank1->BTCR[5]  = 0x10000F06UL;
                FSMC_Bank1E->BWTR[4] = 0x10000703UL;
                FSMC_Bank1->BTCR[4]  = 0x00005059UL;
                rep++;
            }
            if (((RCC->PLLCFGR >> 6) & 0x1FFUL) != 336UL || ((RCC->PLLCFGR >> 24) & 0x0FUL) != 7UL) {
                rep++;
            }
            break;
        }
        case 1U:
            rep += refresh_gpio_port(0U); /* GPIOA */
            rep += refresh_gpio_port(1U); /* GPIOB */
            break;
        case 2U:
            rep += refresh_gpio_port(2U); /* GPIOC */
            rep += refresh_gpio_port(6U); /* GPIOG */
            break;
        case 3U:
            rep += refresh_gpio_port(3U); /* GPIOD */
            break;
        case 4U:
            rep += refresh_gpio_port(4U); /* GPIOE */
            rep += refresh_gpio_port(5U); /* GPIOF */
            break;
        case 5U:
            if (TIM2->PSC != 83UL || TIM2->ARR != 999UL || TIM2->CR2 != (2UL << 4) ||
                (TIM2->CR1 & 1UL) == 0U) {
                TIM2->PSC = 83UL;
                TIM2->ARR = 999UL;
                TIM2->CR2 = (2UL << 4);
                TIM2->CR1 = 1UL;
                rep++;
            }
            if (TIM3->PSC != 3UL || TIM3->ARR != 1049UL || TIM3->CCMR1 != ((6UL << 4) | (1UL << 3)) ||
                TIM3->CCER != 1UL || TIM3->CR1 != ((1UL << 7) | 1UL)) {
                TIM3->PSC   = 3UL;
                TIM3->ARR   = 1049UL;
                TIM3->CCMR1 = (6UL << 4) | (1UL << 3);
                TIM3->CCER  = 1UL;
                TIM3->CR1   = (1UL << 7) | 1UL;
                rep++;
            }
            if (TIM4->PSC != 83UL || TIM4->ARR != 19999UL || TIM4->CCMR1 != ((6UL << 4) | (1UL << 3)) ||
                TIM4->CCER != 1UL || TIM4->CR1 != ((1UL << 7) | 1UL)) {
                TIM4->PSC   = 83UL;
                TIM4->ARR   = 19999UL;
                TIM4->CCMR1 = (6UL << 4) | (1UL << 3);
                TIM4->CCER  = 1UL;
                TIM4->CR1   = (1UL << 7) | 1UL;
                rep++;
            }
            if (TIM14->PSC != 83UL || TIM14->ARR != 999UL || TIM14->CCMR1 != ((6UL << 4) | (1UL << 3)) ||
                TIM14->CCER != 1UL || TIM14->CR1 != ((1UL << 7) | 1UL)) {
                TIM14->PSC   = 83UL;
                TIM14->ARR   = 999UL;
                TIM14->CCMR1 = (6UL << 4) | (1UL << 3);
                TIM14->CCER  = 1UL;
                TIM14->CR1   = (1UL << 7) | 1UL;
                rep++;
            }
            break;
        case 6U: {
            uint32_t u_cr1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
            if (USART1->BRR != 0x02D9UL || (USART1->CR1 & u_cr1) != u_cr1) {
                USART1->BRR  = 0x02D9UL;
                USART1->CR1 |= u_cr1; /* 保留动态 TXEIE 位不覆盖 */
                rep++;
            }
            uint32_t ccr_exp = ADC_CCR_ADCPRE_DIV4 | ADC_CCR_TSVREFE;
            uint32_t smpr2_exp = (7UL << (8U * 3U)) | (7UL << (9U * 3U));
            uint32_t smpr1_exp = (7UL << ((16U - 10U) * 3U)) | (7UL << ((17U - 10U) * 3U));
#if (APP_ENABLE_ADC_DMA == 1)
            uint32_t cr2_req = ADC_CR2_ADON | ADC_CR2_DMA | ADC_CR2_DDS | (1UL << 28) | (6UL << 24);
            uint32_t cr2_msk = cr2_req | ADC_CR2_CONT | (3UL << 28) | (15UL << 24);
            if (ADC_COMMON->CCR != ccr_exp || ADC1->CR1 != ADC_CR1_SCAN ||
                (ADC1->CR2 & cr2_msk) != cr2_req || ADC1->SMPR2 != smpr2_exp || ADC1->SMPR1 != smpr1_exp) {
                ADC_COMMON->CCR = ccr_exp;
                ADC1->CR1       = ADC_CR1_SCAN;
                ADC1->SMPR2     = smpr2_exp;
                ADC1->SMPR1     = smpr1_exp;
                ADC1->SQR1      = (3UL << 20);
                ADC1->SQR3      = (8UL << 0) | (9UL << 5) | (16UL << 10) | (17UL << 15);
                ADC1->CR2       = cr2_req;
                rep++;
            }
            if (ADC1->SR & ADC_SR_OVR) {
                ADC1->SR &= ~ADC_SR_OVR;
                rep++;
            }
#else
            if (ADC_COMMON->CCR != ccr_exp || (ADC1->CR2 & ADC_CR2_ADON) == 0U ||
                ADC1->SMPR2 != smpr2_exp || ADC1->SMPR1 != smpr1_exp) {
                ADC_COMMON->CCR = ccr_exp;
                ADC1->CR1       = 0UL;
                ADC1->CR2      |= ADC_CR2_ADON;
                ADC1->SMPR2     = smpr2_exp;
                ADC1->SMPR1     = smpr1_exp;
                rep++;
            }
#endif
            break;
        }
        case 7U:
        default:
            if ((SYSCFG->EXTICR[2] & 0x00FFUL) != 0x0011UL ||
                (EXTI->FTSR & ((1UL << 8) | (1UL << 9))) != ((1UL << 8) | (1UL << 9)) ||
                (EXTI->RTSR & (1UL << 16)) == 0U ||
                (EXTI->IMR  & ((1UL << 8) | (1UL << 9) | (1UL << 16))) != ((1UL << 8) | (1UL << 9) | (1UL << 16))) {
                SYSCFG->EXTICR[2] = (SYSCFG->EXTICR[2] & ~0x00FFUL) | 0x0011UL;
                EXTI->FTSR       |= (1UL << 8) | (1UL << 9);
                EXTI->RTSR       |= (1UL << 16);
                EXTI->IMR        |= (1UL << 8) | (1UL << 9) | (1UL << 16);
                rep++;
            }
            if ((NVIC->ISER[EXTI9_5_IRQn >> 5] & (1UL << (EXTI9_5_IRQn & 0x1FU))) == 0U ||
                (NVIC->ISER[USART1_IRQn  >> 5] & (1UL << (USART1_IRQn  & 0x1FU))) == 0U ||
                (NVIC->ISER[DMA2_Stream6_IRQn >> 5] & (1UL << (DMA2_Stream6_IRQn & 0x1FU))) == 0U ||
                (NVIC->ISER[PVD_IRQn >> 5] & (1UL << (PVD_IRQn & 0x1FU))) == 0U) {
                nvic_enable_irq(EXTI9_5_IRQn);
                nvic_enable_irq(USART1_IRQn);
                nvic_enable_irq(DMA2_Stream6_IRQn);
                nvic_enable_irq(PVD_IRQn);
                rep++;
            }
#if (APP_ENABLE_ADC_DMA == 1)
            if ((DMA2_Stream0->CR & ((1UL << 8) | (1UL << 0))) != ((1UL << 8) | (1UL << 0))) {
                DMA2_Stream0->CR |= (1UL << 8) | (1UL << 0);
                rep++;
            }
#endif
            /* 巡检 PVD / MPU / Fault 使能 / SysTick 配置，消除仅执行一次 */
            if ((PWR->CR & (PWR_CR_PVDE | (7UL << 5))) != (PWR_CR_PVDE | PWR_CR_PLS_2V9)) {
                PWR->CR = (PWR->CR & ~(7UL << 5)) | PWR_CR_PLS_2V9 | PWR_CR_PVDE;
                rep++;
            }
#if (APP_ENABLE_MPU == 1)
            if ((MPU->CTRL & 5UL) != 5UL) {
                safety_mpu_init();
                rep++;
            }
#endif
            uint32_t sh_req = SCB_SHCSR_MEMFAULTENA | SCB_SHCSR_BUSFAULTENA | SCB_SHCSR_USGFAULTENA;
            if ((SCB->SHCSR & sh_req) != sh_req) {
                SCB->SHCSR |= sh_req;
                rep++;
            }
            uint32_t st_load = (SystemCoreClock / 1000UL) - 1UL;
            if (SysTick->LOAD != st_load || (SysTick->CTRL & 7UL) != 7UL) {
                SysTick->LOAD = st_load;
                SysTick->CTRL = SYSTICK_CTRL_CLKSOURCE | SYSTICK_CTRL_TICKINT | SYSTICK_CTRL_ENABLE;
                rep++;
            }
            break;
    }

    s_slice_repair_acc += rep;
    s_reg_slice_idx = (uint8_t)((s_reg_slice_idx + 1U) & 7U);
    if (s_reg_slice_idx == 0U) {
        du_inc_reg_refresh(s_slice_repair_acc);
        s_slice_repair_acc = 0U;
    } else if (rep > 0U) {
        /* 检测到异常立即上报，不拖延到下一轮结束 */
        du_inc_reg_refresh(rep);
        s_slice_repair_acc = 0U;
    }
    return rep;
#endif
}

void safety_init_unused_gpios_analog(void)
{
    for (uint8_t p = 0U; p < 7U; ++p) {
        (void)refresh_gpio_port(p);
    }
}

void safety_inject_reg_tamper(void)
{
    TIM3->PSC = 99UL;
    GPIOF->OSPEEDR |= (0x3UL << (6U * 2U));
}

void safety_flash_crc_inject_tamper(void)
{
    s_flash_crc_tamper = 1U;
}

void safety_flash_crc_step(void)
{
    const volatile FlashCrcHeader *hdr = &g_flash_crc_hdr;
    __asm volatile ("" : "+r"(hdr));
    if (hdr->magic != 0x43524331UL || hdr->length_words == 0U) {
        return;
    }

    APP_KPRIV_BSS static uint32_t s_word_idx;
    APP_KPRIV_BSS static uint32_t s_epoch_seen;
    APP_KPRIV_BSS static uint8_t  s_inited;

    if (!s_inited || s_epoch_seen != g_crc_hw_epoch) {
        s_word_idx = 0U;
        s_inited   = 1U;
    }

    RCC->AHB1ENR |= RCC_AHB1ENR_CRCEN;
    (void)RCC->AHB1ENR;

    if (s_word_idx == 0U) {
        s_epoch_seen = g_crc_hw_epoch;
        CRC->CR = 1UL;
    }

    const volatile uint32_t *flash_w = (const volatile uint32_t *)FLASH_BASE;
    uint32_t rem = hdr->length_words - s_word_idx;
    uint32_t chunk = (rem > 256U) ? 256U : rem;
    for (uint32_t i = 0U; i < chunk; ++i) {
        CRC->DR = flash_w[s_word_idx + i];
    }
    s_word_idx += chunk;

    if (s_word_idx >= hdr->length_words) {
        uint32_t calc = CRC->DR ^ s_flash_crc_tamper;
        s_flash_crc_tamper = 0U;
        if (calc == hdr->crc32) {
            g_flash_crc_passes++;
        } else {
            g_flash_crc_fails++;
            safety_hardware_failsafe_cutoff();
            du_emergency_stop_all(1U);
            du_write_sec_mode(SEC_MODE_LOCKED);
        }
        s_word_idx = 0U;
    }
}

void safety_pvd_init(void)
{
    RCC->APB1ENR |= RCC_APB1ENR_PWREN;
    (void)RCC->APB1ENR;
    PWR->CR   = (PWR->CR & ~(7UL << 5)) | PWR_CR_PLS_2V9 | PWR_CR_PVDE;
    EXTI->PR  = (1UL << 16);
    EXTI->RTSR |= (1UL << 16);
    EXTI->IMR  |= (1UL << 16);
    nvic_set_priority(PVD_IRQn, 0U);
    nvic_enable_irq(PVD_IRQn);
}

__attribute__((used)) void PVD_IRQHandler(void)
{
    EXTI->PR = (1UL << 16);
    if (PWR->CSR & PWR_CSR_PVDO) {
        g_pvd_events++;
        safety_hardware_failsafe_cutoff();
        du_persist_save_now();
    }
}

/* ==================== 栈底哨兵检测与故障安全停机 ==================== */
uint8_t safety_check_stacks(void)
{
#if (APP_ENABLE_STACK_SENTINEL == 1)
    if (!rtos_check_stack_sentinels()) {
        du_inc_stack_fail();
        du_emergency_stop_all(1U);
        safety_hardware_failsafe_cutoff();
        return 0U;
    }
#endif
    return 1U;
}

/* 故障安全切断：立即清零电机占空比、断开继电器、断电步进四相、拉低蜂鸣器并亮红灯报警 */
void safety_hardware_failsafe_cutoff(void)
{
    TIM3->CCR1 = 0UL;
    RELAY_PORT->BSRR    = (1UL << (RELAY_PIN + 16U));
    STEPPER_PORT->BSRR  = (0x0FUL << (STEPPER_PIN_A + 16U));
    BEEP_PORT->BSRR     = (1UL << (BEEP_PIN + 16U));
    board_rgb_set(1U, 0U, 0U);
}

/* NMI 处理：捕获 RCC CSS 外部晶振失效中断，无缝回退 16MHz HSI 重锁 168MHz PLL */
__attribute__((used)) void NMI_Handler(void)
{
    if (RCC->CIR & RCC_CIR_CSSF) {
        RCC->CIR |= RCC_CIR_CSSC;
        SystemClock_FallbackHSI();
        du_inc_css_fallback();
        du_uart_log("SEC: ", "CSS Triggered! Fallback to HSI");
    }
}

/* 硬件故障统一 C 处理器：先切断负载，再以护栏感知方式安全记录故障现场并软件热复位 */
__attribute__((used)) void safety_fault_c_handler(uint32_t fault_type, uint32_t *stack_frame)
{
    safety_hardware_failsafe_cutoff();

    uint32_t cfsr  = SCB->CFSR;
    uint32_t mmfar = SCB->MMFAR;
    uint32_t bfar  = SCB->BFAR;
    uint32_t sf_addr = (uint32_t)stack_frame;
    uint8_t  sf_in_guard = 0U;

    extern RtosTCB * volatile g_rtos_curr;
    uint32_t guard_lo = 0U, guard_hi = 0U;
    if (g_rtos_curr && g_rtos_curr->stack_base) {
        guard_lo = (uint32_t)g_rtos_curr->stack_base;
        guard_hi = guard_lo + 32U;
        if (sf_addr >= guard_lo && sf_addr < guard_hi) {
            sf_in_guard = 1U;
        }
    }

    SafetyFaultType rec_type = (SafetyFaultType)fault_type;
    uint32_t addr = (fault_type == (uint32_t)FAULT_MEM_MANAGE) ? mmfar : bfar;

    if (fault_type == (uint32_t)FAULT_MEM_MANAGE) {
        uint8_t mmfar_valid = (cfsr & (1UL << 7)) ? 1U : 0U;
        uint8_t mstkerr     = (cfsr & (1UL << 4)) ? 1U : 0U;
        if (mstkerr || sf_in_guard || (mmfar_valid && guard_hi > guard_lo && mmfar >= guard_lo && mmfar < guard_hi)) {
            rec_type = FAULT_STACK;
            addr = mmfar_valid ? mmfar : sf_addr;
        }
    }

    uint32_t pc = (!sf_in_guard && stack_frame) ? stack_frame[6] : 0U;
    uint32_t lr = (!sf_in_guard && stack_frame) ? stack_frame[5] : 0U;

    du_persist_record_fault(rec_type, pc, lr, cfsr, addr);
    nvic_system_reset();
}

/* 异常汇编跳板宏：立即关中断、区分 MSP/PSP 堆栈帧并将故障类型传给 safety_fault_c_handler */
#define DEFINE_FAULT_TRAMPOLINE(HandlerName, FaultId) \
__attribute__((naked, used)) void HandlerName(void)   \
{                                                     \
    __asm volatile (                                  \
        "cpsid i                    \n"               \
        "tst   lr, #4               \n"               \
        "ite   eq                   \n"               \
        "mrseq r1, msp              \n"               \
        "mrsne r1, psp              \n"               \
        "movs  r0, #" #FaultId "    \n"               \
        "b     safety_fault_c_handler \n"             \
    );                                                \
}

DEFINE_FAULT_TRAMPOLINE(HardFault_Handler,  1)
DEFINE_FAULT_TRAMPOLINE(MemManage_Handler,  2)
DEFINE_FAULT_TRAMPOLINE(BusFault_Handler,   3)
DEFINE_FAULT_TRAMPOLINE(UsageFault_Handler, 4)
