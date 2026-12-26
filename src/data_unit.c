/**
 * @file    data_unit.c
 * @brief   常量表驱动三异构掩码 TMR 数据单元、硬件 CRC32+UID 持久区、单缓冲 UART TX 与 SVC #4 桥接
 * @details 1. 70 项关键状态全部存放在 .kpriv 段 (MPU Region 5: 特权 RW / 非特权 RO)，
 *             由 Flash 常量 8 B 描述表 DU_TMR_DESC[70] 统一约束初值/边界/安全默认值/脏域；
 *          2. 主动态掩码自身带盐 TMR 保护，并派生三份旋转异构掩码 (c[1] 存反码)；
 *          3. du_tmr_read_raw_nolock() 在顺序分支与乱序按位多数两种等价表决实现间随机切换；
 *          4. .noinit 双副本 s_persist_a/b 驻留主 SRAM，跨热复位保留并以硬件 CRC32 + UID 校验；
 *          5. s_dma_fill_color 严格留主 SRAM .bss，供 DMA2_Stream6 异步填屏使用。
 */
#include "data_unit.h"
#include "app_conf.h"
#include "stm32f407xx_min.h"
#include "rtos.h"
#include "mini_fmt.h"
#include "safety_sec.h"
#include "drv_buzzer.h"
#include <stddef.h>
#include <string.h>

extern RtosSem g_sem_lcd_dma;
extern volatile uint32_t g_sec_rand_eq_a;
extern volatile uint32_t g_sec_rand_eq_b;

/* 硬件 CRC->DR 共享仲裁纪元：每次 du_hw_crc32_uid() 占用外设时递增，通知后台 Flash CRC 分片重扫 */
APP_KPRIV_BSS __attribute__((used)) volatile uint32_t g_crc_hw_epoch;

/* DMA2_Stream6 LCD 纯色填充源字（严禁放入 CCMRAM，必须位于主 SRAM .bss） */
static volatile uint16_t s_dma_fill_color;

_Static_assert((offsetof(SystemPersistData, crc32) % 4U) == 0U, "SystemPersistData payload must be 4-byte aligned");
_Static_assert((sizeof(SystemPersistData) % 4U) == 0U, "SystemPersistData size must be 4-byte aligned");

/* ==================== 临界区辅助 ==================== */
/* BASEPRI=0x80 屏蔽系统调用与线程调度，放行高优先级 USART1(6)/EXTI9_5(7) 中断 */
static inline uint32_t du_crit_enter(void)
{
    uint32_t old, val = (8U << 4);
    __asm volatile ("mrs %0, basepri\nmsr basepri, %1" : "=r"(old) : "r"(val) : "memory");
    return old;
}

static inline void du_crit_exit(uint32_t old)
{
    __asm volatile ("msr basepri, %0" :: "r"(old) : "memory");
}

/* UART 发送环形缓冲由 USART1_IRQHandler(prio 6) 与特权线程共享，须用 PRIMASK 保护 */
static inline uint32_t du_irq_lock(void)
{
    uint32_t primask;
    __asm volatile ("mrs %0, primask\ncpsid i" : "=r"(primask) :: "memory");
    return primask;
}

static inline void du_irq_unlock(uint32_t primask)
{
    __asm volatile ("msr primask, %0" :: "r"(primask) : "memory");
}

/* 持久区节流写入与故障锁定（s_persist_fault_locked=1 后禁止常规覆盖已捕获的故障现场） */
APP_NOINIT_SECTION static SystemPersistData s_persist_a;
APP_NOINIT_SECTION static SystemPersistData s_persist_b;
APP_KPRIV_BSS static uint32_t s_persist_seq;
APP_KPRIV_BSS static volatile uint8_t s_persist_dirty;
APP_KPRIV_BSS static uint32_t s_last_persist_save_ms;
APP_KPRIV_BSS static volatile uint8_t s_persist_fault_locked;

/* 8 B 紧凑描述表标志位（较原 20 B/项 方案净省 840 B Flash，语义零损失） */
enum {
    TMR_F_SIGNED      = (1U << 0), /* 有符号 16 位符号扩展字段（如 TEMP_X10_C） */
    TMR_F_U32_FULL    = (1U << 1), /* 无符号 32 位全量程（0..0xFFFFFFFF，安全值为 init） */
    TMR_F_SAFE_ZERO   = (1U << 2), /* 三副本全异不可恢复时回退为 0 而非 init_val */
    TMR_F_SAFE_LOCKED = (1U << 3), /* 不可恢复时强制落入 SEC_MODE_LOCKED (0xC3A5) */
    TMR_F_STEPPER     = (1U << 4)  /* 步进电机有符号累计步数 [-1000000, +1000000] */
};

typedef struct {
    uint16_t init_val;
    uint16_t min_val;
    uint16_t max_val;
    uint8_t  dirty_dom;
    uint8_t  flags;
} DuTmrDesc;

_Static_assert(sizeof(DuTmrDesc) == 8U, "DuTmrDesc must stay 8 bytes");

#define DESC_U(init, mn, mx, dom)    { (uint16_t)(init), (uint16_t)(mn), (uint16_t)(mx), (uint8_t)(dom), 0U }
#define DESC_U_SZ(init, mn, mx, dom) { (uint16_t)(init), (uint16_t)(mn), (uint16_t)(mx), (uint8_t)(dom), TMR_F_SAFE_ZERO }
#define DESC_U_SL(init, mn, mx, dom) { (uint16_t)(init), (uint16_t)(mn), (uint16_t)(mx), (uint8_t)(dom), TMR_F_SAFE_LOCKED }
#define DESC_U32(init, dom)          { (uint16_t)(init), 0U, 0xFFFFU, (uint8_t)(dom), TMR_F_U32_FULL }
#define DESC_I16(init, mn, mx, dom)  { (uint16_t)(int16_t)(init), (uint16_t)(int16_t)(mn), (uint16_t)(int16_t)(mx), (uint8_t)(dom), TMR_F_SIGNED }
#define DESC_STEPPER(dom)            { 0U, 0U, 0U, (uint8_t)(dom), (uint8_t)(TMR_F_SIGNED | TMR_F_STEPPER) }

static const DuTmrDesc DU_TMR_DESC[DU_TMR_COUNT] = {
    [DU_TMR_LED_MODE]             = DESC_U(LED_MODE_MANUAL, 0U, 3U, DU_DOM_LED),
    [DU_TMR_LED_R]                = DESC_U(0U, 0U, 1U, DU_DOM_LED),
    [DU_TMR_LED_G]                = DESC_U(0U, 0U, 1U, DU_DOM_LED),
    [DU_TMR_LED_B]                = DESC_U(1U, 0U, 1U, DU_DOM_LED),
    [DU_TMR_LED_PERIOD_MS]        = DESC_U(400U, 100U, 2000U, DU_DOM_LED),
    [DU_TMR_LED_TOGGLE_CNT]       = DESC_U32(0U, DU_DOM_LED),

    [DU_TMR_BEEP_MODE]            = DESC_U(BEEP_MODE_OFF, 0U, 2U, DU_DOM_BEEP),
    [DU_TMR_BEEP_PULSE_MS]        = DESC_U(80U, 10U, 2000U, DU_DOM_BEEP),
    [DU_TMR_BEEP_CNT]             = DESC_U32(0U, DU_DOM_BEEP),

    [DU_TMR_DC_RUN]               = DESC_U(0U, 0U, 1U, DU_DOM_MOTOR),
    [DU_TMR_DC_DIR]               = DESC_U(0U, 0U, 1U, DU_DOM_MOTOR),
    [DU_TMR_DC_DUTY]              = DESC_U_SZ(50U, 0U, 100U, DU_DOM_MOTOR),

    [DU_TMR_SERVO_ANGLE]          = DESC_U(0U, 0U, 180U, DU_DOM_MOTOR),

    [DU_TMR_STEPPER_DIR]          = DESC_U(STEPPER_STOP, 0U, 2U, DU_DOM_MOTOR),
    [DU_TMR_STEPPER_PHASE]        = DESC_U(0U, 0U, 7U, DU_DOM_MOTOR),
    [DU_TMR_STEPPER_DELAY_MS]     = DESC_U(25U, 5U, 500U, DU_DOM_MOTOR),
    [DU_TMR_STEPPER_STEPS]        = DESC_STEPPER(DU_DOM_MOTOR),

    [DU_TMR_UART_RX_BYTES]        = DESC_U32(0U, DU_DOM_UART),
    [DU_TMR_UART_TX_BYTES]        = DESC_U32(0U, DU_DOM_UART),
    [DU_TMR_UART_DIRTY]           = DESC_U_SZ(1U, 0U, 1U, DU_DOM_UART),

    [DU_TMR_RELAY_ON]             = DESC_U(0U, 0U, 1U, DU_DOM_UART),
    [DU_TMR_RELAY_CNT]            = DESC_U32(0U, DU_DOM_UART),

    [DU_TMR_KEY1_DOWN]            = DESC_U(0U, 0U, 1U, DU_DOM_KEY),
    [DU_TMR_KEY2_DOWN]            = DESC_U(0U, 0U, 1U, DU_DOM_KEY),
    [DU_TMR_KEY1_CNT]             = DESC_U32(0U, DU_DOM_KEY),
    [DU_TMR_KEY2_CNT]             = DESC_U32(0U, DU_DOM_KEY),

    [DU_TMR_ADC_POT_RAW]          = DESC_U(0U, 0U, 4095U, DU_DOM_ADC),
    [DU_TMR_ADC_AUX_RAW]          = DESC_U(0U, 0U, 4095U, DU_DOM_ADC),
    [DU_TMR_ADC_TEMP_RAW]         = DESC_U(0U, 0U, 4095U, DU_DOM_ADC),
    [DU_TMR_ADC_VREF_RAW]         = DESC_U(1500U, 0U, 4095U, DU_DOM_ADC),
    [DU_TMR_VDDA_MV]              = DESC_U(3300U, 1800U, 3600U, DU_DOM_ADC),
    [DU_TMR_POT_MV]               = DESC_U(0U, 0U, 3600U, DU_DOM_ADC),
    [DU_TMR_AUX_MV]               = DESC_U(0U, 0U, 3600U, DU_DOM_ADC),
    [DU_TMR_TEMP_X10_C]           = DESC_I16(250, -400, 1250, DU_DOM_ADC),
    [DU_TMR_ADC_WAVE_HEAD]        = DESC_U(0U, 0U, DU_ADC_WAVE_LEN - 1U, DU_DOM_ADC),

    [DU_TMR_IR_LAST_FRAME]        = DESC_U32(0U, DU_DOM_UART),
    [DU_TMR_IR_LAST_CMD]          = DESC_U(0U, 0U, 255U, DU_DOM_UART),
    [DU_TMR_IR_RX_CNT]            = DESC_U32(0U, DU_DOM_UART),

    [DU_TMR_PHOTO_STATE]          = DESC_U(0U, 0U, 1U, DU_DOM_UART),
    [DU_TMR_PHOTO_CNT]            = DESC_U32(0U, DU_DOM_UART),

    [DU_TMR_SEC_MODE]             = DESC_U_SL(SEC_MODE_NORMAL, 0U, 0xFFFFU, DU_DOM_SEC),
    [DU_TMR_IS_WARM_BOOT]         = DESC_U(0U, 0U, 1U, DU_DOM_SEC),
    [DU_TMR_RESET_CAUSE]          = DESC_U(RESET_CAUSE_COLD_POR, 0U, 10U, DU_DOM_SEC),
    [DU_TMR_COLD_BOOT_CNT]        = DESC_U32(1U, DU_DOM_SEC),
    [DU_TMR_WARM_BOOT_CNT]        = DESC_U32(0U, DU_DOM_SEC),
    [DU_TMR_FAULT_RECOVER_CNT]    = DESC_U32(0U, DU_DOM_SEC),

    [DU_TMR_TMR_REPAIRS]          = DESC_U32(0U, DU_DOM_SEC),
    [DU_TMR_TMR_UNRECOV]          = DESC_U32(0U, DU_DOM_SEC),
    [DU_TMR_CRC_REPAIRS]          = DESC_U32(0U, DU_DOM_SEC),
    [DU_TMR_REG_REFRESHES]        = DESC_U32(0U, DU_DOM_SEC),
    [DU_TMR_REG_REPAIRS]          = DESC_U32(0U, DU_DOM_SEC),
    [DU_TMR_JITTER_OPS]           = DESC_U32(0U, DU_DOM_SEC),
    [DU_TMR_LAST_JITTER_US]       = DESC_U(0U, 0U, 1000U, DU_DOM_SEC),
    [DU_TMR_CFI_FAILS]            = DESC_U32(0U, DU_DOM_SEC),
    [DU_TMR_STACK_FAILS]          = DESC_U32(0U, DU_DOM_SEC),
    [DU_TMR_CSS_FALLBACKS]        = DESC_U32(0U, DU_DOM_SEC),

    [DU_TMR_RNG_LAST]             = DESC_U32(0U, DU_DOM_SEC),
    [DU_TMR_RNG_SAMPLES]          = DESC_U32(0U, DU_DOM_SEC),
    [DU_TMR_RNG_FALLBACKS]        = DESC_U32(0U, DU_DOM_SEC),

    [DU_TMR_UART_AUTH_OK]         = DESC_U(0U, 0U, 1U, DU_DOM_SEC),
    [DU_TMR_UART_AUTH_FAILS]      = DESC_U(0U, 0U, 1000U, DU_DOM_SEC),
    [DU_TMR_UART_LOCKED_UNTIL_MS] = DESC_U32(0U, DU_DOM_SEC),

    [DU_TMR_LAST_FAULT_TYPE]      = DESC_U(FAULT_NONE, 0U, 15U, DU_DOM_SEC),
    [DU_TMR_LAST_FAULT_PC]        = DESC_U32(0U, DU_DOM_SEC),
    [DU_TMR_LAST_FAULT_CFSR]      = DESC_U32(0U, DU_DOM_SEC),
    [DU_TMR_LAST_FAULT_ADDR]      = DESC_U32(0U, DU_DOM_SEC),

    /* 电子密码控制器 (VaultGuard F407)：不可恢复时优先回退为上锁安全态 */
    [DU_TMR_VAULT_STATE]          = DESC_U(VAULT_LOCKED, 0U, 0xFFFFU, DU_DOM_VAULT),
    [DU_TMR_VAULT_PIN]            = DESC_U32(0U, DU_DOM_VAULT), /* 初值由 du_system_init_defaults 写入完整 32 位 "4070" */
    [DU_TMR_VAULT_FAILS]          = DESC_U_SZ(0U, 0U, 10U, DU_DOM_VAULT),
    [DU_TMR_VAULT_LOCKOUT_END_MS] = DESC_U32(0U, DU_DOM_VAULT),
    [DU_TMR_VAULT_UNLOCK_END_MS]  = DESC_U32(0U, DU_DOM_VAULT),
    [DU_TMR_VAULT_TAMPER_FLAGS]   = DESC_U_SZ(0U, 0U, 0xFFFFU, DU_DOM_VAULT),
    [DU_TMR_VAULT_TEMP_THR_X10]   = DESC_I16(APP_VAULT_DEFAULT_TEMP_THR, 300, 650, DU_DOM_ADC),
    [DU_TMR_VAULT_CFG_FLAGS]      = DESC_U((VAULT_CFG_DOOR_TAMP | VAULT_CFG_AUTO_FAN), 0U, 0xFFFFU, DU_DOM_VAULT),
};

/* ==================== 运行时数据单元仓（置于 .kpriv，特权 RW / 非特权 RO） ==================== */
typedef struct {
    DuTmrCell  tmr[DU_TMR_COUNT];
    volatile uint32_t ui_dirty_mask;

    char       seg_buf[9];
    uint16_t   adc_wave[DU_ADC_WAVE_LEN];
    uint16_t   light_wave[DU_ADC_WAVE_LEN];
    char       uart_lines[DU_UART_LOG_LINES][DU_UART_LINE_LEN];
    TouchState touch_shadow;
    uint8_t    touch_reinit_req;

    uint8_t    beep_cmd_type; /* 0=none, 1=sound, 2=pulse, 3=stop */
    uint16_t   beep_cmd_param;
    uint8_t    sys_action_req;

    /* 单缓冲 UART 发送环形队列（消除双拷贝冗余缓冲） */
    volatile char     uart_tx_q[DU_UART_TX_Q_CAP];
    volatile uint16_t uart_tx_head;
    volatile uint16_t uart_tx_tail;
} DataUnitRepo;

APP_KPRIV_BSS static DataUnitRepo s_du;

#define MASK_SALT_0 0x5A3C96E1UL
#define MASK_SALT_1 0xA5C3691EUL
#define MASK_SALT_2 0x3C5AA5C3UL
APP_KPRIV_BSS static volatile uint32_t s_mask_tmr[3];

/* ==================== SVC 操作码定义（全索引化，无内核指针暴露） ==================== */
enum {
    DU_SVC_GET_LAB_SNAP   = 1U,
    DU_SVC_GET_SEC_SNAP   = 2U,
    DU_SVC_TMR_READ       = 3U,
    DU_SVC_TMR_WRITE      = 4U,
    DU_SVC_BEEP_CMD       = 7U,
    DU_SVC_SYS_ACTION     = 8U,
    DU_SVC_LED_RGB_WRITE  = 9U,
    DU_SVC_DC_WRITE       = 10U,
    DU_SVC_STEPPER_ADV    = 11U,
    DU_SVC_RELAY_WRITE    = 12U,
    DU_SVC_SEG_PUSH       = 16U,
    DU_SVC_SEG_CLEAR      = 17U,
    DU_SVC_READ_WAVES     = 18U,
    DU_SVC_READ_TOUCH     = 19U,
    DU_SVC_REQ_TOUCH_INIT = 20U,
    DU_SVC_UART_ENQ_TX    = 21U,
    DU_SVC_UART_LOG       = 22U,
    DU_SVC_UART_CLEAR     = 23U,
    DU_SVC_UART_READ_LOGS = 24U,
    DU_SVC_EMERG_STOP     = 25U,
    DU_SVC_TEST_FLIP      = 26U,
    DU_SVC_CONSUME_DIRTY  = 27U,
    DU_SVC_MARK_DIRTY     = 28U,
    DU_SVC_GET_CYCCNT     = 29U,
    DU_SVC_LCD_DMA_FILL   = 30U,
    DU_SVC_VAULT_GET_SNAP = 31U,
    DU_SVC_VAULT_VERIFY   = 32U,
    DU_SVC_VAULT_CHANGE   = 33U,
    DU_SVC_VAULT_LOCK     = 34U,
    DU_SVC_VAULT_EXTEND   = 35U,
    DU_SVC_VAULT_CLEAR_ALARM = 36U
};

/* ==================== 三异构掩码派生与主掩码 TMR ==================== */
static inline uint32_t ror32(uint32_t v, uint8_t shift)
{
    return (v >> shift) | (v << (32U - shift));
}

static uint32_t mask_tmr_read_nolock(void)
{
    uint32_t m0 = s_mask_tmr[0] ^ MASK_SALT_0;
    uint32_t m1 = s_mask_tmr[1] ^ MASK_SALT_1;
    uint32_t m2 = s_mask_tmr[2] ^ MASK_SALT_2;
    if (m0 == m1 && m1 == m2) return m0;
    if (m0 == m1) { s_mask_tmr[2] = m0 ^ MASK_SALT_2; return m0; }
    if (m0 == m2) { s_mask_tmr[1] = m0 ^ MASK_SALT_1; return m0; }
    if (m1 == m2) { s_mask_tmr[0] = m1 ^ MASK_SALT_0; return m1; }
    uint32_t fb = 0xA55A5AA5UL;
    s_mask_tmr[0] = fb ^ MASK_SALT_0;
    s_mask_tmr[1] = fb ^ MASK_SALT_1;
    s_mask_tmr[2] = fb ^ MASK_SALT_2;
    return fb;
}

static void mask_tmr_write_nolock(uint32_t m)
{
    if (m == 0U) m = 0xA55A5AA5UL;
    s_mask_tmr[0] = m ^ MASK_SALT_0;
    s_mask_tmr[1] = m ^ MASK_SALT_1;
    s_mask_tmr[2] = m ^ MASK_SALT_2;
}

static void derive_three_masks(uint32_t base, uint32_t *m0, uint32_t *m1, uint32_t *m2)
{
    *m0 = base;
    *m1 = ror32(base, 11U) ^ 0x9E3779B9UL;
    *m2 = ror32(base, 23U) ^ 0x517CC1B7UL;
}

uint32_t du_get_dyn_mask(void)
{
    uint32_t key = du_crit_enter();
    uint32_t m = mask_tmr_read_nolock();
    du_crit_exit(key);
    return m;
}

void du_set_dyn_mask(uint32_t mask)
{
    uint32_t key = du_crit_enter();
    mask_tmr_write_nolock(mask);
    du_crit_exit(key);
}

/* 硬件 CRC32 计算（先喂入 96-bit 芯片 UID 绑定本片芯片，防止持久块跨板伪造） */
uint32_t du_hw_crc32_uid(const void *data, uint32_t byte_len)
{
    const volatile uint32_t *uid = (const volatile uint32_t *)CHIP_UID_BASE;
    const uint32_t *w = (const uint32_t *)data;
    uint32_t words = byte_len >> 2;

#if (APP_ENABLE_HW_CRC == 1)
    uint32_t key = du_crit_enter();
    RCC->AHB1ENR |= RCC_AHB1ENR_CRCEN;
    (void)RCC->AHB1ENR;
    g_crc_hw_epoch++;
    CRC->CR = 1UL;
    CRC->DR = uid[0];
    CRC->DR = uid[1];
    CRC->DR = uid[2];
    for (uint32_t i = 0U; i < words; ++i) {
        CRC->DR = w[i];
    }
    uint32_t res = CRC->DR;
    du_crit_exit(key);
    return res;
#else
    uint32_t crc = 0xFFFFFFFFUL ^ uid[0] ^ uid[1] ^ uid[2];
    for (uint32_t i = 0U; i < words; ++i) {
        crc ^= w[i];
        for (uint8_t b = 0U; b < 32U; ++b) {
            crc = (crc & 1UL) ? ((crc >> 1) ^ 0xEDB88320UL) : (crc >> 1);
        }
    }
    return ~crc;
#endif
}

/* ==================== 统一三异构掩码 TMR 核心操作 ==================== */
static inline uint32_t desc_init_val(const DuTmrDesc *d)
{
    if (d->flags & TMR_F_SIGNED) {
        return (uint32_t)(int32_t)(int16_t)d->init_val;
    }
    return (uint32_t)d->init_val;
}

static inline uint32_t desc_safe_val(const DuTmrDesc *d)
{
    if (d->flags & TMR_F_SAFE_ZERO)   return 0U;
    if (d->flags & TMR_F_SAFE_LOCKED) return (uint32_t)SEC_MODE_LOCKED;
    return desc_init_val(d);
}

static uint32_t clamp_desc_val(const DuTmrDesc *d, uint32_t raw)
{
    if (d->flags & TMR_F_U32_FULL) {
        return raw;
    }
    if (d->flags & TMR_F_SIGNED) {
        int32_t v  = (int32_t)raw;
        int32_t mn = (d->flags & TMR_F_STEPPER) ? -1000000 : (int32_t)(int16_t)d->min_val;
        int32_t mx = (d->flags & TMR_F_STEPPER) ?  1000000 : (int32_t)(int16_t)d->max_val;
        if (v < mn) return (uint32_t)mn;
        if (v > mx) return (uint32_t)mx;
        return raw;
    }
    if (raw < (uint32_t)d->min_val) return (uint32_t)d->min_val;
    if (raw > (uint32_t)d->max_val) return (uint32_t)d->max_val;
    return raw;
}

static void tmr_encode_cell(DuTmrCell *u, uint32_t v, uint32_t m0, uint32_t m1, uint32_t m2)
{
    u->c[0] = v ^ m0;
    u->c[1] = (~v) ^ m1;
    u->c[2] = v ^ m2;
}

/* 双路径等价表决读取单个 TMR 单元：随机在顺序分支(A)与乱序按位多数(B)间切换，并自动原地修复单副本翻转 */
static uint32_t du_tmr_read_raw_nolock(DuTmrId id, uint8_t *repaired, uint8_t *unrecov)
{
    DuTmrCell *u = &s_du.tmr[id];
    const DuTmrDesc *d = &DU_TMR_DESC[id];
    uint32_t m0, m1, m2;
    derive_three_masks(mask_tmr_read_nolock(), &m0, &m1, &m2);

    uint32_t v0, v1, v2;
    uint32_t res;

    *repaired = 0U;
    *unrecov  = 0U;

    if (((DWT_CYCCNT ^ m0) & 1UL) == 0UL) {
        /* 等价实现 A：顺序读取 + 分支表决 */
        g_sec_rand_eq_a++;
        v0 = u->c[0] ^ m0;
        v1 = ~(u->c[1] ^ m1);
        v2 = u->c[2] ^ m2;

        if (v0 == v1 && v1 == v2) {
            res = v0;
        } else if (v0 == v1) {
            res = v0;
            u->c[2] = res ^ m2;
            *repaired = 1U;
        } else if (v0 == v2) {
            res = v0;
            u->c[1] = (~res) ^ m1;
            *repaired = 1U;
        } else if (v1 == v2) {
            res = v1;
            u->c[0] = res ^ m0;
            *repaired = 1U;
        } else {
            res = desc_safe_val(d);
            tmr_encode_cell(u, res, m0, m1, m2);
            *unrecov = 1U;
        }
    } else {
        /* 等价实现 B：乱序读取 + 按位多数逻辑表决 */
        g_sec_rand_eq_b++;
        v2 = u->c[2] ^ m2;
        v0 = u->c[0] ^ m0;
        v1 = ~(u->c[1] ^ m1);

        uint32_t maj = (v0 & v1) | (v1 & v2) | (v0 & v2);
        uint8_t match = (uint8_t)((v0 == maj) + (v1 == maj) + (v2 == maj));
        if (match == 3U) {
            res = maj;
        } else if (match == 2U) {
            res = maj;
            if (v0 != maj) u->c[0] = res ^ m0;
            if (v1 != maj) u->c[1] = (~res) ^ m1;
            if (v2 != maj) u->c[2] = res ^ m2;
            *repaired = 1U;
        } else {
            res = desc_safe_val(d);
            tmr_encode_cell(u, res, m0, m1, m2);
            *unrecov = 1U;
        }
    }

    uint32_t clamped = clamp_desc_val(d, res);
    if (clamped != res) {
        tmr_encode_cell(u, clamped, m0, m1, m2);
        res = clamped;
    }
    return res;
}

static void du_bump_tmr_stat(uint8_t repaired, uint8_t unrecov)
{
    uint32_t m0, m1, m2;
    derive_three_masks(mask_tmr_read_nolock(), &m0, &m1, &m2);
    if (repaired) {
        uint8_t r = 0U, un = 0U;
        uint32_t cur = du_tmr_read_raw_nolock(DU_TMR_TMR_REPAIRS, &r, &un);
        tmr_encode_cell(&s_du.tmr[DU_TMR_TMR_REPAIRS], cur + 1U, m0, m1, m2);
        s_du.ui_dirty_mask |= DU_DOM_BIT(DU_DOM_SEC);
    }
    if (unrecov) {
        uint8_t r = 0U, un = 0U;
        uint32_t cur = du_tmr_read_raw_nolock(DU_TMR_TMR_UNRECOV, &r, &un);
        tmr_encode_cell(&s_du.tmr[DU_TMR_TMR_UNRECOV], cur + 1U, m0, m1, m2);
        s_du.ui_dirty_mask |= DU_DOM_BIT(DU_DOM_SEC);
    }
}

static uint32_t du_tmr_read_priv(DuTmrId id)
{
    if ((uint32_t)id >= (uint32_t)DU_TMR_COUNT) {
        du_inc_cfi_fail();
        return 0U;
    }
    uint32_t key = du_crit_enter();
    uint8_t rep = 0U, unrec = 0U;
    uint32_t res = du_tmr_read_raw_nolock(id, &rep, &unrec);
    if ((rep || unrec) && (id != DU_TMR_TMR_REPAIRS) && (id != DU_TMR_TMR_UNRECOV)) {
        du_bump_tmr_stat(rep, unrec);
    }
    du_crit_exit(key);
    return res;
}

static void du_tmr_write_priv(DuTmrId id, uint32_t val)
{
    if ((uint32_t)id >= (uint32_t)DU_TMR_COUNT) {
        du_inc_cfi_fail();
        return;
    }
    const DuTmrDesc *d = &DU_TMR_DESC[id];
    uint32_t key = du_crit_enter();
    uint32_t v   = clamp_desc_val(d, val);
    uint32_t m0, m1, m2;
    derive_three_masks(mask_tmr_read_nolock(), &m0, &m1, &m2);
    uint32_t new_c0 = v ^ m0;
    if (s_du.tmr[id].c[0] != new_c0) {
        if (d->dirty_dom != (uint8_t)DU_DOM_NONE) {
            s_du.ui_dirty_mask |= DU_DOM_BIT(d->dirty_dom);
        }
        if (id == DU_TMR_TEMP_X10_C) {
            s_du.ui_dirty_mask |= DU_DOM_BIT(DU_DOM_TOPBAR);
        }
    }
    tmr_encode_cell(&s_du.tmr[id], v, m0, m1, m2);
    s_persist_dirty = 1U;
    du_crit_exit(key);
}

static uint32_t du_tmr_read(DuTmrId id)
{
    if (rtos_in_unprivileged()) {
        return rtos_svc_du_call(DU_SVC_TMR_READ, (uint32_t)id, 0U, 0U);
    }
    return du_tmr_read_priv(id);
}

static void du_tmr_write(DuTmrId id, uint32_t val)
{
    if (rtos_in_unprivileged()) {
        (void)rtos_svc_du_call(DU_SVC_TMR_WRITE, (uint32_t)id, val, 0U);
        return;
    }
    du_tmr_write_priv(id, val);
}

/* ==================== 系统初始化与 .noinit A/B 乒乓持久管理 ==================== */
void du_system_init_defaults(uint32_t dyn_mask)
{
    uint32_t key = du_crit_enter();
    memset(&s_du, 0, sizeof(s_du));
    mask_tmr_write_nolock(dyn_mask ? dyn_mask : 0xA55A5AA5UL);
    s_persist_dirty = 1U;
    s_persist_fault_locked = 0U;

    uint32_t m0, m1, m2;
    derive_three_masks(mask_tmr_read_nolock(), &m0, &m1, &m2);
    for (uint8_t id = 0U; id < (uint8_t)DU_TMR_COUNT; ++id) {
        uint32_t v = clamp_desc_val(&DU_TMR_DESC[id], desc_init_val(&DU_TMR_DESC[id]));
        tmr_encode_cell(&s_du.tmr[id], v, m0, m1, m2);
    }
    tmr_encode_cell(&s_du.tmr[DU_TMR_VAULT_PIN],   0x30373034UL, m0, m1, m2); /* 默认 PIN "4070" (ASCII 小端打包) */
    s_du.ui_dirty_mask = 0xFFFFFFFFUL;
    memcpy(s_du.seg_buf, "LOCK----", 9U);
    du_crit_exit(key);
}

static uint8_t persist_is_valid(const SystemPersistData *p)
{
    if (p->magic != DU_PERSIST_MAGIC) return 0U;
    uint32_t payload_len = (uint32_t)offsetof(SystemPersistData, crc32);
    uint32_t calc = du_hw_crc32_uid(p, payload_len);
    return (calc == p->crc32) ? 1U : 0U;
}

static void persist_sign(SystemPersistData *p)
{
    p->magic = DU_PERSIST_MAGIC;
    uint32_t payload_len = (uint32_t)offsetof(SystemPersistData, crc32);
    p->crc32 = du_hw_crc32_uid(p, payload_len);
}

uint8_t du_persist_try_restore(SystemPersistData *out_data)
{
    uint8_t va = persist_is_valid(&s_persist_a);
    uint8_t vb = persist_is_valid(&s_persist_b);

    if (va && vb) {
        *out_data = (s_persist_a.seq >= s_persist_b.seq) ? s_persist_a : s_persist_b;
        s_persist_seq = out_data->seq;
        return 1U;
    } else if (va) {
        *out_data = s_persist_a;
        out_data->crc_repairs_total++;
        s_persist_b = *out_data;
        persist_sign(&s_persist_b);
        s_persist_seq = out_data->seq;
        return 1U;
    } else if (vb) {
        *out_data = s_persist_b;
        out_data->crc_repairs_total++;
        s_persist_a = *out_data;
        persist_sign(&s_persist_a);
        s_persist_seq = out_data->seq;
        return 1U;
    }
    return 0U;
}

static void persist_build_snapshot(SystemPersistData *snap)
{
    memset(snap, 0, sizeof(*snap));
    snap->dyn_mask          = du_get_dyn_mask();
    snap->seq               = ++s_persist_seq;

    snap->cold_boot_cnt     = du_tmr_read_priv(DU_TMR_COLD_BOOT_CNT);
    snap->warm_boot_cnt     = du_tmr_read_priv(DU_TMR_WARM_BOOT_CNT);
    snap->fault_recover_cnt = du_tmr_read_priv(DU_TMR_FAULT_RECOVER_CNT);
    snap->tmr_repairs_total = du_tmr_read_priv(DU_TMR_TMR_REPAIRS);
    snap->tmr_unrecov_total = du_tmr_read_priv(DU_TMR_TMR_UNRECOV);
    snap->crc_repairs_total = du_tmr_read_priv(DU_TMR_CRC_REPAIRS);
    snap->reg_refresh_total = du_tmr_read_priv(DU_TMR_REG_REFRESHES);
    snap->reg_repairs_total = du_tmr_read_priv(DU_TMR_REG_REPAIRS);
    snap->css_fallback_cnt  = du_tmr_read_priv(DU_TMR_CSS_FALLBACKS);
    snap->cfi_fail_cnt      = du_tmr_read_priv(DU_TMR_CFI_FAILS);
    snap->stack_fail_cnt    = du_tmr_read_priv(DU_TMR_STACK_FAILS);

    snap->last_reset_cause  = (uint8_t)du_tmr_read_priv(DU_TMR_RESET_CAUSE);
    snap->last_fault_type   = (uint8_t)du_tmr_read_priv(DU_TMR_LAST_FAULT_TYPE);
    snap->sec_mode          = (uint16_t)du_tmr_read_priv(DU_TMR_SEC_MODE);
    snap->last_fault_pc     = du_tmr_read_priv(DU_TMR_LAST_FAULT_PC);
    snap->last_fault_cfsr   = du_tmr_read_priv(DU_TMR_LAST_FAULT_CFSR);
    snap->last_fault_addr   = du_tmr_read_priv(DU_TMR_LAST_FAULT_ADDR);

    snap->led_mode          = (uint8_t)du_tmr_read_priv(DU_TMR_LED_MODE);
    snap->led_r             = (uint8_t)du_tmr_read_priv(DU_TMR_LED_R);
    snap->led_g             = (uint8_t)du_tmr_read_priv(DU_TMR_LED_G);
    snap->led_b             = (uint8_t)du_tmr_read_priv(DU_TMR_LED_B);
    snap->led_period_ms     = (uint16_t)du_tmr_read_priv(DU_TMR_LED_PERIOD_MS);
    snap->led_toggle_cnt    = du_tmr_read_priv(DU_TMR_LED_TOGGLE_CNT);

    snap->dc_run            = (uint8_t)du_tmr_read_priv(DU_TMR_DC_RUN);
    snap->dc_dir            = (uint8_t)du_tmr_read_priv(DU_TMR_DC_DIR);
    snap->dc_duty           = (uint8_t)du_tmr_read_priv(DU_TMR_DC_DUTY);
    snap->servo_angle       = (uint8_t)du_tmr_read_priv(DU_TMR_SERVO_ANGLE);
    snap->stepper_dir       = (uint8_t)du_tmr_read_priv(DU_TMR_STEPPER_DIR);
    snap->stepper_delay_ms  = (uint16_t)du_tmr_read_priv(DU_TMR_STEPPER_DELAY_MS);
    snap->stepper_steps     = (int32_t)du_tmr_read_priv(DU_TMR_STEPPER_STEPS);

    snap->relay_on          = (uint8_t)du_tmr_read_priv(DU_TMR_RELAY_ON);
    snap->relay_cnt         = du_tmr_read_priv(DU_TMR_RELAY_CNT);
    snap->key1_cnt          = du_tmr_read_priv(DU_TMR_KEY1_CNT);
    snap->key2_cnt          = du_tmr_read_priv(DU_TMR_KEY2_CNT);
    snap->ir_rx_cnt         = du_tmr_read_priv(DU_TMR_IR_RX_CNT);
    snap->photo_cnt         = du_tmr_read_priv(DU_TMR_PHOTO_CNT);

    uint32_t key = du_crit_enter();
    memcpy(snap->seg_buf, s_du.seg_buf, 8U);
    du_crit_exit(key);

    uint32_t now = millis();
    uint32_t vstate = du_tmr_read_priv(DU_TMR_VAULT_STATE);
    uint32_t lock_end = du_tmr_read_priv(DU_TMR_VAULT_LOCKOUT_END_MS);
    uint32_t pin_u32 = du_tmr_read_priv(DU_TMR_VAULT_PIN);
    snap->vault_pin_masked     = pin_u32 ^ snap->dyn_mask;
    snap->vault_state          = (uint16_t)vstate;
    snap->vault_tamper_flags   = (uint16_t)du_tmr_read_priv(DU_TMR_VAULT_TAMPER_FLAGS);
    snap->vault_fails          = (uint8_t)du_tmr_read_priv(DU_TMR_VAULT_FAILS);
    snap->vault_cfg_flags      = (uint8_t)du_tmr_read_priv(DU_TMR_VAULT_CFG_FLAGS);
    snap->vault_temp_thr_x10   = (int16_t)(int32_t)du_tmr_read_priv(DU_TMR_VAULT_TEMP_THR_X10);
    if (vstate == VAULT_LOCKOUT && (int32_t)(lock_end - now) > 0) {
        snap->vault_lockout_rem_ms = (uint32_t)(lock_end - now);
    } else {
        snap->vault_lockout_rem_ms = 0U;
    }
    persist_sign(snap);
}

void du_persist_save_now(void)
{
    SystemPersistData snap;
    persist_build_snapshot(&snap);
    uint32_t key = du_crit_enter();
    s_persist_a = snap;
    __asm volatile ("dsb" ::: "memory");
    s_persist_b = snap;
    s_persist_dirty = 0U;
    s_last_persist_save_ms = millis();
    du_crit_exit(key);
}

void du_persist_save_if_dirty(uint32_t now_ms)
{
    if (s_persist_fault_locked) {
        return;
    }
    if (!s_persist_dirty || (uint32_t)(now_ms - s_last_persist_save_ms) < 1000U) {
        return;
    }
    SystemPersistData snap;
    persist_build_snapshot(&snap);

    uint32_t key = du_crit_enter();
    uint8_t va = persist_is_valid(&s_persist_a);
    uint8_t vb = persist_is_valid(&s_persist_b);
    if (!va || (vb && s_persist_a.seq <= s_persist_b.seq)) {
        s_persist_a = snap;
    } else {
        s_persist_b = snap;
    }
    s_persist_dirty = 0U;
    s_last_persist_save_ms = now_ms;
    du_crit_exit(key);
}

void du_persist_record_fault(SafetyFaultType ftype, uint32_t pc, uint32_t lr, uint32_t cfsr, uint32_t addr)
{
    uint32_t key = du_crit_enter();
    s_persist_fault_locked = 1U;
    s_persist_dirty = 0U;
    SystemPersistData snap;
    if (!du_persist_try_restore(&snap)) {
        memset(&snap, 0, sizeof(snap));
        snap.dyn_mask = du_get_dyn_mask();
    }
    snap.seq             = ++s_persist_seq;
    snap.last_fault_type = (uint8_t)ftype | 0x80U;
    snap.last_fault_pc   = pc;
    snap.last_fault_lr   = lr;
    snap.last_fault_cfsr = cfsr;
    snap.last_fault_addr = addr;
    if (ftype == FAULT_STACK) {
        snap.stack_fail_cnt++;
    }
    if (snap.sec_mode != (uint16_t)SEC_MODE_LOCKED) {
        snap.sec_mode = (uint16_t)SEC_MODE_NORMAL;
    }
    persist_sign(&snap);
    s_persist_a = snap;
    __asm volatile ("dsb" ::: "memory");
    s_persist_b = snap;
    du_crit_exit(key);
}

void du_apply_restored_state(const SystemPersistData *p, uint8_t keep_actuators_safe)
{
    du_tmr_write_priv(DU_TMR_TMR_REPAIRS,     p->tmr_repairs_total);
    du_tmr_write_priv(DU_TMR_TMR_UNRECOV,     p->tmr_unrecov_total);
    du_tmr_write_priv(DU_TMR_CRC_REPAIRS,     p->crc_repairs_total);
    du_tmr_write_priv(DU_TMR_REG_REFRESHES,   p->reg_refresh_total);
    du_tmr_write_priv(DU_TMR_REG_REPAIRS,     p->reg_repairs_total);
    du_tmr_write_priv(DU_TMR_CSS_FALLBACKS,   p->css_fallback_cnt);
    du_tmr_write_priv(DU_TMR_CFI_FAILS,       p->cfi_fail_cnt);
    du_tmr_write_priv(DU_TMR_STACK_FAILS,     p->stack_fail_cnt);

    du_tmr_write_priv(DU_TMR_LAST_FAULT_TYPE, (uint32_t)(p->last_fault_type & 0x7FU));
    du_tmr_write_priv(DU_TMR_LAST_FAULT_PC,   p->last_fault_pc);
    du_tmr_write_priv(DU_TMR_LAST_FAULT_CFSR, p->last_fault_cfsr);
    du_tmr_write_priv(DU_TMR_LAST_FAULT_ADDR, p->last_fault_addr);

    du_tmr_write_priv(DU_TMR_LED_MODE,        p->led_mode);
    du_tmr_write_priv(DU_TMR_LED_R,           p->led_r);
    du_tmr_write_priv(DU_TMR_LED_G,           p->led_g);
    du_tmr_write_priv(DU_TMR_LED_B,           p->led_b);
    du_tmr_write_priv(DU_TMR_LED_PERIOD_MS,   p->led_period_ms);
    du_tmr_write_priv(DU_TMR_LED_TOGGLE_CNT,  p->led_toggle_cnt);

    if (keep_actuators_safe) {
        du_tmr_write_priv(DU_TMR_DC_RUN,      0U);
        du_tmr_write_priv(DU_TMR_STEPPER_DIR, STEPPER_STOP);
        du_tmr_write_priv(DU_TMR_RELAY_ON,    0U);
        du_tmr_write_priv(DU_TMR_SEC_MODE,    SEC_MODE_NORMAL);
    } else {
        du_tmr_write_priv(DU_TMR_DC_RUN,      p->dc_run);
        du_tmr_write_priv(DU_TMR_STEPPER_DIR, p->stepper_dir);
        du_tmr_write_priv(DU_TMR_RELAY_ON,    p->relay_on);
        du_tmr_write_priv(DU_TMR_SEC_MODE,    p->sec_mode ? p->sec_mode : SEC_MODE_NORMAL);
    }
    du_tmr_write_priv(DU_TMR_DC_DIR,           p->dc_dir);
    du_tmr_write_priv(DU_TMR_DC_DUTY,          p->dc_duty);
    du_tmr_write_priv(DU_TMR_SERVO_ANGLE,      p->servo_angle);
    du_tmr_write_priv(DU_TMR_STEPPER_DELAY_MS, p->stepper_delay_ms);
    du_tmr_write_priv(DU_TMR_STEPPER_STEPS,    (uint32_t)p->stepper_steps);

    du_tmr_write_priv(DU_TMR_RELAY_CNT,        p->relay_cnt);
    du_tmr_write_priv(DU_TMR_KEY1_CNT,         p->key1_cnt);
    du_tmr_write_priv(DU_TMR_KEY2_CNT,         p->key2_cnt);
    du_tmr_write_priv(DU_TMR_IR_RX_CNT,        p->ir_rx_cnt);
    du_tmr_write_priv(DU_TMR_PHOTO_CNT,        p->photo_cnt);

    /* 恢复电子密码控制器配置、加密口令与防复位绕过锁定状态 */
    uint32_t pin_restored = p->vault_pin_masked ^ p->dyn_mask;
    if (pin_restored != 0U) {
        du_tmr_write_priv(DU_TMR_VAULT_PIN, pin_restored);
    }
    du_tmr_write_priv(DU_TMR_VAULT_CFG_FLAGS,    p->vault_cfg_flags);
    du_tmr_write_priv(DU_TMR_VAULT_TEMP_THR_X10, (uint32_t)(int32_t)(p->vault_temp_thr_x10 ? p->vault_temp_thr_x10 : APP_VAULT_DEFAULT_TEMP_THR));
    du_tmr_write_priv(DU_TMR_VAULT_FAILS,        p->vault_fails);
    du_tmr_write_priv(DU_TMR_VAULT_TAMPER_FLAGS, p->vault_tamper_flags);

    uint32_t key = du_crit_enter();
    memcpy(s_du.seg_buf, p->seg_buf, 8U);
    s_du.seg_buf[8] = '\0';
    du_crit_exit(key);

    if (p->vault_state == VAULT_LOCKOUT && p->vault_lockout_rem_ms > 0U) {
        /* 关键抗攻击防线：跨热复位/看门狗复位保持错密锁止倒计时，严禁复位绕过 */
        uint32_t lock_end = millis() + p->vault_lockout_rem_ms;
        uint32_t rem_s = (p->vault_lockout_rem_ms + 999U) / 1000U;
        char seg[9];
        mini_snprintf(seg, sizeof(seg), "ERR--%02uS", (unsigned)(rem_s % 100U));
        du_tmr_write_priv(DU_TMR_VAULT_STATE,          VAULT_LOCKOUT);
        du_tmr_write_priv(DU_TMR_VAULT_LOCKOUT_END_MS, lock_end);
        du_tmr_write_priv(DU_TMR_UART_LOCKED_UNTIL_MS, lock_end);
        du_tmr_write_priv(DU_TMR_UART_AUTH_OK,         0U);
        du_tmr_write_priv(DU_TMR_UART_AUTH_FAILS,      p->vault_fails);
        du_tmr_write_priv(DU_TMR_SERVO_ANGLE,          0U);
        du_tmr_write_priv(DU_TMR_RELAY_ON,             0U);
        du_tmr_write_priv(DU_TMR_DC_RUN,               0U);
        du_tmr_write_priv(DU_TMR_STEPPER_DIR,          STEPPER_STOP);
        du_seg_set_text_priv(seg);
    } else if (keep_actuators_safe) {
        du_tmr_write_priv(DU_TMR_VAULT_STATE,          VAULT_LOCKED);
        du_tmr_write_priv(DU_TMR_VAULT_LOCKOUT_END_MS, 0U);
        du_tmr_write_priv(DU_TMR_SERVO_ANGLE,          0U);
        du_seg_set_text_priv("LOCK----");
    } else {
        uint16_t vs = p->vault_state;
        if (vs == VAULT_ALARM) {
            du_tmr_write_priv(DU_TMR_VAULT_STATE, VAULT_ALARM);
            du_tmr_write_priv(DU_TMR_SERVO_ANGLE, 0U);
            du_tmr_write_priv(DU_TMR_RELAY_ON,    0U);
            du_tmr_write_priv(DU_TMR_DC_RUN,      0U);
            du_tmr_write_priv(DU_TMR_STEPPER_DIR, STEPPER_STOP);
            du_seg_set_text_priv("ALRT----");
        } else if (vs == VAULT_UNLOCKED) {
            /* 开锁态经热复位后强制安全落锁、断继电器、清倒计时残留 */
            du_tmr_write_priv(DU_TMR_VAULT_STATE, VAULT_LOCKED);
            du_tmr_write_priv(DU_TMR_SERVO_ANGLE, 0U);
            du_tmr_write_priv(DU_TMR_RELAY_ON,    0U);
            du_tmr_write_priv(DU_TMR_DC_RUN,      0U);
            du_tmr_write_priv(DU_TMR_STEPPER_DIR, STEPPER_STOP);
            du_tmr_write_priv(DU_TMR_UART_AUTH_OK, 0U);
            du_seg_set_text_priv("LOCK----");
        } else {
            /* 普通软复位默认安全回锁（保留 servo_angle 等参数供 Test D 验证） */
            du_tmr_write_priv(DU_TMR_VAULT_STATE, VAULT_LOCKED);
        }
        du_tmr_write_priv(DU_TMR_VAULT_LOCKOUT_END_MS, 0U);
    }
}

void du_set_boot_info(uint8_t is_warm, BootResetCause cause, uint32_t cold_cnt, uint32_t warm_cnt, uint32_t fault_rec_cnt)
{
    du_tmr_write_priv(DU_TMR_IS_WARM_BOOT,      is_warm ? 1U : 0U);
    du_tmr_write_priv(DU_TMR_RESET_CAUSE,       (uint32_t)cause);
    du_tmr_write_priv(DU_TMR_COLD_BOOT_CNT,     cold_cnt);
    du_tmr_write_priv(DU_TMR_WARM_BOOT_CNT,     warm_cnt);
    du_tmr_write_priv(DU_TMR_FAULT_RECOVER_CNT, fault_rec_cnt);
}

/* ==================== 特权态内部实现 ==================== */
static void du_get_lab_snapshot_priv(LabSnapshot *out)
{
    if (!out) return;
    out->led_mode         = (LedMode)du_tmr_read_priv(DU_TMR_LED_MODE);
    out->led_r            = (uint8_t)du_tmr_read_priv(DU_TMR_LED_R);
    out->led_g            = (uint8_t)du_tmr_read_priv(DU_TMR_LED_G);
    out->led_b            = (uint8_t)du_tmr_read_priv(DU_TMR_LED_B);
    out->led_period_ms    = (uint16_t)du_tmr_read_priv(DU_TMR_LED_PERIOD_MS);
    out->led_toggle_cnt   = du_tmr_read_priv(DU_TMR_LED_TOGGLE_CNT);

    out->beep_mode        = (BeepMode)du_tmr_read_priv(DU_TMR_BEEP_MODE);
    out->beep_pulse_ms    = (uint16_t)du_tmr_read_priv(DU_TMR_BEEP_PULSE_MS);
    out->beep_cnt         = du_tmr_read_priv(DU_TMR_BEEP_CNT);

    out->dc_run           = (uint8_t)du_tmr_read_priv(DU_TMR_DC_RUN);
    out->dc_dir           = (uint8_t)du_tmr_read_priv(DU_TMR_DC_DIR);
    out->dc_duty          = (uint8_t)du_tmr_read_priv(DU_TMR_DC_DUTY);

    out->servo_angle      = (uint8_t)du_tmr_read_priv(DU_TMR_SERVO_ANGLE);

    out->stepper_dir      = (StepperDir)du_tmr_read_priv(DU_TMR_STEPPER_DIR);
    out->stepper_phase    = (uint8_t)du_tmr_read_priv(DU_TMR_STEPPER_PHASE);
    out->stepper_delay_ms = (uint16_t)du_tmr_read_priv(DU_TMR_STEPPER_DELAY_MS);
    out->stepper_steps    = (int32_t)du_tmr_read_priv(DU_TMR_STEPPER_STEPS);

    out->uart_rx_bytes    = du_tmr_read_priv(DU_TMR_UART_RX_BYTES);
    out->uart_tx_bytes    = du_tmr_read_priv(DU_TMR_UART_TX_BYTES);
    out->uart_dirty       = (uint8_t)du_tmr_read_priv(DU_TMR_UART_DIRTY);

    out->relay_on         = (uint8_t)du_tmr_read_priv(DU_TMR_RELAY_ON);
    out->relay_cnt        = du_tmr_read_priv(DU_TMR_RELAY_CNT);

    out->key1_down        = (uint8_t)du_tmr_read_priv(DU_TMR_KEY1_DOWN);
    out->key2_down        = (uint8_t)du_tmr_read_priv(DU_TMR_KEY2_DOWN);
    out->key1_cnt         = du_tmr_read_priv(DU_TMR_KEY1_CNT);
    out->key2_cnt         = du_tmr_read_priv(DU_TMR_KEY2_CNT);

    out->adc_pot_raw      = (uint16_t)du_tmr_read_priv(DU_TMR_ADC_POT_RAW);
    out->adc_aux_raw      = (uint16_t)du_tmr_read_priv(DU_TMR_ADC_AUX_RAW);
    out->adc_temp_raw     = (uint16_t)du_tmr_read_priv(DU_TMR_ADC_TEMP_RAW);
    out->adc_vref_raw     = (uint16_t)du_tmr_read_priv(DU_TMR_ADC_VREF_RAW);
    out->vdda_mv          = (uint16_t)du_tmr_read_priv(DU_TMR_VDDA_MV);
    out->pot_mv           = (uint16_t)du_tmr_read_priv(DU_TMR_POT_MV);
    out->aux_mv           = (uint16_t)du_tmr_read_priv(DU_TMR_AUX_MV);
    out->temp_x10_c       = (int16_t)(int32_t)du_tmr_read_priv(DU_TMR_TEMP_X10_C);
    out->adc_wave_head    = (uint8_t)du_tmr_read_priv(DU_TMR_ADC_WAVE_HEAD);

    out->ir_last_frame    = du_tmr_read_priv(DU_TMR_IR_LAST_FRAME);
    out->ir_last_cmd      = (uint8_t)du_tmr_read_priv(DU_TMR_IR_LAST_CMD);
    out->ir_rx_cnt        = du_tmr_read_priv(DU_TMR_IR_RX_CNT);

    out->photo_state      = (uint8_t)du_tmr_read_priv(DU_TMR_PHOTO_STATE);
    out->photo_cnt        = du_tmr_read_priv(DU_TMR_PHOTO_CNT);

    uint32_t key = du_crit_enter();
    memcpy(out->seg_buf, s_du.seg_buf, 9U);
    du_crit_exit(key);
}

static void du_get_safety_snapshot_priv(SafetySnapshot *out)
{
    if (!out) return;
    out->is_warm_boot      = (uint8_t)du_tmr_read_priv(DU_TMR_IS_WARM_BOOT);
    out->reset_cause       = (BootResetCause)du_tmr_read_priv(DU_TMR_RESET_CAUSE);
    out->cold_boot_cnt     = du_tmr_read_priv(DU_TMR_COLD_BOOT_CNT);
    out->warm_boot_cnt     = du_tmr_read_priv(DU_TMR_WARM_BOOT_CNT);
    out->fault_recover_cnt = du_tmr_read_priv(DU_TMR_FAULT_RECOVER_CNT);
    out->sec_mode          = (SecModeState)du_tmr_read_priv(DU_TMR_SEC_MODE);

    out->dyn_mask          = du_get_dyn_mask();
    out->rng_last          = du_tmr_read_priv(DU_TMR_RNG_LAST);
    out->rng_samples       = du_tmr_read_priv(DU_TMR_RNG_SAMPLES);
    out->rng_fallbacks     = du_tmr_read_priv(DU_TMR_RNG_FALLBACKS);

    out->tmr_repairs       = du_tmr_read_priv(DU_TMR_TMR_REPAIRS);
    out->tmr_unrecov       = du_tmr_read_priv(DU_TMR_TMR_UNRECOV);
    out->crc_repairs       = du_tmr_read_priv(DU_TMR_CRC_REPAIRS);
    out->reg_refreshes     = du_tmr_read_priv(DU_TMR_REG_REFRESHES);
    out->reg_repairs       = du_tmr_read_priv(DU_TMR_REG_REPAIRS);
    out->jitter_ops        = du_tmr_read_priv(DU_TMR_JITTER_OPS);
    out->last_jitter_us    = (uint16_t)du_tmr_read_priv(DU_TMR_LAST_JITTER_US);
    out->cfi_fails         = du_tmr_read_priv(DU_TMR_CFI_FAILS);
    out->stack_fails       = du_tmr_read_priv(DU_TMR_STACK_FAILS);
    out->css_fallbacks     = du_tmr_read_priv(DU_TMR_CSS_FALLBACKS);

    out->uart_auth_ok      = (uint8_t)du_tmr_read_priv(DU_TMR_UART_AUTH_OK);
    out->uart_auth_fails   = du_tmr_read_priv(DU_TMR_UART_AUTH_FAILS);
    uint32_t locked_until  = du_tmr_read_priv(DU_TMR_UART_LOCKED_UNTIL_MS);
    out->uart_locked       = ((int32_t)(locked_until - millis()) > 0) ? 1U : 0U;
    out->priv_isolation_on = APP_ENABLE_UNPRIV_TASKS;

    out->last_fault_type   = (SafetyFaultType)du_tmr_read_priv(DU_TMR_LAST_FAULT_TYPE);
    out->last_fault_pc     = du_tmr_read_priv(DU_TMR_LAST_FAULT_PC);
    out->last_fault_cfsr   = du_tmr_read_priv(DU_TMR_LAST_FAULT_CFSR);
    out->last_fault_addr   = du_tmr_read_priv(DU_TMR_LAST_FAULT_ADDR);
}

static void du_req_beep_cmd_priv(uint8_t cmd_type, uint16_t param)
{
    uint32_t key = du_crit_enter();
    s_du.beep_cmd_type  = cmd_type;
    s_du.beep_cmd_param = param;
    du_crit_exit(key);
    if (cmd_type == 1U || cmd_type == 2U) {
        if (cmd_type == 2U) {
            du_tmr_write_priv(DU_TMR_BEEP_PULSE_MS, param);
        }
        du_tmr_write_priv(DU_TMR_BEEP_CNT, du_tmr_read_priv(DU_TMR_BEEP_CNT) + 1U);
    }
}

static void du_seg_push_char_priv(char ch)
{
    uint32_t key = du_crit_enter();
    for (int i = 0; i < 7; ++i) {
        s_du.seg_buf[i] = s_du.seg_buf[i + 1];
    }
    s_du.seg_buf[7] = ch;
    s_du.seg_buf[8] = '\0';
    s_du.ui_dirty_mask |= DU_DOM_BIT(DU_DOM_KEY);
    s_persist_dirty = 1U;
    du_crit_exit(key);
}

static void du_seg_clear_priv(void)
{
    uint32_t key = du_crit_enter();
    memcpy(s_du.seg_buf, "--------", 9U);
    s_du.ui_dirty_mask |= DU_DOM_BIT(DU_DOM_KEY);
    s_persist_dirty = 1U;
    du_crit_exit(key);
}

void du_seg_set_text_priv(const char *txt8)
{
    if (!txt8) return;
    char next[9];
    uint8_t i = 0U;
    while (i < 8U && txt8[i] != '\0') {
        next[i] = txt8[i];
        i++;
    }
    while (i < 8U) {
        next[i++] = ' ';
    }
    next[8] = '\0';
    uint32_t key = du_crit_enter();
    uint8_t diff = 0U;
    for (uint8_t j = 0U; j < 9U; ++j) {
        if (s_du.seg_buf[j] != next[j]) { diff = 1U; break; }
    }
    if (diff) {
        memcpy(s_du.seg_buf, next, 9U);
        s_du.ui_dirty_mask |= DU_DOM_BIT(DU_DOM_KEY) | DU_DOM_BIT(DU_DOM_VAULT);
    }
    du_crit_exit(key);
}

/* ==================== 电子密码控制器 (VaultGuard F407) 特权核原语 ==================== */
static void du_copy_user_cstr(char *dst, uint32_t dst_sz, const char *src, uint8_t check_user);
static void du_uart_log_priv(const char *prefix, const char *msg, uint8_t check_user);

static VaultState vault_read_state_priv(void)
{
    uint32_t v = du_tmr_read_priv(DU_TMR_VAULT_STATE);
    if (v != VAULT_LOCKED && v != VAULT_UNLOCKED && v != VAULT_LOCKOUT && v != VAULT_ALARM) {
        return VAULT_ALARM;
    }
    return (VaultState)v;
}

static uint32_t vault_pack_pin4(const char *pin4)
{
    return ((uint32_t)(uint8_t)pin4[0])
         | ((uint32_t)(uint8_t)pin4[1] << 8)
         | ((uint32_t)(uint8_t)pin4[2] << 16)
         | ((uint32_t)(uint8_t)pin4[3] << 24);
}

static void vault_unpack_pin4(uint32_t packed, char out[5])
{
    out[0] = (char)(packed & 0xFFU);
    out[1] = (char)((packed >> 8) & 0xFFU);
    out[2] = (char)((packed >> 16) & 0xFFU);
    out[3] = (char)((packed >> 24) & 0xFFU);
    out[4] = '\0';
}

static void vault_wipe_buf(volatile char *buf, uint32_t len)
{
    for (uint32_t i = 0U; i < len; ++i) {
        buf[i] = '\0';
    }
}

static uint8_t vault_is_4digits(const char *s)
{
    if (!s) return 0U;
    for (uint8_t i = 0U; i < 4U; ++i) {
        if (s[i] < '0' || s[i] > '9') return 0U;
    }
    return (s[4] == '\0') ? 1U : 0U;
}

static uint8_t vault_is_weak_pin(const char *s)
{
    if (s[0] == s[1] && s[1] == s[2] && s[2] == s[3]) {
        return 1U; /* 拦截 0000/1111/.../9999 */
    }
    if ((s[1] == s[0] + 1 && s[2] == s[1] + 1 && s[3] == s[2] + 1) ||
        (s[1] == s[0] - 1 && s[2] == s[1] - 1 && s[3] == s[2] - 1)) {
        return 1U; /* 拦截 1234/4321 等顺号弱口令 */
    }
    return 0U;
}

static void vault_get_snapshot_priv(VaultSnapshot *out)
{
    if (!out) return;
    uint32_t now = millis();
    VaultState st = vault_read_state_priv();
    uint32_t lock_end   = du_tmr_read_priv(DU_TMR_VAULT_LOCKOUT_END_MS);
    uint32_t unlock_end = du_tmr_read_priv(DU_TMR_VAULT_UNLOCK_END_MS);
    int16_t  temp_x10   = (int16_t)(int32_t)du_tmr_read_priv(DU_TMR_TEMP_X10_C);
    int16_t  thr_x10    = (int16_t)(int32_t)du_tmr_read_priv(DU_TMR_VAULT_TEMP_THR_X10);
    uint16_t aux_mv     = (uint16_t)du_tmr_read_priv(DU_TMR_AUX_MV);

    out->state         = st;
    out->fails         = (uint8_t)du_tmr_read_priv(DU_TMR_VAULT_FAILS);
    out->lockout_rem_s = (st == VAULT_LOCKOUT && (int32_t)(lock_end - now) > 0)
                         ? (uint16_t)(((uint32_t)(lock_end - now) + 999U) / 1000U) : 0U;
    out->unlock_rem_s  = (st == VAULT_UNLOCKED && (int32_t)(unlock_end - now) > 0)
                         ? (uint16_t)(((uint32_t)(unlock_end - now) + 999U) / 1000U) : 0U;
    out->tamper_flags  = (uint16_t)du_tmr_read_priv(DU_TMR_VAULT_TAMPER_FLAGS);
    out->cfg_flags     = (uint16_t)du_tmr_read_priv(DU_TMR_VAULT_CFG_FLAGS);
    out->temp_thr_x10  = thr_x10;
    out->door_blocked  = (uint8_t)du_tmr_read_priv(DU_TMR_PHOTO_STATE);
    out->light_alert   = (aux_mv < 1200U) ? 1U : 0U;
    out->temp_alert    = (temp_x10 >= thr_x10) ? 1U : 0U;
}

static void vault_lock_priv(uint16_t tamper_reason)
{
    uint32_t now = millis();
    VaultState cur_st = vault_read_state_priv();
    uint32_t lock_end = du_tmr_read_priv(DU_TMR_VAULT_LOCKOUT_END_MS);

    if (tamper_reason != 0U) {
        uint16_t tf = (uint16_t)(du_tmr_read_priv(DU_TMR_VAULT_TAMPER_FLAGS) | tamper_reason);
        du_tmr_write_priv(DU_TMR_VAULT_TAMPER_FLAGS, tf);
        if (!(cur_st == VAULT_LOCKOUT && lock_end != 0U && (int32_t)(lock_end - now) > 0)) {
            du_tmr_write_priv(DU_TMR_VAULT_STATE, VAULT_ALARM);
            du_seg_set_text_priv("ALRT----");
        }
        du_tmr_write_priv(DU_TMR_BEEP_MODE, BEEP_MODE_ALARM);
    } else if (cur_st == VAULT_LOCKOUT && lock_end != 0U && (int32_t)(lock_end - now) > 0) {
        /* 安全防线：活跃 30 s 错密锁止期内严禁通过上锁/LOCK 绕过倒计时 */
        du_tmr_write_priv(DU_TMR_VAULT_STATE, VAULT_LOCKOUT);
    } else if (cur_st == VAULT_ALARM) {
        /* 安全防线：告警态严禁免密上锁清除，须验密或经授权解除 */
        du_tmr_write_priv(DU_TMR_VAULT_STATE, VAULT_ALARM);
    } else {
        du_tmr_write_priv(DU_TMR_VAULT_STATE,        VAULT_LOCKED);
        du_tmr_write_priv(DU_TMR_BEEP_MODE,          BEEP_MODE_OFF);
        du_req_beep_cmd_priv(3U, 0U);
        du_seg_set_text_priv("LOCK----");
    }
    du_tmr_write_priv(DU_TMR_VAULT_UNLOCK_END_MS, 0U);
    du_tmr_write_priv(DU_TMR_SERVO_ANGLE,         0U);
    du_tmr_write_priv(DU_TMR_RELAY_ON,            0U);
    du_tmr_write_priv(DU_TMR_DC_RUN,              0U);
    du_tmr_write_priv(DU_TMR_STEPPER_DIR,         STEPPER_STOP);
    du_tmr_write_priv(DU_TMR_UART_AUTH_OK,        0U);
    du_persist_save_now();
}

static void vault_reset_alarm_demo_priv(void)
{
    uint32_t now = millis();
    uint32_t lock_end = du_tmr_read_priv(DU_TMR_VAULT_LOCKOUT_END_MS);
    du_tmr_write_priv(DU_TMR_SEC_MODE,           SEC_MODE_NORMAL);
    du_tmr_write_priv(DU_TMR_VAULT_TAMPER_FLAGS, 0U);
    du_tmr_write_priv(DU_TMR_BEEP_MODE,          BEEP_MODE_OFF);
    du_req_beep_cmd_priv(3U, 0U);
    if (lock_end != 0U && (int32_t)(lock_end - now) > 0) {
        /* 活跃的 30 s 错密防爆破倒计时即使在解急停时也绝不提前绕过 */
        du_tmr_write_priv(DU_TMR_VAULT_STATE, VAULT_LOCKOUT);
    } else {
        du_tmr_write_priv(DU_TMR_VAULT_STATE,          VAULT_LOCKED);
        du_tmr_write_priv(DU_TMR_VAULT_LOCKOUT_END_MS, 0U);
        du_seg_set_text_priv("LOCK----");
    }
    du_tmr_write_priv(DU_TMR_SERVO_ANGLE, 0U);
    du_tmr_write_priv(DU_TMR_RELAY_ON,    0U);
    du_tmr_write_priv(DU_TMR_DC_RUN,      0U);
    du_tmr_write_priv(DU_TMR_STEPPER_DIR, STEPPER_STOP);
    du_persist_save_now();
}

static VaultVerifyRes vault_verify_pin_priv(const char *pin_in, uint32_t now_ms, uint8_t check_user)
{
    if (check_user && !rtos_svc_user_read_ok((uint32_t)pin_in, 1U)) {
        du_inc_cfi_fail();
        return VAULT_RES_BAD_PIN;
    }
    char in_buf[16];
    du_copy_user_cstr(in_buf, sizeof(in_buf), pin_in, check_user);

    uint32_t lock_end = du_tmr_read_priv(DU_TMR_VAULT_LOCKOUT_END_MS);
    if (lock_end != 0U && (int32_t)(lock_end - now_ms) > 0) {
        du_tmr_write_priv(DU_TMR_VAULT_STATE, VAULT_LOCKOUT);
        vault_wipe_buf(in_buf, sizeof(in_buf));
        return VAULT_RES_LOCKED;
    }
    if ((SecModeState)du_tmr_read_priv(DU_TMR_SEC_MODE) == SEC_MODE_LOCKED) {
        vault_wipe_buf(in_buf, sizeof(in_buf));
        return VAULT_RES_SEC_LOCKED;
    }

    char exp_buf[5];
    vault_unpack_pin4(du_tmr_read_priv(DU_TMR_VAULT_PIN), exp_buf);
    uint8_t eq = sec_const_time_pin_eq(in_buf, exp_buf, 4U);
    vault_wipe_buf(exp_buf, sizeof(exp_buf));
    vault_wipe_buf(in_buf, sizeof(in_buf));

    if (eq) {
        du_tmr_write_priv(DU_TMR_VAULT_STATE,          VAULT_UNLOCKED);
        du_tmr_write_priv(DU_TMR_VAULT_FAILS,          0U);
        du_tmr_write_priv(DU_TMR_VAULT_LOCKOUT_END_MS, 0U);
        du_tmr_write_priv(DU_TMR_VAULT_UNLOCK_END_MS,  now_ms + APP_VAULT_AUTO_RELOCK_MS);
        du_tmr_write_priv(DU_TMR_VAULT_TAMPER_FLAGS,   0U);
        du_tmr_write_priv(DU_TMR_SEC_MODE,             SEC_MODE_NORMAL);
        du_tmr_write_priv(DU_TMR_BEEP_MODE,            BEEP_MODE_OFF);
        du_tmr_write_priv(DU_TMR_SERVO_ANGLE,          90U);
        du_tmr_write_priv(DU_TMR_RELAY_ON,             1U);
        du_tmr_write_priv(DU_TMR_UART_AUTH_OK,         1U);
        du_tmr_write_priv(DU_TMR_UART_AUTH_FAILS,      0U);
        du_tmr_write_priv(DU_TMR_UART_LOCKED_UNTIL_MS, 0U);
        du_seg_set_text_priv("OPEN-30S");
        du_uart_log_priv("VLT: ", "UNLOCK OK", 0U);
        du_req_beep_cmd_priv(1U, BEEP_SND_TURN_ON);
        du_persist_save_now();
        return VAULT_RES_OK;
    }

    uint32_t fails = du_tmr_read_priv(DU_TMR_VAULT_FAILS) + 1U;
    du_tmr_write_priv(DU_TMR_VAULT_FAILS,      fails);
    du_tmr_write_priv(DU_TMR_UART_AUTH_FAILS,  fails);
    du_tmr_write_priv(DU_TMR_UART_AUTH_OK,     0U);
    if (fails >= APP_UART_AUTH_MAX_FAIL) {
        uint32_t le = now_ms + APP_UART_LOCKOUT_MS;
        du_tmr_write_priv(DU_TMR_VAULT_STATE,          VAULT_LOCKOUT);
        du_tmr_write_priv(DU_TMR_VAULT_LOCKOUT_END_MS, le);
        du_tmr_write_priv(DU_TMR_UART_LOCKED_UNTIL_MS, le);
        du_tmr_write_priv(DU_TMR_VAULT_UNLOCK_END_MS,  0U);
        du_tmr_write_priv(DU_TMR_SERVO_ANGLE,          0U);
        du_tmr_write_priv(DU_TMR_RELAY_ON,             0U);
        du_tmr_write_priv(DU_TMR_DC_RUN,               0U);
        du_tmr_write_priv(DU_TMR_STEPPER_DIR,          STEPPER_STOP);
        du_tmr_write_priv(DU_TMR_BEEP_MODE,            BEEP_MODE_ALARM);
        du_seg_set_text_priv("ERR--30S");
        du_uart_log_priv("ALM: ", "3xPIN LOCK 30s", 0U);
        du_persist_save_now();
        return VAULT_RES_LOCKED;
    }
    du_uart_log_priv("WRN: ", "BAD PIN", 0U);
    du_req_beep_cmd_priv(1U, BEEP_SND_DI);
    return VAULT_RES_BAD_PIN;
}

static VaultChangeRes vault_change_pin_priv(const char *old_pin, const char *new_pin, uint32_t now_ms, uint8_t check_user)
{
    if (check_user && (!rtos_svc_user_read_ok((uint32_t)old_pin, 1U) ||
                       !rtos_svc_user_read_ok((uint32_t)new_pin, 1U))) {
        du_inc_cfi_fail();
        return VAULT_CHG_FAIL;
    }
    if (vault_read_state_priv() != VAULT_UNLOCKED && !du_tmr_read_priv(DU_TMR_UART_AUTH_OK)) {
        return VAULT_CHG_DENIED;
    }
    char obuf[16], nbuf[16];
    du_copy_user_cstr(obuf, sizeof(obuf), old_pin, check_user);
    du_copy_user_cstr(nbuf, sizeof(nbuf), new_pin, check_user);

    if (!vault_is_4digits(nbuf) || vault_is_weak_pin(nbuf)) {
        vault_wipe_buf(obuf, sizeof(obuf));
        vault_wipe_buf(nbuf, sizeof(nbuf));
        return VAULT_CHG_WEAK;
    }

    char exp_buf[5];
    vault_unpack_pin4(du_tmr_read_priv(DU_TMR_VAULT_PIN), exp_buf);
    uint8_t eq = sec_const_time_pin_eq(obuf, exp_buf, 4U);
    vault_wipe_buf(exp_buf, sizeof(exp_buf));
    vault_wipe_buf(obuf, sizeof(obuf));

    if (!eq) {
        vault_wipe_buf(nbuf, sizeof(nbuf));
        du_req_beep_cmd_priv(1U, BEEP_SND_ALARM);
        du_uart_log_priv("WRN: ", "CHG PIN BAD OLD", 0U);
        return VAULT_CHG_FAIL;
    }

    uint32_t packed = vault_pack_pin4(nbuf);
    vault_wipe_buf(nbuf, sizeof(nbuf));
    du_tmr_write_priv(DU_TMR_VAULT_PIN, packed);
    du_tmr_write_priv(DU_TMR_VAULT_UNLOCK_END_MS, now_ms + APP_VAULT_AUTO_RELOCK_MS);
    du_uart_log_priv("VLT: ", "PIN CHANGED OK", 0U);
    du_req_beep_cmd_priv(1U, BEEP_SND_TURN_ON);
    du_persist_save_now();
    return VAULT_CHG_OK;
}

static void du_uart_enqueue_tx_priv(const char *s, uint8_t check_user)
{
    if (!s) return;
    if (check_user && !rtos_svc_user_read_ok((uint32_t)s, 1U)) {
        du_inc_cfi_fail();
        return;
    }
    uint32_t key = du_irq_lock();
    uint16_t lim = 128U;
    uint8_t pushed = 0U;
    while (lim-- > 0U) {
        if (check_user && !rtos_svc_user_read_ok((uint32_t)s, 1U)) {
            break;
        }
        char ch = *s++;
        if (ch == '\0') break;
        uint16_t next = (uint16_t)((s_du.uart_tx_head + 1U) % DU_UART_TX_Q_CAP);
        if (next == s_du.uart_tx_tail) break;
        s_du.uart_tx_q[s_du.uart_tx_head] = ch;
        s_du.uart_tx_head = next;
        pushed = 1U;
    }
#if (APP_MODULE_UART_ENABLED == 1 && APP_ENABLE_UART_TX_IRQ == 1)
    if (pushed && (USART1->CR1 & USART_CR1_UE)) {
        USART1->CR1 |= USART_CR1_TXEIE;
    }
#else
    (void)pushed;
#endif
    du_irq_unlock(key);
}

static void du_copy_user_cstr(char *dst, uint32_t dst_sz, const char *src, uint8_t check_user)
{
    if (!dst || dst_sz == 0U) return;
    dst[0] = '\0';
    if (!src) return;
    uint32_t i = 0U;
    while (i + 1U < dst_sz) {
        if (check_user && !rtos_svc_user_read_ok((uint32_t)(src + i), 1U)) {
            break;
        }
        char ch = src[i];
        if (ch == '\0' || ch == '\r' || ch == '\n') break;
        dst[i++] = ch;
    }
    dst[i] = '\0';
}

static void du_uart_log_priv(const char *prefix, const char *msg, uint8_t check_user)
{
    if (check_user) {
        if ((prefix && !rtos_svc_user_read_ok((uint32_t)prefix, 1U)) ||
            (msg && !rtos_svc_user_read_ok((uint32_t)msg, 1U))) {
            du_inc_cfi_fail();
            return;
        }
    }
    char pbuf[16];
    char mbuf[DU_UART_LINE_LEN];
    du_copy_user_cstr(pbuf, sizeof(pbuf), prefix ? prefix : "", check_user);
    du_copy_user_cstr(mbuf, sizeof(mbuf), msg ? msg : "", check_user);

    uint32_t key = du_crit_enter();
    for (uint8_t i = 0; i + 1U < DU_UART_LOG_LINES; ++i) {
        memcpy(s_du.uart_lines[i], s_du.uart_lines[i + 1U], DU_UART_LINE_LEN);
    }
    mini_snprintf(s_du.uart_lines[DU_UART_LOG_LINES - 1U], DU_UART_LINE_LEN, "%s%s", pbuf, mbuf);
    s_du.ui_dirty_mask |= DU_DOM_BIT(DU_DOM_UART);
    du_crit_exit(key);
    du_tmr_write_priv(DU_TMR_UART_DIRTY, 1U);
}

static void du_uart_clear_logs_priv(void)
{
    uint32_t key = du_crit_enter();
    memset(s_du.uart_lines, 0, sizeof(s_du.uart_lines));
    s_du.ui_dirty_mask |= DU_DOM_BIT(DU_DOM_UART);
    du_crit_exit(key);
    du_tmr_write_priv(DU_TMR_UART_DIRTY, 1U);
}

static void du_uart_read_logs_priv(char out_lines[DU_UART_LOG_LINES][DU_UART_LINE_LEN], uint8_t *out_dirty, uint8_t clear_dirty)
{
    if (out_lines) {
        uint32_t key = du_crit_enter();
        memcpy(out_lines, s_du.uart_lines, sizeof(s_du.uart_lines));
        du_crit_exit(key);
    }
    if (out_dirty) *out_dirty = (uint8_t)du_tmr_read_priv(DU_TMR_UART_DIRTY);
    if (clear_dirty) du_tmr_write_priv(DU_TMR_UART_DIRTY, 0U);
}

static void du_emergency_stop_all_priv(uint8_t lock_alarm)
{
    du_tmr_write_priv(DU_TMR_DC_RUN,      0U);
    du_tmr_write_priv(DU_TMR_STEPPER_DIR, STEPPER_STOP);
    du_tmr_write_priv(DU_TMR_RELAY_ON,    0U);
    du_tmr_write_priv(DU_TMR_LED_MODE,    LED_MODE_MANUAL);
    du_tmr_write_priv(DU_TMR_LED_R,       1U);
    du_tmr_write_priv(DU_TMR_LED_G,       0U);
    du_tmr_write_priv(DU_TMR_LED_B,       0U);
    if (lock_alarm) {
        du_tmr_write_priv(DU_TMR_SEC_MODE,           SEC_MODE_EMERGENCY);
        du_tmr_write_priv(DU_TMR_BEEP_MODE,          BEEP_MODE_ALARM);
        du_tmr_write_priv(DU_TMR_VAULT_STATE,        VAULT_ALARM);
        du_tmr_write_priv(DU_TMR_VAULT_TAMPER_FLAGS, du_tmr_read_priv(DU_TMR_VAULT_TAMPER_FLAGS) | VAULT_TAMP_ESTOP);
        du_tmr_write_priv(DU_TMR_SERVO_ANGLE,        0U);
        du_tmr_write_priv(DU_TMR_UART_AUTH_OK,       0U);
        du_seg_set_text_priv("ESTOP---");
    } else {
        du_tmr_write_priv(DU_TMR_BEEP_MODE, BEEP_MODE_OFF);
        du_req_beep_cmd_priv(3U, 0U);
    }
}

/* ==================== SVC #4 内核态统一分发器（索引化 + 严格指针校验） ==================== */
uint32_t du_svc_handle(uint32_t op, uint32_t a1, uint32_t a2, uint32_t a3)
{
    switch (op) {
        case DU_SVC_GET_LAB_SNAP:
            if (!rtos_svc_user_write_ok(a1, sizeof(LabSnapshot))) {
                du_inc_cfi_fail();
                return 0U;
            }
            du_get_lab_snapshot_priv((LabSnapshot *)a1);
            return 0U;
        case DU_SVC_GET_SEC_SNAP:
            if (!rtos_svc_user_write_ok(a1, sizeof(SafetySnapshot))) {
                du_inc_cfi_fail();
                return 0U;
            }
            du_get_safety_snapshot_priv((SafetySnapshot *)a1);
            return 0U;
        case DU_SVC_TMR_READ:
            if (a1 >= (uint32_t)DU_TMR_COUNT) { du_inc_cfi_fail(); return 0U; }
            return du_tmr_read_priv((DuTmrId)a1);
        case DU_SVC_TMR_WRITE:
            if (a1 >= (uint32_t)DU_TMR_COUNT) { du_inc_cfi_fail(); return 0U; }
            du_tmr_write_priv((DuTmrId)a1, a2);
            return 0U;
        case DU_SVC_BEEP_CMD:
            if (a1 < 1U || a1 > 3U) {
                du_inc_cfi_fail();
                return 0U;
            }
            du_req_beep_cmd_priv((uint8_t)a1, (uint16_t)a2);
            return 0U;
        case DU_SVC_SYS_ACTION: {
            if (a1 > (uint32_t)DU_ACT_CHALLENGE) {
                du_inc_cfi_fail();
                return 0U;
            }
            uint32_t key = du_crit_enter();
            s_du.sys_action_req = (uint8_t)a1;
            du_crit_exit(key);
            return 0U;
        }
        case DU_SVC_LED_RGB_WRITE:
            du_tmr_write_priv(DU_TMR_LED_R, a1 ? 1U : 0U);
            du_tmr_write_priv(DU_TMR_LED_G, a2 ? 1U : 0U);
            du_tmr_write_priv(DU_TMR_LED_B, a3 ? 1U : 0U);
            return 0U;
        case DU_SVC_DC_WRITE:
            du_tmr_write_priv(DU_TMR_DC_RUN,  a1 ? 1U : 0U);
            du_tmr_write_priv(DU_TMR_DC_DIR,  a2 ? 1U : 0U);
            du_tmr_write_priv(DU_TMR_DC_DUTY, a3);
            return 0U;
        case DU_SVC_STEPPER_ADV: {
            StepperDir dir = (StepperDir)du_tmr_read_priv(DU_TMR_STEPPER_DIR);
            if (dir != STEPPER_STOP) {
                uint32_t ph = du_tmr_read_priv(DU_TMR_STEPPER_PHASE);
                int32_t  st = (int32_t)du_tmr_read_priv(DU_TMR_STEPPER_STEPS);
                if (dir == STEPPER_CW) { ph = (ph + 1U) & 7U; st++; }
                else                   { ph = (ph + 7U) & 7U; st--; }
                du_tmr_write_priv(DU_TMR_STEPPER_PHASE, ph);
                du_tmr_write_priv(DU_TMR_STEPPER_STEPS, (uint32_t)st);
            }
            return 0U;
        }
        case DU_SVC_RELAY_WRITE: {
            uint8_t nv = a1 ? 1U : 0U;
            if (nv != (uint8_t)du_tmr_read_priv(DU_TMR_RELAY_ON)) {
                du_tmr_write_priv(DU_TMR_RELAY_CNT, du_tmr_read_priv(DU_TMR_RELAY_CNT) + 1U);
            }
            du_tmr_write_priv(DU_TMR_RELAY_ON, nv);
            return 0U;
        }
        case DU_SVC_SEG_PUSH:
            du_seg_push_char_priv((char)a1);
            return 0U;
        case DU_SVC_SEG_CLEAR:
            du_seg_clear_priv();
            return 0U;
        case DU_SVC_READ_WAVES: {
            if ((a1 && !rtos_svc_user_write_ok(a1, sizeof(s_du.adc_wave))) ||
                (a2 && !rtos_svc_user_write_ok(a2, sizeof(s_du.light_wave))) ||
                (a3 && !rtos_svc_user_write_ok(a3, sizeof(uint8_t)))) {
                du_inc_cfi_fail();
                return 0U;
            }
            uint16_t *pw = (uint16_t *)a1;
            uint16_t *lw = (uint16_t *)a2;
            uint8_t  *hd = (uint8_t *)a3;
            uint32_t key = du_crit_enter();
            if (pw) memcpy(pw, s_du.adc_wave, sizeof(s_du.adc_wave));
            if (lw) memcpy(lw, s_du.light_wave, sizeof(s_du.light_wave));
            du_crit_exit(key);
            if (hd) *hd = (uint8_t)du_tmr_read_priv(DU_TMR_ADC_WAVE_HEAD);
            return 0U;
        }
        case DU_SVC_READ_TOUCH: {
            if (!rtos_svc_user_write_ok(a1, sizeof(TouchState))) {
                du_inc_cfi_fail();
                return 0U;
            }
            TouchState *ts = (TouchState *)a1;
            uint32_t key = du_crit_enter();
            *ts = s_du.touch_shadow;
            du_crit_exit(key);
            return 0U;
        }
        case DU_SVC_REQ_TOUCH_INIT: {
            uint32_t key = du_crit_enter();
            s_du.touch_reinit_req = 1U;
            du_crit_exit(key);
            return 0U;
        }
        case DU_SVC_UART_ENQ_TX:
            du_uart_enqueue_tx_priv((const char *)a1, 1U);
            return 0U;
        case DU_SVC_UART_LOG:
            du_uart_log_priv((const char *)a1, (const char *)a2, 1U);
            return 0U;
        case DU_SVC_UART_CLEAR:
            du_uart_clear_logs_priv();
            return 0U;
        case DU_SVC_UART_READ_LOGS:
            if ((a1 && !rtos_svc_user_write_ok(a1, sizeof(s_du.uart_lines))) ||
                (a2 && !rtos_svc_user_write_ok(a2, sizeof(uint8_t)))) {
                du_inc_cfi_fail();
                return 0U;
            }
            du_uart_read_logs_priv((char (*)[DU_UART_LINE_LEN])a1, (uint8_t *)a2, (uint8_t)a3);
            return 0U;
        case DU_SVC_EMERG_STOP:
            du_emergency_stop_all_priv((uint8_t)a1);
            return 0U;
        case DU_SVC_TEST_FLIP: {
            uint32_t key = du_crit_enter();
            s_du.tmr[DU_TMR_LED_PERIOD_MS].c[0] ^= (1UL << 3);
            du_crit_exit(key);
            (void)du_tmr_read_priv(DU_TMR_LED_PERIOD_MS);
            return 0U;
        }
        case DU_SVC_CONSUME_DIRTY: {
            uint32_t key = du_crit_enter();
            uint32_t hit = s_du.ui_dirty_mask & a1;
            s_du.ui_dirty_mask &= ~a1;
            du_crit_exit(key);
            return hit;
        }
        case DU_SVC_MARK_DIRTY:
            if (a1 < 31U) {
                uint32_t key = du_crit_enter();
                s_du.ui_dirty_mask |= (1UL << a1);
                du_crit_exit(key);
            } else {
                du_inc_cfi_fail();
            }
            return 0U;
        case DU_SVC_GET_CYCCNT:
            return DWT_CYCCNT;
        case DU_SVC_LCD_DMA_FILL: {
            if (a2 == 0U || a2 > 65535U) return 0U;
            uint32_t key = du_irq_lock();
            g_sem_lcd_dma.count = 0U;
            s_dma_fill_color = (uint16_t)a1;
            __asm volatile ("dsb" ::: "memory");
            DMA2_Stream6->CR &= ~1UL;
            while (DMA2_Stream6->CR & 1UL) {}
            DMA2->HIFCR = (0x3FUL << 16);
            DMA2_Stream6->PAR  = (uint32_t)&s_dma_fill_color;
            DMA2_Stream6->M0AR = 0x68000002UL;
            DMA2_Stream6->NDTR = a2;
            DMA2_Stream6->FCR  = 0UL;
            DMA2_Stream6->CR   = (1UL << 16) /* PL = Medium (below ADC Stream0 High) */
                               | (1UL << 13) /* MSIZE = 16-bit */
                               | (1UL << 11) /* PSIZE = 16-bit */
                               | (2UL << 6)  /* DIR = M2M */
                               | (1UL << 4)  /* TCIE */
                               | 1UL;        /* EN */
            du_irq_unlock(key);
            return 1U;
        }
        case DU_SVC_VAULT_GET_SNAP:
            if (!rtos_svc_user_write_ok(a1, sizeof(VaultSnapshot))) {
                du_inc_cfi_fail();
                return 0U;
            }
            vault_get_snapshot_priv((VaultSnapshot *)a1);
            return 0U;
        case DU_SVC_VAULT_VERIFY:
            return (uint32_t)vault_verify_pin_priv((const char *)a1, a2, 1U);
        case DU_SVC_VAULT_CHANGE:
            return (uint32_t)vault_change_pin_priv((const char *)a1, (const char *)a2, a3, 1U);
        case DU_SVC_VAULT_LOCK:
            vault_lock_priv((uint16_t)a1);
            return 0U;
        case DU_SVC_VAULT_EXTEND:
            if (vault_read_state_priv() == VAULT_UNLOCKED) {
                du_tmr_write_priv(DU_TMR_VAULT_UNLOCK_END_MS, a1 + APP_VAULT_AUTO_RELOCK_MS);
            }
            return 0U;
        case DU_SVC_VAULT_CLEAR_ALARM:
            vault_reset_alarm_demo_priv();
            return 0U;
        default:
            du_inc_cfi_fail();
            return 0U;
    }
}

/* ==================== 公开业务读写 API ==================== */
void du_get_lab_snapshot(LabSnapshot *out)
{
    if (!out) return;
    if (rtos_in_unprivileged()) {
        (void)rtos_svc_du_call(DU_SVC_GET_LAB_SNAP, (uint32_t)out, 0U, 0U);
    } else {
        du_get_lab_snapshot_priv(out);
    }
}

void du_get_safety_snapshot(SafetySnapshot *out)
{
    if (!out) return;
    if (rtos_in_unprivileged()) {
        (void)rtos_svc_du_call(DU_SVC_GET_SEC_SNAP, (uint32_t)out, 0U, 0U);
    } else {
        du_get_safety_snapshot_priv(out);
    }
}

LedMode du_read_led_mode(void) { return (LedMode)du_tmr_read(DU_TMR_LED_MODE); }
void du_write_led_mode(LedMode mode) { du_tmr_write(DU_TMR_LED_MODE, (uint32_t)mode); }

void du_read_led_rgb(uint8_t *r, uint8_t *g, uint8_t *b)
{
    if (r) *r = (uint8_t)du_tmr_read(DU_TMR_LED_R);
    if (g) *g = (uint8_t)du_tmr_read(DU_TMR_LED_G);
    if (b) *b = (uint8_t)du_tmr_read(DU_TMR_LED_B);
}

void du_write_led_rgb(uint8_t r, uint8_t g, uint8_t b)
{
    if (rtos_in_unprivileged()) {
        (void)rtos_svc_du_call(DU_SVC_LED_RGB_WRITE, r ? 1U : 0U, g ? 1U : 0U, b ? 1U : 0U);
        return;
    }
    du_tmr_write_priv(DU_TMR_LED_R, r ? 1U : 0U);
    du_tmr_write_priv(DU_TMR_LED_G, g ? 1U : 0U);
    du_tmr_write_priv(DU_TMR_LED_B, b ? 1U : 0U);
}

uint16_t du_read_led_period_ms(void) { return (uint16_t)du_tmr_read(DU_TMR_LED_PERIOD_MS); }
void du_write_led_period_ms(uint16_t ms) { du_tmr_write(DU_TMR_LED_PERIOD_MS, ms); }
void du_inc_led_toggle_cnt(void) { du_tmr_write(DU_TMR_LED_TOGGLE_CNT, du_tmr_read(DU_TMR_LED_TOGGLE_CNT) + 1U); }

BeepMode du_read_beep_mode(void) { return (BeepMode)du_tmr_read(DU_TMR_BEEP_MODE); }
void du_write_beep_mode(BeepMode mode) { du_tmr_write(DU_TMR_BEEP_MODE, (uint32_t)mode); }
uint16_t du_read_beep_pulse_ms(void) { return (uint16_t)du_tmr_read(DU_TMR_BEEP_PULSE_MS); }
void du_write_beep_pulse_ms(uint16_t ms) { du_tmr_write(DU_TMR_BEEP_PULSE_MS, ms); }

void du_req_beep_sound(uint8_t snd_id)
{
    if (rtos_in_unprivileged()) {
        (void)rtos_svc_du_call(DU_SVC_BEEP_CMD, 1U, snd_id, 0U);
    } else {
        du_req_beep_cmd_priv(1U, snd_id);
    }
}

void du_req_beep_pulse(uint16_t ms)
{
    if (rtos_in_unprivileged()) {
        (void)rtos_svc_du_call(DU_SVC_BEEP_CMD, 2U, ms, 0U);
    } else {
        du_req_beep_cmd_priv(2U, ms);
    }
}

void du_req_beep_stop(void)
{
    if (rtos_in_unprivileged()) {
        (void)rtos_svc_du_call(DU_SVC_BEEP_CMD, 3U, 0U, 0U);
    } else {
        du_req_beep_cmd_priv(3U, 0U);
    }
}

uint8_t du_consume_beep_cmd(uint8_t *out_cmd_type, uint16_t *out_param)
{
    uint32_t key = du_crit_enter();
    uint8_t t = s_du.beep_cmd_type;
    uint16_t p = s_du.beep_cmd_param;
    s_du.beep_cmd_type = 0U;
    du_crit_exit(key);
    if (out_cmd_type) *out_cmd_type = t;
    if (out_param)    *out_param    = p;
    return (t != 0U) ? 1U : 0U;
}

void du_req_sys_action(DuSysAction act)
{
    if (rtos_in_unprivileged()) {
        (void)rtos_svc_du_call(DU_SVC_SYS_ACTION, (uint32_t)act, 0U, 0U);
        return;
    }
    uint32_t key = du_crit_enter();
    s_du.sys_action_req = (uint8_t)act;
    du_crit_exit(key);
}

DuSysAction du_consume_sys_action(void)
{
    uint32_t key = du_crit_enter();
    uint8_t act = s_du.sys_action_req;
    s_du.sys_action_req = (uint8_t)DU_ACT_NONE;
    du_crit_exit(key);
    return (DuSysAction)act;
}

void du_read_dc_motor(uint8_t *run, uint8_t *dir, uint8_t *duty)
{
    if (run)  *run  = (uint8_t)du_tmr_read(DU_TMR_DC_RUN);
    if (dir)  *dir  = (uint8_t)du_tmr_read(DU_TMR_DC_DIR);
    if (duty) *duty = (uint8_t)du_tmr_read(DU_TMR_DC_DUTY);
}

void du_write_dc_motor(uint8_t run, uint8_t dir, uint8_t duty)
{
    if (rtos_in_unprivileged()) {
        (void)rtos_svc_du_call(DU_SVC_DC_WRITE, run ? 1U : 0U, dir ? 1U : 0U, duty);
        return;
    }
    du_tmr_write_priv(DU_TMR_DC_RUN,  run ? 1U : 0U);
    du_tmr_write_priv(DU_TMR_DC_DIR,  dir ? 1U : 0U);
    du_tmr_write_priv(DU_TMR_DC_DUTY, duty);
}

uint8_t du_read_servo_angle(void) { return (uint8_t)du_tmr_read(DU_TMR_SERVO_ANGLE); }
void du_write_servo_angle(uint8_t deg) { du_tmr_write(DU_TMR_SERVO_ANGLE, deg); }

StepperDir du_read_stepper_dir(void) { return (StepperDir)du_tmr_read(DU_TMR_STEPPER_DIR); }
void du_write_stepper_dir(StepperDir dir) { du_tmr_write(DU_TMR_STEPPER_DIR, (uint32_t)dir); }
uint16_t du_read_stepper_delay_ms(void) { return (uint16_t)du_tmr_read(DU_TMR_STEPPER_DELAY_MS); }
void du_write_stepper_delay_ms(uint16_t ms) { du_tmr_write(DU_TMR_STEPPER_DELAY_MS, ms); }
uint8_t du_read_stepper_phase(void) { return (uint8_t)du_tmr_read(DU_TMR_STEPPER_PHASE); }

void du_advance_stepper_step(void)
{
    if (rtos_in_unprivileged()) {
        (void)rtos_svc_du_call(DU_SVC_STEPPER_ADV, 0U, 0U, 0U);
        return;
    }
    (void)du_svc_handle(DU_SVC_STEPPER_ADV, 0U, 0U, 0U);
}

void du_reset_stepper_steps(void) { du_tmr_write(DU_TMR_STEPPER_STEPS, 0U); }

uint8_t du_read_relay(void) { return (uint8_t)du_tmr_read(DU_TMR_RELAY_ON); }
void du_write_relay(uint8_t on)
{
    if (rtos_in_unprivileged()) {
        (void)rtos_svc_du_call(DU_SVC_RELAY_WRITE, on ? 1U : 0U, 0U, 0U);
        return;
    }
    (void)du_svc_handle(DU_SVC_RELAY_WRITE, on ? 1U : 0U, 0U, 0U);
}

void du_update_keys_hw(uint8_t k1_down, uint8_t k2_down, uint8_t k1_rise, uint8_t k2_rise, uint8_t photo_blk)
{
    du_tmr_write_priv(DU_TMR_KEY1_DOWN,   k1_down ? 1U : 0U);
    du_tmr_write_priv(DU_TMR_KEY2_DOWN,   k2_down ? 1U : 0U);
    du_tmr_write_priv(DU_TMR_PHOTO_STATE, photo_blk ? 1U : 0U);
    if (k1_rise) {
        du_tmr_write_priv(DU_TMR_KEY1_CNT, du_tmr_read_priv(DU_TMR_KEY1_CNT) + 1U);
    }
    if (k2_rise) {
        du_tmr_write_priv(DU_TMR_KEY2_CNT, du_tmr_read_priv(DU_TMR_KEY2_CNT) + 1U);
    }
}

void du_seg_push_char(char ch)
{
    if (rtos_in_unprivileged()) {
        (void)rtos_svc_du_call(DU_SVC_SEG_PUSH, (uint32_t)(uint8_t)ch, 0U, 0U);
    } else {
        du_seg_push_char_priv(ch);
    }
}

void du_seg_clear(void)
{
    if (rtos_in_unprivileged()) {
        (void)rtos_svc_du_call(DU_SVC_SEG_CLEAR, 0U, 0U, 0U);
    } else {
        du_seg_clear_priv();
    }
}

void du_write_adc_results(uint16_t pot_raw, uint16_t aux_raw, uint16_t temp_raw, uint16_t vref_raw,
                          uint16_t vdda_mv, uint16_t pot_mv, uint16_t aux_mv, int16_t temp_x10)
{
    du_tmr_write_priv(DU_TMR_ADC_POT_RAW,  pot_raw);
    du_tmr_write_priv(DU_TMR_ADC_AUX_RAW,  aux_raw);
    du_tmr_write_priv(DU_TMR_ADC_TEMP_RAW, temp_raw);
    du_tmr_write_priv(DU_TMR_ADC_VREF_RAW, vref_raw);
    du_tmr_write_priv(DU_TMR_VDDA_MV,      vdda_mv);
    du_tmr_write_priv(DU_TMR_POT_MV,       pot_mv);
    du_tmr_write_priv(DU_TMR_AUX_MV,       aux_mv);
    du_tmr_write_priv(DU_TMR_TEMP_X10_C,   (uint32_t)(int32_t)temp_x10);

    uint8_t head = (uint8_t)du_tmr_read_priv(DU_TMR_ADC_WAVE_HEAD);
    uint32_t key = du_crit_enter();
    s_du.adc_wave[head]   = pot_mv;
    s_du.light_wave[head] = aux_mv;
    s_du.ui_dirty_mask   |= DU_DOM_BIT(DU_DOM_ADC);
    du_crit_exit(key);
    du_tmr_write_priv(DU_TMR_ADC_WAVE_HEAD, (uint32_t)((head + 1U) % DU_ADC_WAVE_LEN));
}

void du_read_adc_waves(uint16_t *pot_wave, uint16_t *light_wave, uint8_t *head)
{
    if (rtos_in_unprivileged()) {
        (void)rtos_svc_du_call(DU_SVC_READ_WAVES, (uint32_t)pot_wave, (uint32_t)light_wave, (uint32_t)head);
        return;
    }
    (void)du_svc_handle(DU_SVC_READ_WAVES, (uint32_t)pot_wave, (uint32_t)light_wave, (uint32_t)head);
}

void du_record_ir_frame(uint32_t frame, uint8_t cmd)
{
    du_tmr_write(DU_TMR_IR_LAST_FRAME, frame);
    du_tmr_write(DU_TMR_IR_LAST_CMD,   cmd);
    du_tmr_write(DU_TMR_IR_RX_CNT, du_tmr_read(DU_TMR_IR_RX_CNT) + 1U);
}

void du_inc_photo_cnt(void)
{
    du_tmr_write(DU_TMR_PHOTO_CNT, du_tmr_read(DU_TMR_PHOTO_CNT) + 1U);
}

void du_reset_photo_cnt(void)
{
    du_tmr_write(DU_TMR_PHOTO_CNT, 0U);
}

void du_write_touch_state(const TouchState *ts)
{
    if (!ts) return;
    uint32_t key = du_crit_enter();
    uint8_t changed = (s_du.touch_shadow.count != ts->count) ? 1U : 0U;
    s_du.touch_shadow = *ts;
    if (changed) {
        s_du.ui_dirty_mask |= DU_DOM_BIT(DU_DOM_TOPBAR);
    }
    du_crit_exit(key);
}

void du_read_touch_state(TouchState *ts)
{
    if (!ts) return;
    if (rtos_in_unprivileged()) {
        (void)rtos_svc_du_call(DU_SVC_READ_TOUCH, (uint32_t)ts, 0U, 0U);
        return;
    }
    (void)du_svc_handle(DU_SVC_READ_TOUCH, (uint32_t)ts, 0U, 0U);
}

void du_req_touch_reinit(void)
{
    if (rtos_in_unprivileged()) {
        (void)rtos_svc_du_call(DU_SVC_REQ_TOUCH_INIT, 0U, 0U, 0U);
        return;
    }
    (void)du_svc_handle(DU_SVC_REQ_TOUCH_INIT, 0U, 0U, 0U);
}

uint8_t du_consume_touch_reinit(void)
{
    uint32_t key = du_crit_enter();
    uint8_t req = s_du.touch_reinit_req;
    s_du.touch_reinit_req = 0U;
    du_crit_exit(key);
    return req;
}

void du_uart_enqueue_tx(const char *s)
{
    if (!s) return;
    if (rtos_in_unprivileged()) {
        (void)rtos_svc_du_call(DU_SVC_UART_ENQ_TX, (uint32_t)s, 0U, 0U);
    } else {
        du_uart_enqueue_tx_priv(s, 0U);
    }
}

uint8_t du_uart_tx_isr_pop(uint8_t *out_ch)
{
    if (s_du.uart_tx_tail == s_du.uart_tx_head) {
        return 0U;
    }
    *out_ch = (uint8_t)s_du.uart_tx_q[s_du.uart_tx_tail];
    s_du.uart_tx_tail = (uint16_t)((s_du.uart_tx_tail + 1U) % DU_UART_TX_Q_CAP);
    return 1U;
}

uint8_t du_uart_tx_has_data(void)
{
    return (s_du.uart_tx_tail != s_du.uart_tx_head) ? 1U : 0U;
}

void du_uart_add_rx_bytes(uint32_t n)
{
    du_tmr_write_priv(DU_TMR_UART_RX_BYTES, du_tmr_read_priv(DU_TMR_UART_RX_BYTES) + n);
}

void du_uart_add_tx_bytes(uint32_t n)
{
    du_tmr_write_priv(DU_TMR_UART_TX_BYTES, du_tmr_read_priv(DU_TMR_UART_TX_BYTES) + n);
}

void du_uart_log(const char *prefix, const char *msg)
{
    if (rtos_in_unprivileged()) {
        (void)rtos_svc_du_call(DU_SVC_UART_LOG, (uint32_t)prefix, (uint32_t)msg, 0U);
    } else {
        du_uart_log_priv(prefix, msg, 0U);
    }
}

void du_uart_clear_logs(void)
{
    if (rtos_in_unprivileged()) {
        (void)rtos_svc_du_call(DU_SVC_UART_CLEAR, 0U, 0U, 0U);
    } else {
        du_uart_clear_logs_priv();
    }
}

void du_uart_read_logs(char out_lines[DU_UART_LOG_LINES][DU_UART_LINE_LEN], uint8_t *out_dirty, uint8_t clear_dirty)
{
    if (rtos_in_unprivileged()) {
        (void)rtos_svc_du_call(DU_SVC_UART_READ_LOGS, (uint32_t)out_lines, (uint32_t)out_dirty, clear_dirty);
    } else {
        du_uart_read_logs_priv(out_lines, out_dirty, clear_dirty);
    }
}

SecModeState du_read_sec_mode(void)
{
    uint32_t v = du_tmr_read(DU_TMR_SEC_MODE);
    if (v != SEC_MODE_NORMAL && v != SEC_MODE_DIAG_TEST &&
        v != SEC_MODE_EMERGENCY && v != SEC_MODE_LOCKED) {
        return SEC_MODE_LOCKED;
    }
    return (SecModeState)v;
}

void du_write_sec_mode(SecModeState mode)
{
    if (mode != SEC_MODE_NORMAL && mode != SEC_MODE_DIAG_TEST &&
        mode != SEC_MODE_EMERGENCY && mode != SEC_MODE_LOCKED) {
        du_inc_cfi_fail();
        mode = SEC_MODE_LOCKED;
    }
    du_tmr_write(DU_TMR_SEC_MODE, (uint32_t)mode);
}

void du_emergency_stop_all(uint8_t lock_alarm)
{
    if (rtos_in_unprivileged()) {
        (void)rtos_svc_du_call(DU_SVC_EMERG_STOP, lock_alarm ? 1U : 0U, 0U, 0U);
    } else {
        du_emergency_stop_all_priv(lock_alarm);
    }
}

void du_record_rng_sample(uint32_t val, uint8_t used_fallback)
{
    du_tmr_write_priv(DU_TMR_RNG_LAST, val);
    du_tmr_write_priv(DU_TMR_RNG_SAMPLES, du_tmr_read_priv(DU_TMR_RNG_SAMPLES) + 1U);
    if (used_fallback) {
        du_tmr_write_priv(DU_TMR_RNG_FALLBACKS, du_tmr_read_priv(DU_TMR_RNG_FALLBACKS) + 1U);
    }
}

void du_record_jitter_op(uint16_t us)
{
    du_tmr_write_priv(DU_TMR_LAST_JITTER_US, us);
    du_tmr_write_priv(DU_TMR_JITTER_OPS, du_tmr_read_priv(DU_TMR_JITTER_OPS) + 1U);
}

void du_inc_reg_refresh(uint32_t repairs)
{
    du_tmr_write_priv(DU_TMR_REG_REFRESHES, du_tmr_read_priv(DU_TMR_REG_REFRESHES) + 1U);
    if (repairs > 0U) {
        du_tmr_write_priv(DU_TMR_REG_REPAIRS, du_tmr_read_priv(DU_TMR_REG_REPAIRS) + repairs);
    }
}

void du_inc_cfi_fail(void)
{
    du_tmr_write_priv(DU_TMR_CFI_FAILS, du_tmr_read_priv(DU_TMR_CFI_FAILS) + 1U);
}

void du_inc_stack_fail(void)
{
    du_tmr_write_priv(DU_TMR_STACK_FAILS, du_tmr_read_priv(DU_TMR_STACK_FAILS) + 1U);
}

void du_inc_css_fallback(void)
{
    du_tmr_write_priv(DU_TMR_CSS_FALLBACKS, du_tmr_read_priv(DU_TMR_CSS_FALLBACKS) + 1U);
}

void du_write_uart_auth(uint8_t ok, uint32_t fail_cnt, uint32_t locked_until_ms)
{
    du_tmr_write_priv(DU_TMR_UART_AUTH_OK,         ok ? 1U : 0U);
    du_tmr_write_priv(DU_TMR_UART_AUTH_FAILS,      fail_cnt);
    du_tmr_write_priv(DU_TMR_UART_LOCKED_UNTIL_MS, locked_until_ms);
}

void du_read_uart_auth(uint8_t *ok, uint32_t *fail_cnt, uint32_t *locked_until_ms)
{
    if (ok)              *ok              = (uint8_t)du_tmr_read(DU_TMR_UART_AUTH_OK);
    if (fail_cnt)        *fail_cnt        = du_tmr_read(DU_TMR_UART_AUTH_FAILS);
    if (locked_until_ms) *locked_until_ms = du_tmr_read(DU_TMR_UART_LOCKED_UNTIL_MS);
}

void du_test_inject_tmr_bitflip(void)
{
    if (rtos_in_unprivileged()) {
        (void)rtos_svc_du_call(DU_SVC_TEST_FLIP, 0U, 0U, 0U);
        return;
    }
    (void)du_svc_handle(DU_SVC_TEST_FLIP, 0U, 0U, 0U);
}

/* 后台主动擦洗：每轮校验 count 项 TMR 条目，在隐患演变为双比特不可恢复故障前完成自愈 */
void du_tmr_scrub_step(uint8_t count)
{
#if (APP_ENABLE_TMR_SCRUB == 1)
    APP_KPRIV_BSS static uint8_t s_scrub_idx;
    for (uint8_t i = 0U; i < count; ++i) {
        (void)du_tmr_read_priv((DuTmrId)s_scrub_idx);
        s_scrub_idx++;
        if (s_scrub_idx >= (uint8_t)DU_TMR_COUNT) {
            s_scrub_idx = 0U;
        }
    }
#else
    (void)count;
#endif
}

uint32_t du_consume_ui_dirty(uint32_t mask)
{
    if (rtos_in_unprivileged()) {
        return rtos_svc_du_call(DU_SVC_CONSUME_DIRTY, mask, 0U, 0U);
    }
    return du_svc_handle(DU_SVC_CONSUME_DIRTY, mask, 0U, 0U);
}

void du_mark_ui_dirty(uint8_t domain)
{
    if (rtos_in_unprivileged()) {
        (void)rtos_svc_du_call(DU_SVC_MARK_DIRTY, domain, 0U, 0U);
        return;
    }
    (void)du_svc_handle(DU_SVC_MARK_DIRTY, domain, 0U, 0U);
}

uint32_t du_get_cyccnt(void)
{
    if (rtos_in_unprivileged()) {
        return rtos_svc_du_call(DU_SVC_GET_CYCCNT, 0U, 0U, 0U);
    }
    return DWT_CYCCNT;
}

void du_lcd_dma_fill_chunk(uint16_t color, uint32_t chunk_pixels)
{
    if (rtos_in_unprivileged()) {
        (void)rtos_svc_du_call(DU_SVC_LCD_DMA_FILL, (uint32_t)color, chunk_pixels, 0U);
    } else {
        (void)du_svc_handle(DU_SVC_LCD_DMA_FILL, (uint32_t)color, chunk_pixels, 0U);
    }
}

void du_get_vault_snapshot(VaultSnapshot *out)
{
    if (!out) return;
    if (rtos_in_unprivileged()) {
        (void)rtos_svc_du_call(DU_SVC_VAULT_GET_SNAP, (uint32_t)out, 0U, 0U);
    } else {
        vault_get_snapshot_priv(out);
    }
}

VaultVerifyRes du_vault_verify_pin(const char *pin4, uint32_t now_ms)
{
    if (!pin4) return VAULT_RES_BAD_PIN;
    if (rtos_in_unprivileged()) {
        return (VaultVerifyRes)rtos_svc_du_call(DU_SVC_VAULT_VERIFY, (uint32_t)pin4, now_ms, 0U);
    }
    return vault_verify_pin_priv(pin4, now_ms, 0U);
}

VaultChangeRes du_vault_change_pin(const char *old_pin4, const char *new_pin4, uint32_t now_ms)
{
    if (!old_pin4 || !new_pin4) return VAULT_CHG_FAIL;
    if (rtos_in_unprivileged()) {
        return (VaultChangeRes)rtos_svc_du_call(DU_SVC_VAULT_CHANGE, (uint32_t)old_pin4, (uint32_t)new_pin4, now_ms);
    }
    return vault_change_pin_priv(old_pin4, new_pin4, now_ms, 0U);
}

void du_vault_lock(uint16_t tamper_reason)
{
    if (rtos_in_unprivileged()) {
        (void)rtos_svc_du_call(DU_SVC_VAULT_LOCK, (uint32_t)tamper_reason, 0U, 0U);
    } else {
        vault_lock_priv(tamper_reason);
    }
}

void du_vault_extend_unlock(uint32_t now_ms)
{
    if (rtos_in_unprivileged()) {
        (void)rtos_svc_du_call(DU_SVC_VAULT_EXTEND, now_ms, 0U, 0U);
    } else if (vault_read_state_priv() == VAULT_UNLOCKED) {
        du_tmr_write_priv(DU_TMR_VAULT_UNLOCK_END_MS, now_ms + APP_VAULT_AUTO_RELOCK_MS);
    }
}

void du_vault_set_cfg(uint16_t cfg_flags)
{
    du_tmr_write(DU_TMR_VAULT_CFG_FLAGS, (uint32_t)cfg_flags);
}

void du_vault_set_temp_thr(int16_t temp_thr_x10)
{
    du_tmr_write(DU_TMR_VAULT_TEMP_THR_X10, (uint32_t)(int32_t)temp_thr_x10);
}

void du_vault_trigger_tamper(uint16_t tamper_reason)
{
    du_vault_lock(tamper_reason ? tamper_reason : VAULT_TAMP_DOOR);
}

void du_vault_reset_alarm_demo(void)
{
    if (rtos_in_unprivileged()) {
        (void)rtos_svc_du_call(DU_SVC_VAULT_CLEAR_ALARM, 0U, 0U, 0U);
    } else {
        vault_reset_alarm_demo_priv();
    }
}

void du_vault_clear_lockout_hil(void)
{
    du_tmr_write_priv(DU_TMR_VAULT_STATE,          VAULT_LOCKED);
    du_tmr_write_priv(DU_TMR_VAULT_FAILS,          0U);
    du_tmr_write_priv(DU_TMR_VAULT_LOCKOUT_END_MS, 0U);
    du_tmr_write_priv(DU_TMR_UART_LOCKED_UNTIL_MS, 0U);
    du_tmr_write_priv(DU_TMR_UART_AUTH_FAILS,      0U);
    du_tmr_write_priv(DU_TMR_BEEP_MODE,            BEEP_MODE_OFF);
    du_req_beep_cmd_priv(3U, 0U);
}
