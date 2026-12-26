/**
 * @file    periph_labs.c
 * @brief   硬件外设驱动与唯一集中同步入口 hw_io_sync_step() 实现
 * @details 1. DMA2_Stream0 循环扫描 ADC1 (s_adc_dma_buf 须驻留主 SRAM) + 5 点中值/4 窗均值滤波；
 *          2. USART1 RXNE/TXEIE 零阻塞全中断收发 + 恒定时间 AUTH + UID CHALLENGE；
 *          3. PG8 (GTP_INT) 闲时降频至 50ms 心跳扫描软 I2C 触摸；
 *          4. hw_io_sync_step() 为唯一特权硬件同步边界，执行阶段 3/4 乱序执行、8 分片刷新与喂狗。
 */
#include "periph_labs.h"
#include "app_conf.h"
#include "board_batianhu_f407.h"
#include "drv_buzzer.h"
#include "safety_sec.h"
#include "touch_gt9xx.h"
#include "lcd_ili9806g.h"
#include "mini_fmt.h"
#include <string.h>

APP_KPRIV_BSS RtosSem g_sem_led;
APP_KPRIV_BSS RtosSem g_sem_beep;
APP_KPRIV_BSS RtosSem g_sem_lcd_dma;

/* 硬件在环 (HIL) 自动化验证与快照观测区（零侵入测试邮箱，全迁 CCMRAM） */
APP_CCM_BSS __attribute__((used)) volatile uint32_t g_hil_cmd;
APP_CCM_BSS __attribute__((used)) volatile uint32_t g_hil_beep_cnt_snap;
APP_CCM_BSS __attribute__((used)) volatile uint8_t  g_hil_beep_playing_snap;
APP_CCM_BSS __attribute__((used)) volatile uint8_t  g_unpriv_tamper_req;
APP_CCM_BSS __attribute__((used)) volatile uint32_t g_touch_i2c_polls;
APP_CCM_BSS __attribute__((used)) volatile uint32_t g_perf_touch_scan_cy;
APP_CCM_BSS __attribute__((used)) LabSnapshot    g_hil_lab_snap;
APP_CCM_BSS __attribute__((used)) SafetySnapshot g_hil_sec_snap;
APP_CCM_BSS __attribute__((used)) VaultSnapshot  g_hil_vault_snap;

/* ==================== DMA2 ADC 缓冲（严禁放入 CCMRAM，必须在主 SRAM） ==================== */
#if (APP_ENABLE_ADC_DMA == 1)
static volatile uint16_t s_adc_dma_buf[5][4];
#endif

/* ==================== CPU 专用高频缓冲（MinSizeRel 迁入 CCMRAM 零等待访问） ==================== */
#define UART_RX_BUF_SZ 128U
APP_CCM_BSS static volatile uint8_t  s_uart_rx_buf[UART_RX_BUF_SZ];
APP_CCM_BSS static volatile uint8_t  s_uart_rx_head;
APP_CCM_BSS static volatile uint8_t  s_uart_rx_tail;
APP_CCM_BSS static volatile uint32_t s_isr_uart_rx_delta;

APP_CCM_BSS static volatile uint32_t s_isr_uart_tx_delta;

APP_CCM_BSS static char    s_uart_line_acc[DU_UART_LINE_LEN];
APP_CCM_BSS static uint8_t s_uart_line_len;

/* 红外 NEC 解码暂存 */
APP_CCM_BSS static volatile uint32_t s_ir_last_edge_cyccnt;
APP_CCM_BSS static volatile uint32_t s_ir_shift;
APP_CCM_BSS static volatile uint8_t  s_ir_bits;
APP_CCM_BSS static volatile uint8_t  s_isr_ir_ready;
APP_CCM_BSS static volatile uint32_t s_isr_ir_frame;
APP_CCM_BSS static volatile uint8_t  s_isr_ir_cmd;
APP_CCM_BSS static volatile uint32_t s_isr_photo_delta;

static const uint8_t STEPPER_SEQ[8] = {
    0x01U, 0x03U, 0x02U, 0x06U, 0x04U, 0x0CU, 0x08U, 0x09U
};

APP_CCM_BSS static uint8_t s_k1_hist, s_k2_hist;
APP_CCM_BSS static uint8_t s_k1_stable, s_k2_stable;
APP_CCM_BSS static uint8_t s_estop_latched;

#define ADC_MA_LEN 4U
APP_CCM_BSS static uint16_t s_adc_ma_pot[ADC_MA_LEN];
APP_CCM_BSS static uint16_t s_adc_ma_aux[ADC_MA_LEN];
APP_CCM_BSS static uint16_t s_adc_ma_tmp[ADC_MA_LEN];
APP_CCM_BSS static uint16_t s_adc_ma_ref[ADC_MA_LEN];
APP_CCM_BSS static uint8_t  s_adc_ma_idx;
APP_CCM_BSS static uint8_t  s_adc_ma_cnt;

APP_CCM_BSS static TouchState s_hw_touch_shadow;

/* ==================== USART1 (PA9/PA10, 115200 8N1, TXEIE 零阻塞) ==================== */
static void usart1_init(void)
{
#if (APP_MODULE_UART_ENABLED == 1)
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
    (void)RCC->APB2ENR;

    gpio_set_af(USART1_TX_PORT, USART1_TX_PIN, 7U, 2U, 1U);
    gpio_set_af(USART1_RX_PORT, USART1_RX_PIN, 7U, 2U, 1U);

    USART1->CR1 = 0UL;
    USART1->BRR = 0x02D9UL; /* 84 MHz / 115200 = 729.17 -> 0x02D9 */
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE
#if (APP_ENABLE_UART_TX_IRQ == 1)
                | (du_uart_tx_has_data() ? USART_CR1_TXEIE : 0UL)
#endif
                ;

    nvic_set_priority(USART1_IRQn, 6U);
    nvic_enable_irq(USART1_IRQn);
#endif
}

__attribute__((used)) void USART1_IRQHandler(void)
{
    uint32_t sr = USART1->SR;
    if (sr & USART_SR_RXNE) {
        uint8_t ch = (uint8_t)(USART1->DR & 0xFFU);
        uint8_t next = (uint8_t)((s_uart_rx_head + 1U) % UART_RX_BUF_SZ);
        if (next != s_uart_rx_tail) {
            s_uart_rx_buf[s_uart_rx_head] = ch;
            s_uart_rx_head = next;
        }
        s_isr_uart_rx_delta++;
    } else if (sr & 0x0FUL) {
        (void)USART1->DR;
    }

#if (APP_ENABLE_UART_TX_IRQ == 1)
    if ((USART1->CR1 & USART_CR1_TXEIE) && (sr & USART_SR_TXE)) {
        uint8_t ch;
        if (du_uart_tx_isr_pop(&ch)) {
            USART1->DR = ch;
            s_isr_uart_tx_delta++;
        } else {
            USART1->CR1 &= ~USART_CR1_TXEIE;
        }
    }
#endif
}

static void hw_uart_tx_flush(void)
{
#if (APP_MODULE_UART_ENABLED == 1)
#if (APP_ENABLE_UART_TX_IRQ == 1)
    uint32_t tx_d = s_isr_uart_tx_delta;
    if (tx_d > 0U) {
        __asm volatile ("cpsid i" ::: "memory");
        tx_d = s_isr_uart_tx_delta;
        s_isr_uart_tx_delta = 0U;
        __asm volatile ("cpsie i" ::: "memory");
        du_uart_add_tx_bytes(tx_d);
    }
    if (du_uart_tx_has_data()) {
        __asm volatile ("cpsid i" ::: "memory");
        USART1->CR1 |= USART_CR1_TXEIE;
        __asm volatile ("cpsie i" ::: "memory");
    }
#else
    uint8_t ch;
    uint32_t sent = 0U;
    while (sent < 64U && du_uart_tx_isr_pop(&ch)) {
        uint32_t guard = 20000UL;
        while (((USART1->SR & USART_SR_TXE) == 0U) && (guard > 0U)) {
            guard--;
        }
        USART1->DR = ch;
        sent++;
    }
    if (sent > 0U) {
        du_uart_add_tx_bytes(sent);
    }
#endif
#endif
}

static uint8_t str_eq_ci(const char *a, const char *b)
{
    while (*a && *b) {
        char ca = *a++;
        char cb = *b++;
        if (ca >= 'a' && ca <= 'z') ca = (char)(ca - 'a' + 'A');
        if (cb >= 'a' && cb <= 'z') cb = (char)(cb - 'a' + 'A');
        if (ca != cb) return 0U;
    }
    return (*a == *b) ? 1U : 0U;
}

static uint8_t str_eq(const char *a, const char *b)
{
    while (*a && *b) {
        if (*a++ != *b++) return 0U;
    }
    return (*a == *b) ? 1U : 0U;
}

static uint8_t str_starts(const char *s, const char *pfx)
{
    while (*pfx) {
        if (*s++ != *pfx++) return 0U;
    }
    return 1U;
}

/* 共享硬件 UID 绑定挑战码生成与串口审计上报 */
static void hw_send_challenge(void)
{
    uint32_t r = sec_rng_u32();
    uint32_t chal = du_hw_crc32_uid(&r, sizeof(r));
    char resp[32];
    mini_snprintf(resp, sizeof(resp), "CHAL: 0x%08lX\r\n", (unsigned long)chal);
    du_uart_enqueue_tx(resp);
    du_uart_log("SEC: ", resp);
}

static void handle_uart_command(const char *cmd)
{
    du_uart_log("RX: ", cmd);

    uint32_t now = millis();
    uint8_t auth_ok = 0U;
    uint32_t auth_fails = 0U, locked_until = 0U;
    du_read_uart_auth(&auth_ok, &auth_fails, &locked_until);

#if (APP_ENABLE_UART_AUTH == 1)
    if (str_starts(cmd, "AUTH ")) {
        VaultVerifyRes vr = du_vault_verify_pin(cmd + 5, now);
        if (vr == VAULT_RES_OK) {
            du_uart_enqueue_tx("OK: AUTH UNLOCKED\r\n");
        } else if (vr == VAULT_RES_LOCKED) {
            VaultSnapshot vs;
            du_get_vault_snapshot(&vs);
            du_uart_enqueue_tx((vs.fails >= APP_UART_AUTH_MAX_FAIL)
                               ? "ALERT: AUTH LOCKED 30S!\r\n"
                               : "ERR: AUTH LOCKED (RATE LIMIT)\r\n");
        } else if (vr == VAULT_RES_SEC_LOCKED) {
            du_uart_enqueue_tx("DENIED: SEC LOCKED (CRC TAMPER)\r\n");
        } else {
            du_uart_enqueue_tx("ERR: BAD PIN\r\n");
        }
        return;
    }
#endif

    if (str_eq_ci(cmd, "CHALLENGE")) {
        hw_send_challenge();
    } else if (str_eq_ci(cmd, "LOCK")) {
        du_vault_lock(0U);
        du_uart_enqueue_tx("OK: VAULT LOCKED\r\n");
    } else if (str_eq_ci(cmd, "OPEN")) {
        VaultSnapshot vs_o;
        du_get_vault_snapshot(&vs_o);
        if (!auth_ok) {
            du_uart_enqueue_tx("DENIED: SEND 'AUTH <PIN>' FIRST\r\n");
        } else if (vs_o.state == VAULT_LOCKOUT || du_read_sec_mode() == SEC_MODE_LOCKED) {
            du_uart_enqueue_tx("DENIED: LOCKOUT OR SEC LOCKED\r\n");
        } else {
            du_vault_extend_unlock(now);
            du_write_servo_angle(90U);
            du_write_relay(1U);
            du_seg_set_text_priv("OPEN-30S");
            du_uart_enqueue_tx("OK: VAULT OPEN\r\n");
        }
    } else if (str_starts(cmd, "PASSWD ")) {
        /* 格式: PASSWD <OLD4> <NEW4> */
        if (cmd[7] && cmd[8] && cmd[9] && cmd[10] && cmd[11] == ' ' &&
            cmd[12] && cmd[13] && cmd[14] && cmd[15] && cmd[16] == '\0') {
            char old4[5] = { cmd[7], cmd[8], cmd[9], cmd[10], '\0' };
            char new4[5] = { cmd[12], cmd[13], cmd[14], cmd[15], '\0' };
            VaultChangeRes cr = du_vault_change_pin(old4, new4, now);
            for (int i = 0; i < 4; ++i) { old4[i] = '\0'; new4[i] = '\0'; }
            if (cr == VAULT_CHG_OK)          du_uart_enqueue_tx("OK: PIN CHANGED\r\n");
            else if (cr == VAULT_CHG_DENIED) du_uart_enqueue_tx("DENIED: UNLOCK FIRST\r\n");
            else if (cr == VAULT_CHG_WEAK)   du_uart_enqueue_tx("ERR: WEAK PIN\r\n");
            else                             du_uart_enqueue_tx("ERR: BAD OLD PIN\r\n");
        } else {
            du_uart_enqueue_tx("ERR: USAGE PASSWD OLD4 NEW4\r\n");
        }
    } else if (str_eq_ci(cmd, "LED R") || str_eq_ci(cmd, "r") ||
               str_eq_ci(cmd, "LED G") || str_eq_ci(cmd, "g") ||
               str_eq_ci(cmd, "LED B") || str_eq_ci(cmd, "b") ||
               str_eq_ci(cmd, "LED OFF") || str_eq_ci(cmd, "off")) {
        char c = cmd[cmd[0] == 'L' || cmd[0] == 'l' ? 4 : 0];
        if (c >= 'a' && c <= 'z') c = (char)(c - ('a' - 'A'));
        du_write_led_mode(LED_MODE_MANUAL);
        du_write_led_rgb(c == 'R', c == 'G', c == 'B');
        du_uart_enqueue_tx((c == 'R') ? "OK: LED RED\r\n"
                         : (c == 'G') ? "OK: LED GREEN\r\n"
                         : (c == 'B') ? "OK: LED BLUE\r\n"
                                      : "OK: LED OFF\r\n");
    } else if (str_eq_ci(cmd, "BEEP")) {
        rtos_sem_post(&g_sem_beep);
        du_uart_enqueue_tx("OK: BEEP POSTED\r\n");
    } else if (str_eq_ci(cmd, "STATUS")) {
        LabSnapshot ls;
        SafetySnapshot ss;
        VaultSnapshot vs;
        du_get_lab_snapshot(&ls);
        du_get_safety_snapshot(&ss);
        du_get_vault_snapshot(&vs);
        const char *vstr = (vs.state == VAULT_UNLOCKED) ? "OPEN"
                         : (vs.state == VAULT_LOCKOUT)  ? "LOUT"
                         : (vs.state == VAULT_ALARM)    ? "ALRM" : "LOCK";
        char resp[144];
        mini_snprintf(resp, sizeof(resp),
                      "F407: VLT=%s POT=%umV T=%d.%dC CPU=%u%% BOOT=%s TMR_FIX=%lu REG_FIX=%lu\r\n",
                      vstr,
                      (unsigned)ls.pot_mv, ls.temp_x10_c / 10,
                      (ls.temp_x10_c >= 0 ? ls.temp_x10_c : -ls.temp_x10_c) % 10,
                      (unsigned)g_rtos_cpu_usage_pct,
                      ss.is_warm_boot ? "WARM" : "COLD",
                      (unsigned long)ss.tmr_repairs,
                      (unsigned long)ss.reg_repairs);
        du_uart_enqueue_tx(resp);
    } else if (str_eq(cmd, "RESET") || str_eq(cmd, "TAMPER") || str_eq(cmd, "UNLOCK")) {
#if (APP_ENABLE_UART_AUTH == 1)
        if (!auth_ok) {
            du_uart_enqueue_tx("DENIED: SEND 'AUTH 4070' FIRST\r\n");
            return;
        }
#endif
        if (str_eq(cmd, "RESET")) {
            du_persist_save_now();
            nvic_system_reset();
        } else if (str_eq(cmd, "TAMPER")) {
            du_test_inject_tmr_bitflip();
            safety_inject_reg_tamper();
            du_uart_enqueue_tx("OK: FAULT INJECTED\r\n");
        } else {
            du_vault_reset_alarm_demo();
            du_uart_enqueue_tx("OK: SEC NORMAL & LOCKED\r\n");
        }
    } else {
        du_uart_enqueue_tx("ECHO: ");
        du_uart_enqueue_tx(cmd);
        du_uart_enqueue_tx("\r\n");
    }
}

static void hw_uart_rx_poll(void)
{
    uint32_t rx_d = s_isr_uart_rx_delta;
    if (rx_d > 0U) {
        __asm volatile ("cpsid i" ::: "memory");
        rx_d = s_isr_uart_rx_delta;
        s_isr_uart_rx_delta = 0U;
        __asm volatile ("cpsie i" ::: "memory");
        du_uart_add_rx_bytes(rx_d);
    }

    while (s_uart_rx_tail != s_uart_rx_head) {
        char ch = (char)s_uart_rx_buf[s_uart_rx_tail];
        s_uart_rx_tail = (uint8_t)((s_uart_rx_tail + 1U) % UART_RX_BUF_SZ);
        if (ch == '\r' || ch == '\n') {
            if (s_uart_line_len > 0U) {
                s_uart_line_acc[s_uart_line_len] = '\0';
                handle_uart_command(s_uart_line_acc);
                s_uart_line_len = 0U;
            }
        } else if (ch >= 0x20 && ch <= 0x7E) {
            if (s_uart_line_len + 1U < DU_UART_LINE_LEN) {
                s_uart_line_acc[s_uart_line_len++] = ch;
            }
        }
    }
}

/* ADC1 硬件初始化：TIM2_TRGO (1kHz) 触发 + DMA2_Stream0 循环采集 PB0/PB1/温度/VREFINT */
static void adc1_init(void)
{
#if (APP_MODULE_ADC_ENABLED == 1)
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;
    (void)RCC->APB2ENR;

    gpio_set_analog(ADC_POT_PORT, ADC_POT_PIN); /* PB0 = CH8 (VR) */
    gpio_set_analog(ADC_AUX_PORT, ADC_AUX_PIN); /* PB1 = CH9 (LS 光敏) */

    ADC_COMMON->CCR = ADC_CCR_ADCPRE_DIV4 | ADC_CCR_TSVREFE;
    ADC1->SMPR2 = (7UL << (8U * 3U)) | (7UL << (9U * 3U));
    ADC1->SMPR1 = (7UL << ((16U - 10U) * 3U)) | (7UL << ((17U - 10U) * 3U));

#if (APP_ENABLE_ADC_DMA == 1)
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA2EN;
    (void)RCC->AHB1ENR;

    DMA2_Stream0->CR &= ~1UL;
    while (DMA2_Stream0->CR & 1UL) {}
    DMA2->LIFCR = 0x3FUL;

    DMA2_Stream0->PAR  = (uint32_t)&ADC1->DR;
    DMA2_Stream0->M0AR = (uint32_t)s_adc_dma_buf;
    DMA2_Stream0->NDTR = 20UL; /* 5 帧 * 4 通道 */
    DMA2_Stream0->FCR  = 0UL;
    DMA2_Stream0->CR   = (0UL << 25)  /* Channel 0 = ADC1 */
                       | (2UL << 16)  /* PL = High */
                       | (1UL << 13)  /* MSIZE = 16-bit */
                       | (1UL << 11)  /* PSIZE = 16-bit */
                       | (1UL << 10)  /* MINC = 1 */
                       | (1UL << 8)   /* CIRC = 1 */
                       | (1UL << 0);  /* EN = 1 */

    ADC1->SQR1 = (3UL << 20); /* 4 conversions */
    ADC1->SQR3 = (8UL << 0) | (9UL << 5) | (16UL << 10) | (17UL << 15);
    ADC1->CR1  = ADC_CR1_SCAN;
    /* D5: TIM2 TRGO (1 kHz) triggers ADC1 scan instead of continuous conversion */
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
    (void)RCC->APB1ENR;
    TIM2->PSC  = 83UL;       /* 84 MHz / 84 = 1 MHz */
    TIM2->ARR  = 999UL;      /* 1 kHz */
    TIM2->CR2  = (2UL << 4); /* MMS = Update -> TRGO */
    TIM2->EGR  = 1UL;
    TIM2->CR1  = 1UL;

    ADC1->CR2  = ADC_CR2_ADON | ADC_CR2_DMA | ADC_CR2_DDS | (1UL << 28) | (6UL << 24); /* EXTEN=Rising, EXTSEL=TIM2_TRGO */
    delay_ms(8U); /* 等待 TIM2 触发完成首批 >=5 帧 4 通道采集 */
#else
    ADC1->CR1 = 0UL;
    ADC1->CR2 = ADC_CR2_ADON;
#endif
#endif
}

/* 5 点中值滤波：抑制电源开关与瞬态脉冲尖峰干扰 */
static uint16_t median5_u16(uint16_t v[5])
{
    for (int i = 0; i < 4; ++i) {
        for (int j = i + 1; j < 5; ++j) {
            if (v[j] < v[i]) {
                uint16_t t = v[i]; v[i] = v[j]; v[j] = t;
            }
        }
    }
    return v[2];
}

#if (APP_ENABLE_ADC_DMA == 0)
static uint16_t adc1_read_ch(uint8_t ch)
{
    ADC1->SQR1 = 0UL;
    ADC1->SQR3 = (uint32_t)(ch & 0x1FU);
    ADC1->SR   = 0UL;
    ADC1->CR2 |= ADC_CR2_SWSTART;
    uint32_t guard = 100000UL;
    while (((ADC1->SR & ADC_SR_EOC) == 0U) && (guard > 0U)) {
        guard--;
    }
    return (uint16_t)(ADC1->DR & 0xFFFU);
}
#endif

/* 读取并滤波 4 路 ADC 采样值，依据 VREFINT(1.21V) 实时校准 VDDA 与片内温度 */
static void hw_adc_sample_filtered(void)
{
#if (APP_MODULE_ADC_ENABLED == 1)
    uint16_t v_pot[5], v_aux[5], v_tmp[5], v_ref[5];
#if (APP_ENABLE_ADC_DMA == 1)
    if (ADC1->SR & ADC_SR_OVR) {
        ADC1->SR &= ~ADC_SR_OVR;
    }
    for (int i = 0; i < 5; ++i) {
        v_pot[i] = s_adc_dma_buf[i][0] & 0xFFFU;
        v_aux[i] = s_adc_dma_buf[i][1] & 0xFFFU;
        v_tmp[i] = s_adc_dma_buf[i][2] & 0xFFFU;
        v_ref[i] = s_adc_dma_buf[i][3] & 0xFFFU;
    }
#else
    for (int i = 0; i < 5; ++i) {
        v_pot[i] = adc1_read_ch(8U);
        v_aux[i] = adc1_read_ch(9U);
        v_tmp[i] = adc1_read_ch(16U);
        v_ref[i] = adc1_read_ch(17U);
    }
#endif

    s_adc_ma_pot[s_adc_ma_idx] = median5_u16(v_pot);
    s_adc_ma_aux[s_adc_ma_idx] = median5_u16(v_aux);
    s_adc_ma_tmp[s_adc_ma_idx] = median5_u16(v_tmp);
    s_adc_ma_ref[s_adc_ma_idx] = median5_u16(v_ref);

    s_adc_ma_idx = (uint8_t)((s_adc_ma_idx + 1U) % ADC_MA_LEN);
    if (s_adc_ma_cnt < ADC_MA_LEN) s_adc_ma_cnt++;

    uint32_t s_pot = 0, s_aux = 0, s_tmp = 0, s_ref = 0;
    for (uint8_t i = 0U; i < s_adc_ma_cnt; ++i) {
        s_pot += s_adc_ma_pot[i];
        s_aux += s_adc_ma_aux[i];
        s_tmp += s_adc_ma_tmp[i];
        s_ref += s_adc_ma_ref[i];
    }
    uint16_t pot_raw  = (uint16_t)(s_pot / s_adc_ma_cnt);
    uint16_t aux_raw  = (uint16_t)(s_aux / s_adc_ma_cnt);
    uint16_t temp_raw = (uint16_t)(s_tmp / s_adc_ma_cnt);
    uint16_t vref_raw = (uint16_t)(s_ref / s_adc_ma_cnt);

    uint32_t vdda = 3300UL;
    if (vref_raw > 500U && vref_raw < 3000U) {
        vdda = (1210UL * 4095UL) / vref_raw;
    }
    uint16_t pot_mv = (uint16_t)(((uint32_t)pot_raw * vdda) / 4095UL);
    uint16_t aux_mv = (uint16_t)(((uint32_t)aux_raw * vdda) / 4095UL);
    int32_t vsense_mv = (int32_t)(((uint32_t)temp_raw * vdda) / 4095UL);
    int16_t temp_x10  = (int16_t)(((vsense_mv - 760) * 4) + 250);

    du_write_adc_results(pot_raw, aux_raw, temp_raw, vref_raw,
                         (uint16_t)vdda, pot_mv, aux_mv, temp_x10);
#endif
}

/* 初始化蜂鸣器、TIM3 20kHz 直流电机、TIM4 50Hz 舵机、步进四相、继电器、按键及 EXTI8/9 */
static void timers_actuators_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN | RCC_AHB1ENR_GPIOGEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN | RCC_APB1ENR_TIM4EN;
    (void)RCC->APB1ENR;

    gpio_set_output(BEEP_PORT, BEEP_PIN, 0U, 1U, 0U);
    BEEP_PORT->BSRR = (1UL << (BEEP_PIN + 16U));

    gpio_set_af(DCMOTOR_PWM_PORT, DCMOTOR_PWM_PIN, 2U, 2U, 0U);
    gpio_set_output(DCMOTOR_DIR_PORT, DCMOTOR_DIR_PIN, 0U, 1U, 0U);
    TIM3->PSC   = 3UL;
    TIM3->ARR   = 1049UL;
    TIM3->CCR1  = 0UL;
    TIM3->CCMR1 = (6UL << 4) | (1UL << 3);
    TIM3->CCER  = 1UL;
    TIM3->CR1   = (1UL << 7) | 1UL;

    gpio_set_af(SERVO_PWM_PORT, SERVO_PWM_PIN, 2U, 2U, 0U);
    TIM4->PSC   = 83UL;
    TIM4->ARR   = 19999UL;
    TIM4->CCR1  = 1500UL;
    TIM4->CCMR1 = (6UL << 4) | (1UL << 3);
    TIM4->CCER  = 1UL;
    TIM4->CR1   = (1UL << 7) | 1UL;

    for (uint8_t p = STEPPER_PIN_A; p <= STEPPER_PIN_D; ++p) {
        gpio_set_output(STEPPER_PORT, p, 0U, 1U, 0U);
        STEPPER_PORT->BSRR = (1UL << (p + 16U));
    }

    gpio_set_output(RELAY_PORT, RELAY_PIN, 0U, 1U, 0U);
    RELAY_PORT->BSRR = (1UL << (RELAY_PIN + 16U));

    gpio_set_input(KEY1_PORT, KEY1_PIN, 0U);
    gpio_set_input(KEY2_PORT, KEY2_PIN, 0U);

    gpio_set_input(IR_RECV_PORT,  IR_RECV_PIN,  1U);
    gpio_set_input(PHOTO_SW_PORT, PHOTO_SW_PIN, 1U);

    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
    (void)RCC->APB2ENR;
    SYSCFG->EXTICR[2] = (SYSCFG->EXTICR[2] & ~0x00FFUL) | 0x0011UL;
    EXTI->FTSR |= (1UL << 8) | (1UL << 9);
    EXTI->RTSR &= ~((1UL << 8) | (1UL << 9));
    EXTI->PR    = (1UL << 8) | (1UL << 9);
    EXTI->IMR  |= (1UL << 8) | (1UL << 9);

    nvic_set_priority(EXTI9_5_IRQn, 7U);
    nvic_enable_irq(EXTI9_5_IRQn);
}

/* DMA2 Stream6 中断：LCD 纯色块异步填充完成后清标志并释放信号量唤醒 Task_UI */
__attribute__((used)) void DMA2_Stream6_IRQHandler(void)
{
    if (DMA2->HISR & (1UL << 21)) { /* TCIF6 */
        DMA2->HIFCR = (0x3FUL << 16);
        DMA2_Stream6->CR &= ~1UL;
        rtos_sem_post(&g_sem_lcd_dma);
    } else {
        DMA2->HIFCR = (0x3FUL << 16);
    }
}

/* EXTI Line 5..9 中断：PB8 计数光电遮挡边沿，PB9 基于 DWT 微秒间隔执行红外 NEC 32 位解码 */
__attribute__((used)) void EXTI9_5_IRQHandler(void)
{
    uint32_t pr = EXTI->PR;
    if (pr & (1UL << 8)) {
        EXTI->PR = (1UL << 8);
        s_isr_photo_delta++;
    }
    if (pr & (1UL << 9)) {
        EXTI->PR = (1UL << 9);
        uint32_t now = DWT_CYCCNT;
        uint32_t us  = (now - s_ir_last_edge_cyccnt) / (SystemCoreClock / 1000000UL);
        s_ir_last_edge_cyccnt = now;

        if (us > 12000U && us < 15000U) {
            s_ir_shift = 0U;
            s_ir_bits  = 0U;
        } else if (us > 800U && us < 2700U) {
            s_ir_shift >>= 1;
            if (us > 1700U) s_ir_shift |= 0x80000000UL;
            s_ir_bits++;
            if (s_ir_bits == 32U) {
                uint8_t cmd     = (uint8_t)((s_ir_shift >> 16) & 0xFFU);
                uint8_t cmd_inv = (uint8_t)((s_ir_shift >> 24) & 0xFFU);
                if ((uint8_t)(cmd ^ cmd_inv) == 0xFFU) {
                    s_isr_ir_frame = s_ir_shift;
                    s_isr_ir_cmd   = cmd;
                    s_isr_ir_ready = 1U;
                }
                s_ir_bits = 0U;
            }
        }
    }
}

/* 高安全电子密码控制器周期闭环状态机（特权态，每 5 ms 由 hw_io_sync_step 调用） */
static void hw_vault_logic_step(uint32_t now_t, uint8_t photo_blk)
{
    APP_CCM_BSS static uint16_t s_last_shown_sec;
    APP_CCM_BSS static uint8_t  s_sec_shown_valid;
    APP_CCM_BSS static uint32_t s_last_lout_save_ms;

    VaultSnapshot vs;
    LabSnapshot ls;
    du_get_vault_snapshot(&vs);
    du_get_lab_snapshot(&ls);

    /* 1. 安全异常 (Flash CRC 篡改等) 强制锁死为告警态 */
    if (du_read_sec_mode() == SEC_MODE_LOCKED && vs.state != VAULT_ALARM) {
        du_vault_lock(VAULT_TAMP_SEC);
        du_uart_log("ALM: ", "SEC LOCKED (CRC)");
        return;
    }

    /* 2. 错密限速锁定倒计时（每秒刷新持久区以防掉电/软复位绕过） */
    if (vs.state == VAULT_LOCKOUT) {
        if (vs.lockout_rem_s == 0U) {
            du_vault_clear_lockout_hil();
            du_seg_set_text_priv("LOCK----");
            du_uart_log("VLT: ", "LOCKOUT END");
            s_sec_shown_valid = 0U;
        } else {
            if (!s_sec_shown_valid || vs.lockout_rem_s != s_last_shown_sec) {
                char seg[9];
                mini_snprintf(seg, sizeof(seg), "ERR--%02uS", (unsigned)(vs.lockout_rem_s % 100U));
                du_seg_set_text_priv(seg);
                s_last_shown_sec  = vs.lockout_rem_s;
                s_sec_shown_valid = 1U;
            }
            if ((uint32_t)(now_t - s_last_lout_save_ms) >= 1000U) {
                s_last_lout_save_ms = now_t;
                du_persist_save_now();
            }
        }
        return;
    }

    /* 3. 开锁态：超时自动回锁 + 温度联锁自动散热风机 */
    if (vs.state == VAULT_UNLOCKED) {
        if (vs.unlock_rem_s == 0U) {
            du_vault_lock(0U);
            du_uart_log("VLT: ", "AUTO RELOCK");
            s_sec_shown_valid = 0U;
            return;
        }
        if (!s_sec_shown_valid || vs.unlock_rem_s != s_last_shown_sec) {
            char seg[9];
            mini_snprintf(seg, sizeof(seg), "OPEN-%02uS", (unsigned)(vs.unlock_rem_s % 100U));
            du_seg_set_text_priv(seg);
            s_last_shown_sec  = vs.unlock_rem_s;
            s_sec_shown_valid = 1U;
        }
        if (vs.cfg_flags & VAULT_CFG_AUTO_FAN) {
            if (ls.temp_x10_c >= vs.temp_thr_x10) {
                int32_t diff = (int32_t)ls.temp_x10_c - (int32_t)vs.temp_thr_x10;
                uint8_t duty = (uint8_t)(40 + (diff * 6) / 10);
                if (duty > 100U) duty = 100U;
                du_write_dc_motor(1U, 0U, duty);
            } else if (ls.temp_x10_c <= (int16_t)(vs.temp_thr_x10 - 20)) {
                if (ls.dc_run) du_write_dc_motor(0U, 0U, ls.dc_duty);
            }
        }
        return;
    }

    s_sec_shown_valid = 0U;

    /* 4. 布防锁定态：门磁防撬 / 光敏开盖防拆 / 危险高温热攻击监测 */
    if (vs.state == VAULT_LOCKED) {
        if ((vs.cfg_flags & VAULT_CFG_DOOR_TAMP) && photo_blk) {
            du_vault_lock(VAULT_TAMP_DOOR);
            du_uart_log("ALM: ", "DOOR TAMPER!");
        } else if ((vs.cfg_flags & VAULT_CFG_LIGHT_TAMP) && ls.aux_mv < 1200U) {
            du_vault_lock(VAULT_TAMP_LIGHT);
            du_uart_log("ALM: ", "LIGHT TAMPER!");
        } else if (ls.temp_x10_c >= (int16_t)(vs.temp_thr_x10 + 100)) {
            du_vault_lock(VAULT_TAMP_TEMP);
            du_uart_log("ALM: ", "OVER-TEMP LOCK!");
        }
    }
}

/* ==================== 唯一集中硬件 I/O 同步入口（唯一特权硬件边界，含四阶段 CFI 校验） ==================== */
void hw_io_sync_step(void)
{
    APP_CCM_BSS static uint32_t s_adc_div;
    APP_CCM_BSS static uint32_t s_last_touch_poll_ms;
    APP_CCM_BSS static uint32_t s_last_touch_active_ms;
    APP_CCM_BSS static uint32_t s_last_ui_activity_ms;
    APP_CCM_BSS static uint8_t  s_activity_inited;
    APP_CCM_BSS static uint8_t  s_pg8_idle;
    APP_CCM_BSS static uint8_t  s_pg8_inited;
    APP_CCM_BSS static uint8_t  s_photo_hist;
    APP_CCM_BSS static uint8_t  s_photo_stable;

    CfiContext cfi;
    cfi_begin(&cfi, 0x13572468UL);

    /* ---------- 阶段 1：集中读取全部硬件输入并写入内存数据单元 ---------- */
    uint8_t raw_k1 = (uint8_t)((KEY1_PORT->IDR >> KEY1_PIN) & 1U);
    uint8_t raw_k2 = (uint8_t)((KEY2_PORT->IDR >> KEY2_PIN) & 1U);
    uint8_t photo_blk = (uint8_t)(((PHOTO_SW_PORT->IDR >> PHOTO_SW_PIN) & 1U) == 0U);

    s_k1_hist    = (uint8_t)(((s_k1_hist << 1) | raw_k1) & 0x07U);
    s_k2_hist    = (uint8_t)(((s_k2_hist << 1) | raw_k2) & 0x07U);
    s_photo_hist = (uint8_t)(((s_photo_hist << 1) | photo_blk) & 0x07U);

    uint8_t next_k1 = s_k1_stable;
    uint8_t next_k2 = s_k2_stable;
    if (s_k1_hist == 0x07U) next_k1 = 1U;
    else if (s_k1_hist == 0x00U) next_k1 = 0U;
    if (s_k2_hist == 0x07U) next_k2 = 1U;
    else if (s_k2_hist == 0x00U) next_k2 = 0U;
    if (s_photo_hist == 0x07U) s_photo_stable = 1U;
    else if (s_photo_hist == 0x00U) s_photo_stable = 0U;

    uint8_t k1_rise = (next_k1 && !s_k1_stable) ? 1U : 0U;
    uint8_t k2_rise = (next_k2 && !s_k2_stable) ? 1U : 0U;
    s_k1_stable = next_k1;
    s_k2_stable = next_k2;

    du_update_keys_hw(s_k1_stable, s_k2_stable, k1_rise, k2_rise, s_photo_stable);
    if (k1_rise) {
        VaultSnapshot vs_k;
        du_get_vault_snapshot(&vs_k);
        if (vs_k.state == VAULT_UNLOCKED) {
            du_vault_lock(0U);
            du_uart_log("KEY: ", "K1 MANUAL LOCK");
        } else {
            rtos_sem_post(&g_sem_led);
        }
    }
    if (k2_rise) {
        du_write_beep_mode(BEEP_MODE_OFF);
        du_req_beep_stop();
        periph_beep_pulse(60U);
    }

    if (s_k1_stable && s_k2_stable) {
        if (!s_estop_latched) {
            s_estop_latched = 1U;
            du_emergency_stop_all(1U);
            du_uart_log("SEC: ", "HW E-STOP (K1+K2)!");
            du_uart_enqueue_tx("ALERT: HW E-STOP TRIGGERED\r\n");
        }
    } else {
        s_estop_latched = 0U;
    }

    if (s_isr_photo_delta > 0U) {
        __asm volatile ("cpsid i" ::: "memory");
        uint32_t d = s_isr_photo_delta;
        s_isr_photo_delta = 0U;
        __asm volatile ("cpsie i" ::: "memory");
        while (d--) du_inc_photo_cnt();
    }
    if (s_isr_ir_ready) {
        __asm volatile ("cpsid i" ::: "memory");
        uint32_t fr = s_isr_ir_frame;
        uint8_t  cm = s_isr_ir_cmd;
        s_isr_ir_ready = 0U;
        __asm volatile ("cpsie i" ::: "memory");
        du_record_ir_frame(fr, cm);
        VaultSnapshot vs_ir;
        du_get_vault_snapshot(&vs_ir);
        if (vs_ir.state == VAULT_UNLOCKED) {
            du_vault_lock(0U);
            du_uart_log("IR: ", "REMOTE LOCK");
        }
    }

    hw_uart_rx_poll();

    if ((s_adc_div++ & 0x0FU) == 0U) {
        hw_adc_sample_filtered();
    }

#if (APP_MODULE_TOUCH_ENABLED == 1)
    if (du_consume_touch_reinit()) {
        touch_init();
        s_pg8_inited = 0U;
    }
    uint32_t now_t = millis();
    uint8_t pg8 = (uint8_t)((GTP_INT_PORT->IDR >> GTP_INT_PIN) & 1U);
    if (!s_pg8_inited) {
        s_pg8_idle   = pg8;
        s_pg8_inited = 1U;
    }
#if (APP_ENABLE_TOUCH_INT_OPT == 1)
    uint8_t touch_due = ((pg8 != s_pg8_idle) ||
                         (s_hw_touch_shadow.count > 0U) ||
                         ((uint32_t)(now_t - s_last_touch_active_ms) < 300U))
                        ? (((uint32_t)(now_t - s_last_touch_poll_ms) >= 10U) ? 1U : 0U)
                        : (((uint32_t)(now_t - s_last_touch_poll_ms) >= 50U) ? 1U : 0U);
#else
    uint8_t touch_due = ((uint32_t)(now_t - s_last_touch_poll_ms) >= 10U) ? 1U : 0U;
#endif
    if (touch_due) {
        s_last_touch_poll_ms = now_t;
        g_touch_i2c_polls++;
        uint32_t ts0 = DWT_CYCCNT;
        touch_scan(&s_hw_touch_shadow);
        g_perf_touch_scan_cy = (uint32_t)(DWT_CYCCNT - ts0);
        if (s_hw_touch_shadow.count > 0U) {
            s_last_touch_active_ms = now_t;
        } else {
            s_pg8_idle = (uint8_t)((GTP_INT_PORT->IDR >> GTP_INT_PIN) & 1U);
        }
        du_write_touch_state(&s_hw_touch_shadow);
    }
#endif
    /* D2: 30 秒无触摸/无按键自动将背光 PWM 调暗至 25%，有操作立即恢复 100% */
    if (!s_activity_inited) {
        s_last_ui_activity_ms = now_t;
        s_activity_inited = 1U;
    }
    if (s_hw_touch_shadow.count > 0U || s_k1_stable || s_k2_stable) {
        s_last_ui_activity_ms = now_t;
        if (g_lcd_bl_pct != 100U) {
            lcd_set_backlight_pct(100U);
        }
    } else if ((uint32_t)(now_t - s_last_ui_activity_ms) >= 30000U) {
        if (g_lcd_bl_pct != 25U) {
            lcd_set_backlight_pct(25U);
        }
    }
    cfi_step(&cfi, 0xA1B2C3D4UL);

    /* ---------- 阶段 2：抗攻击随机化、非特权请求执行与安全校验 ---------- */
    DuSysAction sys_act = du_consume_sys_action();
    if (sys_act == DU_ACT_SOFT_RESET) {
        du_persist_save_now();
        nvic_system_reset();
    } else if (sys_act == DU_ACT_REG_TAMPER) {
        safety_inject_reg_tamper();
    } else if (sys_act == DU_ACT_WDT_IWDG_TEST) {
        (void)safety_wdt_trigger_test(1U);
    } else if (sys_act == DU_ACT_WDT_WWDG_TEST) {
        (void)safety_wdt_trigger_test(2U);
    } else if (sys_act == DU_ACT_RNG_SAMPLE) {
        (void)sec_rng_u32();
    } else if (sys_act == DU_ACT_FLASH_TAMPER) {
        safety_flash_crc_inject_tamper();
    } else if (sys_act == DU_ACT_CHALLENGE) {
        hw_send_challenge();
    }

    hw_vault_logic_step(now_t, s_photo_stable);

    sec_dummy_ops();
    if ((s_adc_div & 0x1FU) == 0U) {
        sec_random_jitter_us(7U);
    }
    uint8_t operational = sec_mode_is_operational_double_check();
    cfi_step(&cfi, 0x22334455UL);

    /* ---------- 阶段 3：将内存数据单元中的目标输出唯一刷新至硬件寄存器（随机执行序列） ---------- */
    uint8_t out_ord[4];
    uint8_t out_done_mask = 0U;
    sec_shuffle4(out_ord);
    for (uint8_t k = 0U; k < 4U; ++k) {
        uint8_t slot = out_ord[k];
        switch (slot) {
            case 0U: {
                uint8_t b_cmd = 0U;
                uint16_t b_param = 0U;
                if (du_consume_beep_cmd(&b_cmd, &b_param)) {
                    if (b_cmd == 1U) Beep_Play((uint8_t)b_param);
                    else if (b_cmd == 2U) Beep_PlayPulseMs(b_param);
                    else if (b_cmd == 3U) Beep_Stop();
                }
                BeepMode bmode = du_read_beep_mode();
                if (bmode == BEEP_MODE_ON) {
                    Beep_SetContinuous(1U);
                } else if (bmode == BEEP_MODE_ALARM) {
                    Beep_SetContinuous(0U);
                    if (!Beep_IsPlaying()) {
                        Beep_Play(BEEP_SND_ALARM);
                    }
                } else {
                    Beep_SetContinuous(0U);
                }
#if (APP_MUTE_BUZZER_HW == 1)
                /* 静音开发/HIL 测试模式：PG7 物理恒拉低无声，DRV_Buzzer 状态机与计数照常运转 */
                BEEP_PORT->BSRR = (1UL << (BEEP_PIN + 16U));
#else
                /* 正式验收演示模式：按非阻塞 DRV_Buzzer 内存期望输出驱动 PG7 */
                if (Beep_GetOutput()) BEEP_PORT->BSRR = (1UL << BEEP_PIN);
                else                  BEEP_PORT->BSRR = (1UL << (BEEP_PIN + 16U));
#endif
#if (APP_MODULE_LED_ENABLED == 1)
                if (operational) {
                    uint8_t r = 0U, g = 0U, b = 0U;
                    du_read_led_rgb(&r, &g, &b);
                    board_rgb_set(r, g, b);
                } else {
                    board_rgb_set(1U, 0U, 0U);
                }
#endif
                break;
            }
            case 1U:
                if (operational) {
#if (APP_MODULE_MOTOR_ENABLED == 1)
                    uint8_t dc_run = 0U, dc_dir = 0U, dc_duty = 0U;
                    du_read_dc_motor(&dc_run, &dc_dir, &dc_duty);
                    if (dc_dir) DCMOTOR_DIR_PORT->BSRR = (1UL << DCMOTOR_DIR_PIN);
                    else        DCMOTOR_DIR_PORT->BSRR = (1UL << (DCMOTOR_DIR_PIN + 16U));
                    TIM3->CCR1 = dc_run ? (((uint32_t)dc_duty * 1050UL) / 100UL) : 0UL;
#endif
                } else {
                    TIM3->CCR1 = 0UL;
                }
                break;
            case 2U:
                if (operational) {
#if (APP_MODULE_SERVO_ENABLED == 1)
                    uint8_t deg = du_read_servo_angle();
                    TIM4->CCR1 = 500UL + ((uint32_t)deg * 2000UL) / 180UL;
#endif
                }
                break;
            case 3U:
                if (operational) {
#if (APP_MODULE_STEPPER_ENABLED == 1)
                    StepperDir sdir = du_read_stepper_dir();
                    if (sdir == STEPPER_STOP) {
                        STEPPER_PORT->BSRR = (0x0FUL << (STEPPER_PIN_A + 16U));
                    } else {
                        uint8_t pat = STEPPER_SEQ[du_read_stepper_phase() & 7U];
                        uint32_t set_bits = ((uint32_t)pat << STEPPER_PIN_A);
                        uint32_t rst_bits = ((uint32_t)(~pat & 0x0FU) << (STEPPER_PIN_A + 16U));
                        STEPPER_PORT->BSRR = set_bits | rst_bits;
                    }
#endif
#if (APP_MODULE_RELAY_ENABLED == 1)
                    if (du_read_relay()) RELAY_PORT->BSRR = (1UL << RELAY_PIN);
                    else                 RELAY_PORT->BSRR = (1UL << (RELAY_PIN + 16U));
#endif
                } else {
                    RELAY_PORT->BSRR   = (1UL << (RELAY_PIN + 16U));
                    STEPPER_PORT->BSRR = (0x0FUL << (STEPPER_PIN_A + 16U));
                }
                /* 周期性刷新背光占空比输出寄存器 */
                TIM14->CCR1 = ((uint32_t)(g_lcd_bl_pct <= 100U ? g_lcd_bl_pct : 100U) * 1000UL) / 100UL;
                break;
            default:
                break;
        }
        out_done_mask |= (uint8_t)(1U << slot);
    }

    hw_uart_tx_flush();
    cfi_step(&cfi, 0x66778899UL ^ (uint32_t)out_done_mask);

    /* ---------- 阶段 4：8 分片寄存器刷新、Flash CRC 自检、TMR 擦洗与持久保存（随机执行序列） ---------- */
    uint8_t mnt_ord[4];
    uint8_t mnt_done_mask = 0U;
    sec_shuffle4(mnt_ord);
    for (uint8_t k = 0U; k < 4U; ++k) {
        uint8_t slot = mnt_ord[k];
        switch (slot) {
            case 0U: (void)safety_refresh_registers_slice(); break;
            case 1U: safety_flash_crc_step();                break;
            case 2U: du_tmr_scrub_step(8U);                  break;
            case 3U: du_persist_save_if_dirty(millis());     break;
            default: break;
        }
        mnt_done_mask |= (uint8_t)(1U << slot);
    }

    uint8_t stack_ok = safety_check_stacks();
    int32_t hung_task = rtos_check_tasks_alive(millis());
    APP_CCM_BSS static uint8_t s_hung_latched;
    if (hung_task >= 0 && !s_hung_latched) {
        s_hung_latched = 1U;
        safety_hardware_failsafe_cutoff();
        du_persist_record_fault(FAULT_TASK_HANG, 0U, 0U, 0U, (uint32_t)hung_task);
    }

    cfi_step(&cfi, 0xDEAD1234UL ^ (uint32_t)mnt_done_mask);

    uint32_t exp = 0x13572468UL;
    exp = ((exp << 5) | (exp >> 27)) ^ 0xA1B2C3D4UL;
    exp = ((exp << 5) | (exp >> 27)) ^ 0x22334455UL;
    exp = ((exp << 5) | (exp >> 27)) ^ (0x66778899UL ^ 0x0FUL);
    exp = ((exp << 5) | (exp >> 27)) ^ (0xDEAD1234UL ^ 0x0FUL);

    if (cfi_verify(&cfi, exp) && stack_ok && hung_task < 0) {
        safety_wdt_feed();
    }

    /* 更新只读调试快照并处理 HIL 自动化测试邮箱 */
    du_get_lab_snapshot(&g_hil_lab_snap);
    du_get_safety_snapshot(&g_hil_sec_snap);
    du_get_vault_snapshot(&g_hil_vault_snap);
    g_hil_beep_cnt_snap     = Beep_GetPlayCount();
    g_hil_beep_playing_snap = Beep_IsPlaying();

    if (g_hil_cmd != 0U) {
        uint32_t cmd = g_hil_cmd;
        g_hil_cmd = 0U;
        switch (cmd) {
            case 1U:  du_test_inject_tmr_bitflip(); break;
            case 2U:  safety_inject_reg_tamper(); break;
            case 3U:
#if (APP_MUTE_BUZZER_HW == 0)
                du_req_beep_sound(BEEP_SND_LIFE_RESET);
#endif
                du_uart_enqueue_tx("HIL_TXEIE_OK\r\n");
                hw_uart_tx_flush();
                break;
            case 4U:
                du_write_servo_angle(135U);
                du_write_led_period_ms(600U);
                du_persist_save_now();
                nvic_system_reset();
                break;
            case 5U:
                du_write_dc_motor(1U, 0U, 70U);
                (void)safety_wdt_trigger_test(1U);
                break;
            case 6U:
                *(volatile uint32_t *)0x00000000UL = 0xDEADBEEFUL;
                break;
            case 7U:
                handle_uart_command("CHALLENGE");
                handle_uart_command("AUTH 1111");
                handle_uart_command("AUTH 2222");
                handle_uart_command("AUTH 3333");
                handle_uart_command("RESET");
                handle_uart_command("AUTH 4070");
                break;
            case 8U:
                du_write_dc_motor(1U, 0U, 55U);
                (void)safety_wdt_trigger_test(2U);
                break;
            case 9U:  g_unpriv_tamper_req = 1U; break;
            case 10U: g_unpriv_tamper_req = 2U; break; /* Test H1: write .kpriv TCB */
            case 11U: g_unpriv_tamper_req = 3U; break; /* Test H2: SVC confused deputy */
            case 12U: g_unpriv_tamper_req = 4U; break; /* Test H3: stack guard Region 7 */
            case 13U: g_unpriv_tamper_req = 5U; break; /* Test H4: Task_UI hang -> Task WDG */
            case 14U: safety_flash_crc_inject_tamper(); break;
            case 15U: du_write_stepper_dir(STEPPER_CW); break;
            case 16U: du_write_stepper_dir(STEPPER_STOP); break;
            case 17U:
                /* Test D2: 模拟 30s 无操作立即触发背光自动调暗至 25% */
                s_last_ui_activity_ms = millis() - 31000U;
                lcd_set_backlight_pct(25U);
                break;
            case 18U:
                /* Vault HIL 1: 连续提交 3 次错误 PIN 触发 VAULT_LOCKOUT */
                du_vault_clear_lockout_hil();
                for (int i = 0; i < 3; ++i) (void)du_vault_verify_pin("1234", millis());
                break;
            case 19U:
                /* Vault HIL 2: 立即落盘并软复位，验证不绕过 VAULT_LOCKOUT */
                du_persist_save_now();
                nvic_system_reset();
                break;
            case 20U:
                /* Vault HIL 3: 清除测试锁定并提交默认 PIN "4070" 开锁 */
                du_vault_clear_lockout_hil();
                (void)du_vault_verify_pin("4070", millis());
                break;
            case 21U: {
                /* Vault HIL 4: 改密闭环 (4070->2580->核验旧失败新成功->改回4070) */
                du_vault_clear_lockout_hil();
                (void)du_vault_verify_pin("4070", millis());
                VaultChangeRes r1 = du_vault_change_pin("4070", "2580", millis());
                du_vault_lock(0U);
                VaultVerifyRes r_old = du_vault_verify_pin("4070", millis());
                VaultVerifyRes r_new = du_vault_verify_pin("2580", millis());
                VaultChangeRes r_bk  = du_vault_change_pin("2580", "4070", millis());
                du_uart_log("HIL21:", (r1 == VAULT_CHG_OK && r_old == VAULT_RES_BAD_PIN &&
                                       r_new == VAULT_RES_OK && r_bk == VAULT_CHG_OK) ? "PASS" : "FAIL");
                du_mark_ui_dirty(DU_DOM_VAULT);
                break;
            }
            case 22U:
                /* Vault HIL 5: 落锁并触发门磁防拆告警切断 */
                du_vault_clear_lockout_hil();
                du_vault_lock(0U);
                du_vault_trigger_tamper(VAULT_TAMP_DOOR);
                break;
            case 23U:
                /* Vault HIL 6: 触发非特权 Task_UI 真实路径测试 (4070 开锁 + 审计日志 + 挑战码) */
                g_unpriv_tamper_req = 6U;
                break;
            case 24U:
                /* Vault HIL 7 (红队防绕过): 3次错密锁定 -> 调 LOCK 企图绕过 -> 提交 4070 仍须拒止 */
                du_vault_clear_lockout_hil();
                for (int i = 0; i < 3; ++i) (void)du_vault_verify_pin("1234", millis());
                du_vault_lock(0U);
                (void)du_vault_verify_pin("4070", millis());
                break;
            default:
                break;
        }
    }
}

/* ==================== 业务层纯内存接口（无直接硬件访问） ==================== */
void periph_beep_pulse(uint16_t ms)
{
    du_write_beep_pulse_ms(ms);
    rtos_sem_post(&g_sem_beep);
}

void periph_uart_send_str(const char *s)
{
    du_uart_enqueue_tx(s);
}

void periph_uart_log(const char *prefix, const char *msg)
{
    du_uart_log(prefix, msg);
}

void periph_ir_sim_code(uint8_t cmd)
{
    uint32_t frame = 0x00FFUL | ((uint32_t)cmd << 16) | ((uint32_t)(uint8_t)(~cmd) << 24);
    du_record_ir_frame(frame, cmd);
}

void periph_labs_init(void)
{
    memset(&s_hw_touch_shadow, 0, sizeof(s_hw_touch_shadow));
    rtos_sem_init(&g_sem_led,     "SEM_LED",  0U);
    rtos_sem_init(&g_sem_beep,    "SEM_BEEP", 0U);
    rtos_sem_init(&g_sem_lcd_dma, "SEM_LCD",  0U);

    nvic_set_priority(DMA2_Stream6_IRQn, 9U);
    nvic_enable_irq(DMA2_Stream6_IRQn);

    Beep_Init();
    board_leds_init();
    timers_actuators_init();
    usart1_init();
    adc1_init();
    hw_adc_sample_filtered();

    /* D3: 精简 WFI Sleep 模式下外设低功耗时钟门控（保留 Flash/SRAM1/SRAM2） */
    RCC->AHB1LPENR = (1UL << 15) | (1UL << 16) | (1UL << 17)
                   | RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN
                   | RCC_AHB1ENR_GPIODEN | RCC_AHB1ENR_GPIOEEN | RCC_AHB1ENR_GPIOFEN
                   | RCC_AHB1ENR_GPIOGEN | RCC_AHB1ENR_CRCEN   | RCC_AHB1ENR_DMA2EN;
    RCC->AHB2LPENR = RCC_AHB2ENR_RNGEN;
    RCC->AHB3LPENR = RCC_AHB3ENR_FSMCEN;
    RCC->APB1LPENR = RCC_APB1ENR_TIM2EN | RCC_APB1ENR_TIM3EN | RCC_APB1ENR_TIM4EN
                   | RCC_APB1ENR_TIM14EN | RCC_APB1ENR_WWDGEN | RCC_APB1ENR_PWREN;
    RCC->APB2LPENR = RCC_APB2ENR_USART1EN | RCC_APB2ENR_ADC1EN | RCC_APB2ENR_SYSCFGEN;

    du_uart_log("SYS: ", "USART1 115200 TXEIE Ready");
    du_uart_log("SEC: ", "3-Mask+HWCRC+DMA+UnprivMPU");
    du_uart_enqueue_tx("\r\n=== Batianhu F407 Full-Optimized Safety OS Ready ===\r\n");
}
