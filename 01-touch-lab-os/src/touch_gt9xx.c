/**
 * @file    touch_gt9xx.c
 * @brief   GT5688 / GT9xx 五点电容触摸屏软件 I2C 驱动 (~350 kHz)
 * @details 硬件锁定：实板为 GT5688 (0xBA, SCL=PD7, SDA=PD3, RST=PD6, INT=PG8)，
 *          配合 scan_mode=5 锁定 swap_xy=1, inv_x=0, inv_y=0；
 *          空闲态仅读 1 B 状态寄存器以降低软 I2C CPU 占用，按下后突发读取首点坐标。
 */
#include "touch_gt9xx.h"
#include "app_conf.h"
#include "board_batianhu_f407.h"
#include "lcd_ili9806g.h"
#include "rtos.h"
#include "safety_sec.h"
#include <string.h>

#define GTP_REG_CONFIG_DATA 0x8047U
#define GTP_REG_PRODUCT_ID  0x8140U
#define GTP_REG_STATUS      0x814EU

APP_CCM_BSS TouchInfo g_touch_info;

static inline void scl_hi(void) { GTP_SCL_PORT->BSRR = (1UL << GTP_SCL_PIN); }
static inline void scl_lo(void) { GTP_SCL_PORT->BSRR = (1UL << (GTP_SCL_PIN + 16U)); }
static inline void sda_hi(void) { GTP_SDA_PORT->BSRR = (1UL << GTP_SDA_PIN); }
static inline void sda_lo(void) { GTP_SDA_PORT->BSRR = (1UL << (GTP_SDA_PIN + 16U)); }
static inline uint8_t sda_rd(void) { return (uint8_t)((GTP_SDA_PORT->IDR >> GTP_SDA_PIN) & 1U); }

static inline void i2c_dly(void)
{
    /* ~350 kHz reliable Fast-mode Soft-I2C (240 cycles = 1.43 us at 168 MHz) */
    uint32_t start = DWT_CYCCNT;
    while ((uint32_t)(DWT_CYCCNT - start) < 240UL) {
        __asm volatile ("nop");
    }
}

static void i2c_start(void)
{
    sda_hi();
    scl_hi();
    i2c_dly();
    sda_lo();
    i2c_dly();
    scl_lo();
    i2c_dly();
}

static void i2c_stop(void)
{
    sda_lo();
    i2c_dly();
    scl_hi();
    i2c_dly();
    sda_hi();
    i2c_dly();
}

static uint8_t i2c_write_byte(uint8_t byte)
{
    for (uint8_t i = 0; i < 8U; ++i) {
        if (byte & 0x80U) sda_hi();
        else sda_lo();
        i2c_dly();
        scl_hi();
        i2c_dly();
        scl_lo();
        byte <<= 1;
    }
    /* Release SDA for ACK */
    sda_hi();
    i2c_dly();
    scl_hi();
    i2c_dly();
    uint8_t nack = sda_rd();
    scl_lo();
    i2c_dly();
    return nack; /* 0 = ACK, 1 = NACK */
}

static uint8_t i2c_read_byte(uint8_t send_ack)
{
    uint8_t val = 0U;
    sda_hi(); /* Release SDA */
    for (uint8_t i = 0; i < 8U; ++i) {
        val <<= 1;
        scl_hi();
        i2c_dly();
        if (sda_rd()) val |= 1U;
        scl_lo();
        i2c_dly();
    }
    if (send_ack) sda_lo();
    else sda_hi();
    i2c_dly();
    scl_hi();
    i2c_dly();
    scl_lo();
    sda_hi();
    i2c_dly();
    return val;
}

static uint8_t gtp_write_reg(uint8_t addr8, uint16_t reg, const uint8_t *data, uint16_t len)
{
    i2c_start();
    if (i2c_write_byte(addr8 & 0xFEU)) { i2c_stop(); return 1U; }
    if (i2c_write_byte((uint8_t)(reg >> 8))) { i2c_stop(); return 1U; }
    if (i2c_write_byte((uint8_t)(reg & 0xFFU))) { i2c_stop(); return 1U; }
    for (uint16_t i = 0; i < len; ++i) {
        if (i2c_write_byte(data[i])) { i2c_stop(); return 1U; }
    }
    i2c_stop();
    return 0U;
}

static uint8_t gtp_read_reg(uint8_t addr8, uint16_t reg, uint8_t *buf, uint16_t len)
{
    i2c_start();
    if (i2c_write_byte(addr8 & 0xFEU)) { i2c_stop(); return 1U; }
    if (i2c_write_byte((uint8_t)(reg >> 8))) { i2c_stop(); return 1U; }
    if (i2c_write_byte((uint8_t)(reg & 0xFFU))) { i2c_stop(); return 1U; }
    i2c_stop();

    i2c_start();
    if (i2c_write_byte(addr8 | 0x01U)) { i2c_stop(); return 1U; }
    for (uint16_t i = 0; i < len; ++i) {
        buf[i] = i2c_read_byte((uint8_t)(i + 1U < len));
    }
    i2c_stop();
    return 0U;
}

/* 窗口看门狗安全延时：将长延时切分为 <= 10 ms 小段并在段间安全喂 WWDG，防止触摸复位期间误复位 */
static void gtp_delay_wwdg_safe(uint32_t total_ms)
{
    if (!rtos_is_running()) {
        delay_ms(total_ms);
        return;
    }
    while (total_ms > 0U) {
        uint32_t step = (total_ms > 10U) ? 10U : total_ms;
        delay_ms(step);
        safety_wwdg_kick_safe();
        total_ms -= step;
    }
}

/* 硬件复位与地址选择时序：复位释放前 INT=低选 0xBA（霸天虎默认），INT=高选 0x28 */
static void gtp_hw_reset(uint8_t select_addr_28)
{
    /* INT output low -> 0xBA, INT output high -> 0x28 */
    gpio_set_output(GTP_INT_PORT, GTP_INT_PIN, 0U, 2U, 0U);
    if (select_addr_28) {
        GTP_INT_PORT->BSRR = (1UL << GTP_INT_PIN);
    } else {
        GTP_INT_PORT->BSRR = (1UL << (GTP_INT_PIN + 16U));
    }

    GTP_RST_PORT->BSRR = (1UL << (GTP_RST_PIN + 16U)); /* RST low */
    gtp_delay_wwdg_safe(20U);
    GTP_RST_PORT->BSRR = (1UL << GTP_RST_PIN);         /* RST high */
    gtp_delay_wwdg_safe(10U);

    /* Release INT as floating input */
    gpio_set_input(GTP_INT_PORT, GTP_INT_PIN, 0U);
    gtp_delay_wwdg_safe(60U);
}

static uint8_t gtp_probe_addr(uint8_t addr8)
{
    uint8_t info[10] = {0};
    if (gtp_read_reg(addr8, GTP_REG_PRODUCT_ID, info, sizeof(info)) != 0U) {
        return 0U;
    }
    /* Verify valid ASCII product ID (e.g. "5688", "911", "917S", "9157") */
    if (info[0] < '0' || info[0] > 'Z') {
        return 0U;
    }
    g_touch_info.detected = 1U;
    g_touch_info.i2c_addr = addr8;
    for (int i = 0; i < 4; ++i) {
        char c = (char)info[i];
        g_touch_info.product_id[i] = (c >= 0x20 && c <= 0x7E) ? c : '\0';
    }
    g_touch_info.product_id[4] = '\0';
    g_touch_info.fw_ver = (uint16_t)(((uint16_t)info[5] << 8) | info[4]);

    /*
     * GT5688 config table starts at 0x8050 (X_MAX at 0x8051..0x8052, Y_MAX at 0x8053..0x8054,
     * SWITCH1 at 0x8056). GT911/GT917S/GT9157 config table starts at 0x8047 (X_MAX at 0x8048).
     */
    uint16_t cfg_base = (g_touch_info.product_id[0] == '5' && g_touch_info.product_id[1] == '6')
                      ? 0x8050U : 0x8047U;
    uint8_t cfg[8] = {0};
    if (gtp_read_reg(addr8, cfg_base, cfg, sizeof(cfg)) == 0U) {
        g_touch_info.native_xmax = (uint16_t)(((uint16_t)cfg[2] << 8) | cfg[1]);
        g_touch_info.native_ymax = (uint16_t)(((uint16_t)cfg[4] << 8) | cfg[3]);
    }
    if (g_touch_info.native_xmax < 200U || g_touch_info.native_xmax > 2048U) {
        g_touch_info.native_xmax = 480U;
    }
    if (g_touch_info.native_ymax < 200U || g_touch_info.native_ymax > 2048U) {
        g_touch_info.native_ymax = 854U;
    }

    /*
     * Our LCD runs in landscape 854x480 (EmbedFire scan_mode = 5, right-side up on desk).
     * Match EmbedFire GT5688/GT9xx scan_mode=5 transform:
     *   Portrait native (480x854) -> swap_xy=1, inv_x=0, inv_y=0
     *   Landscape native (854x480) -> swap_xy=0, inv_x=0, inv_y=0
     */
    if (g_touch_info.native_xmax <= g_touch_info.native_ymax) {
        g_touch_info.swap_xy = 1U;
        g_touch_info.inv_x   = 0U;
        g_touch_info.inv_y   = 0U;
    } else {
        g_touch_info.swap_xy = 0U;
        g_touch_info.inv_x   = 0U;
        g_touch_info.inv_y   = 0U;
    }

    uint8_t zero = 0U;
    (void)gtp_write_reg(addr8, GTP_REG_STATUS, &zero, 1U);
    return 1U;
}

uint8_t touch_init(void)
{
    memset(&g_touch_info, 0, sizeof(g_touch_info));

    RCC->AHB1ENR |= RCC_AHB1ENR_GPIODEN | RCC_AHB1ENR_GPIOGEN;
    (void)RCC->AHB1ENR;

    /* SCL (PD7) & SDA (PD3) open-drain with pull-up */
    sda_hi();
    scl_hi();
    gpio_set_output(GTP_SCL_PORT, GTP_SCL_PIN, 1U, 2U, 1U);
    gpio_set_output(GTP_SDA_PORT, GTP_SDA_PIN, 1U, 2U, 1U);
    gpio_set_output(GTP_RST_PORT, GTP_RST_PIN, 0U, 2U, 0U);

    /* Try 0xBA first (EmbedFire Batianhu default) */
    gtp_hw_reset(0U);
    if (gtp_probe_addr(0xBAU)) return 1U;

    /* Fallback: try 0x28 */
    gtp_hw_reset(1U);
    if (gtp_probe_addr(0x28U)) return 1U;

    /* Last resort: check 0xBA without re-reset */
    if (gtp_probe_addr(0xBAU)) return 1U;

    return 0U;
}

void touch_set_transform(uint8_t swap_xy, uint8_t inv_x, uint8_t inv_y)
{
    g_touch_info.swap_xy = swap_xy;
    g_touch_info.inv_x   = inv_x;
    g_touch_info.inv_y   = inv_y;
}

uint8_t touch_scan(TouchState *state)
{
    if (!state) return 0U;
    if (!g_touch_info.detected) {
        state->count = 0U;
        return 0U;
    }

    uint8_t status = 0U;
    uint8_t hdr[9];
    uint8_t count = 0U;
    uint8_t have_pt0 = 0U;

    if (state->count > 0U) {
        /* Touch active: burst-read status + first touch point in one I2C transaction */
        if (gtp_read_reg(g_touch_info.i2c_addr, GTP_REG_STATUS, hdr, 9U) != 0U) {
            return 0U;
        }
        status = hdr[0];
        have_pt0 = 1U;
    } else {
        /* Idle: read 1-byte status only to minimize Soft-I2C polling overhead */
        if (gtp_read_reg(g_touch_info.i2c_addr, GTP_REG_STATUS, &status, 1U) != 0U) {
            return 0U;
        }
    }

    if ((status & 0x80U) == 0U) {
        /* No fresh frame yet; keep previous state */
        return 0U;
    }

    count = status & 0x0FU;
    if (count > TOUCH_MAX_POINTS) {
        count = 0U;
    }

    if (count > 0U) {
        uint8_t raw[8U * TOUCH_MAX_POINTS];
        uint8_t ok = 1U;
        if (have_pt0) {
            for (uint8_t k = 0U; k < 8U; ++k) {
                raw[k] = hdr[1U + k];
            }
            if (count > 1U) {
                if (gtp_read_reg(g_touch_info.i2c_addr, GTP_REG_STATUS + 9U, &raw[8U],
                                 (uint16_t)((count - 1U) * 8U)) != 0U) {
                    ok = 0U;
                }
            }
        } else {
            if (gtp_read_reg(g_touch_info.i2c_addr, GTP_REG_STATUS + 1U, raw,
                             (uint16_t)(count * 8U)) != 0U) {
                ok = 0U;
            }
        }
        if (ok) {
            state->count = count;
            for (uint8_t i = 0; i < count; ++i) {
                const uint8_t *p = &raw[i * 8U];
                uint8_t  tid = p[0] & 0x0FU;
                uint32_t rx  = (uint32_t)p[1] | ((uint32_t)p[2] << 8);
                uint32_t ry  = (uint32_t)p[3] | ((uint32_t)p[4] << 8);
                uint16_t sz  = (uint16_t)((uint16_t)p[5] | ((uint16_t)p[6] << 8));

                /* Scale raw coordinates to LCD dimensions */
                uint32_t sx, sy;
                if (g_touch_info.swap_xy) {
                    sx = (ry * (LCD_WIDTH  - 1U)) / g_touch_info.native_ymax;
                    sy = (rx * (LCD_HEIGHT - 1U)) / g_touch_info.native_xmax;
                } else {
                    sx = (rx * (LCD_WIDTH  - 1U)) / g_touch_info.native_xmax;
                    sy = (ry * (LCD_HEIGHT - 1U)) / g_touch_info.native_ymax;
                }
                if (sx >= LCD_WIDTH)  sx = LCD_WIDTH  - 1U;
                if (sy >= LCD_HEIGHT) sy = LCD_HEIGHT - 1U;

                if (g_touch_info.inv_x) sx = (LCD_WIDTH  - 1U) - sx;
                if (g_touch_info.inv_y) sy = (LCD_HEIGHT - 1U) - sy;

                state->pts[i].id   = tid;
                state->pts[i].x    = (uint16_t)sx;
                state->pts[i].y    = (uint16_t)sy;
                state->pts[i].size = sz;
            }
        }
    } else {
        state->count = 0U;
    }

    /* Clear buffer status bit so IC updates next frame */
    uint8_t zero = 0U;
    (void)gtp_write_reg(g_touch_info.i2c_addr, GTP_REG_STATUS, &zero, 1U);
    return 1U;
}
