/**
 * @file    lcd_ili9806g.c
 * @brief   野火/冰火 4.5 寸 854x480 ILI9806G FSMC 彩屏驱动与低像素极简点阵渲染实现
 * @details 硬件铁律：
 *          1. 保留经实板验证的官方 GIP 寄存器初始化序列与 scan_mode=5 (RGB 横屏正置)；
 *          2. FSMC 读写时序分离 (BTCR[5] 保守读 / BWTR[4] 快速写) 并启用 X 窗口缓存减少指令开销；
 *          3. >= 2048 px 矩形填充自动经 SVC #4 启动 DMA2_Stream6 异步搬运（源字放主 SRAM）；
 *          4. 中文字模采用二分查找 + 2-bit 行模式/Top-256 字典实时无损解码。
 */
#include "lcd_ili9806g.h"
#include "app_conf.h"
#include "board_batianhu_f407.h"
#include "font_data.h"
#include "data_unit.h"
#include "periph_labs.h"
#include "rtos.h"

/* FSMC Bank1 NORSRAM3 (PG10 = FSMC_NE3, PF0 = FSMC_A0) */
#define FSMC_LCD_CMD_ADDR   ((__IO uint16_t *)0x68000000UL)
#define FSMC_LCD_DATA_ADDR  ((__IO uint16_t *)0x68000002UL)

APP_CCM_BSS __attribute__((used)) volatile uint16_t g_lcd_id;
APP_CCM_BSS uint8_t g_lcd_scan_mode; /* Landscape 854x480 (initialized to 5 in lcd_init) */
APP_CCM_BSS __attribute__((used)) volatile uint8_t g_lcd_bl_pct;
APP_CCM_BSS static uint16_t s_win_x0;
APP_CCM_BSS static uint16_t s_win_x1;

static inline void lcd_wr_cmd(uint16_t cmd)
{
    *FSMC_LCD_CMD_ADDR = cmd;
}

static inline void lcd_wr_data(uint16_t data)
{
    *FSMC_LCD_DATA_ADDR = data;
}

static inline uint16_t lcd_rd_data(void)
{
    return *FSMC_LCD_DATA_ADDR;
}

static void lcd_gpio_config(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIODEN
                  | RCC_AHB1ENR_GPIOEEN
                  | RCC_AHB1ENR_GPIOFEN
                  | RCC_AHB1ENR_GPIOGEN;
    (void)RCC->AHB1ENR;

    /* FSMC AF12, Very High Speed (3), Pull-Up (1) */
    const uint8_t pd_pins[] = { 0, 1, 4, 5, 8, 9, 10, 14, 15 };
    for (uint32_t i = 0; i < sizeof(pd_pins); ++i) {
        gpio_set_af(GPIOD, pd_pins[i], 12U, 3U, 1U);
    }
    for (uint8_t pin = 7U; pin <= 15U; ++pin) {
        gpio_set_af(GPIOE, pin, 12U, 3U, 1U);
    }
    gpio_set_af(LCD_DC_PORT, LCD_DC_PIN, 12U, 3U, 1U); /* PF0  = FSMC_A0  */
    gpio_set_af(LCD_CS_PORT, LCD_CS_PIN, 12U, 3U, 1U); /* PG10 = FSMC_NE3 */

    /* RST (PF11) push-pull output; Backlight PF9 -> TIM14_CH1 (AF9) 1 kHz PWM */
    gpio_set_output(LCD_RST_PORT, LCD_RST_PIN, 0U, 2U, 1U);
    LCD_RST_PORT->BSRR = (1UL << LCD_RST_PIN);

    RCC->APB1ENR |= RCC_APB1ENR_TIM14EN;
    (void)RCC->APB1ENR;
    gpio_set_af(LCD_BK_PORT, LCD_BK_PIN, 9U, 2U, 0U);
    TIM14->PSC   = 83UL;  /* 84 MHz / 84 = 1 MHz */
    TIM14->ARR   = 999UL; /* 1 kHz PWM */
    TIM14->CCR1  = 0UL;   /* Backlight off during init */
    TIM14->CCMR1 = (6UL << 4) | (1UL << 3);
    TIM14->CCER  = 1UL;
    TIM14->CR1   = (1UL << 7) | 1UL;
    g_lcd_bl_pct = 0U;
}

static void lcd_fsmc_config(void)
{
    RCC->AHB3ENR |= RCC_AHB3ENR_FSMCEN;
    (void)RCC->AHB3ENR;

    /* Split read/write timing: keep conservative read timing in BTCR[5], fast write in BWTR[4] */
    FSMC_Bank1->BTCR[4] = 0UL;
    FSMC_Bank1->BTCR[5] = (1UL << 28)   /* ACCMOD = Mode B */
                        | (15UL << 8)   /* DATAST = 15 (read) */
                        | (6UL << 0);   /* ADDSET = 6  (read) */

    FSMC_Bank1E->BWTR[4] = (1UL << 28)  /* ACCMOD = Mode B */
                         | (7UL << 8)   /* DATAST = 7 (write) */
                         | (3UL << 0);  /* ADDSET = 3 (write) */

    FSMC_Bank1->BTCR[4] = (1UL << 14)   /* EXTMOD = 1 */
                        | (1UL << 12)   /* WREN */
                        | (1UL << 6)    /* FACCEN (required for MTYP=NOR) */
                        | (1UL << 4)    /* MWID = 16-bit */
                        | (2UL << 2)    /* MTYP = NOR Flash */
                        | (1UL << 0);   /* MBKEN */
}

static void lcd_hw_reset(void)
{
    LCD_RST_PORT->BSRR = (1UL << (LCD_RST_PIN + 16U));
    delay_ms(20U);
    LCD_RST_PORT->BSRR = (1UL << LCD_RST_PIN);
    delay_ms(120U);
}

static uint8_t lcd_probe_rd_u8(void)
{
    delay_us(2U);
    uint16_t v = lcd_rd_data();
    __asm volatile("dsb" ::: "memory");
    return (uint8_t)(v & 0xFFU);
}

static void lcd_probe_wr_data(uint16_t d)
{
    lcd_wr_data(d);
    __asm volatile("dsb" ::: "memory");
    delay_us(2U);
}

static void lcd_probe_id(void)
{
    /* Enable EXTC command set first for ILI9806G ID read */
    delay_us(20U);
    lcd_wr_cmd(0xFF);
    __asm volatile("dsb" ::: "memory");
    delay_us(2U);
    lcd_probe_wr_data(0xFF);
    lcd_probe_wr_data(0x98);
    lcd_probe_wr_data(0x06);
    delay_us(10U);

    /* Read 0xD3 (ILI9806G returns dummy, 0x00, 0x98, 0x06) */
    lcd_wr_cmd(0xD3);
    __asm volatile("dsb" ::: "memory");
    (void)lcd_probe_rd_u8();
    (void)lcd_probe_rd_u8();
    uint8_t d2 = lcd_probe_rd_u8();
    uint8_t d3 = lcd_probe_rd_u8();
    g_lcd_id = (uint16_t)(((uint16_t)d2 << 8) | d3);

    if (g_lcd_id == 0x0000U || g_lcd_id == 0xFFFFU) {
        /* Fallback: check 0x0000..0x0002 under EXTC (ILI9806G ID1/ID2/ID3) */
        delay_us(5U);
        lcd_wr_cmd(0x00);
        __asm volatile("dsb" ::: "memory");
        uint8_t id1 = lcd_probe_rd_u8();
        lcd_wr_cmd(0x01);
        __asm volatile("dsb" ::: "memory");
        uint8_t id2 = lcd_probe_rd_u8();
        if (id1 != 0xFFU && id1 != 0x00U) {
            g_lcd_id = (uint16_t)(((uint16_t)id1 << 8) | id2);
        }
    }
}

static void lcd_wr_seq(uint16_t cmd, const uint8_t *data, uint8_t len)
{
    delay_us(50U);
    lcd_wr_cmd(cmd);
    __asm volatile("dsb" ::: "memory");
    for (uint8_t i = 0; i < len; ++i) {
        lcd_wr_data(data[i]);
    }
    __asm volatile("dsb" ::: "memory");
}

/* Wildfire/Binghuo 4.5" 854x480 40-pin U1 ILI9806G 官方寄存器序列（字节码表驱动，内容 100% 锁定） */
static void ili9806g_reg_config(void)
{
    static const uint8_t ILI9806G_INIT_SEQ[] = {
        0xFF,  3, 0xFF, 0x98, 0x06,
        0xBA,  1, 0x60,
        0xBC, 21, 0x03, 0x0E, 0x61, 0xFF, 0x05, 0x05, 0x1B, 0x10,
                  0x73, 0x63, 0xFF, 0xFF, 0x05, 0x05, 0x00, 0x00,
                  0xD5, 0xD0, 0x01, 0x00, 0x40,
        0xBD,  8, 0x01, 0x23, 0x45, 0x67, 0x01, 0x23, 0x45, 0x67,
        0xBE,  9, 0x01, 0x2D, 0xCB, 0xA2, 0x62, 0xF2, 0xE2, 0x22, 0x22,
        0xC7,  1, 0x63,
        0xED,  3, 0x7F, 0x0F, 0x00,
        0xC0,  3, 0x03, 0x0B, 0x00,
        0xFC,  1, 0x08,
        0xDF,  6, 0x00, 0x00, 0x00, 0x00, 0x00, 0x20,
        0xF3,  1, 0x74,
        0xB4,  3, 0x00, 0x00, 0x00,
        0xF7,  1, 0x89,
        0xB1,  3, 0x00, 0x12, 0x10,
        0xF2,  4, 0x80, 0x5B, 0x40, 0x28,
        0xC1,  4, 0x17, 0x7D, 0x7A, 0x20,
        0xE0, 16, 0x00, 0x11, 0x1C, 0x0E, 0x0F, 0x0C, 0xC7, 0x06,
                  0x06, 0x0A, 0x10, 0x12, 0x0A, 0x10, 0x02, 0x00,
        0xE1, 16, 0x00, 0x12, 0x18, 0x0C, 0x0F, 0x0A, 0x77, 0x06,
                  0x07, 0x0A, 0x0E, 0x0B, 0x10, 0x1D, 0x17, 0x00,
        0x35,  1, 0x00,
        0x3A,  1, 0x55,
        0x00
    };
    const uint8_t *p = ILI9806G_INIT_SEQ;
    while (*p != 0x00U) {
        uint8_t cmd = *p++;
        uint8_t len = *p++;
        lcd_wr_seq(cmd, p, len);
        p += len;
    }
    lcd_wr_cmd(0x20U); /* Display Inversion OFF */

    delay_us(50U);
    lcd_wr_cmd(0x11U); /* Sleep Out */
    delay_ms(120U);

    lcd_wr_cmd(0x29U); /* Display ON */
    delay_ms(20U);
}

void lcd_set_backlight_pct(uint8_t pct)
{
    if (pct > 100U) pct = 100U;
    g_lcd_bl_pct = pct;
    TIM14->CCR1 = (uint32_t)pct * 10UL;
}

void lcd_backlight(uint8_t on)
{
    lcd_set_backlight_pct(on ? 100U : 0U);
}

void lcd_set_scan_mode(uint8_t mode)
{
    if (mode > 7U) {
        return;
    }
    g_lcd_scan_mode = mode;
    s_win_x0 = 0xFFFFU;
    s_win_x1 = 0xFFFFU;
    lcd_wr_cmd(0x36);
    /* RGB order (bit3 = 0) verified on this 40-pin Binghuo ILI9806G panel */
    lcd_wr_data((uint16_t)((uint16_t)mode << 5));
    lcd_set_window(0U, 0U, LCD_WIDTH, LCD_HEIGHT);
}

void lcd_init(void)
{
    s_win_x0 = 0xFFFFU;
    s_win_x1 = 0xFFFFU;
    lcd_gpio_config();
    lcd_fsmc_config();
    lcd_hw_reset();
    lcd_probe_id();
    ili9806g_reg_config();
    /* Landscape 854x480 right-side-up on desk: scan mode 5 */
    lcd_set_scan_mode(5U);
    lcd_clear(UI_BG);
    lcd_backlight(1U);
}

void lcd_set_window(uint16_t x, uint16_t y, uint16_t w, uint16_t h)
{
    uint16_t x1 = (uint16_t)(x + w - 1U);
    uint16_t y1 = (uint16_t)(y + h - 1U);

    if (x != s_win_x0 || x1 != s_win_x1) {
        s_win_x0 = x;
        s_win_x1 = x1;
        lcd_wr_cmd(0x2A);
        lcd_wr_data(x >> 8);
        lcd_wr_data(x & 0xFFU);
        lcd_wr_data(x1 >> 8);
        lcd_wr_data(x1 & 0xFFU);
    }

    lcd_wr_cmd(0x2B);
    lcd_wr_data(y >> 8);
    lcd_wr_data(y & 0xFFU);
    lcd_wr_data(y1 >> 8);
    lcd_wr_data(y1 & 0xFFU);

    lcd_wr_cmd(0x2C);
}

/* 实心矩形填充：像素数 >= 2048 且 RTOS 已运行时分块走 DMA2_Stream6 异步填充释放 CPU，否则 8x 展开直写 */
void lcd_fill_rect(int32_t x, int32_t y, int32_t w, int32_t h, uint16_t color)
{
    if (w <= 0 || h <= 0) return;
    if (x < 0) { w += x; x = 0; }
    if (y < 0) { h += y; y = 0; }
    if (x >= (int32_t)LCD_WIDTH || y >= (int32_t)LCD_HEIGHT) return;
    if (x + w > (int32_t)LCD_WIDTH)  w = (int32_t)LCD_WIDTH  - x;
    if (y + h > (int32_t)LCD_HEIGHT) h = (int32_t)LCD_HEIGHT - y;
    if (w <= 0 || h <= 0) return;

    lcd_set_window((uint16_t)x, (uint16_t)y, (uint16_t)w, (uint16_t)h);

    uint32_t total = (uint32_t)w * (uint32_t)h;
    if (total >= 2048U && rtos_is_running()) {
        while (total > 0U) {
            uint32_t chunk = (total > 65535U) ? 65535U : total;
            du_lcd_dma_fill_chunk(color, chunk);
            if (!rtos_sem_pend(&g_sem_lcd_dma, 50U)) {
                break;
            }
            total -= chunk;
        }
        if (total == 0U) return;
    }

    __IO uint16_t *ram = FSMC_LCD_DATA_ADDR;
    while (total >= 8U) {
        *ram = color; *ram = color; *ram = color; *ram = color;
        *ram = color; *ram = color; *ram = color; *ram = color;
        total -= 8U;
    }
    while (total--) {
        *ram = color;
    }
}

void lcd_clear(uint16_t color)
{
    lcd_fill_rect(0, 0, (int32_t)LCD_WIDTH, (int32_t)LCD_HEIGHT, color);
}

void lcd_draw_rect(int32_t x, int32_t y, int32_t w, int32_t h, uint16_t color)
{
    if (w <= 0 || h <= 0) return;
    lcd_fill_rect(x, y, w, 1, color);
    lcd_fill_rect(x, y + h - 1, w, 1, color);
    lcd_fill_rect(x, y, 1, h, color);
    lcd_fill_rect(x + w - 1, y, 1, h, color);
}

/* 统一字库 MSB-first 内联位流读取与规范 Huffman 解码（消除 -Oz 每 bit 函数调用开销） */
static inline __attribute__((always_inline)) uint32_t fbr_read1(uint32_t *pos)
{
    uint32_t p = (*pos)++;
    return (FONT_BITSTREAM[p >> 3] >> (7U - (p & 7U))) & 1U;
}

static inline __attribute__((always_inline)) uint32_t fbr_read_bits(uint32_t *pos, uint8_t n)
{
    uint32_t p = *pos;
    uint32_t v = 0U;
    while (n--) {
        v = (v << 1) | ((FONT_BITSTREAM[p >> 3] >> (7U - (p & 7U))) & 1U);
        p++;
    }
    *pos = p;
    return v;
}

static uint8_t fbr_huff(uint32_t *ppos)
{
    uint32_t pos = *ppos;
    uint32_t code = 0U, first = 0U, idx = 0U;
    for (uint8_t l = 0U; l < FONT_HUFF_MAX_LEN; ++l) {
        code = (code << 1) | ((FONT_BITSTREAM[pos >> 3] >> (7U - (pos & 7U))) & 1U);
        pos++;
        uint32_t c = FONT_HUFF_COUNTS[l];
        if (code < (first + c)) {
            *ppos = pos;
            return FONT_HUFF_SYMS[idx + (code - first)];
        }
        idx += c;
        first = (first + c) << 1;
    }
    *ppos = pos;
    return 0U;
}

static void decode_ascii8(uint8_t idx, uint8_t out_rows[16])
{
    uint32_t pos = FONT_ASCII_BLK_BITS[idx >> 3];
    uint8_t target = (uint8_t)(idx & (FONT_BLK_STRIDE - 1U));
    for (uint8_t g = 0U; g <= target; ++g) {
        uint8_t prev = 0U;
        for (uint8_t r = 0U; r < 16U; ++r) {
            if (fbr_read1(&pos)) {
                prev = fbr_huff(&pos);
            }
            if (g == target) out_rows[r] = prev;
        }
    }
}

/* 二分查找 Unicode 码点并无损解压 16x16 汉字点阵 */
static uint8_t decode_zh16(uint16_t code, uint16_t out_rows[16])
{
    int32_t lo = 0;
    int32_t hi = (int32_t)FONT_ZH16_COUNT - 1;
    int32_t hit = -1;
    while (lo <= hi) {
        int32_t mid = (lo + hi) >> 1;
        uint16_t c = FONT_ZH_CODES[mid];
        if (c == code) {
            hit = mid;
            break;
        }
        if (c < code) lo = mid + 1;
        else          hi = mid - 1;
    }
    if (hit < 0) return 0U;

    uint32_t pos = FONT_ZH_BLK_BITS[(uint32_t)hit >> 3];
    uint8_t target = (uint8_t)((uint32_t)hit & (FONT_BLK_STRIDE - 1U));
    for (uint8_t g = 0U; g <= target; ++g) {
        uint8_t ph = 0U, pl = 0U;
        for (uint8_t r = 0U; r < 16U; ++r) {
            if (fbr_read1(&pos) == 0U) {
                ph = fbr_huff(&pos);
                pl = fbr_huff(&pos);
            } else {
                uint32_t sub = fbr_read_bits(&pos, 2U);
                if (sub == 1U) {
                    ph = fbr_huff(&pos);
                } else if (sub == 2U) {
                    uint16_t dw = FONT_ZH_ROW_DICT[fbr_read_bits(&pos, 5U)];
                    ph = (uint8_t)(dw >> 8);
                    pl = (uint8_t)(dw & 0xFFU);
                } else if (sub == 3U) {
                    pl = fbr_huff(&pos);
                }
            }
            if (g == target) out_rows[r] = (uint16_t)(((uint16_t)ph << 8) | pl);
        }
    }
    return 1U;
}

static void draw_glyph_8x16(int32_t x, int32_t y, const uint8_t *rows,
                            uint16_t fg, uint16_t bg, uint8_t scale)
{
    if (scale == 0U) scale = 1U;
    if (x < 0 || y < 0
        || (x + 8 * scale) > (int32_t)LCD_WIDTH
        || (y + 16 * scale) > (int32_t)LCD_HEIGHT) {
        return;
    }
    lcd_set_window((uint16_t)x, (uint16_t)y, (uint16_t)(8U * scale), (uint16_t)(16U * scale));
    __IO uint16_t *ram = FSMC_LCD_DATA_ADDR;
    if (scale == 1U) {
        for (int32_t row = 0; row < 16; ++row) {
            uint8_t bits = rows[row];
            *ram = (bits & 0x80U) ? fg : bg;
            *ram = (bits & 0x40U) ? fg : bg;
            *ram = (bits & 0x20U) ? fg : bg;
            *ram = (bits & 0x10U) ? fg : bg;
            *ram = (bits & 0x08U) ? fg : bg;
            *ram = (bits & 0x04U) ? fg : bg;
            *ram = (bits & 0x02U) ? fg : bg;
            *ram = (bits & 0x01U) ? fg : bg;
        }
        return;
    }
    for (int32_t row = 0; row < 16; ++row) {
        uint8_t bits = rows[row];
        for (uint8_t sy = 0; sy < scale; ++sy) {
            for (int32_t col = 0; col < 8; ++col) {
                uint16_t px = (bits & (0x80U >> col)) ? fg : bg;
                for (uint8_t sx = 0; sx < scale; ++sx) {
                    *ram = px;
                }
            }
        }
    }
}

static void draw_glyph_16x16(int32_t x, int32_t y, const uint16_t *rows,
                             uint16_t fg, uint16_t bg)
{
    if (x < 0 || y < 0
        || (x + 16) > (int32_t)LCD_WIDTH
        || (y + 16) > (int32_t)LCD_HEIGHT) {
        return;
    }
    lcd_set_window((uint16_t)x, (uint16_t)y, 16U, 16U);
    __IO uint16_t *ram = FSMC_LCD_DATA_ADDR;
    for (int32_t row = 0; row < 16; ++row) {
        uint16_t w = rows[row];
        uint8_t b0 = (uint8_t)(w >> 8);
        uint8_t b1 = (uint8_t)(w & 0xFFU);
        *ram = (b0 & 0x80U) ? fg : bg; *ram = (b0 & 0x40U) ? fg : bg;
        *ram = (b0 & 0x20U) ? fg : bg; *ram = (b0 & 0x10U) ? fg : bg;
        *ram = (b0 & 0x08U) ? fg : bg; *ram = (b0 & 0x04U) ? fg : bg;
        *ram = (b0 & 0x02U) ? fg : bg; *ram = (b0 & 0x01U) ? fg : bg;
        *ram = (b1 & 0x80U) ? fg : bg; *ram = (b1 & 0x40U) ? fg : bg;
        *ram = (b1 & 0x20U) ? fg : bg; *ram = (b1 & 0x10U) ? fg : bg;
        *ram = (b1 & 0x08U) ? fg : bg; *ram = (b1 & 0x04U) ? fg : bg;
        *ram = (b1 & 0x02U) ? fg : bg; *ram = (b1 & 0x01U) ? fg : bg;
    }
}

int32_t lcd_text_width(const char *utf8, uint8_t scale)
{
    if (!utf8) return 0;
    if (scale == 0U) scale = 1U;
    int32_t w = 0;
    const uint8_t *p = (const uint8_t *)utf8;
    while (*p) {
        if (*p < 0x80U) {
            w += 8 * scale;
            p++;
        } else if ((*p & 0xF0U) == 0xE0U && p[1] && p[2]) {
            w += 16 * scale;
            p += 3;
        } else if ((*p & 0xE0U) == 0xC0U && p[1]) {
            w += 8 * scale;
            p += 2;
        } else {
            p++;
        }
    }
    return w;
}

void lcd_draw_text(int32_t x, int32_t y, const char *utf8,
                   uint16_t fg, uint16_t bg, uint8_t scale)
{
    if (!utf8) return;
    if (scale == 0U) scale = 1U;
    int32_t cx = x;
    const uint8_t *p = (const uint8_t *)utf8;
    while (*p) {
        if (*p < 0x80U) {
            uint8_t c = *p++;
            if (c < 0x20U || c > 0x7EU) c = ' ';
            uint8_t ascii_rows[16];
            decode_ascii8((uint8_t)(c - 0x20U), ascii_rows);
            draw_glyph_8x16(cx, y, ascii_rows, fg, bg, scale);
            cx += 8 * scale;
        } else if ((*p & 0xF0U) == 0xE0U && p[1] && p[2]) {
            uint16_t cp = (uint16_t)(((uint16_t)(p[0] & 0x0FU) << 12)
                                   | ((uint16_t)(p[1] & 0x3FU) << 6)
                                   |  (uint16_t)(p[2] & 0x3FU));
            p += 3;
            uint16_t zh_rows[16];
            if (decode_zh16(cp, zh_rows)) {
                draw_glyph_16x16(cx, y, zh_rows, fg, bg);
            } else {
                lcd_draw_rect(cx + 1, y + 1, 14, 14, fg);
            }
            cx += 16;
        } else if ((*p & 0xE0U) == 0xC0U && p[1]) {
            uint16_t cp = (uint16_t)(((uint16_t)(p[0] & 0x1FU) << 6) | (uint16_t)(p[1] & 0x3FU));
            p += 2;
            if (cp == 0x00B0U) {
                lcd_fill_rect(cx, y, 8 * scale, 16 * scale, bg);
                lcd_draw_rect(cx + 2 * scale, y + 2 * scale, 4 * scale, 4 * scale, fg);
            }
            cx += 8 * scale;
        } else {
            p++;
        }
    }
}

void lcd_draw_text_centered(int32_t x, int32_t y, int32_t w, int32_t h,
                            const char *utf8, uint16_t fg, uint16_t bg, uint8_t scale)
{
    int32_t tw = lcd_text_width(utf8, scale);
    int32_t th = 16 * (scale ? scale : 1);
    int32_t tx = x + (w - tw) / 2;
    int32_t ty = y + (h - th) / 2;
    lcd_draw_text(tx, ty, utf8, fg, bg, scale);
}

/* 紧凑查表版七段数码管字符绘制（0..9/A..F 查 SEG_HEX，扩展字母查 SEG_EXTRA） */
void lcd_draw_7seg_char(int32_t x, int32_t y, int32_t w, int32_t h,
                        char ch, uint16_t on_color, uint16_t off_color, uint16_t bg_color)
{
    /* Segment bits: bit0=A(top), 1=B(TR), 2=C(BR), 3=D(bot), 4=E(BL), 5=F(TL), 6=G(mid) */
    static const uint8_t SEG_HEX[16] = {
        0x3FU, 0x06U, 0x5BU, 0x4FU, 0x66U, 0x6DU, 0x7DU, 0x07U,
        0x7FU, 0x6FU, 0x77U, 0x7CU, 0x39U, 0x5EU, 0x79U, 0x71U
    };
    static const struct { char ch; uint8_t mask; } SEG_EXTRA[] = {
        {'L', 0x38U}, {'P', 0x73U}, {'O', 0x3FU}, {'S', 0x6DU}, {'N', 0x37U},
        {'R', 0x50U}, {'T', 0x78U}, {'K', 0x76U}, {'U', 0x3EU},
        {'H', 0x76U}, {'*', 0x76U}, {'#', 0x76U}, {'-', 0x40U}
    };
    uint8_t mask = 0U;
    if (ch >= 'a' && ch <= 'z') ch = (char)(ch - ('a' - 'A'));
    if (ch >= '0' && ch <= '9') {
        mask = SEG_HEX[ch - '0'];
    } else if (ch >= 'A' && ch <= 'F') {
        mask = SEG_HEX[10 + (ch - 'A')];
    } else {
        for (uint32_t i = 0U; i < sizeof(SEG_EXTRA) / sizeof(SEG_EXTRA[0]); ++i) {
            if (SEG_EXTRA[i].ch == ch) {
                mask = SEG_EXTRA[i].mask;
                break;
            }
        }
    }

    lcd_fill_rect(x, y, w, h, bg_color);
    int32_t t = (w / 6);
    if (t < 4) t = 4;
    int32_t pad = 3;
    int32_t mid = y + h / 2 - t / 2;
    int32_t hw = w - 2 * pad - 2 * t;
    int32_t vh = (h / 2) - pad - t - 2;

    lcd_fill_rect(x + pad + t,         y + pad,           hw, t, (mask & 0x01U) ? on_color : off_color); /* A */
    lcd_fill_rect(x + w - pad - t,     y + pad + t + 1,   t, vh, (mask & 0x02U) ? on_color : off_color); /* B */
    lcd_fill_rect(x + w - pad - t,     mid + t + 1,       t, vh, (mask & 0x04U) ? on_color : off_color); /* C */
    lcd_fill_rect(x + pad + t,         y + h - pad - t,   hw, t, (mask & 0x08U) ? on_color : off_color); /* D */
    lcd_fill_rect(x + pad,             mid + t + 1,       t, vh, (mask & 0x10U) ? on_color : off_color); /* E */
    lcd_fill_rect(x + pad,             y + pad + t + 1,   t, vh, (mask & 0x20U) ? on_color : off_color); /* F */
    lcd_fill_rect(x + pad + t,         mid,               hw, t, (mask & 0x40U) ? on_color : off_color); /* G */
}
