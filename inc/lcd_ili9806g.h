/**
 * @file    lcd_ili9806g.h
 * @brief   野火/冰火 4.5 寸 854x480 ILI9806G FSMC 彩屏驱动与低像素极简绘图接口
 * @details 硬件铁律：scan_mode=5 横屏 RGB，左侧 x=0..213 恒黑，全部 UI 位于右侧 640x480；
 *          矩形填充 >= 2048 px 时在 RTOS 下自动走 DMA2_Stream6 异步传输。
 */
#ifndef LCD_ILI9806G_H
#define LCD_ILI9806G_H

#include <stdint.h>

/* 横屏物理分辨率 854x480 */
#define LCD_WIDTH   854U
#define LCD_HEIGHT  480U

/* 8-bit R/G/B 打包为 16-bit RGB565 宏 */
#define RGB565(r, g, b) ((uint16_t)((((r) & 0xF8U) << 8) | (((g) & 0xFCU) << 3) | (((b) & 0xF8U) >> 3)))

/* 基础标准色 */
#define COLOR_BLACK       0x0000U
#define COLOR_WHITE       0xFFFFU
#define COLOR_RED         0xF800U
#define COLOR_GREEN       0x07E0U
#define COLOR_BLUE        0x001FU
#define COLOR_YELLOW      0xFFE0U
#define COLOR_CYAN        0x07FFU
#define COLOR_MAGENTA     0xF81FU
#define COLOR_ORANGE      0xFD20U
#define COLOR_GRAY        0x8410U

/* 高对比度深色低像素 UI 主题调色板 */
#define UI_BG             COLOR_BLACK            /* 纯黑背景（降低 IPS 漏光灰雾感） */
#define UI_TOPBAR         RGB565(8,   12,  20)   /* 顶部状态栏底色 */
#define UI_CARD           RGB565(10,  15,  24)   /* 卡片底色 */
#define UI_CARD_ACTIVE    RGB565(20,  32,  52)   /* 按钮/高亮底色（降亮度抑横向串扰） */
#define UI_BORDER         RGB565(72,  104, 152)  /* 卡片/按钮边框色 */
#define UI_TEXT           COLOR_WHITE            /* 主文本纯白色 */
#define UI_MUTED          RGB565(172, 190, 216)  /* 辅助弱化文本色 */
#define UI_FILL_BLUE      RGB565(16,  62,  118)  /* 深饱和蓝底（大色块防横向串扰） */
#define UI_FILL_GREEN     RGB565(14,  96,  48)   /* 深饱和绿底 */
#define UI_FILL_AMBER     RGB565(128, 76,  12)   /* 深饱和琥珀底 */
#define UI_FILL_RED       RGB565(138, 26,  26)   /* 深饱和红底 */
#define UI_FILL_TEAL      RGB565(12,  88,  86)   /* 深饱和青绿底 */
#define UI_ACCENT_BLUE    RGB565(56,  189, 248)  /* 天蓝强调色 */
#define UI_ACCENT_GREEN   RGB565(34,  197, 94)   /* 翠绿强调色 */
#define UI_ACCENT_AMBER   RGB565(251, 191, 36)   /* 琥珀强调色 */
#define UI_ACCENT_RED     RGB565(248, 113, 113)  /* 珊瑚红强调色 */
#define UI_ACCENT_PURPLE  RGB565(168, 85,  247)  /* 紫罗兰强调色 */
#define UI_ACCENT_TEAL    RGB565(20,  184, 166)  /* 青绿强调色 */
#define UI_ACCENT_PINK    RGB565(244, 114, 182)  /* 粉色强调色 */

/* 屏 ID 探测结果与运行态背光/扫描模式观测变量 */
extern volatile uint16_t g_lcd_id;        /* 探测到的驱动芯片 ID (实板为 0x9806) */
extern uint8_t g_lcd_scan_mode;           /* 当前 MADCTL 扫描方向（锁定 5） */
extern volatile uint8_t g_lcd_bl_pct;     /* 当前背光 PWM 占空比 (0..100%) */

/* 初始化、背光 PWM 与窗口控制 */
void lcd_init(void);                                     /* FSMC+TIM14+ILI9806G 全套初始化 */
void lcd_backlight(uint8_t on);                          /* 背光开关 (on=1 -> 100%, 0 -> 0%) */
void lcd_set_backlight_pct(uint8_t pct);                 /* 设置背光 PWM 占空比 (0..100%) */
void lcd_set_scan_mode(uint8_t mode);                    /* 配置 MADCTL 扫描方向 (0..7) */
void lcd_set_window(uint16_t x, uint16_t y, uint16_t w, uint16_t h); /* 设置 GRAM 写入矩形窗口 */

/* 低像素极简基础图元 */
void lcd_clear(uint16_t color);                                               /* 全屏清色 */
void lcd_fill_rect(int32_t x, int32_t y, int32_t w, int32_t h, uint16_t color); /* 实心矩形（>=2048px 走 DMA2） */
void lcd_draw_rect(int32_t x, int32_t y, int32_t w, int32_t h, uint16_t color); /* 1px 空心矩形边框 */

/* UTF-8 中英文点阵文字渲染（ASCII 支持 scale 1..2，汉字固定 16x16 scale=1） */
int32_t lcd_text_width(const char *utf8, uint8_t scale);
void lcd_draw_text(int32_t x, int32_t y, const char *utf8, uint16_t fg, uint16_t bg, uint8_t scale);
void lcd_draw_text_centered(int32_t x, int32_t y, int32_t w, int32_t h, const char *utf8, uint16_t fg, uint16_t bg, uint8_t scale);

/* 实验 3.9：矩形拼接七段数码管字符绘制 */
void lcd_draw_7seg_char(int32_t x, int32_t y, int32_t w, int32_t h, char ch, uint16_t on_color, uint16_t off_color, uint16_t bg_color);

#endif /* LCD_ILI9806G_H */
