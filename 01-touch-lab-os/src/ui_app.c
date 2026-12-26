/**
 * @file    ui_app.c
 * @brief   野火霸天虎 854x480 彩屏右 3/4 (640x480) 低像素极简触控中台实现
 * @details 严格遵守：
 *          1. 左侧 1/4 [0..213] 保持纯黑不显示且屏蔽触摸，全部 UI 位于 UI_X0=214..853；
 *          2. 全部按钮/卡片/进度条/色块采用直边低像素矩形（命中 DMA2_Stream6 异步填充，
 *             移除圆角/圆/斜线/粗线与三角查找表，大幅压缩 Flash 并提升全刷速度）；
 *          3. 仅通过 data_unit 受保护内存接口读写状态，绝不直接触碰外设或触摸 I2C；
 *          4. 保留全部 10 个功能页面、全部触摸热区与 g_unpriv_tamper_req = 1..5 HIL 注入点。
 */
#include "ui_app.h"
#include "app_conf.h"
#include "lcd_ili9806g.h"
#include "touch_gt9xx.h"
#include "periph_labs.h"
#include "data_unit.h"
#include "safety_sec.h"
#include "drv_buzzer.h"
#include "rtos.h"
#include "stm32f407xx_min.h"
#include "mini_fmt.h"
#include <string.h>

extern RtosTCB * volatile g_rtos_curr;

#define snprintf mini_snprintf

/* 硬件在环非特权越权测试标志（由 periph_labs.c 置位，ui_app_step 触发） */
extern volatile uint8_t  g_unpriv_tamper_req;
extern volatile uint32_t g_touch_i2c_polls;

#define UI_X0  214                          /* 右侧 UI 视口起始 X 坐标（左侧 0..213 恒黑屏蔽） */
#define UI_W   ((int32_t)LCD_WIDTH - UI_X0) /* 右侧 UI 视口宽度：640 px */
#define UI_H   ((int32_t)LCD_HEIGHT)        /* 右侧 UI 视口高度：480 px */

volatile UiPage   g_ui_page     = PAGE_HOME;
volatile uint32_t g_ui_frames   = 0U;
volatile uint8_t  g_demo_active = 0U;
__attribute__((used)) volatile uint32_t g_perf_full_redraw_cy = 0U; /* DWT 实测全屏重绘周期数 */

/* 局部刷新与脏状态跟踪变量 */
static uint8_t  s_need_full_redraw = 1U;
static uint8_t  s_force_page_dyn   = 0U;
static uint32_t s_last_refresh_ms  = 0U;
static uint32_t s_last_topbar_ms   = 0U;
static uint8_t  s_last_topbar_cpu  = 0xFFU;
static uint8_t  s_last_topbar_tp   = 0xFFU;
static uint32_t s_last_rtos_sec    = 0xFFFFFFFFUL;
static uint32_t s_last_rtos_ctx    = 0xFFFFFFFFUL;

/* 触摸影子区：必须驻留主 SRAM（非 CCMRAM），以满足 SVC #4 rtos_svc_user_write_ok() 指针校验 */
static TouchState s_ts;
static uint8_t    s_prev_down     = 0U;
static uint32_t   s_last_click_ms = 0U;

/* 安全页提示文案与五指画板上一帧坐标（非 DMA 数据，迁入 CCMRAM） */
APP_CCM_BSS static char s_sec_toast[64];
APP_CCM_BSS static int16_t s_paint_px[TOUCH_MAX_POINTS];
APP_CCM_BSS static int16_t s_paint_py[TOUCH_MAX_POINTS];
static uint8_t s_paint_color_idx = 5U;
static uint8_t s_paint_radius    = 4U;
static uint8_t s_paint_bars_mode = 0U;

static const uint16_t FINGER_COLORS[5] = {
    UI_ACCENT_RED, UI_ACCENT_GREEN, UI_ACCENT_BLUE, UI_ACCENT_AMBER, UI_ACCENT_PURPLE
};

/* 将视口相对坐标 (0..639) 映射为物理 LCD 绝对 X 坐标 (214..853) */
static inline int32_t vx(int32_t x) { return UI_X0 + x; }

/* 判定物理触摸点 (px, py) 是否命中视口相对矩形区域 */
static inline uint8_t hit_vrect(int32_t px, int32_t py, int32_t x, int32_t y, int32_t w, int32_t h)
{
    int32_t sx = UI_X0 + x;
    return (px >= sx && px < (sx + w) && py >= y && py < (y + h)) ? 1U : 0U;
}

/* 绘制低像素直边扁平按钮（实心矩形 + 1px 边框 + 居中文字） */
static void draw_button(int32_t x, int32_t y, int32_t w, int32_t h,
                        const char *label, uint16_t fill, uint16_t border, uint16_t fg, uint8_t scale)
{
    int32_t sx = vx(x);
    lcd_fill_rect(sx, y, w, h, fill);
    lcd_draw_rect(sx, y, w, h, border);
    lcd_draw_text_centered(sx, y, w, h, label, fg, fill, scale, 1);
}

/* 绘制低像素直边卡片容器（大面积填充可直接走 DMA2_Stream6 加速） */
static void draw_card(int32_t x, int32_t y, int32_t w, int32_t h, const char *title, uint16_t accent)
{
    int32_t sx = vx(x);
    lcd_fill_rect(sx, y, w, h, UI_CARD);
    lcd_draw_rect(sx, y, w, h, UI_BORDER);
    lcd_fill_rect(sx + 8, y + 8, 4, 18, accent);
    lcd_draw_text(sx + 18, y + 10, title, UI_TEXT, UI_CARD, 1, 1);
}

static void switch_page(UiPage p)
{
    g_ui_page = p;
    s_need_full_redraw = 1U;
    s_force_page_dyn   = 1U;
    s_last_topbar_cpu  = 0xFFU;
    s_last_topbar_tp   = 0xFFU;
    s_last_rtos_sec    = 0xFFFFFFFFUL;
    s_last_rtos_ctx    = 0xFFFFFFFFUL;
    for (uint8_t i = 0; i < TOUCH_MAX_POINTS; ++i) {
        s_paint_px[i] = -1;
        s_paint_py[i] = -1;
    }
    s_paint_bars_mode = 0U;
}

/* ==================== 顶部状态栏 (y = 0..46) ==================== */
static const char *page_title(UiPage p)
{
    switch (p) {
        case PAGE_HOME:        return "F407 安全综合实验台";
        case PAGE_LED_BEEP:    return "3.1彩灯/3.2蜂鸣/3.8秒表";
        case PAGE_MOTOR_SERVO: return "3.3电机/3.4舵机/3.5步进";
        case PAGE_UART_IO:     return "3.6串口/3.7继电器/红外/光电";
        case PAGE_KEY_7SEG:    return "3.9 按键与8位数码管";
        case PAGE_ADC_TEMP:    return "3.10 ADC / 3.14 温度";
        case PAGE_PAINT_5PT:   return "3.12 彩条 / 3.13 画板";
        case PAGE_RTOS_SEM:    return "3.16~3.22 RTOS与信号量";
        case PAGE_ALL_IN_ONE:  return "3.23 综合测试总览";
        case PAGE_SAFETY_SEC:  return "安全监控与故障注入";
        default:               return "F407 LAB OS";
    }
}

static void draw_topbar_static(void)
{
    lcd_fill_rect(vx(0), 0, UI_W, 44, UI_TOPBAR);
    lcd_fill_rect(vx(0), 44, UI_W, 2, UI_ACCENT_BLUE);

    int32_t title_x = 12;
    if (g_ui_page != PAGE_HOME) {
        draw_button(8, 6, 78, 32, "< 首页", UI_CARD_ACTIVE, UI_ACCENT_BLUE, UI_TEXT, 1);
        title_x = 96;
    }
    lcd_draw_text(vx(title_x), 14, page_title(g_ui_page), UI_TEXT, UI_TOPBAR, 1, 1);
}

static void draw_topbar_dynamic(void)
{
    LabSnapshot ls;
    du_get_lab_snapshot(&ls);
    char buf[36];
    int16_t t10  = ls.temp_x10_c;
    int16_t tabs = (t10 >= 0) ? t10 : (int16_t)(-t10);
    snprintf(buf, sizeof(buf), "%2d.%dC CPU:%2u%% TP:%u",
             t10 / 10, tabs % 10, (unsigned)g_rtos_cpu_usage_pct, (unsigned)s_ts.count);
    lcd_draw_text(vx(UI_W - 166), 14, buf, UI_ACCENT_TEAL, UI_TOPBAR, 1, 1);
}

/* ==================== PAGE 0: HOME LAUNCHER (3x3 网格) ==================== */
typedef struct {
    const char *title;
    const char *sub;
    const char *labs;
    uint16_t    accent;
    UiPage      target;
} HomeTile;

static const HomeTile HOME_TILES[9] = {
    { "彩灯与蜂鸣",   "RGB/蜂鸣/秒表",   "3.1/3.2/3.8",  UI_ACCENT_RED,    PAGE_LED_BEEP    },
    { "电机与舵机",   "PWM/舵机/步进",   "3.3/3.4/3.5",  UI_ACCENT_AMBER,  PAGE_MOTOR_SERVO },
    { "串口与IO",     "UART/继电/红外",  "3.6/3.7/3.11", UI_ACCENT_BLUE,   PAGE_UART_IO     },
    { "按键数码管",   "按键/4x4键盘",    "3.9",          UI_ACCENT_GREEN,  PAGE_KEY_7SEG    },
    { "ADC与温度",    "双通道示波",      "3.10/3.14",    UI_ACCENT_TEAL,   PAGE_ADC_TEMP    },
    { "触控画板",     "彩条/5指画板",    "3.12/3.13",    UI_ACCENT_PINK,   PAGE_PAINT_5PT   },
    { "RTOS信号量",   "任务/调度/SEM",   "3.16~3.22",    UI_ACCENT_PURPLE, PAGE_RTOS_SEM    },
    { "综合总览",     "全外设自检",      "3.23",         UI_ACCENT_BLUE,   PAGE_ALL_IN_ONE  },
    { "安全监控",     "TMR/MPU/看门狗",  "安全核心",     UI_ACCENT_RED,    PAGE_SAFETY_SEC  },
};

static void home_tile_rect(int idx, int32_t *x, int32_t *y, int32_t *w, int32_t *h)
{
    int col = idx % 3;
    int row = idx / 3;
    *w = 200;
    *h = 124;
    *x = 10 + col * 210;
    *y = 54 + row * 134;
}

static void draw_home_full(void)
{
    lcd_fill_rect(vx(0), 46, UI_W, UI_H - 46, UI_BG);
    for (int i = 0; i < 9; ++i) {
        int32_t x, y, w, h;
        home_tile_rect(i, &x, &y, &w, &h);
        int32_t sx = vx(x);
        lcd_fill_rect(sx, y, w, h, UI_CARD);
        lcd_draw_rect(sx, y, w, h, UI_BORDER);
        lcd_fill_rect(sx + 2, y + 2, w - 4, 4, HOME_TILES[i].accent);

        lcd_draw_text(sx + 12, y + 18, HOME_TILES[i].labs,  HOME_TILES[i].accent, UI_CARD, 1, 1);
        lcd_draw_text(sx + 12, y + 48, HOME_TILES[i].title, UI_TEXT,              UI_CARD, 1, 1);
        lcd_draw_text(sx + 12, y + 80, HOME_TILES[i].sub,   UI_MUTED,             UI_CARD, 1, 1);
    }

    SafetySnapshot ss;
    du_get_safety_snapshot(&ss);
    char foot[96];
    snprintf(foot, sizeof(foot), "%s | %s | LCD:%04X | TP:%s | K1+K2急停",
             ss.is_warm_boot ? "热启" : "冷启",
             (APP_BUILD_DEBUG == 1) ? "Dbg-O0" : "Min-Os",
             (unsigned)g_lcd_id,
             g_touch_info.detected ? g_touch_info.product_id : "NONE");
    lcd_draw_text_centered(vx(0), 455, UI_W, 22, foot, UI_MUTED, UI_BG, 1, 1);
}

static void touch_home(int32_t px, int32_t py)
{
    for (int i = 0; i < 9; ++i) {
        int32_t x, y, w, h;
        home_tile_rect(i, &x, &y, &w, &h);
        if (hit_vrect(px, py, x, y, w, h)) {
            switch_page(HOME_TILES[i].target);
            return;
        }
    }
}

/* ==================== PAGE 1: LED / BEEP / SYSTICK ==================== */
static void draw_led_beep_full(void)
{
    lcd_fill_rect(vx(0), 46, UI_W, UI_H - 46, UI_BG);
    draw_card(10,  54, 322, 416, "3.1 RGB 彩灯 (PF6/7/8)", UI_ACCENT_RED);
#if (APP_MUTE_BUZZER_HW == 1)
    draw_card(342, 54, 288, 198, "3.2 蜂鸣器 PG7 (静音)", UI_ACCENT_AMBER);
#else
    draw_card(342, 54, 288, 198, "3.2 蜂鸣器 PG7",        UI_ACCENT_AMBER);
#endif
    draw_card(342, 262, 288, 208, "3.8 SysTick 秒表",     UI_ACCENT_BLUE);
}

static void draw_led_beep_dyn(void)
{
    LabSnapshot ls;
    du_get_lab_snapshot(&ls);

    static const char *mnames[4] = { "跑马", "七彩", "手动", "信号" };
    for (int i = 0; i < 4; ++i) {
        uint8_t act = ((int)ls.led_mode == i);
        draw_button(20 + i * 76, 94, 72, 40, mnames[i],
                    act ? UI_ACCENT_BLUE : UI_CARD_ACTIVE,
                    act ? COLOR_WHITE : UI_BORDER,
                    act ? COLOR_BLACK : UI_TEXT, 1);
    }

    draw_button(20,  152, 96, 86, ls.led_r ? "R:开" : "R:关",
                ls.led_r ? RGB565(185, 28, 28) : UI_BG, UI_ACCENT_RED, COLOR_WHITE, 1);
    draw_button(122, 152, 96, 86, ls.led_g ? "G:开" : "G:关",
                ls.led_g ? RGB565(21, 128, 61) : UI_BG, UI_ACCENT_GREEN, COLOR_WHITE, 1);
    draw_button(224, 152, 96, 86, ls.led_b ? "B:开" : "B:关",
                ls.led_b ? RGB565(29, 78, 216) : UI_BG, UI_ACCENT_BLUE, COLOR_WHITE, 1);

    char buf[48];
    snprintf(buf, sizeof(buf), "周期:%4ums 计数:%lu   ",
             (unsigned)ls.led_period_ms, (unsigned long)ls.led_toggle_cnt);
    lcd_draw_text(vx(20), 258, buf, UI_TEXT, UI_CARD, 1, 1);

    draw_button(20,  292, 96, 52, "-加快", UI_CARD_ACTIVE, UI_ACCENT_TEAL, UI_TEXT, 1);
    draw_button(122, 292, 96, 52, "+减慢", UI_CARD_ACTIVE, UI_ACCENT_TEAL, UI_TEXT, 1);
    draw_button(224, 292, 96, 52, "全关",  UI_CARD_ACTIVE, UI_ACCENT_RED, UI_TEXT, 1);

    lcd_draw_text(vx(20), 374, "TMR数据单元同步", UI_MUTED, UI_CARD, 1, 1);

    /* BEEP 2x2 */
    draw_button(354, 94,  128, 50, "静音",
                ls.beep_mode == BEEP_MODE_OFF ? UI_ACCENT_GREEN : UI_CARD_ACTIVE, UI_BORDER,
                ls.beep_mode == BEEP_MODE_OFF ? COLOR_BLACK : UI_TEXT, 1);
    draw_button(490, 94,  128, 50, "长鸣",
                ls.beep_mode == BEEP_MODE_ON ? UI_ACCENT_RED : UI_CARD_ACTIVE, UI_BORDER,
                COLOR_WHITE, 1);
    draw_button(354, 154, 128, 50, "报警",
                ls.beep_mode == BEEP_MODE_ALARM ? UI_ACCENT_AMBER : UI_CARD_ACTIVE, UI_BORDER,
                ls.beep_mode == BEEP_MODE_ALARM ? COLOR_BLACK : UI_TEXT, 1);
    draw_button(490, 154, 128, 50, "短响", UI_CARD_ACTIVE, UI_ACCENT_AMBER, UI_ACCENT_AMBER, 1);

    snprintf(buf, sizeof(buf), "触发:%lu 状态:%s   ",
             (unsigned long)ls.beep_cnt,
             ls.beep_mode == BEEP_MODE_OFF ? "OFF" : (ls.beep_mode == BEEP_MODE_ON ? "ON " : "ALM"));
    lcd_draw_text(vx(354), 218, buf, UI_TEXT, UI_CARD, 1, 1);

    /* SysTick Stopwatch */
    uint32_t sw   = periph_stopwatch_ms();
    uint32_t mins = (sw / 60000UL) % 100UL;
    uint32_t secs = (sw / 1000UL) % 60UL;
    uint32_t ms   = sw % 1000UL;
    snprintf(buf, sizeof(buf), "%02lu:%02lu.%03lu", (unsigned long)mins, (unsigned long)secs, (unsigned long)ms);
    lcd_draw_text_centered(vx(354), 306, 264, 56, buf, UI_ACCENT_BLUE, UI_CARD, 2, 1);

    draw_button(354, 386, 128, 56, ls.sw_running ? "暂停" : "启动",
                ls.sw_running ? UI_ACCENT_AMBER : UI_ACCENT_GREEN, UI_BORDER, COLOR_BLACK, 1);
    draw_button(490, 386, 128, 56, "清零", UI_CARD_ACTIVE, UI_ACCENT_RED, UI_TEXT, 1);
}

static void touch_led_beep(int32_t px, int32_t py)
{
    LabSnapshot ls;
    du_get_lab_snapshot(&ls);

    for (int i = 0; i < 4; ++i) {
        if (hit_vrect(px, py, 20 + i * 76, 94, 72, 40)) {
            du_write_led_mode((LedMode)i);
            draw_led_beep_dyn();
            return;
        }
    }
    if (hit_vrect(px, py, 20, 152, 96, 86)) {
        du_write_led_mode(LED_MODE_MANUAL);
        du_write_led_rgb(!ls.led_r, ls.led_g, ls.led_b);
    } else if (hit_vrect(px, py, 122, 152, 96, 86)) {
        du_write_led_mode(LED_MODE_MANUAL);
        du_write_led_rgb(ls.led_r, !ls.led_g, ls.led_b);
    } else if (hit_vrect(px, py, 224, 152, 96, 86)) {
        du_write_led_mode(LED_MODE_MANUAL);
        du_write_led_rgb(ls.led_r, ls.led_g, !ls.led_b);
    } else if (hit_vrect(px, py, 20, 292, 96, 52)) {
        if (ls.led_period_ms > 100U) du_write_led_period_ms((uint16_t)(ls.led_period_ms - 100U));
    } else if (hit_vrect(px, py, 122, 292, 96, 52)) {
        if (ls.led_period_ms < 1500U) du_write_led_period_ms((uint16_t)(ls.led_period_ms + 100U));
    } else if (hit_vrect(px, py, 224, 292, 96, 52)) {
        du_write_led_mode(LED_MODE_MANUAL);
        du_write_led_rgb(0U, 0U, 0U);
    } else if (hit_vrect(px, py, 354, 94, 128, 50)) {
        du_write_beep_mode(BEEP_MODE_OFF);
        du_req_beep_stop();
    } else if (hit_vrect(px, py, 490, 94, 128, 50)) {
        du_write_beep_mode(BEEP_MODE_ON);
    } else if (hit_vrect(px, py, 354, 154, 128, 50)) {
        du_write_beep_mode(BEEP_MODE_ALARM);
    } else if (hit_vrect(px, py, 490, 154, 128, 50)) {
        du_write_beep_mode(BEEP_MODE_OFF);
        du_req_beep_sound(BEEP_SND_DI);
    } else if (hit_vrect(px, py, 354, 386, 128, 56)) {
        du_write_sw_running(!ls.sw_running, millis());
    } else if (hit_vrect(px, py, 490, 386, 128, 56)) {
        du_reset_stopwatch(millis());
    }
    draw_led_beep_dyn();
}

/* ==================== PAGE 2: DC MOTOR / SERVO / STEPPER ==================== */
static void draw_motor_servo_full(void)
{
    lcd_fill_rect(vx(0), 46, UI_W, UI_H - 46, UI_BG);
    draw_card(10,  54, 620, 136, "3.3 电机 PWM (PA6/PA7)", UI_ACCENT_AMBER);
    draw_card(10, 198, 620, 134, "3.4 舵机 50Hz (PB6)",    UI_ACCENT_BLUE);
    draw_card(10, 340, 620, 130, "3.5 步进电机 (PC6~PC9)", UI_ACCENT_PURPLE);
}

static void draw_motor_servo_dyn(void)
{
    LabSnapshot ls;
    du_get_lab_snapshot(&ls);
    char buf[80];

    /* --- 3.3 DC Motor (flat pixel status block, zero trig/circle overhead) --- */
    uint16_t m_acc = ls.dc_run ? UI_ACCENT_AMBER : UI_BORDER;
    lcd_fill_rect(vx(20), 88, 96, 92, UI_BG);
    lcd_draw_rect(vx(20), 88, 96, 92, m_acc);
    lcd_fill_rect(vx(22), 90, 92, 6, m_acc);
    lcd_draw_text_centered(vx(20), 98, 96, 28, ls.dc_run ? "运行" : "停止",
                           ls.dc_run ? UI_ACCENT_GREEN : UI_MUTED, UI_BG, 1, 1);
    snprintf(buf, sizeof(buf), "%3u%%", (unsigned)ls.dc_duty);
    lcd_draw_text_centered(vx(20), 126, 96, 36, buf, UI_ACCENT_AMBER, UI_BG, 2, 1);
    lcd_draw_text_centered(vx(20), 158, 96, 20, ls.dc_dir ? "反转" : "正转", UI_MUTED, UI_BG, 1, 1);

    snprintf(buf, sizeof(buf), "占空比:%3u%%  20kHz  方向:%s ",
             (unsigned)ls.dc_duty, ls.dc_dir ? "反转" : "正转");
    lcd_draw_text(vx(128), 88, buf, UI_TEXT, UI_CARD, 1, 1);

    lcd_fill_rect(vx(128), 110, 490, 26, UI_BG);
    int32_t fill_w = ((int32_t)ls.dc_duty * 486) / 100;
    if (fill_w > 0) {
        lcd_fill_rect(vx(130), 112, fill_w, 22, ls.dc_run ? UI_ACCENT_AMBER : UI_BORDER);
    }
    lcd_draw_rect(vx(128), 110, 490, 26, UI_BORDER);

    draw_button(128, 144, 116, 36, ls.dc_run ? "停止" : "启动",
                ls.dc_run ? UI_ACCENT_RED : UI_ACCENT_GREEN, UI_BORDER, COLOR_BLACK, 1);
    draw_button(252, 144, 116, 36, "换向", UI_CARD_ACTIVE, UI_ACCENT_AMBER, UI_TEXT, 1);
    draw_button(376, 144, 116, 36, "-10%", UI_CARD_ACTIVE, UI_BORDER, UI_TEXT, 1);
    draw_button(500, 144, 118, 36, "+10%", UI_CARD_ACTIVE, UI_BORDER, UI_TEXT, 1);

    /* --- 3.4 Servo (flat pixel angle readout + bar) --- */
    lcd_fill_rect(vx(20), 232, 146, 90, UI_BG);
    lcd_draw_rect(vx(20), 232, 146, 90, UI_ACCENT_BLUE);
    snprintf(buf, sizeof(buf), "%3u", (unsigned)ls.servo_angle);
    lcd_draw_text_centered(vx(20), 240, 146, 40, buf, UI_ACCENT_BLUE, UI_BG, 2, 1);
    lcd_fill_rect(vx(28), 288, 130, 18, UI_CARD);
    int32_t sbar_w = ((int32_t)ls.servo_angle * 126) / 180;
    if (sbar_w > 0) {
        lcd_fill_rect(vx(30), 290, sbar_w, 14, UI_ACCENT_BLUE);
    }
    lcd_draw_rect(vx(28), 288, 130, 18, UI_BORDER);

    snprintf(buf, sizeof(buf), "角度:%3u°  脉宽:%4luus ",
             (unsigned)ls.servo_angle, (unsigned long)(500UL + (uint32_t)ls.servo_angle * 2000UL / 180UL));
    lcd_draw_text(vx(178), 230, buf, UI_TEXT, UI_CARD, 1, 1);

    draw_button(178, 252, 104, 32, "0°",
                ls.servo_angle == 0U ? UI_ACCENT_BLUE : UI_CARD_ACTIVE, UI_BORDER,
                ls.servo_angle == 0U ? COLOR_BLACK : UI_TEXT, 1);
    draw_button(290, 252, 104, 32, "90°",
                ls.servo_angle == 90U ? UI_ACCENT_BLUE : UI_CARD_ACTIVE, UI_BORDER,
                ls.servo_angle == 90U ? COLOR_BLACK : UI_TEXT, 1);
    draw_button(402, 252, 104, 32, "180°",
                ls.servo_angle == 180U ? UI_ACCENT_BLUE : UI_CARD_ACTIVE, UI_BORDER,
                ls.servo_angle == 180U ? COLOR_BLACK : UI_TEXT, 1);
    draw_button(514, 252, 104, 32, ls.servo_sweep ? "停扫" : "扫摆",
                ls.servo_sweep ? UI_ACCENT_AMBER : UI_CARD_ACTIVE, UI_ACCENT_BLUE,
                ls.servo_sweep ? COLOR_BLACK : UI_TEXT, 1);
    draw_button(178, 290, 214, 32, "-15°", UI_CARD_ACTIVE, UI_BORDER, UI_TEXT, 1);
    draw_button(404, 290, 214, 32, "+15°", UI_CARD_ACTIVE, UI_BORDER, UI_TEXT, 1);

    /* --- 3.5 Stepper --- */
    draw_button(20,  374, 94, 34, "正转",
                ls.stepper_dir == STEPPER_CW ? UI_ACCENT_GREEN : UI_CARD_ACTIVE, UI_BORDER,
                ls.stepper_dir == STEPPER_CW ? COLOR_BLACK : UI_TEXT, 1);
    draw_button(122, 374, 94, 34, "停止",
                ls.stepper_dir == STEPPER_STOP ? UI_ACCENT_RED : UI_CARD_ACTIVE, UI_BORDER,
                COLOR_WHITE, 1);
    draw_button(224, 374, 94, 34, "反转",
                ls.stepper_dir == STEPPER_CCW ? UI_ACCENT_BLUE : UI_CARD_ACTIVE, UI_BORDER,
                ls.stepper_dir == STEPPER_CCW ? COLOR_BLACK : UI_TEXT, 1);
    draw_button(330, 374, 90, 34, "加快", UI_CARD_ACTIVE, UI_ACCENT_PURPLE, UI_TEXT, 1);
    draw_button(428, 374, 90, 34, "减慢", UI_CARD_ACTIVE, UI_ACCENT_PURPLE, UI_TEXT, 1);
    draw_button(526, 374, 92, 34, "清零", UI_CARD_ACTIVE, UI_BORDER, UI_MUTED, 1);

    snprintf(buf, sizeof(buf), "相:%u/7 步数:%-7ld 间隔:%3ums   ",
             (unsigned)ls.stepper_phase, (long)ls.stepper_steps, (unsigned)ls.stepper_delay_ms);
    lcd_draw_text(vx(20), 414, buf, UI_TEXT, UI_CARD, 1, 1);

    static const uint8_t seq[8] = { 0x1, 0x3, 0x2, 0x6, 0x4, 0xC, 0x8, 0x9 };
    uint8_t pat = (ls.stepper_dir == STEPPER_STOP) ? 0U : seq[ls.stepper_phase & 7U];
    static const char *coils[4] = { "A:PC6", "B:PC7", "C:PC8", "D:PC9" };
    for (int i = 0; i < 4; ++i) {
        uint8_t on = (pat >> i) & 1U;
        draw_button(20 + i * 152, 434, 144, 28, coils[i],
                    on ? UI_ACCENT_PURPLE : UI_BG, on ? COLOR_WHITE : UI_BORDER, UI_TEXT, 1);
    }
}

static void touch_motor_servo(int32_t px, int32_t py)
{
    LabSnapshot ls;
    du_get_lab_snapshot(&ls);

    if (hit_vrect(px, py, 128, 144, 116, 36)) {
        du_write_dc_motor(!ls.dc_run, ls.dc_dir, ls.dc_duty);
    } else if (hit_vrect(px, py, 252, 144, 116, 36)) {
        du_write_dc_motor(ls.dc_run, !ls.dc_dir, ls.dc_duty);
    } else if (hit_vrect(px, py, 128, 106, 490, 34)) {
        int32_t pct = ((px - vx(128)) * 100) / 490;
        if (pct < 0) pct = 0;
        if (pct > 100) pct = 100;
        du_write_dc_motor(ls.dc_run, ls.dc_dir, (uint8_t)pct);
    } else if (hit_vrect(px, py, 376, 144, 116, 36)) {
        uint8_t d = (ls.dc_duty >= 10U) ? (uint8_t)(ls.dc_duty - 10U) : 0U;
        du_write_dc_motor(ls.dc_run, ls.dc_dir, d);
    } else if (hit_vrect(px, py, 500, 144, 118, 36)) {
        uint8_t d = (ls.dc_duty <= 90U) ? (uint8_t)(ls.dc_duty + 10U) : 100U;
        du_write_dc_motor(ls.dc_run, ls.dc_dir, d);
    } else if (hit_vrect(px, py, 178, 252, 104, 32)) {
        du_write_servo_sweep(0U); du_write_servo_angle(0U);
    } else if (hit_vrect(px, py, 290, 252, 104, 32)) {
        du_write_servo_sweep(0U); du_write_servo_angle(90U);
    } else if (hit_vrect(px, py, 402, 252, 104, 32)) {
        du_write_servo_sweep(0U); du_write_servo_angle(180U);
    } else if (hit_vrect(px, py, 514, 252, 104, 32)) {
        du_write_servo_sweep(!ls.servo_sweep);
    } else if (hit_vrect(px, py, 178, 290, 214, 32)) {
        du_write_servo_sweep(0U);
        du_write_servo_angle((ls.servo_angle >= 15U) ? (uint8_t)(ls.servo_angle - 15U) : 0U);
    } else if (hit_vrect(px, py, 404, 290, 214, 32)) {
        du_write_servo_sweep(0U);
        du_write_servo_angle((ls.servo_angle <= 165U) ? (uint8_t)(ls.servo_angle + 15U) : 180U);
    } else if (hit_vrect(px, py, 20, 374, 94, 34)) {
        du_write_stepper_dir(STEPPER_CW);
    } else if (hit_vrect(px, py, 122, 374, 94, 34)) {
        du_write_stepper_dir(STEPPER_STOP);
    } else if (hit_vrect(px, py, 224, 374, 94, 34)) {
        du_write_stepper_dir(STEPPER_CCW);
    } else if (hit_vrect(px, py, 330, 374, 90, 34)) {
        if (ls.stepper_delay_ms > 5U) du_write_stepper_delay_ms((uint16_t)(ls.stepper_delay_ms - 5U));
    } else if (hit_vrect(px, py, 428, 374, 90, 34)) {
        if (ls.stepper_delay_ms < 200U) du_write_stepper_delay_ms((uint16_t)(ls.stepper_delay_ms + 10U));
    } else if (hit_vrect(px, py, 526, 374, 92, 34)) {
        du_reset_stepper_steps();
    }
    draw_motor_servo_dyn();
}

/* ==================== PAGE 3: UART / RELAY / IR / PHOTO ==================== */
static void draw_uart_io_full(void)
{
    lcd_fill_rect(vx(0), 46, UI_W, UI_H - 46, UI_BG);
    draw_card(10,  54, 340, 416, "3.6 串口1 (115200)", UI_ACCENT_BLUE);
    draw_card(360, 54, 270, 124, "3.7 继电器 (PA4)",   UI_ACCENT_GREEN);
    draw_card(360, 188, 270, 154, "3.11 红外 (PB9)",   UI_ACCENT_AMBER);
    draw_card(360, 352, 270, 118, "3.15 光电 (PB8)",   UI_ACCENT_TEAL);
}

static void draw_uart_io_dyn(void)
{
    LabSnapshot ls;
    du_get_lab_snapshot(&ls);
    char logs[DU_UART_LOG_LINES][DU_UART_LINE_LEN];
    du_uart_read_logs(logs, (uint8_t *)0, 1U);
    char buf[64];

    lcd_fill_rect(vx(20), 90, 320, 218, UI_BG);
    lcd_draw_rect(vx(20), 90, 320, 218, UI_BORDER);
    for (uint8_t i = 0; i < DU_UART_LOG_LINES && i < 7U; ++i) {
        char line[39];
        snprintf(line, sizeof(line), "%s", logs[i]);
        lcd_draw_text(vx(26), 98 + i * 29, line, UI_ACCENT_TEAL, UI_BG, 1, 1);
    }
    snprintf(buf, sizeof(buf), "TX: %lu B   RX: %lu B   ",
             (unsigned long)ls.uart_tx_bytes, (unsigned long)ls.uart_rx_bytes);
    lcd_draw_text(vx(20), 316, buf, UI_MUTED, UI_CARD, 1, 1);

    draw_button(20,  342, 154, 40, "HELLO",  UI_CARD_ACTIVE, UI_ACCENT_BLUE, UI_TEXT, 1);
    draw_button(186, 342, 154, 40, "发状态", UI_CARD_ACTIVE, UI_ACCENT_BLUE, UI_TEXT, 1);
    draw_button(20,  390, 154, 40, "测试帧", UI_CARD_ACTIVE, UI_ACCENT_BLUE, UI_TEXT, 1);
    draw_button(186, 390, 154, 40, "清日志", UI_CARD_ACTIVE, UI_ACCENT_RED,  UI_TEXT, 1);
    lcd_draw_text(vx(20), 442, "AUTH 4070 / STATUS / BEEP", UI_MUTED, UI_CARD, 1, 1);

    draw_button(372, 94, 128, 64, ls.relay_on ? "吸合" : "断开",
                ls.relay_on ? UI_ACCENT_GREEN : UI_BG,
                ls.relay_on ? COLOR_WHITE : UI_BORDER,
                ls.relay_on ? COLOR_BLACK : UI_TEXT, 1);
    snprintf(buf, sizeof(buf), "动作:%lu  ", (unsigned long)ls.relay_cnt);
    lcd_draw_text(vx(510), 104, buf, UI_TEXT, UI_CARD, 1, 1);
    lcd_draw_text(vx(510), 132, ls.relay_on ? "PA4=HIGH" : "PA4=LOW ", UI_MUTED, UI_CARD, 1, 1);

    snprintf(buf, sizeof(buf), "键值:0x%02X 计数:%lu   ",
             (unsigned)ls.ir_last_cmd, (unsigned long)ls.ir_rx_cnt);
    lcd_draw_text(vx(372), 224, buf, UI_ACCENT_AMBER, UI_CARD, 1, 1);
    snprintf(buf, sizeof(buf), "帧:0x%08lX", (unsigned long)ls.ir_last_frame);
    lcd_draw_text(vx(372), 246, buf, UI_MUTED, UI_CARD, 1, 1);

    draw_button(372, 276, 58, 48, "CH-",  UI_CARD_ACTIVE, UI_BORDER, UI_TEXT, 1);
    draw_button(436, 276, 58, 48, "CH+",  UI_CARD_ACTIVE, UI_BORDER, UI_TEXT, 1);
    draw_button(500, 276, 58, 48, "VOL+", UI_CARD_ACTIVE, UI_BORDER, UI_TEXT, 1);
    draw_button(564, 276, 54, 48, "PLAY", UI_CARD_ACTIVE, UI_BORDER, UI_TEXT, 1);

    snprintf(buf, sizeof(buf), "状态:%s 计数:%lu   ",
             ls.photo_state ? "遮挡" : "畅通", (unsigned long)ls.photo_cnt);
    lcd_draw_text(vx(372), 386, buf, UI_TEXT, UI_CARD, 1, 1);
    draw_button(372, 414, 124, 42, "模拟", UI_CARD_ACTIVE, UI_ACCENT_TEAL, UI_TEXT, 1);
    draw_button(504, 414, 114, 42, "清零", UI_CARD_ACTIVE, UI_BORDER, UI_MUTED, 1);
}

static void touch_uart_io(int32_t px, int32_t py)
{
    LabSnapshot ls;
    du_get_lab_snapshot(&ls);

    if (hit_vrect(px, py, 20, 342, 154, 40)) {
        periph_uart_send_str("Hello from Batianhu STM32F407!\r\n");
        periph_uart_log("TX: ", "Hello from Batianhu STM32F407!");
    } else if (hit_vrect(px, py, 186, 342, 154, 40)) {
        char msg[44];
        snprintf(msg, sizeof(msg), "POT=%umV T=%d.%dC CPU=%u%%",
                 (unsigned)ls.pot_mv, ls.temp_x10_c / 10,
                 (ls.temp_x10_c >= 0 ? ls.temp_x10_c : -ls.temp_x10_c) % 10,
                 (unsigned)g_rtos_cpu_usage_pct);
        periph_uart_send_str(msg);
        periph_uart_send_str("\r\n");
        periph_uart_log("TX: ", msg);
    } else if (hit_vrect(px, py, 20, 390, 154, 40)) {
        periph_uart_send_str("AA 55 01 02 03 04\r\n");
        periph_uart_log("TX: ", "AA 55 01 02 03 04");
    } else if (hit_vrect(px, py, 186, 390, 154, 40)) {
        du_uart_clear_logs();
        periph_uart_log("SYS: ", "Log cleared");
    } else if (hit_vrect(px, py, 372, 94, 128, 64)) {
        du_write_relay(!ls.relay_on);
    } else if (hit_vrect(px, py, 372, 276, 58, 48)) {
        periph_ir_sim_code(0x45U);
    } else if (hit_vrect(px, py, 436, 276, 58, 48)) {
        periph_ir_sim_code(0x47U);
    } else if (hit_vrect(px, py, 500, 276, 58, 48)) {
        periph_ir_sim_code(0x15U);
    } else if (hit_vrect(px, py, 564, 276, 54, 48)) {
        periph_ir_sim_code(0x43U);
    } else if (hit_vrect(px, py, 372, 414, 124, 42)) {
        periph_photo_sim_trigger();
    } else if (hit_vrect(px, py, 504, 414, 114, 42)) {
        du_reset_photo_cnt();
    }
    draw_uart_io_dyn();
}

/* ==================== PAGE 4: KEY & 7-SEGMENT DISPLAY ==================== */
static const char KEYPAD_CHARS[16] = {
    '1','2','3','A',
    '4','5','6','B',
    '7','8','9','C',
    '*','0','#','D'
};

static void draw_key_7seg_full(void)
{
    lcd_fill_rect(vx(0), 46, UI_W, UI_H - 46, UI_BG);
    draw_card(10,  54, 620, 134, "8位数码管",      UI_ACCENT_RED);
    draw_card(10, 198, 368, 272, "4x4 触控键盘",   UI_ACCENT_BLUE);
    draw_card(388, 198, 242, 272, "按键 PA0/PC13", UI_ACCENT_GREEN);

    for (int i = 0; i < 16; ++i) {
        int col = i % 4, row = i / 4;
        char lbl[2] = { KEYPAD_CHARS[i], '\0' };
        uint16_t accent = (col == 3) ? UI_ACCENT_AMBER : UI_ACCENT_BLUE;
        draw_button(22 + col * 88, 236 + row * 56, 80, 48, lbl, UI_CARD_ACTIVE, accent, UI_TEXT, 2);
    }
    draw_button(402, 404, 214, 48, "清零", UI_CARD_ACTIVE, UI_ACCENT_RED, UI_TEXT, 1);
}

static void draw_key_7seg_dyn(void)
{
    LabSnapshot ls;
    du_get_lab_snapshot(&ls);

    for (int i = 0; i < 8; ++i) {
        lcd_draw_7seg_char(vx(24 + i * 75), 90, 66, 84, ls.seg_buf[i],
                           COLOR_RED, RGB565(45, 16, 20), COLOR_BLACK);
    }

    char buf[40];
    draw_button(402, 238, 214, 52, ls.key1_down ? "K1:开" : "K1 PA0",
                ls.key1_down ? UI_ACCENT_GREEN : UI_BG, UI_ACCENT_GREEN,
                ls.key1_down ? COLOR_BLACK : UI_TEXT, 1);
    draw_button(402, 300, 214, 52, ls.key2_down ? "K2:开" : "K2 PC13",
                ls.key2_down ? UI_ACCENT_AMBER : UI_BG, UI_ACCENT_AMBER,
                ls.key2_down ? COLOR_BLACK : UI_TEXT, 1);

    snprintf(buf, sizeof(buf), "K1:%lu  K2:%lu  ",
             (unsigned long)ls.key1_cnt, (unsigned long)ls.key2_cnt);
    lcd_draw_text(vx(402), 368, buf, UI_TEXT, UI_CARD, 1, 1);
}

static void touch_key_7seg(int32_t px, int32_t py)
{
    for (int i = 0; i < 16; ++i) {
        int col = i % 4, row = i / 4;
        if (hit_vrect(px, py, 22 + col * 88, 236 + row * 56, 80, 48)) {
            du_seg_push_char(KEYPAD_CHARS[i]);
            du_req_beep_sound(BEEP_SND_DI);
            draw_key_7seg_dyn();
            return;
        }
    }
    if (hit_vrect(px, py, 402, 404, 214, 48)) {
        du_seg_clear();
        draw_key_7seg_dyn();
    }
}

/* ==================== PAGE 5: ADC OSCILLOSCOPE & TEMP ==================== */
static void draw_adc_temp_full(void)
{
    lcd_fill_rect(vx(0), 46, UI_W, UI_H - 46, UI_BG);
    draw_card(10,  54, 149, 104, "电位PB0",  UI_ACCENT_GREEN);
    draw_card(167, 54, 149, 104, "温度CH16", UI_ACCENT_RED);
    draw_card(324, 54, 149, 104, "VDDA",     UI_ACCENT_BLUE);
    draw_card(481, 54, 149, 104, "光敏PB1",  UI_ACCENT_AMBER);
    draw_card(10, 168, 620, 302, "双通道示波 (PB0/PB1)", UI_ACCENT_TEAL);
}

static void draw_adc_temp_dyn(void)
{
    LabSnapshot ls;
    du_get_lab_snapshot(&ls);
    uint16_t pot_w[DU_ADC_WAVE_LEN];
    uint16_t ls_w[DU_ADC_WAVE_LEN];
    uint8_t head = 0U;
    du_read_adc_waves(pot_w, ls_w, &head);

    char buf[32];
    snprintf(buf, sizeof(buf), "%u.%02uV", (unsigned)(ls.pot_mv / 1000U), (unsigned)((ls.pot_mv % 1000U) / 10U));
    lcd_draw_text(vx(20), 90, buf, UI_ACCENT_GREEN, UI_CARD, 2, 1);
    snprintf(buf, sizeof(buf), "CH8:%4u", (unsigned)ls.adc_pot_raw);
    lcd_draw_text(vx(20), 132, buf, UI_MUTED, UI_CARD, 1, 1);

    int16_t t10  = ls.temp_x10_c;
    int16_t tabs = (t10 >= 0) ? t10 : (int16_t)(-t10);
    snprintf(buf, sizeof(buf), "%2d.%dC", t10 / 10, tabs % 10);
    lcd_draw_text(vx(177), 90, buf, UI_ACCENT_RED, UI_CARD, 2, 1);
    snprintf(buf, sizeof(buf), "CH16:%4u", (unsigned)ls.adc_temp_raw);
    lcd_draw_text(vx(177), 132, buf, UI_MUTED, UI_CARD, 1, 1);

    snprintf(buf, sizeof(buf), "%u.%02uV", (unsigned)(ls.vdda_mv / 1000U), (unsigned)((ls.vdda_mv % 1000U) / 10U));
    lcd_draw_text(vx(334), 90, buf, UI_ACCENT_BLUE, UI_CARD, 2, 1);
    snprintf(buf, sizeof(buf), "VREF:%4u", (unsigned)ls.adc_vref_raw);
    lcd_draw_text(vx(334), 132, buf, UI_MUTED, UI_CARD, 1, 1);

    snprintf(buf, sizeof(buf), "%u.%02uV", (unsigned)(ls.aux_mv / 1000U), (unsigned)((ls.aux_mv % 1000U) / 10U));
    lcd_draw_text(vx(491), 90, buf, UI_ACCENT_AMBER, UI_CARD, 2, 1);
    snprintf(buf, sizeof(buf), "CH9:%4u", (unsigned)ls.adc_aux_raw);
    lcd_draw_text(vx(491), 132, buf, UI_MUTED, UI_CARD, 1, 1);

    const int32_t gx = vx(58), gy = 206, gw = 558, gh = 248;
    lcd_fill_rect(gx, gy, gw, gh, COLOR_BLACK);
    lcd_draw_rect(gx, gy, gw, gh, UI_BORDER);

    for (int i = 1; i <= 3; ++i) {
        int32_t ly = gy + (gh * i) / 4;
        lcd_fill_rect(gx + 1, ly, gw - 2, 1, RGB565(28, 42, 62));
    }
    lcd_draw_text(vx(18), gy - 4,        "3.3V", UI_MUTED, UI_CARD, 1, 1);
    lcd_draw_text(vx(18), gy + gh/2 - 8, "1.6V", UI_MUTED, UI_CARD, 1, 1);
    lcd_draw_text(vx(18), gy + gh - 14,  "0.0V", UI_MUTED, UI_CARD, 1, 1);

    int32_t prev_x = -1, prev_y_pot = -1, prev_y_ls = -1;
    for (uint8_t i = 0; i < DU_ADC_WAVE_LEN; ++i) {
        uint8_t idx = (uint8_t)((head + i) % DU_ADC_WAVE_LEN);
        uint32_t mv_pot = pot_w[idx];
        uint32_t mv_ls  = ls_w[idx];
        if (mv_pot > 3300UL) mv_pot = 3300UL;
        if (mv_ls  > 3300UL) mv_ls  = 3300UL;
        int32_t x     = gx + 4 + ((int32_t)i * (gw - 8)) / (int32_t)(DU_ADC_WAVE_LEN - 1U);
        int32_t y_pot = gy + gh - 4 - (int32_t)((mv_pot * (uint32_t)(gh - 8)) / 3300UL);
        int32_t y_ls  = gy + gh - 4 - (int32_t)((mv_ls  * (uint32_t)(gh - 8)) / 3300UL);
        if (prev_x >= 0) {
            int32_t ymin_p = (prev_y_pot < y_pot) ? prev_y_pot : y_pot;
            int32_t ymax_p = (prev_y_pot > y_pot) ? prev_y_pot : y_pot;
            int32_t ymin_l = (prev_y_ls  < y_ls)  ? prev_y_ls  : y_ls;
            int32_t ymax_l = (prev_y_ls  > y_ls)  ? prev_y_ls  : y_ls;
            int32_t dx = x - prev_x;
            if (dx > 0) {
                lcd_fill_rect(prev_x, prev_y_pot, dx + 1, 2, UI_ACCENT_GREEN);
                lcd_fill_rect(prev_x, prev_y_ls,  dx + 1, 2, UI_ACCENT_AMBER);
            }
            lcd_fill_rect(x, ymin_p, 2, (ymax_p - ymin_p) + 2, UI_ACCENT_GREEN);
            lcd_fill_rect(x, ymin_l, 2, (ymax_l - ymin_l) + 2, UI_ACCENT_AMBER);
        } else {
            lcd_fill_rect(x, y_pot, 3, 2, UI_ACCENT_GREEN);
            lcd_fill_rect(x, y_ls,  3, 2, UI_ACCENT_AMBER);
        }
        prev_x     = x;
        prev_y_pot = y_pot;
        prev_y_ls  = y_ls;
    }
}

/* ==================== PAGE 6: 5-POINT CAPACITIVE TOUCH PAINT ==================== */
#define CANVAS_LX 10
#define CANVAS_Y  100
#define CANVAS_W  620
#define CANVAS_H  342

/* 在画板有效区域内绘制裁剪后的方形像素点（替代圆形画笔） */
static void paint_sq_dot(int32_t cx, int32_t cy, int32_t r, uint16_t col)
{
    int32_t sz = r * 2 + 1;
    int32_t x0 = cx - r, y0 = cy - r;
    int32_t lx = vx(CANVAS_LX + 2), rx = vx(CANVAS_LX + CANVAS_W - 2);
    int32_t ty = CANVAS_Y + 2, by = CANVAS_Y + CANVAS_H - 2;
    if (x0 < lx) { sz -= (lx - x0); x0 = lx; }
    if (x0 + sz > rx) sz = rx - x0;
    int32_t h = r * 2 + 1;
    if (y0 < ty) { h -= (ty - y0); y0 = ty; }
    if (y0 + h > by) h = by - y0;
    if (sz > 0 && h > 0) lcd_fill_rect(x0, y0, sz, h, col);
}

/* 整数 Bresenham 步进绘制连续方形像素笔迹（零斜线/圆形驱动依赖） */
static void paint_sq_line(int32_t x0, int32_t y0, int32_t x1, int32_t y1, int32_t r, uint16_t col)
{
    int32_t dx = (x1 >= x0) ? (x1 - x0) : (x0 - x1);
    int32_t dy = (y1 >= y0) ? (y0 - y1) : (y1 - y0);
    int32_t sx = (x0 < x1) ? 1 : -1;
    int32_t sy = (y0 < y1) ? 1 : -1;
    int32_t err = dx + dy;
    for (;;) {
        paint_sq_dot(x0, y0, r, col);
        if (x0 == x1 && y0 == y1) break;
        int32_t e2 = 2 * err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}

static void draw_paint_toolbar(void)
{
    lcd_fill_rect(vx(0), 46, UI_W, 52, UI_BG);
    static const uint16_t sw[5] = { COLOR_RED, COLOR_GREEN, COLOR_CYAN, COLOR_YELLOW, COLOR_WHITE };
    for (int i = 0; i < 5; ++i) {
        int32_t sx = vx(10 + i * 46);
        lcd_fill_rect(sx, 54, 40, 38, sw[i]);
        lcd_draw_rect(sx, 54, 40, 38,
                      s_paint_color_idx == i ? UI_ACCENT_AMBER : UI_BORDER);
    }
    draw_button(244, 54, 68, 38, "五指",
                s_paint_color_idx == 5U ? UI_ACCENT_PURPLE : UI_CARD_ACTIVE, UI_BORDER, COLOR_WHITE, 1);
    draw_button(318, 54, 68, 38, s_paint_radius <= 3U ? "细笔" : "粗笔",
                UI_CARD_ACTIVE, UI_BORDER, UI_TEXT, 1);
    draw_button(392, 54, 82, 38, "3.12彩条",
                s_paint_bars_mode ? UI_ACCENT_AMBER : UI_CARD_ACTIVE, UI_BORDER,
                s_paint_bars_mode ? COLOR_BLACK : UI_TEXT, 1);
    draw_button(480, 54, 72, 38, "清零", UI_CARD_ACTIVE, UI_ACCENT_RED, UI_TEXT, 1);
    draw_button(558, 54, 72, 38, "重连", UI_CARD_ACTIVE, UI_ACCENT_AMBER, UI_ACCENT_AMBER, 1);
}

static void draw_paint_full(void)
{
    draw_paint_toolbar();
    lcd_fill_rect(vx(CANVAS_LX), CANVAS_Y, CANVAS_W, CANVAS_H, COLOR_BLACK);
    lcd_draw_rect(vx(CANVAS_LX), CANVAS_Y, CANVAS_W, CANVAS_H, UI_ACCENT_PINK);
    lcd_draw_text_centered(vx(CANVAS_LX), CANVAS_Y + 150, CANVAS_W, 38,
                           "1~5指画板", UI_MUTED, COLOR_BLACK, 1, 1);
    lcd_fill_rect(vx(0), 446, UI_W, 34, UI_BG);
}

static void draw_paint_coords(void)
{
    char buf[96];
    int pos = snprintf(buf, sizeof(buf), "TP:%u ", (unsigned)s_ts.count);
    for (uint8_t i = 0; i < s_ts.count && i < 5U; ++i) {
        pos += snprintf(buf + pos, sizeof(buf) - (size_t)pos, "P%u(%u,%u) ",
                        (unsigned)s_ts.pts[i].id, (unsigned)s_ts.pts[i].x, (unsigned)s_ts.pts[i].y);
    }
    while (pos < 72 && pos < (int)sizeof(buf) - 1) buf[pos++] = ' ';
    buf[pos] = '\0';
    lcd_draw_text(vx(12), 454, buf, UI_ACCENT_PINK, UI_BG, 1, 1);
}

static void handle_paint_continuous(void)
{
    static const uint16_t sw[5] = { COLOR_RED, COLOR_GREEN, COLOR_CYAN, COLOR_YELLOW, COLOR_WHITE };
    uint8_t active_mask = 0U;

    for (uint8_t i = 0; i < s_ts.count; ++i) {
        uint8_t id = s_ts.pts[i].id % TOUCH_MAX_POINTS;
        int32_t x = s_ts.pts[i].x;
        int32_t y = s_ts.pts[i].y;
        active_mask |= (uint8_t)(1U << id);

        if (hit_vrect(x, y, CANVAS_LX + 2, CANVAS_Y + 2, CANVAS_W - 4, CANVAS_H - 4)) {
            uint16_t col = (s_paint_color_idx < 5U) ? sw[s_paint_color_idx] : FINGER_COLORS[id];
            if (s_paint_px[id] >= 0) {
                paint_sq_line(s_paint_px[id], s_paint_py[id], x, y, s_paint_radius, col);
            } else {
                paint_sq_dot(x, y, s_paint_radius, col);
            }
            s_paint_px[id] = (int16_t)x;
            s_paint_py[id] = (int16_t)y;
        } else {
            s_paint_px[id] = -1;
            s_paint_py[id] = -1;
        }
    }
    for (uint8_t id = 0; id < TOUCH_MAX_POINTS; ++id) {
        if ((active_mask & (1U << id)) == 0U) {
            s_paint_px[id] = -1;
            s_paint_py[id] = -1;
        }
    }
    draw_paint_coords();
}

static void touch_paint_toolbar(int32_t px, int32_t py)
{
    for (int i = 0; i < 5; ++i) {
        if (hit_vrect(px, py, 10 + i * 46, 54, 40, 38)) {
            s_paint_color_idx = (uint8_t)i;
            draw_paint_toolbar();
            return;
        }
    }
    if (hit_vrect(px, py, 244, 54, 68, 38)) {
        s_paint_color_idx = 5U;
        draw_paint_toolbar();
    } else if (hit_vrect(px, py, 318, 54, 68, 38)) {
        s_paint_radius = (s_paint_radius <= 3U) ? 7U : 3U;
        draw_paint_toolbar();
    } else if (hit_vrect(px, py, 392, 54, 82, 38)) {
        s_paint_bars_mode = !s_paint_bars_mode;
        if (s_paint_bars_mode) {
            lcd_draw_color_bars(vx(CANVAS_LX + 2), CANVAS_Y + 2, CANVAS_W - 4, CANVAS_H - 4);
        } else {
            lcd_fill_rect(vx(CANVAS_LX + 2), CANVAS_Y + 2, CANVAS_W - 4, CANVAS_H - 4, COLOR_BLACK);
        }
        draw_paint_toolbar();
    } else if (hit_vrect(px, py, 480, 54, 72, 38)) {
        s_paint_bars_mode = 0U;
        lcd_fill_rect(vx(CANVAS_LX + 2), CANVAS_Y + 2, CANVAS_W - 4, CANVAS_H - 4, COLOR_BLACK);
        draw_paint_toolbar();
    } else if (hit_vrect(px, py, 558, 54, 72, 38)) {
        du_req_touch_reinit();
        du_req_beep_sound(BEEP_SND_DI);
    }
}

/* ==================== PAGE 7: RTOS TASKS & SEMAPHORES ==================== */
static void draw_rtos_full(void)
{
    lcd_fill_rect(vx(0), 46, UI_W, UI_H - 46, UI_BG);
    draw_card(10,  54, 388, 416, "RTOS 任务调度",   UI_ACCENT_PURPLE);
    draw_card(408, 54, 222, 416, "3.18/3.22 信号量", UI_ACCENT_AMBER);
}

static void draw_rtos_dyn(void)
{
    LabSnapshot ls;
    du_get_lab_snapshot(&ls);
    char buf[64];

    lcd_draw_text(vx(20), 94, "任务      P 状态  计数      栈%", UI_ACCENT_PURPLE, UI_CARD, 1, 1);
    lcd_fill_rect(vx(20), 114, 368, 1, UI_BORDER);

    for (uint8_t i = 0; i < g_rtos_task_count && i < 6U; ++i) {
        RtosTCB *t = &g_rtos_tasks[i];
        uint8_t pct = rtos_task_stack_used_pct(i);
        int32_t ry = 126 + i * 44;
        snprintf(buf, sizeof(buf), "%-9s %u %s %-7lu %2u%%",
                 t->name ? t->name : "?", (unsigned)t->prio,
                 rtos_state_str(t->state), (unsigned long)t->run_count, (unsigned)pct);
        lcd_draw_text(vx(20), ry, buf,
                      (t->state == RTOS_TASK_WAIT_SEM) ? UI_ACCENT_AMBER : UI_TEXT, UI_CARD, 1, 1);

        lcd_fill_rect(vx(318), ry + 2, 68, 12, UI_BG);
        int32_t bw = ((int32_t)pct * 66) / 100;
        if (bw > 66) bw = 66;
        lcd_fill_rect(vx(319), ry + 3, bw, 10, (pct > 75U) ? UI_ACCENT_RED : UI_ACCENT_GREEN);
    }

    snprintf(buf, sizeof(buf), "切换:%lu CPU:%2u%% %lus  ",
             (unsigned long)g_rtos_ctx_switches, (unsigned)g_rtos_cpu_usage_pct,
             (unsigned long)(millis() / 1000UL));
    lcd_draw_text(vx(20), 426, buf, UI_ACCENT_TEAL, UI_CARD, 1, 1);

    snprintf(buf, sizeof(buf), "LED : %lu / %lu",
             (unsigned long)g_sem_led.post_total, (unsigned long)g_sem_led.pend_total);
    lcd_draw_text(vx(420), 98, buf, UI_ACCENT_GREEN, UI_CARD, 1, 1);
    draw_button(420, 126, 198, 68, "发 SEM_LED", UI_CARD_ACTIVE, UI_ACCENT_GREEN, UI_TEXT, 1);

    snprintf(buf, sizeof(buf), "BEEP: %lu / %lu",
             (unsigned long)g_sem_beep.post_total, (unsigned long)g_sem_beep.pend_total);
    lcd_draw_text(vx(420), 218, buf, UI_ACCENT_AMBER, UI_CARD, 1, 1);
    draw_button(420, 246, 198, 68, "发 SEM_BEEP", UI_CARD_ACTIVE, UI_ACCENT_AMBER, UI_TEXT, 1);

    draw_button(420, 354, 198, 76,
                ls.led_mode == LED_MODE_SEM_PULSE ? "信号模式:开" : "信号模式:关",
                ls.led_mode == LED_MODE_SEM_PULSE ? UI_ACCENT_PURPLE : UI_CARD_ACTIVE,
                UI_ACCENT_PURPLE, COLOR_WHITE, 1);
}

static void touch_rtos(int32_t px, int32_t py)
{
    LedMode cur = du_read_led_mode();
    if (hit_vrect(px, py, 420, 126, 198, 68)) {
        du_write_led_mode(LED_MODE_SEM_PULSE);
        rtos_sem_post(&g_sem_led);
    } else if (hit_vrect(px, py, 420, 246, 198, 68)) {
        periph_beep_pulse(120U);
    } else if (hit_vrect(px, py, 420, 354, 198, 76)) {
        du_write_led_mode((cur == LED_MODE_SEM_PULSE) ? LED_MODE_MARQUEE : LED_MODE_SEM_PULSE);
    }
    draw_rtos_dyn();
}

/* ==================== PAGE 8: ALL-IN-ONE DASHBOARD ==================== */
static void draw_all_in_one_full(void)
{
    lcd_fill_rect(vx(0), 46, UI_W, UI_H - 46, UI_BG);
    draw_card(10,  54, 346, 416, "硬件总览",      UI_ACCENT_BLUE);
    draw_card(366, 54, 264, 416, "3.23 综合测试", UI_ACCENT_GREEN);
}

static void draw_all_in_one_dyn(void)
{
    LabSnapshot ls;
    du_get_lab_snapshot(&ls);

    char buf[52];
    int32_t y = 96;
    snprintf(buf, sizeof(buf), "MCU: F407ZGT6 @ %luM (%s)",
             (unsigned long)(SystemCoreClock / 1000000UL), g_clock_source_hse ? "HSE" : "HSI");
    lcd_draw_text(vx(20), y, buf, UI_TEXT, UI_CARD, 1, 1); y += 38;

    snprintf(buf, sizeof(buf), "LCD: ILI9806G 0x%04X", (unsigned)g_lcd_id);
    lcd_draw_text(vx(20), y, buf, UI_ACCENT_GREEN, UI_CARD, 1, 1); y += 38;

    snprintf(buf, sizeof(buf), "TP: %s 0x%02X (%ux%u)",
             g_touch_info.detected ? g_touch_info.product_id : "NONE",
             (unsigned)g_touch_info.i2c_addr, (unsigned)g_touch_info.native_xmax, (unsigned)g_touch_info.native_ymax);
    lcd_draw_text(vx(20), y, buf, g_touch_info.detected ? UI_ACCENT_GREEN : UI_ACCENT_RED, UI_CARD, 1, 1); y += 38;

    int16_t t10  = ls.temp_x10_c;
    int16_t tabs = (t10 >= 0) ? t10 : (int16_t)(-t10);
    snprintf(buf, sizeof(buf), "PB0:%4umV 温度:%2d.%dC",
             (unsigned)ls.pot_mv, t10 / 10, tabs % 10);
    lcd_draw_text(vx(20), y, buf, UI_ACCENT_TEAL, UI_CARD, 1, 1); y += 38;

    snprintf(buf, sizeof(buf), "UART1: TX=%lu RX=%lu",
             (unsigned long)ls.uart_tx_bytes, (unsigned long)ls.uart_rx_bytes);
    lcd_draw_text(vx(20), y, buf, UI_TEXT, UI_CARD, 1, 1); y += 38;

    snprintf(buf, sizeof(buf), "舵机:%3u° 电机:%3u%% 步:%ld",
             (unsigned)ls.servo_angle, (unsigned)ls.dc_duty, (long)ls.stepper_steps);
    lcd_draw_text(vx(20), y, buf, UI_ACCENT_AMBER, UI_CARD, 1, 1); y += 38;

    snprintf(buf, sizeof(buf), "K1:%lu K2:%lu IR:%lu 光:%lu",
             (unsigned long)ls.key1_cnt, (unsigned long)ls.key2_cnt,
             (unsigned long)ls.ir_rx_cnt, (unsigned long)ls.photo_cnt);
    lcd_draw_text(vx(20), y, buf, UI_TEXT, UI_CARD, 1, 1); y += 38;

    snprintf(buf, sizeof(buf), "RTOS:%u 切换:%lu CPU:%u%%",
             (unsigned)g_rtos_task_count, (unsigned long)g_rtos_ctx_switches, (unsigned)g_rtos_cpu_usage_pct);
    lcd_draw_text(vx(20), y, buf, UI_ACCENT_PURPLE, UI_CARD, 1, 1); y += 38;

    snprintf(buf, sizeof(buf), "UP:%lus  FPS:%lu",
             (unsigned long)(millis() / 1000UL), (unsigned long)g_ui_frames);
    lcd_draw_text(vx(20), y, buf, UI_MUTED, UI_CARD, 1, 1);

    draw_button(378, 98, 240, 72, g_demo_active ? "停止综合" : "启动综合",
                g_demo_active ? UI_ACCENT_RED : UI_ACCENT_GREEN, COLOR_WHITE,
                g_demo_active ? COLOR_WHITE : COLOR_BLACK, 1);

    draw_button(378, 188, 115, 64, "蜂鸣",   UI_CARD_ACTIVE, UI_ACCENT_AMBER,  UI_TEXT, 1);
    draw_button(503, 188, 115, 64, "串口",   UI_CARD_ACTIVE, UI_ACCENT_BLUE,   UI_TEXT, 1);

    draw_button(378, 268, 115, 64, "七彩",   UI_CARD_ACTIVE, UI_ACCENT_PINK,   UI_TEXT, 1);
    draw_button(503, 268, 115, 64, "信号量", UI_CARD_ACTIVE, UI_ACCENT_PURPLE, UI_TEXT, 1);

    draw_button(378, 356, 240, 74, "全停止",
                UI_CARD_ACTIVE, UI_BORDER, UI_MUTED, 1);
}

static void touch_all_in_one(int32_t px, int32_t py)
{
    if (hit_vrect(px, py, 378, 98, 240, 72)) {
        g_demo_active = !g_demo_active;
        if (g_demo_active) {
            du_write_led_mode(LED_MODE_RAINBOW);
            du_write_led_period_ms(250U);
            du_write_dc_motor(1U, 0U, 60U);
            du_write_servo_sweep(1U);
            du_write_stepper_dir(STEPPER_CW);
            du_write_relay(1U);
            du_req_beep_sound(BEEP_SND_TURN_ON);
            periph_uart_send_str("DEMO: All-in-one lab demo STARTED!\r\n");
        } else {
            du_write_dc_motor(0U, 0U, 50U);
            du_write_servo_sweep(0U);
            du_write_stepper_dir(STEPPER_STOP);
            du_write_relay(0U);
            du_write_led_mode(LED_MODE_MARQUEE);
            du_write_led_period_ms(400U);
        }
    } else if (hit_vrect(px, py, 378, 188, 115, 64)) {
        periph_beep_pulse(120U);
    } else if (hit_vrect(px, py, 503, 188, 115, 64)) {
        periph_uart_send_str("SELF-TEST: STM32F407ZGT6 + ILI9806G + GT5688 OK!\r\n");
        periph_uart_log("TX: ", "SELF-TEST OK!");
    } else if (hit_vrect(px, py, 378, 268, 115, 64)) {
        du_write_led_mode(LED_MODE_RAINBOW);
        du_write_led_period_ms(200U);
    } else if (hit_vrect(px, py, 503, 268, 115, 64)) {
        rtos_sem_post(&g_sem_led);
        rtos_sem_post(&g_sem_beep);
    } else if (hit_vrect(px, py, 378, 356, 240, 74)) {
        g_demo_active = 0U;
        du_write_dc_motor(0U, 0U, 50U);
        du_write_servo_sweep(0U); du_write_servo_angle(90U);
        du_write_stepper_dir(STEPPER_STOP);
        du_write_beep_mode(BEEP_MODE_OFF); du_req_beep_stop();
        du_write_relay(0U);
        du_write_led_mode(LED_MODE_MARQUEE);
        du_write_led_period_ms(400U);
    }
    draw_all_in_one_dyn();
}

/* ==================== PAGE 9: SAFETY / FAULT-TOLERANCE / SECURITY ==================== */
static const char *reset_cause_str(BootResetCause c)
{
    switch (c) {
        case RESET_CAUSE_COLD_POR:     return "冷POR";
        case RESET_CAUSE_COLD_CORRUPT: return "冷CRC";
        case RESET_CAUSE_WARM_SFT:     return "热SFT";
        case RESET_CAUSE_WARM_PIN:     return "热PIN";
        case RESET_CAUSE_WARM_IWDG:    return "IWDG";
        case RESET_CAUSE_WARM_WWDG:    return "WWDG";
        case RESET_CAUSE_WARM_FAULT:   return "故障";
        default:                       return "?";
    }
}

static const char *sec_mode_str(SecModeState m)
{
    switch (m) {
        case SEC_MODE_NORMAL:    return "正常(5A3C)";
        case SEC_MODE_DIAG_TEST: return "自检(3C5A)";
        case SEC_MODE_EMERGENCY: return "急停(A5C3)";
        case SEC_MODE_LOCKED:    return "锁止(C3A5)";
        default:                 return "异常";
    }
}

static void draw_safety_sec_full(void)
{
    lcd_fill_rect(vx(0), 46, UI_W, UI_H - 46, UI_BG);
    draw_card(10,  54, 346, 416, "安全状态监控", UI_ACCENT_RED);
    draw_card(366, 54, 264, 416, "故障注入/蜂鸣", UI_ACCENT_TEAL);
}

static void draw_safety_sec_dyn(void)
{
    SafetySnapshot ss;
    du_get_safety_snapshot(&ss);
    char buf[54];
    int32_t y = 92;

    snprintf(buf, sizeof(buf), "启动:%s  %s   ",
             ss.is_warm_boot ? "热启" : "冷启", reset_cause_str(ss.reset_cause));
    lcd_draw_text(vx(20), y, buf, ss.is_warm_boot ? UI_ACCENT_GREEN : UI_ACCENT_AMBER, UI_CARD, 1, 1); y += 30;

    snprintf(buf, sizeof(buf), "冷:%-3lu 热:%-3lu 故障:%-3lu",
             (unsigned long)ss.cold_boot_cnt, (unsigned long)ss.warm_boot_cnt,
             (unsigned long)ss.fault_recover_cnt);
    lcd_draw_text(vx(20), y, buf, UI_TEXT, UI_CARD, 1, 1); y += 30;

    snprintf(buf, sizeof(buf), "态:%s %s",
             sec_mode_str(ss.sec_mode),
             (APP_BUILD_DEBUG == 1) ? "Dbg" : "Min");
    lcd_draw_text(vx(20), y, buf,
                  (ss.sec_mode == SEC_MODE_NORMAL) ? UI_ACCENT_GREEN : UI_ACCENT_RED, UI_CARD, 1, 1); y += 30;

    snprintf(buf, sizeof(buf), "RNG:%08lX (%lu/%lu)",
             (unsigned long)ss.rng_last, (unsigned long)ss.rng_samples, (unsigned long)ss.rng_fallbacks);
    lcd_draw_text(vx(20), y, buf, UI_ACCENT_BLUE, UI_CARD, 1, 1); y += 30;

    snprintf(buf, sizeof(buf), "MASK:%08lX J:%lu(%uus)",
             (unsigned long)ss.dyn_mask, (unsigned long)ss.jitter_ops, (unsigned)ss.last_jitter_us);
    lcd_draw_text(vx(20), y, buf, UI_TEXT, UI_CARD, 1, 1); y += 30;

    snprintf(buf, sizeof(buf), "TMR:%-4lu/%-2lu CRC:%-2lu",
             (unsigned long)ss.tmr_repairs, (unsigned long)ss.tmr_unrecov, (unsigned long)ss.crc_repairs);
    lcd_draw_text(vx(20), y, buf, UI_ACCENT_AMBER, UI_CARD, 1, 1); y += 30;

    snprintf(buf, sizeof(buf), "REG:%-6lu 修:%-3lu",
             (unsigned long)ss.reg_refreshes, (unsigned long)ss.reg_repairs);
    lcd_draw_text(vx(20), y, buf, UI_ACCENT_TEAL, UI_CARD, 1, 1); y += 30;

    snprintf(buf, sizeof(buf), "MPU:%s WDT:%s%s U:%s S:%lu",
             APP_ENABLE_MPU ? "8" : "0",
             APP_ENABLE_WDT ? "I" : "-",
             APP_ENABLE_WWDG ? "W" : "",
             ss.priv_isolation_on ? "1" : "0",
             (unsigned long)ss.stack_fails);
    lcd_draw_text(vx(20), y, buf, UI_TEXT, UI_CARD, 1, 1); y += 30;

    snprintf(buf, sizeof(buf), "CSS:%lu CFI:%lu AUTH:%s(%lu)",
             (unsigned long)ss.css_fallbacks,
             (unsigned long)ss.cfi_fails,
             ss.uart_locked ? "L" : (ss.uart_auth_ok ? "OK" : "-"),
             (unsigned long)ss.uart_auth_fails);
    lcd_draw_text(vx(20), y, buf, UI_MUTED, UI_CARD, 1, 1); y += 30;

    snprintf(buf, sizeof(buf), "F:%u PC:%08lX A:%08lX",
             (unsigned)ss.last_fault_type, (unsigned long)ss.last_fault_pc,
             (unsigned long)ss.last_fault_addr);
    lcd_draw_text(vx(20), y, buf, ss.last_fault_type ? UI_ACCENT_RED : UI_MUTED, UI_CARD, 1, 1); y += 34;

    lcd_draw_text(vx(20), y, "K1+K2=急停", UI_ACCENT_AMBER, UI_CARD, 1, 1);

    /* Right panel buttons */
    draw_button(378, 92,  116, 46, "TMR翻转", UI_CARD_ACTIVE, UI_ACCENT_AMBER,  UI_TEXT, 1);
    draw_button(502, 92,  116, 46, "篡改REG", UI_CARD_ACTIVE, UI_ACCENT_TEAL,   UI_TEXT, 1);
    draw_button(378, 146, 116, 46, "热复位",  UI_CARD_ACTIVE, UI_ACCENT_BLUE,   UI_TEXT, 1);
    draw_button(502, 146, 116, 46, "WDT测试", UI_CARD_ACTIVE, UI_ACCENT_PURPLE, UI_TEXT, 1);
    draw_button(378, 200, 116, 46,
                (ss.sec_mode == SEC_MODE_NORMAL) ? "急停" : "解急停",
                (ss.sec_mode == SEC_MODE_NORMAL) ? UI_ACCENT_RED : UI_ACCENT_GREEN,
                COLOR_WHITE, COLOR_WHITE, 1);
    draw_button(502, 200, 116, 46, "采RNG",   UI_CARD_ACTIVE, UI_ACCENT_BLUE,   UI_TEXT, 1);

    lcd_fill_rect(vx(376), 252, 244, 24, UI_BG);
    lcd_draw_text(vx(378), 256, s_sec_toast, UI_ACCENT_GREEN, UI_BG, 1, 1);

#if (APP_MUTE_BUZZER_HW == 1)
    lcd_draw_text(vx(378), 284, "蜂鸣 (静音):", UI_MUTED, UI_CARD, 1, 1);
#else
    lcd_draw_text(vx(378), 284, "蜂鸣音效:", UI_MUTED, UI_CARD, 1, 1);
#endif
    static const char *snd_lbl[6] = { "0电", "1开", "2关", "3响", "4复", "5警" };
    for (int i = 0; i < 6; ++i) {
        int col = i % 3;
        int row = i / 3;
        draw_button(378 + col * 82, 308 + row * 56, 76, 48, snd_lbl[i],
                    UI_CARD_ACTIVE, UI_ACCENT_AMBER, UI_TEXT, 1);
    }
    draw_button(378, 424, 240, 36, "停蜂鸣", UI_CARD_ACTIVE, UI_ACCENT_RED, UI_TEXT, 1);
}

static void touch_safety_sec(int32_t px, int32_t py)
{
    SafetySnapshot ss;
    du_get_safety_snapshot(&ss);

    if (hit_vrect(px, py, 378, 92, 116, 46)) {
        du_test_inject_tmr_bitflip();
        du_req_beep_sound(BEEP_SND_DI);
        snprintf(s_sec_toast, sizeof(s_sec_toast), "TMR翻转OK");
    } else if (hit_vrect(px, py, 502, 92, 116, 46)) {
        du_req_sys_action(DU_ACT_REG_TAMPER);
        du_req_beep_sound(BEEP_SND_DI);
        snprintf(s_sec_toast, sizeof(s_sec_toast), "REG已篡改");
    } else if (hit_vrect(px, py, 378, 146, 116, 46)) {
        du_req_sys_action(DU_ACT_SOFT_RESET);
    } else if (hit_vrect(px, py, 502, 146, 116, 46)) {
        if (APP_ENABLE_WDT) {
            du_req_sys_action(DU_ACT_WDT_IWDG_TEST);
            snprintf(s_sec_toast, sizeof(s_sec_toast), "IWDG 2s复位");
        } else {
            snprintf(s_sec_toast, sizeof(s_sec_toast), "Debug关WDT");
        }
    } else if (hit_vrect(px, py, 378, 200, 116, 46)) {
        if (ss.sec_mode == SEC_MODE_NORMAL) {
            du_emergency_stop_all(1U);
            snprintf(s_sec_toast, sizeof(s_sec_toast), "急停已锁止");
        } else {
            du_write_sec_mode(SEC_MODE_NORMAL);
            du_write_beep_mode(BEEP_MODE_OFF);
            du_req_beep_stop();
            snprintf(s_sec_toast, sizeof(s_sec_toast), "急停已解除");
        }
    } else if (hit_vrect(px, py, 502, 200, 116, 46)) {
        du_req_sys_action(DU_ACT_RNG_SAMPLE);
        du_req_beep_sound(BEEP_SND_DI);
        snprintf(s_sec_toast, sizeof(s_sec_toast), "已采RNG");
    } else if (hit_vrect(px, py, 378, 424, 240, 36)) {
        du_write_beep_mode(BEEP_MODE_OFF);
        du_req_beep_stop();
        snprintf(s_sec_toast, sizeof(s_sec_toast), "蜂鸣静音");
    } else {
        for (int i = 0; i < 6; ++i) {
            int col = i % 3;
            int row = i / 3;
            if (hit_vrect(px, py, 378 + col * 82, 308 + row * 56, 76, 48)) {
                du_write_beep_mode(BEEP_MODE_OFF);
                du_req_beep_sound((uint8_t)i);
                snprintf(s_sec_toast, sizeof(s_sec_toast), "音效 #%d", i);
                break;
            }
        }
    }
    draw_safety_sec_dyn();
}

/* ==================== Main UI Dispatch ==================== */
void ui_app_init(void)
{
    memset(&s_ts, 0, sizeof(s_ts));
    snprintf(s_sec_toast, sizeof(s_sec_toast), "安全OK");
    for (uint8_t i = 0; i < TOUCH_MAX_POINTS; ++i) {
        s_paint_px[i] = -1;
        s_paint_py[i] = -1;
    }
    /* 左侧 1/4 保持纯黑不用 */
    lcd_fill_rect(0, 0, UI_X0, UI_H, COLOR_BLACK);
    g_ui_page = PAGE_HOME;
    s_need_full_redraw = 1U;
}

/* 全屏重绘当前页面并记录 DWT 周期耗时（供 HIL 性能基准采样） */
static void redraw_current_full(void)
{
    uint32_t t0 = du_get_cyccnt();
    draw_topbar_static();
    draw_topbar_dynamic();
    switch (g_ui_page) {
        case PAGE_HOME:        draw_home_full(); break;
        case PAGE_LED_BEEP:    draw_led_beep_full(); draw_led_beep_dyn(); break;
        case PAGE_MOTOR_SERVO: draw_motor_servo_full(); draw_motor_servo_dyn(); break;
        case PAGE_UART_IO:     draw_uart_io_full(); draw_uart_io_dyn(); break;
        case PAGE_KEY_7SEG:    draw_key_7seg_full(); draw_key_7seg_dyn(); break;
        case PAGE_ADC_TEMP:    draw_adc_temp_full(); draw_adc_temp_dyn(); break;
        case PAGE_PAINT_5PT:   draw_paint_full(); draw_paint_coords(); break;
        case PAGE_RTOS_SEM:    draw_rtos_full(); draw_rtos_dyn(); break;
        case PAGE_ALL_IN_ONE:  draw_all_in_one_full(); draw_all_in_one_dyn(); break;
        case PAGE_SAFETY_SEC:  draw_safety_sec_full(); draw_safety_sec_dyn(); break;
    }
    g_perf_full_redraw_cy = (uint32_t)(du_get_cyccnt() - t0);
    s_need_full_redraw = 0U;
    g_ui_frames++;
}

/* 派发单次点击事件（铁律：强制忽略左侧 1/4 黑屏区 px < UI_X0 的任何触摸） */
static void handle_click(int32_t px, int32_t py)
{
    if (px < UI_X0) {
        return;
    }

    if (py < 46) {
        if (g_ui_page != PAGE_HOME && hit_vrect(px, py, 0, 0, 92, 46)) {
            switch_page(PAGE_HOME);
        }
        return;
    }

    switch (g_ui_page) {
        case PAGE_HOME:        touch_home(px, py); break;
        case PAGE_LED_BEEP:    touch_led_beep(px, py); break;
        case PAGE_MOTOR_SERVO: touch_motor_servo(px, py); break;
        case PAGE_UART_IO:     touch_uart_io(px, py); break;
        case PAGE_KEY_7SEG:    touch_key_7seg(px, py); break;
        case PAGE_PAINT_5PT:   touch_paint_toolbar(px, py); break;
        case PAGE_RTOS_SEM:    touch_rtos(px, py); break;
        case PAGE_ALL_IN_ONE:  touch_all_in_one(px, py); break;
        case PAGE_SAFETY_SEC:  touch_safety_sec(px, py); break;
        default: break;
    }
}

static uint32_t page_dirty_mask(UiPage p)
{
    switch (p) {
        case PAGE_LED_BEEP:    return DU_DOM_BIT(DU_DOM_LED) | DU_DOM_BIT(DU_DOM_BEEP);
        case PAGE_MOTOR_SERVO: return DU_DOM_BIT(DU_DOM_MOTOR);
        case PAGE_UART_IO:     return DU_DOM_BIT(DU_DOM_UART);
        case PAGE_KEY_7SEG:    return DU_DOM_BIT(DU_DOM_KEY);
        case PAGE_ADC_TEMP:    return DU_DOM_BIT(DU_DOM_ADC);
        case PAGE_RTOS_SEM:    return DU_DOM_BIT(DU_DOM_LED);
        case PAGE_ALL_IN_ONE:  return 0xFFFFFFFFUL & ~DU_DOM_BIT(DU_DOM_TOPBAR);
        case PAGE_SAFETY_SEC:  return DU_DOM_BIT(DU_DOM_SEC);
        default:               return 0U;
    }
}

static uint8_t page_is_dirty(const LabSnapshot *ls, uint32_t now)
{
    if (s_force_page_dyn) {
        s_force_page_dyn = 0U;
        (void)du_consume_ui_dirty(page_dirty_mask(g_ui_page));
        return 1U;
    }
    uint32_t mask = page_dirty_mask(g_ui_page);
    uint8_t hit = (du_consume_ui_dirty(mask) != 0U) ? 1U : 0U;
    if (g_ui_page == PAGE_LED_BEEP && ls->sw_running) return 1U;
    if (g_ui_page == PAGE_UART_IO && ls->uart_dirty) return 1U;
    if (g_ui_page == PAGE_RTOS_SEM || g_ui_page == PAGE_ALL_IN_ONE) {
        uint32_t sec = now / 1000UL;
        uint32_t ctx = g_rtos_ctx_switches;
        if (sec != s_last_rtos_sec || ctx != s_last_rtos_ctx) {
            s_last_rtos_sec = sec;
            s_last_rtos_ctx = ctx;
            return 1U;
        }
    }
    return hit;
}

void ui_app_step(void)
{
    if (g_unpriv_tamper_req) {
        uint8_t req = g_unpriv_tamper_req;
        g_unpriv_tamper_req = 0U;
        if (req == 1U) {
            /* Test F2: 非特权 Task_UI 故意越权直写 TIM3->CCR1，验证 MPU Region 4 硬件 MemManage 拦截 */
            *(volatile uint32_t *)0x40000434UL = 123UL;
        } else if (req == 2U) {
            /* Test H1: 非特权 Task_UI 尝试改写 .kpriv 中的 TCB control_val 提权，验证 Region 5 拦截 */
            *(volatile uint32_t *)&g_rtos_tasks[1].control_val = 0x02UL;
        } else if (req == 3U) {
            /* Test H2: 非特权 Task_UI 通过 SVC 传入内核地址（混淆代理），验证内核校验拒绝 */
            du_get_lab_snapshot((LabSnapshot *)&g_rtos_tasks[0]);
        } else if (req == 4U) {
            /* Test H3: 非特权 Task_UI 故意写当前任务自身栈底 32B Guard，验证 Region 7 硬件栈溢出捕获 */
            *(volatile uint32_t *)g_rtos_curr->stack_base = 0xDEADBEEFUL;
        } else if (req == 5U) {
            /* Test H4: 非特权 Task_UI 模拟任务挂死，验证任务存活看门狗触发安全停机与热恢复 */
            for (;;) {
                __asm volatile ("nop");
            }
        }
    }

    if (s_need_full_redraw) {
        redraw_current_full();
    }

    /* 从受保护数据单元影子区读取触摸坐标（绝不直接调用 Soft-I2C 硬件） */
    du_read_touch_state(&s_ts);

    uint32_t now = millis();
    uint8_t down = (s_ts.count > 0U) ? 1U : 0U;

    if (g_ui_page == PAGE_PAINT_5PT) {
        handle_paint_continuous();
    }

    if (down && !s_prev_down && (uint32_t)(now - s_last_click_ms) > 140U) {
        s_last_click_ms = now;
        handle_click(s_ts.pts[0].x, s_ts.pts[0].y);
        s_force_page_dyn = 1U;
    }

    if (down && g_ui_page == PAGE_MOTOR_SERVO && hit_vrect(s_ts.pts[0].x, s_ts.pts[0].y, 128, 106, 490, 34)) {
        LabSnapshot ls;
        du_get_lab_snapshot(&ls);
        int32_t pct = ((s_ts.pts[0].x - vx(128)) * 100) / 490;
        if (pct < 0) pct = 0;
        if (pct > 100) pct = 100;
        du_write_dc_motor(ls.dc_run, ls.dc_dir, (uint8_t)pct);
        s_force_page_dyn = 1U;
    }
    s_prev_down = down;

    LabSnapshot ls;
    du_get_lab_snapshot(&ls);

    if ((uint32_t)(now - s_last_topbar_ms) >= 250U) {
        s_last_topbar_ms = now;
        uint8_t cpu = g_rtos_cpu_usage_pct;
        uint32_t tb_dirty = du_consume_ui_dirty(DU_DOM_BIT(DU_DOM_TOPBAR));
#if (APP_ENABLE_UI_DIRTY_OPT == 1)
        if (tb_dirty || cpu != s_last_topbar_cpu || s_ts.count != s_last_topbar_tp) {
            s_last_topbar_cpu = cpu;
            s_last_topbar_tp  = s_ts.count;
            draw_topbar_dynamic();
        }
#else
        (void)tb_dirty;
        (void)cpu;
        draw_topbar_dynamic();
#endif
    }

    uint32_t refresh_ms = (g_ui_page == PAGE_ADC_TEMP || g_ui_page == PAGE_MOTOR_SERVO) ? 120U : 220U;
    if ((uint32_t)(now - s_last_refresh_ms) >= refresh_ms || (g_ui_page == PAGE_UART_IO && ls.uart_dirty)) {
        s_last_refresh_ms = now;
#if (APP_ENABLE_UI_DIRTY_OPT == 1)
        if (g_ui_page != PAGE_HOME && g_ui_page != PAGE_PAINT_5PT && !page_is_dirty(&ls, now)) {
            return;
        }
#endif
        switch (g_ui_page) {
            case PAGE_LED_BEEP:    draw_led_beep_dyn(); break;
            case PAGE_MOTOR_SERVO: draw_motor_servo_dyn(); break;
            case PAGE_UART_IO:     draw_uart_io_dyn(); break;
            case PAGE_KEY_7SEG:    draw_key_7seg_dyn(); break;
            case PAGE_ADC_TEMP:    draw_adc_temp_dyn(); break;
            case PAGE_RTOS_SEM:    draw_rtos_dyn(); break;
            case PAGE_ALL_IN_ONE:  draw_all_in_one_dyn(); break;
            case PAGE_SAFETY_SEC:  draw_safety_sec_dyn(); break;
            default: break;
        }
        g_ui_frames++;
    }
}
