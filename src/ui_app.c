/**
 * @file    ui_app.c
 * @brief   野火霸天虎 854x480 彩屏右 3/4 (640x480) 高安全电子密码控制器低像素极简 UI
 * @details 严格遵守：
 *          1. 左侧 1/4 [0..213] 保持纯黑不显示且屏蔽触摸，全部 UI 位于 UI_X0=214..853；
 *          2. 全部组件采用直边低像素矩形（命中 DMA2_Stream6 异步填充），静态按钮表驱动；
 *          3. 全部非 DMA 状态驻留 CCMRAM，SVC #4 指针参数严格走 Task_UI 活动栈；
 *          4. 保留底部 5 页直达 Tab 栏、局部脏缓存零闪烁刷新、防肩窥动态洗牌键盘、
 *             15s 输密超时清空、未解锁防拆配置拦截及 g_unpriv_tamper_req = 1..6 HIL 注入点。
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
extern volatile uint8_t g_unpriv_tamper_req;

#define UI_X0    214                          /* 右侧 UI 视口起始 X 坐标（左侧 0..213 恒黑屏蔽） */
#define UI_W     ((int32_t)LCD_WIDTH - UI_X0) /* 右侧 UI 视口宽度：640 px */
#define UI_H     ((int32_t)LCD_HEIGHT)        /* 右侧 UI 视口高度：480 px */
#define TOPBAR_H 44
#define TABBAR_Y 434

/* 全部 UI 运行态与局部绘图缓存驻留 CCMRAM（零主 SRAM 占用；s_ts 改为栈局部） */
APP_CCM_BSS volatile UiPage   g_ui_page;
APP_CCM_BSS volatile uint32_t g_ui_frames;
APP_CCM_BSS volatile uint8_t  g_demo_active;
APP_CCM_BSS __attribute__((used)) volatile uint32_t g_perf_full_redraw_cy;

APP_CCM_BSS static uint8_t  s_need_full_redraw;
APP_CCM_BSS static uint8_t  s_force_page_dyn;
APP_CCM_BSS static uint32_t s_last_refresh_ms;
APP_CCM_BSS static uint32_t s_last_topbar_ms;
APP_CCM_BSS static uint8_t  s_last_topbar_cpu;
APP_CCM_BSS static uint8_t  s_last_topbar_tp;
APP_CCM_BSS static uint32_t s_last_rtos_sec;
APP_CCM_BSS static uint32_t s_last_rtos_ctx;
APP_CCM_BSS static uint16_t s_last_v_state;
APP_CCM_BSS static uint16_t s_last_v_sec;

APP_CCM_BSS static char     s_last_seg_drawn[9];
APP_CCM_BSS static uint16_t s_last_banner_state;
APP_CCM_BSS static uint16_t s_last_banner_rem;
APP_CCM_BSS static uint8_t  s_last_rand_btn;
APP_CCM_BSS static uint16_t s_prev_v_state_ui;
APP_CCM_BSS static uint8_t  s_last_passwd_unlocked;
APP_CCM_BSS static uint8_t  s_last_passwd_step;
APP_CCM_BSS static uint16_t s_env_last_cfg;
APP_CCM_BSS static uint8_t  s_env_last_open;
APP_CCM_BSS static uint8_t  s_env_last_relay;
APP_CCM_BSS static uint8_t  s_env_last_dc;
APP_CCM_BSS static uint8_t  s_env_last_step;
APP_CCM_BSS static uint8_t  s_audit_force_logs;
APP_CCM_BSS static uint8_t  s_last_sec_mode_btn;
APP_CCM_BSS static uint8_t  s_sec_hl_row;       /* 0=无, 1=TMR行高亮, 2=REG行高亮 */
APP_CCM_BSS static uint8_t  s_sec_hl_drawn;     /* 上次已清底绘制的高亮状态 */
APP_CCM_BSS static uint8_t  s_sec_toast_dirty;  /* 安全页提示框脏标志（避免 4.5Hz 盲清频闪） */
APP_CCM_BSS static uint8_t  s_sec_reg_pending;  /* 等待 8 分片巡检完成 REG 自愈确认 */
APP_CCM_BSS static uint32_t s_sec_hl_until_ms;
APP_CCM_BSS static uint32_t s_sec_reg_base;

APP_CCM_BSS static uint8_t  s_prev_down;
APP_CCM_BSS static uint32_t s_last_click_ms;

APP_CCM_BSS static char     s_pin_buf[5];
APP_CCM_BSS static uint8_t  s_pin_len;
APP_CCM_BSS static uint32_t s_pin_last_key_ms;
APP_CCM_BSS static uint8_t  s_pad_digits[10];

APP_CCM_BSS static char     s_chg_old[5];
APP_CCM_BSS static char     s_chg_new1[5];
APP_CCM_BSS static uint8_t  s_chg_step; /* 0=输原密, 1=输新密, 2=再次确认 */

APP_CCM_BSS static char     s_vault_toast[40];
APP_CCM_BSS static char     s_sec_toast[40];
APP_CCM_BSS static char     s_chg_toast[40];
APP_CCM_BSS static char     s_env_toast[40];

/* ==================== 基础绘图、表驱动按钮与坐标辅助 ==================== */
typedef struct {
    int16_t     x, y, w, h;
    uint16_t    fill, border, fg;
    const char *label;
} UiBtnSpec;

static inline int32_t vx(int32_t x) { return UI_X0 + x; }

static inline uint8_t hit_vrect(int32_t px, int32_t py, int32_t x, int32_t y, int32_t w, int32_t h)
{
    int32_t sx = UI_X0 + x;
    return (px >= sx && px < (sx + w) && py >= y && py < (y + h)) ? 1U : 0U;
}

static void draw_button(int32_t x, int32_t y, int32_t w, int32_t h,
                        const char *label, uint16_t fill, uint16_t border, uint16_t fg, uint8_t scale)
{
    int32_t sx = vx(x);
    lcd_fill_rect(sx, y, w, h, fill);
    lcd_draw_rect(sx, y, w, h, border);
    lcd_draw_text_centered(sx, y, w, h, label, fg, fill, scale);
}

static void draw_btn_list(const UiBtnSpec *btns, uint8_t n)
{
    for (uint8_t i = 0U; i < n; ++i) {
        draw_button(btns[i].x, btns[i].y, btns[i].w, btns[i].h,
                    btns[i].label, btns[i].fill, btns[i].border, btns[i].fg, 1U);
    }
}

static void draw_banner(int32_t x, int32_t y, int32_t w, int32_t h,
                        const char *txt, uint16_t bg, uint16_t fg, uint16_t border_col, uint8_t has_border)
{
    int32_t sx = vx(x);
    lcd_fill_rect(sx, y, w, h, bg);
    if (has_border) lcd_draw_rect(sx, y, w, h, border_col);
    lcd_draw_text_centered(sx, y, w, h, txt, fg, bg, 1U);
}

static void draw_toast(int32_t x, int32_t y, int32_t w, int32_t h, const char *txt, uint16_t fg)
{
    lcd_fill_rect(vx(x), y, w, h, UI_BG);
    lcd_draw_text_centered(vx(x), y, w, h, txt, fg, UI_BG, 1U);
}

static void draw_card(int32_t x, int32_t y, int32_t w, int32_t h, const char *title, uint16_t accent)
{
    int32_t sx = vx(x);
    lcd_fill_rect(sx, y, w, h, UI_CARD);
    lcd_draw_rect(sx, y, w, h, UI_BORDER);
    lcd_fill_rect(sx + 8, y + 8, 4, 18, accent);
    lcd_draw_text(sx + 18, y + 10, title, UI_TEXT, UI_CARD, 1U);
}

static void draw_page_bg_cards(const char *t_l, int32_t w_l, uint16_t a_l,
                               const char *t_r, int32_t x_r, int32_t w_r, uint16_t a_r)
{
    lcd_fill_rect(vx(0), TOPBAR_H, UI_W, TABBAR_Y - TOPBAR_H, UI_BG);
    draw_card(10,  52, w_l, 374, t_l, a_l);
    draw_card(x_r, 52, w_r, 374, t_r, a_r);
}

static void pin_wipe(char *buf, uint32_t len)
{
    for (uint32_t i = 0U; i < len; ++i) {
        ((volatile char *)buf)[i] = '\0';
    }
}

static void pin_clear_input(void)
{
    pin_wipe(s_pin_buf, sizeof(s_pin_buf));
    s_pin_len = 0U;
    s_pin_last_key_ms = 0U;
}

static void pad_reset_order(void)
{
    static const uint8_t def[10] = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 0 };
    memcpy(s_pad_digits, def, sizeof(def));
}

/* 基于内核 RNG 快照与 DWT 周期计数执行 Fisher-Yates 动态键盘洗牌（防肩窥） */
static void pad_shuffle_digits(void)
{
    SafetySnapshot ss;
    du_get_safety_snapshot(&ss);
    uint32_t r = ss.rng_last ^ du_get_cyccnt() ^ (millis() * 2654435761UL);
    for (int i = 9; i > 0; --i) {
        r ^= r << 13; r ^= r >> 17; r ^= r << 5;
        int j = (int)(r % (uint32_t)(i + 1));
        uint8_t tmp = s_pad_digits[i];
        s_pad_digits[i] = s_pad_digits[j];
        s_pad_digits[j] = tmp;
    }
    du_req_sys_action(DU_ACT_RNG_SAMPLE);
}

static void reset_ui_draw_cache(void)
{
    s_last_seg_drawn[0]    = '\0';
    s_last_banner_state    = 0xFFFFU;
    s_last_banner_rem      = 0xFFFFU;
    s_last_rand_btn        = 0xFFU;
    s_last_passwd_unlocked = 0xFFU;
    s_last_passwd_step     = 0xFFU;
    s_env_last_cfg         = 0xFFFFU;
    s_env_last_open        = 0xFFU;
    s_env_last_relay       = 0xFFU;
    s_env_last_dc          = 0xFFU;
    s_env_last_step        = 0xFFU;
    s_audit_force_logs     = 1U;
    s_last_sec_mode_btn    = 0xFFU;
    s_sec_hl_row           = 0U;
    s_sec_hl_drawn         = 0xFFU;
    s_sec_toast_dirty      = 1U;
    s_sec_reg_pending      = 0U;
}

static void switch_page(UiPage p)
{
    g_ui_page = p;
    pin_clear_input();
    if (p == PAGE_PASSWD) {
        s_chg_step = 0U;
        pin_wipe(s_chg_old, sizeof(s_chg_old));
        pin_wipe(s_chg_new1, sizeof(s_chg_new1));
    }
    s_need_full_redraw = 1U;
    s_force_page_dyn   = 1U;
    s_last_topbar_cpu  = 0xFFU;
    s_last_topbar_tp   = 0xFFU;
    s_last_rtos_sec    = 0xFFFFFFFFUL;
    s_last_rtos_ctx    = 0xFFFFFFFFUL;
    s_last_v_state     = 0xFFFFU;
    s_last_v_sec       = 0xFFFFU;
    s_prev_v_state_ui  = 0xFFFFU;
    reset_ui_draw_cache();
}

/* ==================== 顶部状态栏 (y=0..44) 与底部 5 页 Tab 栏 (y=434..478) ==================== */
static const char *page_title(UiPage p)
{
    static const char *const titles[5] = {
        "F407 安全密码控制器",
        "改密与远程鉴权",
        "防拆与权限联锁",
        "审计日志与任务",
        "安全监控与注入"
    };
    return (p <= PAGE_SAFETY_SEC) ? titles[p] : "F407 VAULT";
}

static const char *vault_state_str(VaultState s)
{
    switch (s) {
        case VAULT_LOCKED:   return "已上锁布防";
        case VAULT_UNLOCKED: return "已鉴权开锁";
        case VAULT_LOCKOUT:  return "错密锁定中";
        case VAULT_ALARM:    return "告警锁闭态";
        default:             return "异常锁闭";
    }
}

static uint16_t vault_state_color(VaultState s)
{
    switch (s) {
        case VAULT_UNLOCKED: return UI_ACCENT_GREEN;
        case VAULT_LOCKOUT:  return UI_ACCENT_AMBER;
        case VAULT_ALARM:    return UI_ACCENT_RED;
        default:             return UI_ACCENT_BLUE;
    }
}

static uint16_t vault_banner_fill(VaultState s)
{
    switch (s) {
        case VAULT_UNLOCKED: return UI_FILL_GREEN;
        case VAULT_LOCKOUT:  return UI_FILL_AMBER;
        case VAULT_ALARM:    return UI_FILL_RED;
        default:             return UI_FILL_BLUE;
    }
}

static void draw_topbar_static(void)
{
    lcd_fill_rect(vx(0), 0, UI_W, 42, UI_TOPBAR);
    lcd_fill_rect(vx(0), 42, UI_W, 2, UI_ACCENT_BLUE);
    lcd_draw_text(vx(12), 13, page_title(g_ui_page), UI_TEXT, UI_TOPBAR, 1U);
}

static void draw_topbar_dynamic(const LabSnapshot *ls, uint8_t tp_cnt)
{
    char buf[32];
    int16_t t10  = ls->temp_x10_c;
    int16_t tabs = (t10 >= 0) ? t10 : (int16_t)(-t10);
    snprintf(buf, sizeof(buf), "%2d.%dC CPU:%2u%% TP:%u",
             t10 / 10, tabs % 10, (unsigned)g_rtos_cpu_usage_pct, (unsigned)tp_cnt);
    lcd_draw_text(vx(UI_W - 166), 13, buf, UI_ACCENT_TEAL, UI_TOPBAR, 1U);
}

static void draw_tabbar(void)
{
    static const char *const tabs[5] = { "密码锁", "改密", "防拆控", "审计", "安全测" };
    lcd_fill_rect(vx(0), TABBAR_Y, UI_W, UI_H - TABBAR_Y, UI_TOPBAR);
    lcd_fill_rect(vx(0), TABBAR_Y, UI_W, 2, UI_BORDER);
    for (int i = 0; i < 5; ++i) {
        uint8_t act = ((int)g_ui_page == i);
        draw_button(8 + i * 126, TABBAR_Y + 6, 120, 34, tabs[i],
                    act ? UI_FILL_BLUE : UI_CARD,
                    act ? UI_ACCENT_BLUE : UI_BORDER,
                    act ? COLOR_WHITE : UI_TEXT, 1U);
    }
}

/* ==================== 共享 8 位七段数码管与 4x4 密码键盘 ==================== */
static void draw_8seg_cached(int32_t x, int32_t y, int32_t total_w, int32_t h, const char *txt8, uint16_t on_col)
{
    uint8_t diff = 0U;
    for (uint8_t i = 0U; i < 8U; ++i) {
        if (txt8[i] != s_last_seg_drawn[i]) { diff = 1U; break; }
    }
    if (!diff) return;
    memcpy(s_last_seg_drawn, txt8, 9U);
    int32_t dw = (total_w - 7 * 4) / 8;
    for (int i = 0; i < 8; ++i) {
        char ch = txt8[i] ? txt8[i] : ' ';
        lcd_draw_7seg_char(vx(x + i * (dw + 4)), y, dw, h, ch, on_col, RGB565(30, 35, 45), RGB565(12, 16, 24));
    }
}

static void draw_keypad(int32_t kx, int32_t ky, const char *ok_lbl)
{
    const int32_t bw = 86, bh = 54, gx = 8, gy = 8;
    char lbl[4];
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            snprintf(lbl, sizeof(lbl), "%u", (unsigned)s_pad_digits[r * 3 + c]);
            draw_button(kx + c * (bw + gx), ky + r * (bh + gy), bw, bh, lbl,
                        UI_CARD_ACTIVE, UI_BORDER, UI_TEXT, 2U);
        }
    }
    draw_button(kx,                 ky + 3 * (bh + gy), bw, bh, "清空", UI_CARD_ACTIVE, UI_ACCENT_AMBER, UI_ACCENT_AMBER, 1U);
    snprintf(lbl, sizeof(lbl), "%u", (unsigned)s_pad_digits[9]);
    draw_button(kx + (bw + gx),     ky + 3 * (bh + gy), bw, bh, lbl,    UI_CARD_ACTIVE, UI_BORDER,       UI_TEXT,         2U);
    draw_button(kx + 2 * (bw + gx), ky + 3 * (bh + gy), bw, bh, "退格", UI_CARD_ACTIVE, UI_ACCENT_BLUE,  UI_TEXT,         1U);

    int32_t by = ky + 4 * (bh + gy) + 2;
    draw_button(kx,       by, 134, 52, ok_lbl, UI_FILL_GREEN,  UI_ACCENT_GREEN, COLOR_WHITE, 1U);
    draw_button(kx + 142, by, 64,  52, "洗牌", UI_CARD_ACTIVE, UI_ACCENT_TEAL,  UI_TEXT,     1U);
    draw_button(kx + 212, by, 62,  52, "消警", UI_CARD_ACTIVE, UI_ACCENT_RED,   UI_TEXT,     1U);
}

/* 返回值: 0..9=数字, 10=清空, 11=退格, 12=确认, 13=洗牌, 14=消警, -1=未命中 */
static int hit_keypad(int32_t px, int32_t py, int32_t kx, int32_t ky)
{
    const int32_t bw = 86, bh = 54, gx = 8, gy = 8;
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            if (hit_vrect(px, py, kx + c * (bw + gx), ky + r * (bh + gy), bw, bh)) {
                return (int)s_pad_digits[r * 3 + c];
            }
        }
    }
    if (hit_vrect(px, py, kx,                 ky + 3 * (bh + gy), bw, bh)) return 10;
    if (hit_vrect(px, py, kx + (bw + gx),     ky + 3 * (bh + gy), bw, bh)) return (int)s_pad_digits[9];
    if (hit_vrect(px, py, kx + 2 * (bw + gx), ky + 3 * (bh + gy), bw, bh)) return 11;

    int32_t by = ky + 4 * (bh + gy) + 2;
    if (hit_vrect(px, py, kx,       by, 134, 52)) return 12;
    if (hit_vrect(px, py, kx + 142, by, 64,  52)) return 13;
    if (hit_vrect(px, py, kx + 212, by, 62,  52)) return 14;
    return -1;
}

static void handle_keypad_common(int k, const char *ok_lbl, void (*on_submit)(void),
                                 char *toast, uint32_t toast_sz, uint8_t show_cnt_toast)
{
    if (k >= 0 && k <= 12) {
        VaultSnapshot vs_ext;
        du_get_vault_snapshot(&vs_ext);
        if (vs_ext.state == VAULT_UNLOCKED) {
            du_vault_extend_unlock(millis()); /* 输入过程自动续期防止中途回锁 */
        }
    }
    if (k >= 0 && k <= 9) {
        if (s_pin_len < 4U) {
            s_pin_buf[s_pin_len++] = (char)('0' + k);
            s_pin_buf[s_pin_len]   = '\0';
            s_pin_last_key_ms      = millis();
            du_req_beep_sound(BEEP_SND_DI);
            if (show_cnt_toast) snprintf(toast, toast_sz, "已输入 %u/4 位", (unsigned)s_pin_len);
        }
    } else if (k == 10) {
        pin_clear_input();
        if (show_cnt_toast) snprintf(toast, toast_sz, "输入已清空");
    } else if (k == 11) {
        if (s_pin_len > 0U) {
            s_pin_buf[--s_pin_len] = '\0';
            s_pin_last_key_ms = millis();
        }
    } else if (k == 12) {
        on_submit();
    } else if (k == 13) {
        pad_shuffle_digits();
        draw_keypad(346, 94, ok_lbl);
        if (show_cnt_toast) snprintf(toast, toast_sz, "键位已洗牌");
    } else if (k == 14) {
        du_write_beep_mode(BEEP_MODE_OFF);
        du_req_beep_stop();
        if (show_cnt_toast) snprintf(toast, toast_sz, "警报已静音");
    }
}

/* ==================== PAGE 0: 密码锁控主面板 ==================== */
static void draw_vault_full(void)
{
    static const UiBtnSpec btns[2] = {
        { 20,  284, 94, 52, UI_CARD_ACTIVE, UI_ACCENT_BLUE, UI_TEXT,     "立即上锁" },
        { 222, 284, 94, 52, UI_FILL_RED,    UI_ACCENT_RED,  COLOR_WHITE, "急停锁"   },
    };
    draw_page_bg_cards("门锁状态与显示", 316, UI_ACCENT_BLUE, "4x4 安全键盘", 336, 294, UI_ACCENT_TEAL);
    draw_btn_list(btns, 2U);
    lcd_draw_text_centered(vx(20), 392, 296, 22, "默认PIN:4070 | K1锁 K1+K2急停", UI_MUTED, UI_CARD, 1U);
    draw_keypad(346, 94, "确认开锁");
}

__attribute__((noinline)) static void draw_vault_dyn(const LabSnapshot *ls, const VaultSnapshot *vs)
{
    if (s_prev_v_state_ui == (uint16_t)VAULT_UNLOCKED && vs->state == VAULT_LOCKED) {
        snprintf(s_vault_toast, sizeof(s_vault_toast), "已超时自动上锁");
    } else if (s_prev_v_state_ui == (uint16_t)VAULT_LOCKOUT && vs->state == VAULT_LOCKED) {
        snprintf(s_vault_toast, sizeof(s_vault_toast), "锁定解除请输密");
    }
    s_prev_v_state_ui = (uint16_t)vs->state;

    uint16_t scol = vault_state_color(vs->state);
    uint16_t rem = (vs->state == VAULT_UNLOCKED) ? vs->unlock_rem_s
                 : (vs->state == VAULT_LOCKOUT)  ? vs->lockout_rem_s : 0U;
    if ((uint16_t)vs->state != s_last_banner_state || rem != s_last_banner_rem) {
        s_last_banner_state = (uint16_t)vs->state;
        s_last_banner_rem   = rem;
        char banner[32];
        if (vs->state == VAULT_UNLOCKED || vs->state == VAULT_LOCKOUT) {
            snprintf(banner, sizeof(banner), "%s %us", vault_state_str(vs->state), (unsigned)rem);
        } else {
            snprintf(banner, sizeof(banner), "%s", vault_state_str(vs->state));
        }
        draw_banner(20, 90, 296, 48, banner, vault_banner_fill(vs->state), COLOR_WHITE, scol, 1U);
        s_last_seg_drawn[0] = '\0';
    }

    char seg[9];
    if (s_pin_len > 0U) {
        memset(seg, '-', 8U);
        for (uint8_t i = 0U; i < s_pin_len && i < 4U; ++i) seg[4U + i] = '*';
        seg[8] = '\0';
    } else {
        memcpy(seg, ls->seg_buf, 9U);
    }
    draw_8seg_cached(20, 150, 296, 56, seg, scol);

    char buf[44];
    snprintf(buf, sizeof(buf), "锁舌:%3u° 继电:%s 错:%u/3  ",
             (unsigned)ls->servo_angle, ls->relay_on ? "通" : "断", (unsigned)vs->fails);
    lcd_draw_text(vx(20), 220, buf, UI_TEXT, UI_CARD, 1U);

    snprintf(buf, sizeof(buf), "门磁:%s 防拆:%02X 键:%s  ",
             vs->door_blocked ? "开" : "闭",
             (unsigned)vs->tamper_flags,
             (vs->cfg_flags & VAULT_CFG_RAND_PAD) ? "乱序" : "顺序");
    lcd_draw_text(vx(20), 248, buf,
                  (vs->tamper_flags || vs->door_blocked) ? UI_ACCENT_AMBER : UI_MUTED, UI_CARD, 1U);

    uint8_t rand_on = (vs->cfg_flags & VAULT_CFG_RAND_PAD) ? 1U : 0U;
    if (rand_on != s_last_rand_btn) {
        s_last_rand_btn = rand_on;
        draw_button(121, 284, 94, 52, rand_on ? "随机:开" : "随机:关",
                    rand_on ? UI_FILL_TEAL : UI_CARD_ACTIVE, UI_ACCENT_TEAL,
                    rand_on ? COLOR_WHITE : UI_TEXT, 1U);
    }
    draw_toast(20, 352, 296, 30, s_vault_toast, UI_ACCENT_GREEN);
}

static void submit_vault_pin(void)
{
    if (s_pin_len != 4U) {
        snprintf(s_vault_toast, sizeof(s_vault_toast), "请输入4位密码");
        return;
    }
    /* 经当前 Task_UI 栈副本传给 SVC #4（满足 rtos_svc_user_read_ok 校验，防 .ccmbss 拒止） */
    char pin_stk[5];
    memcpy(pin_stk, s_pin_buf, sizeof(pin_stk));
    pin_stk[4] = '\0';
    VaultVerifyRes r = du_vault_verify_pin(pin_stk, millis());
    pin_wipe(pin_stk, sizeof(pin_stk));
    pin_clear_input();

    VaultSnapshot vs;
    du_get_vault_snapshot(&vs);
    if (vs.cfg_flags & VAULT_CFG_RAND_PAD) {
        pad_shuffle_digits();
        draw_keypad(346, 94, "确认开锁");
    }

    if (r == VAULT_RES_OK) {
        snprintf(s_vault_toast, sizeof(s_vault_toast), "开锁成功 (30s回锁)");
    } else if (r == VAULT_RES_LOCKED) {
        snprintf(s_vault_toast, sizeof(s_vault_toast), "错密锁定 %us", (unsigned)vs.lockout_rem_s);
    } else if (r == VAULT_RES_SEC_LOCKED) {
        snprintf(s_vault_toast, sizeof(s_vault_toast), "安全篡改已锁死");
    } else {
        snprintf(s_vault_toast, sizeof(s_vault_toast), "密码错误 (%u/3)", (unsigned)vs.fails);
    }
}

static void touch_vault(int32_t px, int32_t py)
{
    VaultSnapshot vs;
    LabSnapshot ls;
    du_get_vault_snapshot(&vs);

    if (hit_vrect(px, py, 20, 284, 94, 52)) {
        du_vault_lock(0U);
        pin_clear_input();
        du_get_vault_snapshot(&vs);
        s_prev_v_state_ui = (uint16_t)vs.state;
        snprintf(s_vault_toast, sizeof(s_vault_toast),
                 (vs.state == VAULT_LOCKOUT) ? "锁定中禁止操作"
               : (vs.state == VAULT_ALARM)   ? "告警请输密码解除" : "已安全上锁");
    } else if (hit_vrect(px, py, 121, 284, 94, 52)) {
        uint16_t nf = (uint16_t)(vs.cfg_flags ^ VAULT_CFG_RAND_PAD);
        du_vault_set_cfg(nf);
        if (nf & VAULT_CFG_RAND_PAD) pad_shuffle_digits();
        else                         pad_reset_order();
        draw_keypad(346, 94, "确认开锁");
        snprintf(s_vault_toast, sizeof(s_vault_toast), (nf & VAULT_CFG_RAND_PAD) ? "随机键盘开启" : "恢复标准键盘");
    } else if (hit_vrect(px, py, 222, 284, 94, 52)) {
        du_emergency_stop_all(1U);
        pin_clear_input();
        du_get_vault_snapshot(&vs);
        s_prev_v_state_ui = (uint16_t)vs.state;
        snprintf(s_vault_toast, sizeof(s_vault_toast), "已急停锁闭");
    } else {
        int k = hit_keypad(px, py, 346, 94);
        if (k >= 0) {
            handle_keypad_common(k, "确认开锁", submit_vault_pin, s_vault_toast, sizeof(s_vault_toast), 1U);
        }
    }
    du_get_lab_snapshot(&ls);
    du_get_vault_snapshot(&vs);
    draw_vault_dyn(&ls, &vs);
}

/* ==================== PAGE 1: 改密与远程鉴权 ==================== */
static void draw_passwd_full(void)
{
    static const UiBtnSpec btns[2] = {
        { 20,  358, 142, 50, UI_CARD_ACTIVE, UI_ACCENT_BLUE,  UI_TEXT, "生成挑战码" },
        { 174, 358, 142, 50, UI_CARD_ACTIVE, UI_ACCENT_AMBER, UI_TEXT, "重置步骤"   },
    };
    draw_page_bg_cards("口令修改与挑战码", 316, UI_ACCENT_AMBER, "密码输入键盘", 336, 294, UI_ACCENT_TEAL);
    lcd_draw_text(vx(20), 328, "禁全同/顺号弱口令", UI_MUTED, UI_CARD, 1U);
    draw_btn_list(btns, 2U);
    draw_keypad(346, 94, "确认步骤");
}

__attribute__((noinline)) static void draw_passwd_dyn(const VaultSnapshot *vs)
{
    static const char *const step_txt[3] = {
        "步骤1/3: 输入原4位密码",
        "步骤2/3: 输入新4位密码",
        "步骤3/3: 再输新密码确认"
    };
    SafetySnapshot ss;
    du_get_safety_snapshot(&ss);

    uint8_t unlocked = (vs->state == VAULT_UNLOCKED) ? 1U : 0U;
    if (unlocked != s_last_passwd_unlocked) {
        s_last_passwd_unlocked = unlocked;
        draw_banner(20, 92, 296, 34,
                    unlocked ? "权限已解锁,允许改密" : "请先在密码锁页解锁",
                    unlocked ? UI_FILL_GREEN : UI_FILL_RED,
                    COLOR_WHITE, unlocked ? UI_ACCENT_GREEN : UI_ACCENT_RED, 1U);
    }

    uint8_t step = (uint8_t)(s_chg_step % 3U);
    if (step != s_last_passwd_step) {
        s_last_passwd_step = step;
        lcd_fill_rect(vx(20), 140, 296, 20, UI_CARD);
        lcd_draw_text(vx(20), 142, step_txt[step], UI_ACCENT_AMBER, UI_CARD, 1U);
    }

    char mask[9];
    memset(mask, '-', 8U);
    for (uint8_t i = 0U; i < s_pin_len && i < 4U; ++i) mask[4U + i] = '*';
    mask[8] = '\0';
    draw_8seg_cached(20, 172, 296, 48, mask, UI_ACCENT_TEAL);

    draw_toast(20, 232, 296, 26, s_chg_toast, UI_ACCENT_GREEN);

    char buf[44];
    snprintf(buf, sizeof(buf), "串口鉴权:%s 错:%-2lu 锁:%u ",
             ss.uart_auth_ok ? "通过" : "未验",
             (unsigned long)ss.uart_auth_fails,
             (unsigned)ss.uart_locked);
    lcd_draw_text(vx(20), 274, buf, UI_TEXT, UI_CARD, 1U);

    snprintf(buf, sizeof(buf), "RNG:%08lX", (unsigned long)ss.rng_last);
    lcd_draw_text(vx(20), 302, buf, UI_ACCENT_BLUE, UI_CARD, 1U);
}

static void submit_passwd_step(void)
{
    VaultSnapshot vs;
    du_get_vault_snapshot(&vs);
    if (vs.state != VAULT_UNLOCKED) {
        pin_clear_input();
        snprintf(s_chg_toast, sizeof(s_chg_toast), "未解锁,禁止改密");
        return;
    }
    if (s_pin_len != 4U) {
        snprintf(s_chg_toast, sizeof(s_chg_toast), "请输入满4位数字");
        return;
    }
    if (s_chg_step == 0U) {
        memcpy(s_chg_old, s_pin_buf, 5U);
        pin_clear_input();
        s_pin_last_key_ms = millis();
        s_chg_step = 1U;
        snprintf(s_chg_toast, sizeof(s_chg_toast), "请输入新密码");
    } else if (s_chg_step == 1U) {
        memcpy(s_chg_new1, s_pin_buf, 5U);
        pin_clear_input();
        s_pin_last_key_ms = millis();
        s_chg_step = 2U;
        snprintf(s_chg_toast, sizeof(s_chg_toast), "请再次确认新密码");
    } else {
        uint8_t eq = 1U;
        for (uint8_t i = 0U; i < 5U; ++i) {
            if (s_chg_new1[i] != s_pin_buf[i]) { eq = 0U; break; }
        }
        if (!eq) {
            snprintf(s_chg_toast, sizeof(s_chg_toast), "两次新密不一致!");
        } else {
            char old_stk[5], new_stk[5];
            memcpy(old_stk, s_chg_old, sizeof(old_stk));
            memcpy(new_stk, s_pin_buf, sizeof(new_stk));
            old_stk[4] = '\0';
            new_stk[4] = '\0';
            VaultChangeRes r = du_vault_change_pin(old_stk, new_stk, millis());
            pin_wipe(old_stk, sizeof(old_stk));
            pin_wipe(new_stk, sizeof(new_stk));
            snprintf(s_chg_toast, sizeof(s_chg_toast),
                     (r == VAULT_CHG_OK)     ? "改密成功已落盘"
                   : (r == VAULT_CHG_WEAK)   ? "弱口令已拒绝"
                   : (r == VAULT_CHG_DENIED) ? "权限不足已拒绝" : "原密码错误!");
        }
        pin_clear_input();
        pin_wipe(s_chg_old, sizeof(s_chg_old));
        pin_wipe(s_chg_new1, sizeof(s_chg_new1));
        s_chg_step = 0U;
    }
}

static void touch_passwd(int32_t px, int32_t py)
{
    if (hit_vrect(px, py, 20, 358, 142, 50)) {
        du_req_sys_action(DU_ACT_CHALLENGE);
        snprintf(s_chg_toast, sizeof(s_chg_toast), "已发UID挑战码");
    } else if (hit_vrect(px, py, 174, 358, 142, 50)) {
        pin_clear_input();
        pin_wipe(s_chg_old, sizeof(s_chg_old));
        pin_wipe(s_chg_new1, sizeof(s_chg_new1));
        s_chg_step = 0U;
        snprintf(s_chg_toast, sizeof(s_chg_toast), "已重置改密流程");
    } else {
        int k = hit_keypad(px, py, 346, 94);
        if (k >= 0) {
            handle_keypad_common(k, "确认步骤", submit_passwd_step, s_chg_toast, sizeof(s_chg_toast), 0U);
        }
    }
    VaultSnapshot vs;
    du_get_vault_snapshot(&vs);
    draw_passwd_dyn(&vs);
}

/* ==================== PAGE 2: 防拆环境监测与权限联锁执行器 ==================== */
static void draw_env_lock_full(void)
{
    static const UiBtnSpec btns[7] = {
        { 20,  308, 92,  42, UI_CARD_ACTIVE, UI_ACCENT_TEAL,   UI_TEXT, "阈-5C"      },
        { 121, 308, 92,  42, UI_CARD_ACTIVE, UI_ACCENT_TEAL,   UI_TEXT, "阈+5C"      },
        { 222, 308, 94,  42, UI_CARD_ACTIVE, UI_ACCENT_RED,    UI_TEXT, "模拟撬门"   },
        { 20,  360, 142, 42, UI_CARD_ACTIVE, UI_ACCENT_PURPLE, UI_TEXT, "模拟红外锁" },
        { 346, 214, 86,  44, UI_CARD_ACTIVE, UI_ACCENT_BLUE,   UI_TEXT, "0°闭"       },
        { 440, 214, 86,  44, UI_CARD_ACTIVE, UI_ACCENT_GREEN,  UI_TEXT, "90°开"      },
        { 534, 214, 86,  44, UI_CARD_ACTIVE, UI_ACCENT_AMBER,  UI_TEXT, "180°"       },
    };
    draw_page_bg_cards("防拆与环境感知", 316, UI_ACCENT_TEAL, "权限联锁执行器", 336, 294, UI_ACCENT_AMBER);
    draw_btn_list(btns, 7U);
    lcd_draw_text(vx(346), 326, "步进机械闩:", UI_MUTED, UI_CARD, 1U);
}

__attribute__((noinline)) static void draw_env_lock_dyn(const LabSnapshot *ls, const VaultSnapshot *vs)
{
    char buf[44];
    int16_t t10 = ls->temp_x10_c;
    int16_t tabs = (t10 >= 0) ? t10 : (int16_t)(-t10);
    snprintf(buf, sizeof(buf), "温:%2d.%dC 阈:%2d.%dC  ",
             t10 / 10, tabs % 10, vs->temp_thr_x10 / 10,
             (vs->temp_thr_x10 >= 0 ? vs->temp_thr_x10 : -vs->temp_thr_x10) % 10);
    lcd_draw_text(vx(20), 90, buf, vs->temp_alert ? UI_ACCENT_RED : UI_TEXT, UI_CARD, 1U);

    snprintf(buf, sizeof(buf), "光:%4umV 供:%4umV  ", (unsigned)ls->aux_mv, (unsigned)ls->vdda_mv);
    lcd_draw_text(vx(20), 116, buf, vs->light_alert ? UI_ACCENT_AMBER : UI_ACCENT_TEAL, UI_CARD, 1U);

    /* 精简阶梯波示波器 (电位器 VR / 光敏 LS) */
    const int32_t sx = vx(20), sy = 144, sw = 296, sh = 104;
    lcd_fill_rect(sx, sy, sw, sh, UI_BG);
    lcd_draw_rect(sx, sy, sw, sh, UI_BORDER);
    uint16_t pw[DU_ADC_WAVE_LEN], lw[DU_ADC_WAVE_LEN];
    uint8_t head = 0U;
    du_read_adc_waves(pw, lw, &head);
    for (int i = 0; i < sw; i += 4) {
        int idx = ((int)head + (i * (int)DU_ADC_WAVE_LEN) / sw) % (int)DU_ADC_WAVE_LEN;
        int yp = sy + sh - 4 - ((int)pw[idx] * (sh - 8)) / 3600;
        int yl = sy + sh - 4 - ((int)lw[idx] * (sh - 8)) / 3600;
        if (yp < sy + 2) yp = sy + 2;
        if (yl < sy + 2) yl = sy + 2;
        lcd_fill_rect(sx + i, yp, 3, 3, UI_ACCENT_AMBER);
        lcd_fill_rect(sx + i, yl, 3, 3, UI_ACCENT_TEAL);
    }

    uint16_t cfg_bits = (uint16_t)(vs->cfg_flags & (VAULT_CFG_DOOR_TAMP | VAULT_CFG_LIGHT_TAMP | VAULT_CFG_AUTO_FAN));
    if (cfg_bits != s_env_last_cfg) {
        s_env_last_cfg = cfg_bits;
        uint8_t d = (cfg_bits & VAULT_CFG_DOOR_TAMP)  ? 1U : 0U;
        uint8_t l = (cfg_bits & VAULT_CFG_LIGHT_TAMP) ? 1U : 0U;
        uint8_t f = (cfg_bits & VAULT_CFG_AUTO_FAN)   ? 1U : 0U;
        draw_button(20,  258, 142, 42, d ? "门磁:开" : "门磁:关", d ? UI_FILL_BLUE  : UI_CARD_ACTIVE, d ? UI_ACCENT_BLUE  : UI_BORDER, COLOR_WHITE, 1U);
        draw_button(174, 258, 142, 42, l ? "光敏:开" : "光敏:关", l ? UI_FILL_AMBER : UI_CARD_ACTIVE, l ? UI_ACCENT_AMBER : UI_BORDER, COLOR_WHITE, 1U);
        draw_button(174, 360, 142, 42, f ? "温控:开" : "温控:关", f ? UI_FILL_GREEN : UI_CARD_ACTIVE, f ? UI_ACCENT_GREEN : UI_BORDER, COLOR_WHITE, 1U);
    }

    uint8_t open = (vs->state == VAULT_UNLOCKED) ? 1U : 0U;
    if (open != s_env_last_open) {
        s_env_last_open = open;
        draw_banner(346, 90, 274, 32,
                    open ? "已解锁:允许控制执行器" : "锁闭态:禁止越权控制",
                    open ? UI_FILL_GREEN : UI_FILL_RED,
                    COLOR_WHITE, open ? UI_ACCENT_GREEN : UI_ACCENT_RED, 1U);
    }

    uint8_t relay_on = ls->relay_on ? 1U : 0U;
    if (relay_on != s_env_last_relay) {
        s_env_last_relay = relay_on;
        draw_button(346, 134, 274, 48, relay_on ? "继电器供电: 通" : "继电器供电: 断",
                    relay_on ? UI_FILL_GREEN : UI_CARD_ACTIVE,
                    relay_on ? UI_ACCENT_GREEN : UI_BORDER, COLOR_WHITE, 1U);
    }

    snprintf(buf, sizeof(buf), "锁舌舵机: %3u°", (unsigned)ls->servo_angle);
    lcd_draw_text(vx(346), 192, buf, UI_TEXT, UI_CARD, 1U);

    uint8_t dc_run = ls->dc_run ? 1U : 0U;
    if (dc_run != s_env_last_dc) {
        s_env_last_dc = dc_run;
        draw_button(346, 270, 274, 46, dc_run ? "散热风机: 运行" : "散热风机: 停止",
                    dc_run ? UI_FILL_TEAL : UI_CARD_ACTIVE,
                    dc_run ? UI_ACCENT_TEAL : UI_BORDER, COLOR_WHITE, 1U);
    }

    uint8_t sdir = (uint8_t)ls->stepper_dir;
    if (sdir != s_env_last_step) {
        s_env_last_step = sdir;
        draw_button(346, 348, 86, 40, "正转", sdir == STEPPER_CW   ? UI_FILL_BLUE : UI_CARD_ACTIVE, sdir == STEPPER_CW   ? UI_ACCENT_BLUE : UI_BORDER, COLOR_WHITE, 1U);
        draw_button(440, 348, 86, 40, "停止", sdir == STEPPER_STOP ? UI_FILL_RED  : UI_CARD_ACTIVE, sdir == STEPPER_STOP ? UI_ACCENT_RED  : UI_BORDER, COLOR_WHITE, 1U);
        draw_button(534, 348, 86, 40, "反转", sdir == STEPPER_CCW  ? UI_FILL_BLUE : UI_CARD_ACTIVE, sdir == STEPPER_CCW  ? UI_ACCENT_BLUE : UI_BORDER, COLOR_WHITE, 1U);
    }

    draw_toast(346, 394, 274, 24, s_env_toast, UI_ACCENT_AMBER);
}

static void touch_env_lock(int32_t px, int32_t py)
{
    VaultSnapshot vs;
    LabSnapshot ls;
    du_get_vault_snapshot(&vs);
    du_get_lab_snapshot(&ls);

    if (hit_vrect(px, py, 20, 258, 142, 42) ||
        hit_vrect(px, py, 174, 258, 142, 42) ||
        hit_vrect(px, py, 20, 308, 92, 42) ||
        hit_vrect(px, py, 121, 308, 92, 42) ||
        hit_vrect(px, py, 174, 360, 142, 42)) {
        if (vs.state != VAULT_UNLOCKED) {
            du_req_beep_sound(BEEP_SND_DI);
            snprintf(s_env_toast, sizeof(s_env_toast), "拒绝:请先解锁!");
        } else {
            du_vault_extend_unlock(millis());
            if (hit_vrect(px, py, 20, 258, 142, 42)) {
                du_vault_set_cfg((uint16_t)(vs.cfg_flags ^ VAULT_CFG_DOOR_TAMP));
                snprintf(s_env_toast, sizeof(s_env_toast), "门磁防拆已切换");
            } else if (hit_vrect(px, py, 174, 258, 142, 42)) {
                du_vault_set_cfg((uint16_t)(vs.cfg_flags ^ VAULT_CFG_LIGHT_TAMP));
                snprintf(s_env_toast, sizeof(s_env_toast), "光敏防拆已切换");
            } else if (hit_vrect(px, py, 20, 308, 92, 42)) {
                du_vault_set_temp_thr((int16_t)(vs.temp_thr_x10 - 50));
                snprintf(s_env_toast, sizeof(s_env_toast), "温度阈值已下调");
            } else if (hit_vrect(px, py, 121, 308, 92, 42)) {
                du_vault_set_temp_thr((int16_t)(vs.temp_thr_x10 + 50));
                snprintf(s_env_toast, sizeof(s_env_toast), "温度阈值已上调");
            } else {
                du_vault_set_cfg((uint16_t)(vs.cfg_flags ^ VAULT_CFG_AUTO_FAN));
                snprintf(s_env_toast, sizeof(s_env_toast), "自动温控已切换");
            }
        }
    } else if (hit_vrect(px, py, 222, 308, 94, 42)) {
        du_vault_trigger_tamper(VAULT_TAMP_DOOR);
        periph_uart_log("ALM: ", "SIM DOOR TAMPER");
        snprintf(s_env_toast, sizeof(s_env_toast), "已触发门磁告警");
    } else if (hit_vrect(px, py, 20, 360, 142, 42)) {
        periph_ir_sim_code(0x45U);
        if (vs.state == VAULT_UNLOCKED) du_vault_lock(0U);
        snprintf(s_env_toast, sizeof(s_env_toast), "红外落锁已触发");
    } else if (px >= vx(346)) {
        if (vs.state != VAULT_UNLOCKED) {
            du_req_beep_sound(BEEP_SND_DI);
            snprintf(s_env_toast, sizeof(s_env_toast), "拒绝:请先解锁!");
        } else {
            du_vault_extend_unlock(millis());
            if (hit_vrect(px, py, 346, 134, 274, 48)) {
                du_write_relay(!ls.relay_on);
                snprintf(s_env_toast, sizeof(s_env_toast), ls.relay_on ? "继电器已断" : "继电器已通");
            } else if (hit_vrect(px, py, 346, 214, 86, 44)) {
                du_write_servo_angle(0U);
            } else if (hit_vrect(px, py, 440, 214, 86, 44)) {
                du_write_servo_angle(90U);
            } else if (hit_vrect(px, py, 534, 214, 86, 44)) {
                du_write_servo_angle(180U);
            } else if (hit_vrect(px, py, 346, 270, 274, 46)) {
                if (vs.cfg_flags & VAULT_CFG_AUTO_FAN) {
                    du_vault_set_cfg((uint16_t)(vs.cfg_flags & ~VAULT_CFG_AUTO_FAN));
                }
                du_write_dc_motor(!ls.dc_run, 0U, 70U);
                snprintf(s_env_toast, sizeof(s_env_toast), ls.dc_run ? "手动风机关" : "手动风机开");
            } else if (hit_vrect(px, py, 346, 348, 86, 40)) {
                du_write_stepper_dir(STEPPER_CW);
            } else if (hit_vrect(px, py, 440, 348, 86, 40)) {
                du_write_stepper_dir(STEPPER_STOP);
            } else if (hit_vrect(px, py, 534, 348, 86, 40)) {
                du_write_stepper_dir(STEPPER_CCW);
            }
        }
    }
    du_get_lab_snapshot(&ls);
    du_get_vault_snapshot(&vs);
    draw_env_lock_dyn(&ls, &vs);
}

/* ==================== PAGE 3: 安全审计日志与 RTOS 监控 ==================== */
static void draw_audit_full(void)
{
    static const UiBtnSpec btns[3] = {
        { 20,  364, 96, 44, UI_CARD_ACTIVE, UI_ACCENT_BLUE, UI_TEXT, "发状态" },
        { 124, 364, 96, 44, UI_CARD_ACTIVE, UI_ACCENT_TEAL, UI_TEXT, "挑战码" },
        { 228, 364, 98, 44, UI_CARD_ACTIVE, UI_ACCENT_RED,  UI_TEXT, "清日志" },
    };
    draw_page_bg_cards("USART1 安全审计日志", 326, UI_ACCENT_BLUE, "RTOS 任务与信号量", 346, 284, UI_ACCENT_PURPLE);
    draw_btn_list(btns, 3U);
}

__attribute__((noinline)) static void draw_audit_dyn(const LabSnapshot *ls)
{
    /* 审计日志接收缓冲放当前 Task_UI 栈（满足 SVC #4 用户写校验，零主 SRAM 增量） */
    char lines[DU_UART_LOG_LINES][DU_UART_LINE_LEN];
    uint8_t dirty = 0U;
    du_uart_read_logs(lines, &dirty, 1U);

    if (dirty || s_audit_force_logs) {
        s_audit_force_logs = 0U;
        lcd_fill_rect(vx(20), 90, 306, 240, UI_BG);
        lcd_draw_rect(vx(20), 90, 306, 240, UI_BORDER);
        for (uint8_t i = 0U; i < DU_UART_LOG_LINES; ++i) {
            if (lines[i][0]) {
                char line36[37];
                uint8_t j = 0U;
                while (j < 36U && lines[i][j] != '\0') {
                    line36[j] = lines[i][j];
                    j++;
                }
                line36[j] = '\0';
                uint16_t col = (line36[0] == 'A') ? UI_ACCENT_RED
                             : (line36[0] == 'W') ? UI_ACCENT_AMBER : UI_TEXT;
                lcd_draw_text(vx(26), 100 + i * 31, line36, col, UI_BG, 1U);
            }
        }
    }

    char buf[44];
    snprintf(buf, sizeof(buf), "RX:%-6lu TX:%-6lu",
             (unsigned long)ls->uart_rx_bytes, (unsigned long)ls->uart_tx_bytes);
    lcd_draw_text(vx(20), 338, buf, UI_MUTED, UI_CARD, 1U);

    snprintf(buf, sizeof(buf), "切换:%-7lu CPU:%2u%% ",
             (unsigned long)g_rtos_ctx_switches, (unsigned)g_rtos_cpu_usage_pct);
    lcd_draw_text(vx(356), 92, buf, UI_ACCENT_PURPLE, UI_CARD, 1U);

    for (uint8_t i = 0U; i < g_rtos_task_count && i < 6U; ++i) {
        const RtosTCB *t = &g_rtos_tasks[i];
        snprintf(buf, sizeof(buf), "%-9s P%u %s %2u%%",
                 t->name ? t->name : "?",
                 (unsigned)t->prio,
                 rtos_state_str(t->state),
                 (unsigned)rtos_task_stack_used_pct(i));
        lcd_draw_text(vx(356), 126 + i * 32, buf, UI_TEXT, UI_CARD, 1U);
    }

    snprintf(buf, sizeof(buf), "LED:%lu/%lu BP:%lu/%lu  ",
             (unsigned long)g_sem_led.post_total,  (unsigned long)g_sem_led.pend_total,
             (unsigned long)g_sem_beep.post_total, (unsigned long)g_sem_beep.pend_total);
    lcd_draw_text(vx(356), 334, buf, UI_ACCENT_TEAL, UI_CARD, 1U);
    snprintf(buf, sizeof(buf), "LCD DMA:%lu/%lu  ",
             (unsigned long)g_sem_lcd_dma.post_total, (unsigned long)g_sem_lcd_dma.pend_total);
    lcd_draw_text(vx(356), 366, buf, UI_MUTED, UI_CARD, 1U);
}

static void touch_audit(int32_t px, int32_t py)
{
    LabSnapshot ls;
    if (hit_vrect(px, py, 20, 364, 96, 44)) {
        VaultSnapshot vs;
        du_get_vault_snapshot(&vs);
        du_get_lab_snapshot(&ls);
        char resp[72];
        snprintf(resp, sizeof(resp), "STATUS VLT=%s T=%d.%dC CPU=%u%%\r\n",
                 (vs.state == VAULT_UNLOCKED) ? "OPEN" : "LOCK",
                 ls.temp_x10_c / 10,
                 (ls.temp_x10_c >= 0 ? ls.temp_x10_c : -ls.temp_x10_c) % 10,
                 (unsigned)g_rtos_cpu_usage_pct);
        periph_uart_send_str(resp);
        periph_uart_log("TX: ", "STATUS SENT");
        s_audit_force_logs = 1U;
    } else if (hit_vrect(px, py, 124, 364, 96, 44)) {
        du_req_sys_action(DU_ACT_CHALLENGE);
        s_audit_force_logs = 1U;
    } else if (hit_vrect(px, py, 228, 364, 98, 44)) {
        du_uart_clear_logs();
        s_audit_force_logs = 1U;
    }
    du_get_lab_snapshot(&ls);
    draw_audit_dyn(&ls);
}

/* ==================== PAGE 4: 安全监控与故障注入 ==================== */
static const char *reset_cause_str(BootResetCause c)
{
    static const char *const names[7] = { "冷POR", "冷CRC", "热SFT", "热PIN", "IWDG", "WWDG", "故障" };
    return (c <= RESET_CAUSE_WARM_FAULT) ? names[c] : "?";
}

static void draw_safety_sec_full(void)
{
    static const UiBtnSpec btns[6] = {
        { 378, 88,  116, 44, UI_CARD_ACTIVE, UI_ACCENT_AMBER,  UI_TEXT, "TMR翻转" },
        { 502, 88,  116, 44, UI_CARD_ACTIVE, UI_ACCENT_TEAL,   UI_TEXT, "篡改REG" },
        { 378, 138, 116, 44, UI_CARD_ACTIVE, UI_ACCENT_BLUE,   UI_TEXT, "热复位"  },
        { 502, 138, 116, 44, UI_CARD_ACTIVE, UI_ACCENT_PURPLE, UI_TEXT, "WDT测试" },
        { 502, 188, 116, 44, UI_CARD_ACTIVE, UI_ACCENT_RED,    UI_TEXT, "Flash篡" },
        { 378, 386, 240, 32, UI_CARD_ACTIVE, UI_ACCENT_RED,    UI_TEXT, "停蜂鸣"  },
    };
    draw_page_bg_cards("安全状态监控", 346, UI_ACCENT_RED, "故障注入/蜂鸣", 366, 264, UI_ACCENT_TEAL);
    lcd_draw_text(vx(20), 361, (APP_BUILD_DEBUG == 1) ? "Dbg-O0 禁WDT" : "Min-Oz 全保护", UI_ACCENT_AMBER, UI_CARD, 1U);
    draw_btn_list(btns, 6U);

#if (APP_MUTE_BUZZER_HW == 1)
    lcd_draw_text(vx(378), 266, "蜂鸣 (静音):", UI_MUTED, UI_CARD, 1U);
#else
    lcd_draw_text(vx(378), 266, "蜂鸣音效:", UI_MUTED, UI_CARD, 1U);
#endif
    static const char *const snd_lbl[6] = { "0电", "1开", "2关", "3响", "4复", "5警" };
    for (int i = 0; i < 6; ++i) {
        draw_button(378 + (i % 3) * 82, 288 + (i / 3) * 48, 76, 42, snd_lbl[i],
                    UI_CARD_ACTIVE, UI_ACCENT_AMBER, UI_TEXT, 1U);
    }
}

__attribute__((noinline)) static void draw_safety_sec_dyn(void)
{
    extern volatile uint32_t g_flash_crc_passes;
    extern volatile uint32_t g_flash_crc_fails;
    extern volatile uint32_t g_sec_rand_seq_ops;
    extern volatile uint32_t g_sec_rand_eq_a;
    extern volatile uint32_t g_sec_rand_eq_b;

    SafetySnapshot ss;
    du_get_safety_snapshot(&ss);
    uint32_t now = millis();
    if (s_sec_reg_pending && ss.reg_repairs > s_sec_reg_base) {
        s_sec_reg_pending = 0U;
        snprintf(s_sec_toast, sizeof(s_sec_toast), "REG已自愈! 共%lu项", (unsigned long)ss.reg_repairs);
        s_sec_toast_dirty = 1U;
        s_sec_hl_until_ms = now + 1000U;
    }
    uint8_t hl_act = (s_sec_hl_row && (int32_t)(s_sec_hl_until_ms - now) > 0) ? s_sec_hl_row : 0U;
    if (hl_act == 0U && s_sec_hl_row != 0U) {
        s_sec_hl_row = 0U;
        lcd_draw_rect(vx(378), 88, 116, 44, UI_ACCENT_AMBER);
        lcd_draw_rect(vx(502), 88, 116, 44, UI_ACCENT_TEAL);
    }
    uint8_t hl_changed = (hl_act != s_sec_hl_drawn) ? 1U : 0U;
    s_sec_hl_drawn = hl_act;

    char buf[54];
    int32_t y = 88;

    snprintf(buf, sizeof(buf), "启动:%s %-5s 态:%04X ",
             ss.is_warm_boot ? "热启" : "冷启", reset_cause_str(ss.reset_cause), (unsigned)ss.sec_mode);
    lcd_draw_text(vx(20), y, buf, ss.is_warm_boot ? UI_ACCENT_GREEN : UI_ACCENT_AMBER, UI_CARD, 1U); y += 27;

    snprintf(buf, sizeof(buf), "冷:%-3lu 热:%-3lu 故障:%-3lu ",
             (unsigned long)ss.cold_boot_cnt, (unsigned long)ss.warm_boot_cnt, (unsigned long)ss.fault_recover_cnt);
    lcd_draw_text(vx(20), y, buf, UI_TEXT, UI_CARD, 1U); y += 27;

    snprintf(buf, sizeof(buf), "RNG:%08lX (%lu/%lu)  ",
             (unsigned long)ss.rng_last, (unsigned long)ss.rng_samples, (unsigned long)ss.rng_fallbacks);
    lcd_draw_text(vx(20), y, buf, UI_ACCENT_BLUE, UI_CARD, 1U); y += 27;

    snprintf(buf, sizeof(buf), "MASK:%08lX J:%lu(%uus) ",
             (unsigned long)ss.dyn_mask, (unsigned long)ss.jitter_ops, (unsigned)ss.last_jitter_us);
    lcd_draw_text(vx(20), y, buf, UI_TEXT, UI_CARD, 1U); y += 27;

    uint16_t tmr_bg = (hl_act == 1U) ? UI_FILL_AMBER : UI_CARD;
    uint16_t tmr_fg = (hl_act == 1U) ? COLOR_WHITE   : UI_ACCENT_AMBER;
    if (hl_changed) lcd_fill_rect(vx(18), y - 2, 330, 20, tmr_bg);
    snprintf(buf, sizeof(buf), "TMR:%-4lu/%-2lu CRC:%-2lu ",
             (unsigned long)ss.tmr_repairs, (unsigned long)ss.tmr_unrecov, (unsigned long)ss.crc_repairs);
    lcd_draw_text(vx(20), y, buf, tmr_fg, tmr_bg, 1U); y += 27;

    uint16_t reg_bg = (hl_act == 2U) ? UI_FILL_TEAL : UI_CARD;
    uint16_t reg_fg = (hl_act == 2U) ? COLOR_WHITE  : UI_ACCENT_TEAL;
    if (hl_changed) lcd_fill_rect(vx(18), y - 2, 330, 20, reg_bg);
    snprintf(buf, sizeof(buf), "REG:%-6lu 修:%-3lu ",
             (unsigned long)ss.reg_refreshes, (unsigned long)ss.reg_repairs);
    lcd_draw_text(vx(20), y, buf, reg_fg, reg_bg, 1U); y += 27;

    snprintf(buf, sizeof(buf), "FCRC:%lu/%lu SEQ:%lu  ",
             (unsigned long)g_flash_crc_passes, (unsigned long)g_flash_crc_fails, (unsigned long)g_sec_rand_seq_ops);
    lcd_draw_text(vx(20), y, buf, g_flash_crc_fails ? UI_ACCENT_RED : UI_ACCENT_GREEN, UI_CARD, 1U); y += 27;

    snprintf(buf, sizeof(buf), "EQ:%lu/%lu CFI:%lu STK:%lu  ",
             (unsigned long)g_sec_rand_eq_a, (unsigned long)g_sec_rand_eq_b,
             (unsigned long)ss.cfi_fails, (unsigned long)ss.stack_fails);
    lcd_draw_text(vx(20), y, buf, UI_MUTED, UI_CARD, 1U); y += 27;

    snprintf(buf, sizeof(buf), "MPU:%s WDT:%s%s U:%s CSS:%lu ",
             APP_ENABLE_MPU ? "8" : "0",
             APP_ENABLE_WDT ? "I" : "-",
             APP_ENABLE_WWDG ? "W" : "",
             ss.priv_isolation_on ? "1" : "0",
             (unsigned long)ss.css_fallbacks);
    lcd_draw_text(vx(20), y, buf, UI_TEXT, UI_CARD, 1U); y += 27;

    snprintf(buf, sizeof(buf), "F:%u PC:%08lX A:%08lX ",
             (unsigned)ss.last_fault_type, (unsigned long)ss.last_fault_pc, (unsigned long)ss.last_fault_addr);
    lcd_draw_text(vx(20), y, buf, ss.last_fault_type ? UI_ACCENT_RED : UI_MUTED, UI_CARD, 1U);

    uint8_t is_norm = (ss.sec_mode == SEC_MODE_NORMAL) ? 1U : 0U;
    if (is_norm != s_last_sec_mode_btn) {
        s_last_sec_mode_btn = is_norm;
        draw_button(378, 188, 116, 44, is_norm ? "急停" : "解急停",
                    is_norm ? UI_FILL_RED : UI_FILL_GREEN,
                    is_norm ? UI_ACCENT_RED : UI_ACCENT_GREEN, COLOR_WHITE, 1U);
    }

    if (s_sec_toast_dirty) {
        s_sec_toast_dirty = 0U;
        lcd_fill_rect(vx(376), 238, 244, 22, UI_BG);
        lcd_draw_text(vx(378), 241, s_sec_toast, UI_ACCENT_GREEN, UI_BG, 1U);
    }
}

static void touch_safety_sec(int32_t px, int32_t py)
{
    SafetySnapshot ss;
    du_get_safety_snapshot(&ss);
    s_sec_toast_dirty = 1U;

    if (hit_vrect(px, py, 378, 88, 116, 44)) {
        du_test_inject_tmr_bitflip();
        du_get_safety_snapshot(&ss);
        snprintf(s_sec_toast, sizeof(s_sec_toast), "TMR自愈! 共%lu次", (unsigned long)ss.tmr_repairs);
        periph_uart_log("SEC: ", "TMR FLIP->FIXED");
        s_sec_hl_row      = 1U;
        s_sec_reg_pending = 0U;
        s_sec_hl_until_ms = millis() + 1000U;
        lcd_draw_rect(vx(378), 88, 116, 44, COLOR_WHITE);
        lcd_draw_rect(vx(502), 88, 116, 44, UI_ACCENT_TEAL);
    } else if (hit_vrect(px, py, 502, 88, 116, 44)) {
        s_sec_reg_base    = ss.reg_repairs;
        s_sec_reg_pending = 1U;
        du_req_sys_action(DU_ACT_REG_TAMPER);
        snprintf(s_sec_toast, sizeof(s_sec_toast), "REG篡改注入中...");
        periph_uart_log("SEC: ", "REG TAMPER->FIX");
        s_sec_hl_row      = 2U;
        s_sec_hl_until_ms = millis() + 1200U;
        lcd_draw_rect(vx(378), 88, 116, 44, UI_ACCENT_AMBER);
        lcd_draw_rect(vx(502), 88, 116, 44, COLOR_WHITE);
    } else if (hit_vrect(px, py, 378, 138, 116, 44)) {
        du_req_sys_action(DU_ACT_SOFT_RESET);
    } else if (hit_vrect(px, py, 502, 138, 116, 44)) {
        if (APP_ENABLE_WDT) {
            du_req_sys_action(DU_ACT_WDT_IWDG_TEST);
            snprintf(s_sec_toast, sizeof(s_sec_toast), "IWDG 2s复位");
        } else {
            snprintf(s_sec_toast, sizeof(s_sec_toast), "Debug关WDT");
        }
    } else if (hit_vrect(px, py, 378, 188, 116, 44)) {
        if (ss.sec_mode == SEC_MODE_NORMAL) {
            du_emergency_stop_all(1U);
            snprintf(s_sec_toast, sizeof(s_sec_toast), "急停已锁止");
        } else {
            du_vault_reset_alarm_demo();
            snprintf(s_sec_toast, sizeof(s_sec_toast), "已解急停");
        }
    } else if (hit_vrect(px, py, 502, 188, 116, 44)) {
        du_req_sys_action(DU_ACT_FLASH_TAMPER);
        snprintf(s_sec_toast, sizeof(s_sec_toast), "已注Flash篡");
    } else if (hit_vrect(px, py, 378, 386, 240, 32)) {
        du_write_beep_mode(BEEP_MODE_OFF);
        du_req_beep_stop();
        snprintf(s_sec_toast, sizeof(s_sec_toast), "蜂鸣静音");
    } else {
        for (int i = 0; i < 6; ++i) {
            if (hit_vrect(px, py, 378 + (i % 3) * 82, 288 + (i / 3) * 48, 76, 42)) {
                du_write_beep_mode(BEEP_MODE_OFF);
                du_req_beep_sound((uint8_t)i);
                snprintf(s_sec_toast, sizeof(s_sec_toast), "音效 #%d", i);
                break;
            }
        }
    }
    draw_safety_sec_dyn();
}

/* ==================== UI 主调度入口 ==================== */
void ui_app_init(void)
{
    VaultSnapshot vs_init;
    du_get_vault_snapshot(&vs_init);
    /* 关键修复：s_pad_digits 迁入 .ccmbss 后开机清零，须先恢复 0..9 标准序列再按配置洗牌 */
    pad_reset_order();
    if (vs_init.cfg_flags & VAULT_CFG_RAND_PAD) pad_shuffle_digits();
    snprintf(s_vault_toast, sizeof(s_vault_toast), "请输入密码解锁");
    snprintf(s_chg_toast,   sizeof(s_chg_toast),   "仅解锁态允许改密");
    snprintf(s_env_toast,   sizeof(s_env_toast),   "实时监测中");
    snprintf(s_sec_toast,   sizeof(s_sec_toast),   "安全OK");
    /* 铁律：左侧 1/4 保持纯黑不用 */
    lcd_fill_rect(0, 0, UI_X0, UI_H, COLOR_BLACK);
    switch_page(PAGE_VAULT);
}

static uint32_t page_dirty_mask(UiPage p);

__attribute__((noinline)) static void redraw_current_full(void)
{
    LabSnapshot ls;
    VaultSnapshot vs;
    du_get_lab_snapshot(&ls);
    du_get_vault_snapshot(&vs);

    uint32_t t0 = du_get_cyccnt();
    reset_ui_draw_cache();
    draw_topbar_static();
    draw_topbar_dynamic(&ls, 0U);
    switch (g_ui_page) {
        case PAGE_VAULT:      draw_vault_full();      draw_vault_dyn(&ls, &vs);    break;
        case PAGE_PASSWD:     draw_passwd_full();     draw_passwd_dyn(&vs);        break;
        case PAGE_ENV_LOCK:   draw_env_lock_full();   draw_env_lock_dyn(&ls, &vs); break;
        case PAGE_AUDIT_LOG:  draw_audit_full();      draw_audit_dyn(&ls);         break;
        case PAGE_SAFETY_SEC: draw_safety_sec_full(); draw_safety_sec_dyn();       break;
    }
    draw_tabbar();
    g_perf_full_redraw_cy = (uint32_t)(du_get_cyccnt() - t0);
    s_need_full_redraw = 0U;
    s_force_page_dyn   = 0U;
    s_last_v_state     = (uint16_t)vs.state;
    s_last_v_sec       = (vs.state == VAULT_UNLOCKED) ? vs.unlock_rem_s : vs.lockout_rem_s;
    (void)du_consume_ui_dirty(page_dirty_mask(g_ui_page));
    g_ui_frames++;
}

static void handle_click(int32_t px, int32_t py)
{
    if (px < UI_X0) return; /* 铁律：强制忽略左侧 1/4 黑屏屏蔽区 */
    if (py >= TABBAR_Y) {
        for (int i = 0; i < 5; ++i) {
            if (hit_vrect(px, py, 8 + i * 126, TABBAR_Y + 6, 120, 34)) {
                if (g_ui_page != (UiPage)i) switch_page((UiPage)i);
                return;
            }
        }
        return;
    }
    if (py < TOPBAR_H) return;

    switch (g_ui_page) {
        case PAGE_VAULT:      touch_vault(px, py);      break;
        case PAGE_PASSWD:     touch_passwd(px, py);     break;
        case PAGE_ENV_LOCK:   touch_env_lock(px, py);   break;
        case PAGE_AUDIT_LOG:  touch_audit(px, py);      break;
        case PAGE_SAFETY_SEC: touch_safety_sec(px, py); break;
        default: break;
    }
}

static uint32_t page_dirty_mask(UiPage p)
{
    switch (p) {
        case PAGE_VAULT:      return DU_DOM_BIT(DU_DOM_VAULT) | DU_DOM_BIT(DU_DOM_KEY) | DU_DOM_BIT(DU_DOM_MOTOR);
        case PAGE_PASSWD:     return DU_DOM_BIT(DU_DOM_VAULT);
        case PAGE_ENV_LOCK:   return DU_DOM_BIT(DU_DOM_ADC) | DU_DOM_BIT(DU_DOM_MOTOR) | DU_DOM_BIT(DU_DOM_VAULT);
        case PAGE_AUDIT_LOG:  return DU_DOM_BIT(DU_DOM_UART);
        case PAGE_SAFETY_SEC: return DU_DOM_BIT(DU_DOM_SEC) | DU_DOM_BIT(DU_DOM_VAULT);
        default:              return 0U;
    }
}

static uint8_t page_is_dirty(const LabSnapshot *ls, const VaultSnapshot *vs, uint32_t now)
{
    if (s_force_page_dyn) {
        s_force_page_dyn = 0U;
        (void)du_consume_ui_dirty(page_dirty_mask(g_ui_page));
        return 1U;
    }
    uint8_t hit = (du_consume_ui_dirty(page_dirty_mask(g_ui_page)) != 0U) ? 1U : 0U;
    if (g_ui_page == PAGE_VAULT) {
        uint16_t rem = (vs->state == VAULT_UNLOCKED) ? vs->unlock_rem_s : vs->lockout_rem_s;
        if ((uint16_t)vs->state != s_last_v_state || rem != s_last_v_sec) {
            s_last_v_state = (uint16_t)vs->state;
            s_last_v_sec   = rem;
            return 1U;
        }
    }
    if (g_ui_page == PAGE_AUDIT_LOG) {
        if (ls->uart_dirty) return 1U;
        uint32_t sec = now / 1000UL;
        if (sec != s_last_rtos_sec || g_rtos_ctx_switches != s_last_rtos_ctx) {
            s_last_rtos_sec = sec;
            s_last_rtos_ctx = g_rtos_ctx_switches;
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
            *(volatile uint32_t *)0x40000434UL = 123UL; /* Test F2: MPU R4 */
        } else if (req == 2U) {
            *(volatile uint32_t *)&g_rtos_tasks[1].control_val = 0x02UL; /* Test H1: MPU R5 */
        } else if (req == 3U) {
            du_get_lab_snapshot((LabSnapshot *)&g_rtos_tasks[0]); /* Test H2: SVC 混淆代理 */
        } else if (req == 4U) {
            *(volatile uint32_t *)g_rtos_curr->stack_base = 0xDEADBEEFUL; /* Test H3: MPU R7 */
        } else if (req == 5U) {
            for (;;) { __asm volatile ("nop"); } /* Test H4: Task WDG */
        } else if (req == 6U) {
            memcpy(s_pin_buf, "4070", 5U);
            s_pin_len = 4U;
            submit_vault_pin();
            char tmp_logs[DU_UART_LOG_LINES][DU_UART_LINE_LEN];
            uint8_t tmp_dirty = 0U;
            du_uart_read_logs(tmp_logs, &tmp_dirty, 0U);
            du_req_sys_action(DU_ACT_CHALLENGE);
            s_force_page_dyn = 1U;
        }
    }

    if (s_need_full_redraw) {
        redraw_current_full();
    }

    /* 触摸出参驻留 Task_UI 栈（满足 SVC #4 写校验，零主 SRAM 占用） */
    TouchState ts;
    du_read_touch_state(&ts);
    uint32_t now = millis();
    uint8_t down = (ts.count > 0U) ? 1U : 0U;

    /* 15 s 输密无操作超时自动清空输入缓冲及改密中间态（防残余口令泄露） */
    if ((s_pin_len > 0U || s_chg_step != 0U) && s_pin_last_key_ms != 0U &&
        (uint32_t)(now - s_pin_last_key_ms) >= APP_VAULT_INPUT_TIMEOUT_MS) {
        pin_clear_input();
        if (g_ui_page == PAGE_PASSWD || s_chg_step != 0U) {
            pin_wipe(s_chg_old, sizeof(s_chg_old));
            pin_wipe(s_chg_new1, sizeof(s_chg_new1));
            s_chg_step = 0U;
            snprintf(s_chg_toast, sizeof(s_chg_toast), "输入超时已重置");
        }
        s_force_page_dyn = 1U;
        if (g_ui_page == PAGE_VAULT) {
            snprintf(s_vault_toast, sizeof(s_vault_toast), "输入超时已清空");
        }
    }

    if (down && !s_prev_down && (uint32_t)(now - s_last_click_ms) > 140U) {
        s_last_click_ms = now;
        handle_click(ts.pts[0].x, ts.pts[0].y);
        if (s_need_full_redraw) {
            redraw_current_full();
            s_prev_down = down;
            return;
        }
    }
    s_prev_down = down;

    LabSnapshot ls;
    VaultSnapshot vs;
    du_get_lab_snapshot(&ls);
    du_get_vault_snapshot(&vs);

    if ((uint32_t)(now - s_last_topbar_ms) >= 250U) {
        s_last_topbar_ms = now;
        uint8_t cpu = g_rtos_cpu_usage_pct;
        uint32_t tb_dirty = du_consume_ui_dirty(DU_DOM_BIT(DU_DOM_TOPBAR));
        if (tb_dirty || cpu != s_last_topbar_cpu || ts.count != s_last_topbar_tp) {
            s_last_topbar_cpu = cpu;
            s_last_topbar_tp  = ts.count;
            draw_topbar_dynamic(&ls, ts.count);
        }
    }

    uint32_t refresh_ms = (g_ui_page == PAGE_ENV_LOCK) ? 150U : 220U;
    if ((uint32_t)(now - s_last_refresh_ms) >= refresh_ms || (g_ui_page == PAGE_AUDIT_LOG && ls.uart_dirty)) {
        s_last_refresh_ms = now;
        if (!page_is_dirty(&ls, &vs, now)) {
            return;
        }
        switch (g_ui_page) {
            case PAGE_VAULT:      draw_vault_dyn(&ls, &vs);    break;
            case PAGE_PASSWD:     draw_passwd_dyn(&vs);        break;
            case PAGE_ENV_LOCK:   draw_env_lock_dyn(&ls, &vs); break;
            case PAGE_AUDIT_LOG:  draw_audit_dyn(&ls);         break;
            case PAGE_SAFETY_SEC: draw_safety_sec_dyn();       break;
        }
        g_ui_frames++;
    }
}
