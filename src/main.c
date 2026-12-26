/**
 * @file    main.c
 * @brief   野火霸天虎 STM32F407 综合实验主控入口与特权/非特权 RTOS 任务编排
 * @details 仅 Task_HW (Prio 1) 运行在特权线程模式，作为全系统唯一硬件 I/O 同步边界；
 *          Task_UI / Task_Beep / Task_LED / Task_Act / Idle 均运行在非特权线程模式 (CONTROL=0x03)，
 *          由 Cortex-M4 8 区域 MPU 硬件强制禁止业务任务直接触碰外设与系统核心寄存器。
 */
#include "app_conf.h"
#include "board_batianhu_f407.h"
#include "lcd_ili9806g.h"
#include "touch_gt9xx.h"
#include "periph_labs.h"
#include "data_unit.h"
#include "safety_sec.h"
#include "drv_buzzer.h"
#include "rtos.h"
#include "ui_app.h"

/* RTOS 任务栈：Debug 下位于主 SRAM，MinSizeRel 下全部迁入 64KB CCMRAM 并按实测水位精准裁剪 */
#if (APP_BUILD_DEBUG == 1)
APP_STACK_SECTION static uint32_t s_stk_hw[384];
APP_STACK_SECTION static uint32_t s_stk_ui[640];
APP_STACK_SECTION static uint32_t s_stk_led[128];
APP_STACK_SECTION static uint32_t s_stk_beep[128];
APP_STACK_SECTION static uint32_t s_stk_actuator[128];
#else
APP_STACK_SECTION static uint32_t s_stk_hw[368];
APP_STACK_SECTION static uint32_t s_stk_ui[496];
APP_STACK_SECTION static uint32_t s_stk_led[96];
APP_STACK_SECTION static uint32_t s_stk_beep[96];
APP_STACK_SECTION static uint32_t s_stk_actuator[96];
#endif

/* Task 1 (Prio 1, 特权态): 唯一硬件抽象 I/O 同步任务（每 5 ms 执行一次，含寄存器刷新与喂狗） */
static void task_hw_entry(void *arg)
{
    (void)arg;
    for (;;) {
        hw_io_sync_step();
        rtos_delay_ms(APP_HW_SYNC_PERIOD_MS);
    }
}

/* Task 2 (Prio 2, 非特权态): 右 3/4 区域 640x480 触控界面任务 */
static void task_ui_entry(void *arg)
{
    (void)arg;
    ui_app_init();
    for (;;) {
        ui_app_step();
        rtos_delay_ms(15U);
    }
}

/* Task 3 (Prio 2, 非特权态): 非阻塞蜂鸣器信号量响应任务（零阻塞延时） */
static void task_beep_entry(void *arg)
{
    (void)arg;
    for (;;) {
        if (rtos_sem_pend(&g_sem_beep, 500U)) {
            uint16_t dur = du_read_beep_pulse_ms();
            du_req_beep_pulse(dur ? dur : 80U);
        }
    }
}

/* Task 4 (Prio 3, 非特权态): RGB 跑马灯/七彩/信号量逻辑任务 */
static void task_led_entry(void *arg)
{
    (void)arg;
    uint8_t step = 0U;
    static const uint8_t RAINBOW[7][3] = {
        {1U,0U,0U}, {1U,1U,0U}, {0U,1U,0U}, {0U,1U,1U}, {0U,0U,1U}, {1U,0U,1U}, {1U,1U,1U}
    };
    for (;;) {
        LedMode mode = du_read_led_mode();
        uint16_t period = du_read_led_period_ms();

        if (mode == LED_MODE_SEM_PULSE) {
            if (rtos_sem_pend(&g_sem_led, 500U)) {
                step = (uint8_t)((step + 1U) % 7U);
                du_write_led_rgb(RAINBOW[step][0], RAINBOW[step][1], RAINBOW[step][2]);
                du_inc_led_toggle_cnt();
            }
        } else if (mode == LED_MODE_MARQUEE) {
            du_write_led_rgb(step == 0U, step == 1U, step == 2U);
            step = (uint8_t)((step + 1U) % 3U);
            du_inc_led_toggle_cnt();
            rtos_delay_ms(period);
        } else if (mode == LED_MODE_RAINBOW) {
            du_write_led_rgb(RAINBOW[step][0], RAINBOW[step][1], RAINBOW[step][2]);
            step = (uint8_t)((step + 1U) % 7U);
            du_inc_led_toggle_cnt();
            rtos_delay_ms(period);
        } else {
            /* 密码控制器状态灯语：告警/锁止=250ms红灯快闪，开锁=绿灯常亮，布防上锁=蓝灯常亮 */
            VaultSnapshot vs;
            du_get_vault_snapshot(&vs);
            SecModeState sm = du_read_sec_mode();
            if (vs.state == VAULT_ALARM || vs.state == VAULT_LOCKOUT || sm != SEC_MODE_NORMAL) {
                step = (uint8_t)(step ^ 1U);
                du_write_led_rgb(step, 0U, 0U);
                rtos_delay_ms(250U);
            } else if (vs.state == VAULT_UNLOCKED) {
                du_write_led_rgb(0U, 1U, 0U);
                rtos_delay_ms(120U);
            } else {
                du_write_led_rgb(0U, 0U, 1U);
                rtos_delay_ms(120U);
            }
        }
    }
}

/* 执行器任务最大周期抖动实测值 (us)，用于 HIL 验证速率单调优先级抢占效果 */
APP_CCM_BSS __attribute__((used)) volatile uint32_t g_perf_act_max_jitter_us;

/* Task 5 (Prio 2, 非特权态): 步进电机节拍控制任务（高于 UI 确保毫秒级低抖动） */
static void task_actuator_entry(void *arg)
{
    (void)arg;
    uint32_t prev_step_cy = 0U;
    uint16_t prev_d = 0U;
    for (;;) {
        StepperDir sdir = du_read_stepper_dir();
        if (sdir != STEPPER_STOP) {
            uint32_t now_cy = du_get_cyccnt();
            if (prev_step_cy != 0U && prev_d != 0U) {
                uint32_t elapsed_us = (now_cy - prev_step_cy) / (SystemCoreClock / 1000000UL);
                uint32_t target_us  = (uint32_t)prev_d * 1000UL;
                uint32_t diff_us    = (elapsed_us >= target_us) ? (elapsed_us - target_us) : (target_us - elapsed_us);
                if (diff_us > g_perf_act_max_jitter_us) {
                    g_perf_act_max_jitter_us = diff_us;
                }
            }
            prev_step_cy = now_cy;
            du_advance_stepper_step();
        } else {
            prev_step_cy = 0U;
        }
        uint16_t d = (sdir != STEPPER_STOP) ? du_read_stepper_delay_ms() : 25U;
        prev_d = d;
        rtos_delay_ms(d);
    }
}

/* 系统主入口：按 时钟 -> MPU -> 冷热启动/PVD -> RTOS -> 外设/LCD/触摸 -> 未用脚模拟化 -> 双看门狗 -> 启动调度 顺序初始化 */
__attribute__((used)) int main(void)
{
    SystemClock_Config();
    safety_mpu_init();
    safety_boot_init();

    rtos_init();
    periph_labs_init();
#if (APP_MODULE_LCD_ENABLED == 1)
    lcd_init();
#endif
#if (APP_MODULE_TOUCH_ENABLED == 1)
    touch_init();
#endif
    safety_init_unused_gpios_analog();

    /* 在初始化完毕进入 RTOS 前启动双看门狗 (IWDG + WWDG) */
    safety_wdt_init();

    /* 仅 Task_HW 运行在特权模式 (1U)，其余业务与 UI 任务均以非特权模式隔离 (0U)；按速率单调重排优先级 */
    (void)rtos_task_create_ex("Task_HW",   task_hw_entry,       (void *)0, s_stk_hw,       sizeof(s_stk_hw) / 4U,       1U, 1U);
    int32_t id_act  = rtos_task_create_ex("Task_Act",  task_actuator_entry, (void *)0, s_stk_actuator, sizeof(s_stk_actuator) / 4U, 2U, 0U);
    int32_t id_beep = rtos_task_create_ex("Task_Beep", task_beep_entry,     (void *)0, s_stk_beep,     sizeof(s_stk_beep) / 4U,     3U, 0U);
    int32_t id_led  = rtos_task_create_ex("Task_LED",  task_led_entry,      (void *)0, s_stk_led,      sizeof(s_stk_led) / 4U,      3U, 0U);
    int32_t id_ui   = rtos_task_create_ex("Task_UI",   task_ui_entry,       (void *)0, s_stk_ui,       sizeof(s_stk_ui) / 4U,       4U, 0U);

    rtos_task_set_wdg(id_ui,   1200U);
    rtos_task_set_wdg(id_beep, 1200U);
    rtos_task_set_wdg(id_led,  1200U);
    rtos_task_set_wdg(id_act,  1600U);

    rtos_start();

    for (;;) {
        __asm volatile ("nop");
    }
}
