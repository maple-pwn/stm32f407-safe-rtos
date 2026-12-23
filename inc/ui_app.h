/**
 * @file    ui_app.h
 * @brief   右侧 3/4 视口 (640x480, UI_X0=214) 低像素极简触控中台 UI 接口
 * @details 左侧 1/4 (x=0..213) 恒为纯黑且屏蔽触摸；全部 10 个页面仅通过受保护的
 *          data_unit 内存接口读写状态，绝不直接访问外设寄存器。
 */
#ifndef UI_APP_H
#define UI_APP_H

#include <stdint.h>

/* 10 个功能页面枚举 */
typedef enum {
    PAGE_HOME = 0,     /* 首页 3x3 导航网格 */
    PAGE_LED_BEEP,     /* 实验 3.1 RGB 彩灯、3.2 蜂鸣器、3.8 SysTick 秒表 */
    PAGE_MOTOR_SERVO,  /* 实验 3.3 直流电机、3.4 舵机、3.5 步进电机 */
    PAGE_UART_IO,      /* 实验 3.6 串口 1、3.7 继电器、3.11 红外、3.15 光电 */
    PAGE_KEY_7SEG,     /* 实验 3.9 实体按键、4x4 触控键盘与 8 位数码管 */
    PAGE_ADC_TEMP,     /* 实验 3.10 双通道 ADC 示波器、3.14 片内温度 */
    PAGE_PAINT_5PT,    /* 实验 3.12 彩条测试、3.13 五点触控方形像素画板 */
    PAGE_RTOS_SEM,     /* 实验 3.16~3.22 RTOS 多任务调度与信号量 */
    PAGE_ALL_IN_ONE,   /* 实验 3.23 全外设综合联动与硬件总览 */
    PAGE_SAFETY_SEC    /* 安全综合专页：容错 / 抗干扰 / 抗攻击 / 故障注入与冷热启动监控 */
} UiPage;

/* 全局 UI 观测变量（供 HIL 脚本与综合页监控） */
extern volatile UiPage   g_ui_page;     /* 当前激活页面编号 */
extern volatile uint32_t g_ui_frames;   /* 累计刷新帧计数 */
extern volatile uint8_t  g_demo_active; /* 一键综合联动演示运行标志 */

/* 初始化 UI 状态并清黑左侧 1/4 屏蔽区（由 Task_UI 启动时调用） */
void ui_app_init(void);

/* 周期 UI 刷新与触控派发步进（由非特权 Task_UI 每 15 ms 调用） */
void ui_app_step(void);

#endif /* UI_APP_H */
