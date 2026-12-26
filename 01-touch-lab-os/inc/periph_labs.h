/**
 * @file    periph_labs.h
 * @brief   板载外设抽象与唯一硬件同步入口声明
 * @details 严格遵循“内存变量处理与硬件单点解耦”架构：
 *          业务逻辑层禁止直接操作硬件寄存器，统一由 hw_io_sync_step()
 *          在唯一位置完成“硬件输入 -> 内存数据单元”及“内存数据单元 -> 硬件输出”同步。
 */
#ifndef PERIPH_LABS_H
#define PERIPH_LABS_H

#include <stdint.h>
#include "rtos.h"
#include "data_unit.h"

/* 跨任务同步信号量（定义在 .kpriv 内核私有段，非特权任务通过 SVC #2/#3 操作） */
extern RtosSem g_sem_led;     /* RGB 信号量脉冲模式同步信号量 */
extern RtosSem g_sem_beep;    /* 非阻塞蜂鸣器短鸣触发信号量 */
extern RtosSem g_sem_lcd_dma; /* DMA2_Stream6 填屏完成唤醒信号量 */

/**
 * @brief  初始化全部板载及扩展外设硬件与信号量
 */
void periph_labs_init(void);

/**
 * @brief  唯一集中硬件输入/输出同步入口（由固定节拍任务周期调用）
 * @note   全工程控制逻辑除系统初始化、LCD/FSMC绘图与ISR外，仅在此处访问 GPIO/TIM/ADC/USART/Touch 硬件
 */
void hw_io_sync_step(void);

/* 纯内存控制辅助接口（供业务与 UI 层调用，绝不直接触碰硬件寄存器） */
void periph_beep_pulse(uint16_t ms);
void periph_uart_send_str(const char *s);
void periph_uart_log(const char *prefix, const char *msg);
void periph_ir_sim_code(uint8_t cmd);
void periph_photo_sim_trigger(void);
uint32_t periph_stopwatch_ms(void);

#endif /* PERIPH_LABS_H */
