/**
 * @file    drv_buzzer.h
 * @brief   非阻塞有源蜂鸣器驱动头文件（参考 1\DRV_Buzzer.h 规范重构并适配 PG7 有源蜂鸣器）
 * @details 修复原头文件全角分号与类型问题；通过 1 ms SysTick 节拍推进多段节奏表，
 *          仅更新内存输出标志，由唯一硬件同步入口 hw_io_sync_step() 驱动 PG7，彻底消除阻塞延时。
 *          开发/静音测试期间若 APP_MUTE_BUZZER_HW==1，底层 PG7 恒拉低而状态机照常运行。
 */
#ifndef DRV_BUZZER_H
#define DRV_BUZZER_H

#include <stdint.h>

/* 音效编号定义（兼容原 0~4 并扩展 5=安全报警音） */
typedef enum {
    BEEP_SND_POWER_ON   = 0U, /* 0: 上电音 */
    BEEP_SND_TURN_ON    = 1U, /* 1: 开机音（双短鸣） */
    BEEP_SND_TURN_OFF   = 2U, /* 2: 关机音（长鸣） */
    BEEP_SND_DI         = 3U, /* 3: “滴”音（短促按键提示） */
    BEEP_SND_LIFE_RESET = 4U, /* 4: 寿命/热复位恢复提示音（三连音） */
    BEEP_SND_ALARM      = 5U, /* 5: 安全报警音（循环急促提示） */
    BEEP_SND_COUNT      = 6U
} BeepSoundId;

/**
 * @brief  初始化非阻塞蜂鸣器状态机
 */
void Beep_Init(void);

/**
 * @brief  1 ms 非阻塞推进处理（在 SysTick_Handler 中调用，仅更新内存输出状态）
 */
void Beep_Handler(void);

/**
 * @brief  触发指定预设音效（立即返回，零阻塞）
 * @param  num 音效编号（0~5，对应 BeepSoundId）
 */
void Beep_Play(uint8_t num);

/**
 * @brief  触发自定义时长的单次短鸣（立即返回，零阻塞）
 * @param  duration_ms 鸣响时长（ms）
 */
void Beep_PlayPulseMs(uint16_t duration_ms);

/**
 * @brief  设置持续长鸣或循环报警状态（由内存模式同步）
 * @param  continuous_on 1=强制常鸣，0=交由节奏表控制
 */
void Beep_SetContinuous(uint8_t continuous_on);

/**
 * @brief  立即停止当前音效播放
 */
void Beep_Stop(void);

/**
 * @brief  读取当前内存蜂鸣器输出期望电平（供 hw_io_sync_step 唯一位置写硬件）
 * @return 1=蜂鸣器应发声，0=静音
 */
uint8_t Beep_GetOutput(void);

/**
 * @brief  读取累计播放触发次数
 */
uint32_t Beep_GetPlayCount(void);

/**
 * @brief  查询当前是否正在播放节奏音
 */
uint8_t Beep_IsPlaying(void);

#endif /* DRV_BUZZER_H */
