/**
 * @file    drv_buzzer.c
 * @brief   非阻塞有源蜂鸣器驱动实现（适配野火霸天虎 PG7 高电平有源蜂鸣器）
 * @details 参考 1\DRV_Buzzer.c 的索引表驱动思想：
 *          1. 每段节奏由 {电平状态(1/0), 持续毫秒数} 组成，duration_ms=0 表示结束，
 *             duration_ms=0xFFFF 表示从头循环（用于报警模式）。
 *          2. SysTick_Handler 每 1 ms 调用 Beep_Handler() 更新内存状态变量 s_beep_out，
 *             不在中断中直接阻塞或操作硬件寄存器，由 hw_io_sync_step() 统一刷新 PG7。
 */
#include "drv_buzzer.h"
#include "app_conf.h"

typedef struct {
    uint8_t  level;       /* 1=发声, 0=静音 */
    uint16_t duration_ms; /* 0=结束符, 0xFFFF=循环回到段首 */
} BeepSegment;

/* 0: 上电音（100 ms 单声提示） */
static const BeepSegment MUSIC_POWER_ON[] = {
    { 1U, 100U },
    { 0U, 0U   }
};

/* 1: 开机音（两声清脆短鸣） */
static const BeepSegment MUSIC_TURN_ON[] = {
    { 1U, 75U  },
    { 0U, 65U  },
    { 1U, 120U },
    { 0U, 0U   }
};

/* 2: 关机音（300 ms 降调长鸣） */
static const BeepSegment MUSIC_TURN_OFF[] = {
    { 1U, 300U },
    { 0U, 0U   }
};

/* 3: “滴”音（60 ms 按键/触摸反馈） */
static const BeepSegment MUSIC_DI[] = {
    { 1U, 60U  },
    { 0U, 0U   }
};

/* 4: 寿命/热启动恢复音（双短+长三连音） */
static const BeepSegment MUSIC_LIFE_RESET[] = {
    { 1U, 70U  },
    { 0U, 55U  },
    { 1U, 70U  },
    { 0U, 55U  },
    { 1U, 180U },
    { 0U, 0U   }
};

/* 5: 安全报警音（循环 120 ms 响 / 180 ms 停） */
static const BeepSegment MUSIC_ALARM[] = {
    { 1U, 120U    },
    { 0U, 180U    },
    { 0U, 0xFFFFU }
};

static const BeepSegment * const MUSIC_LIST[BEEP_SND_COUNT] = {
    MUSIC_POWER_ON,
    MUSIC_TURN_ON,
    MUSIC_TURN_OFF,
    MUSIC_DI,
    MUSIC_LIFE_RESET,
    MUSIC_ALARM
};

APP_CCM_BSS static const BeepSegment * volatile s_track_head;
APP_CCM_BSS static volatile uint16_t s_seg_idx;
APP_CCM_BSS static volatile uint16_t s_remain_ms;
APP_CCM_BSS static volatile uint8_t  s_beep_out;
APP_CCM_BSS static volatile uint8_t  s_continuous;
APP_CCM_BSS static volatile uint32_t s_play_cnt;
APP_CCM_BSS static volatile uint16_t s_custom_ms;

/* 1 ms SysTick 钩子入口：覆盖 system_stm32f407.c 中的弱定义 */
void drv_buzzer_systick_hook(void)
{
    Beep_Handler();
}

/* 复位非阻塞蜂鸣器全部状态变量 */
void Beep_Init(void)
{
    s_track_head = (const BeepSegment *)0;
    s_seg_idx    = 0U;
    s_remain_ms  = 0U;
    s_beep_out   = 0U;
    s_continuous = 0U;
    s_play_cnt   = 0U;
    s_custom_ms  = 0U;
}

void Beep_Handler(void)
{
#if (APP_MODULE_BUZZER_ENABLED == 0)
    s_beep_out = 0U;
    return;
#else
    /* 常鸣模式最高优先级 */
    if (s_continuous) {
        s_beep_out = 1U;
        return;
    }

    /* 自定义单次脉冲倒计时 */
    if (s_custom_ms > 0U) {
        s_custom_ms--;
        s_beep_out = (s_custom_ms > 0U) ? 1U : 0U;
        return;
    }

    /* 节奏表推进 */
    if (s_track_head == (const BeepSegment *)0) {
        s_beep_out = 0U;
        return;
    }

    if (s_remain_ms > 0U) {
        s_remain_ms--;
        if (s_remain_ms > 0U) {
            return;
        }
        /* 当前段完成，推进到下一段 */
        s_seg_idx++;
    }

    const BeepSegment *seg = &s_track_head[s_seg_idx];
    if (seg->duration_ms == 0U) {
        /* 到达结束符 */
        s_track_head = (const BeepSegment *)0;
        s_seg_idx    = 0U;
        s_remain_ms  = 0U;
        s_beep_out   = 0U;
    } else if (seg->duration_ms == 0xFFFFU) {
        /* 回到段首循环播放（报警模式） */
        s_seg_idx    = 0U;
        seg          = &s_track_head[0];
        s_beep_out   = seg->level;
        s_remain_ms  = seg->duration_ms;
    } else {
        s_beep_out   = seg->level;
        s_remain_ms  = seg->duration_ms;
    }
#endif
}

/* 触发指定预设音效（关中断原子切换指针与计数，零阻塞立即返回） */
void Beep_Play(uint8_t num)
{
#if (APP_MODULE_BUZZER_ENABLED == 1)
    if (num >= (uint8_t)BEEP_SND_COUNT) {
        return;
    }
    __asm volatile ("cpsid i" ::: "memory");
    s_custom_ms  = 0U;
    s_continuous = 0U;
    s_track_head = MUSIC_LIST[num];
    s_seg_idx    = 0U;
    s_remain_ms  = s_track_head[0].duration_ms;
    s_beep_out   = s_track_head[0].level;
    s_play_cnt++;
    __asm volatile ("cpsie i" ::: "memory");
#else
    (void)num;
#endif
}

/* 触发自定义时长单次脉冲（上限钳位 2000 ms，零阻塞立即返回） */
void Beep_PlayPulseMs(uint16_t duration_ms)
{
#if (APP_MODULE_BUZZER_ENABLED == 1)
    if (duration_ms == 0U) {
        return;
    }
    if (duration_ms > 2000U) {
        duration_ms = 2000U;
    }
    __asm volatile ("cpsid i" ::: "memory");
    s_track_head = (const BeepSegment *)0;
    s_seg_idx    = 0U;
    s_remain_ms  = 0U;
    s_continuous = 0U;
    s_custom_ms  = duration_ms;
    s_beep_out   = 1U;
    s_play_cnt++;
    __asm volatile ("cpsie i" ::: "memory");
#else
    (void)duration_ms;
#endif
}

/* 切换持续长鸣标志（由 hw_io_sync_step 根据 BEEP_MODE_ON 同步） */
void Beep_SetContinuous(uint8_t continuous_on)
{
    s_continuous = continuous_on ? 1U : 0U;
    if (!s_continuous && s_track_head == (const BeepSegment *)0 && s_custom_ms == 0U) {
        s_beep_out = 0U;
    }
}

/* 原子清零全部发声状态并立即静音 */
void Beep_Stop(void)
{
    __asm volatile ("cpsid i" ::: "memory");
    s_continuous = 0U;
    s_custom_ms  = 0U;
    s_track_head = (const BeepSegment *)0;
    s_seg_idx    = 0U;
    s_remain_ms  = 0U;
    s_beep_out   = 0U;
    __asm volatile ("cpsie i" ::: "memory");
}

uint8_t Beep_GetOutput(void)
{
    return s_beep_out;
}

uint32_t Beep_GetPlayCount(void)
{
    return s_play_cnt;
}

uint8_t Beep_IsPlaying(void)
{
    return (s_continuous || s_custom_ms > 0U || s_track_head != (const BeepSegment *)0) ? 1U : 0U;
}
