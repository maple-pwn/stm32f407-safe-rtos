/**
 * @file    data_unit.h
 * @brief   受保护的数据单元、三异构掩码 TMR、硬件 CRC32+UID 持久区及 SVC 桥接定义
 * @details 1. 三模冗余 (TMR) 采用主掩码自身 TMR 保护 + 3 份旋转派生异构掩码 + c[1] 反码存储；
 *          2. .noinit 持久区采用 STM32 硬件 CRC32 + 96-bit 芯片 UID 绑定，支持脏标志 A/B 乒乓更新；
 *          3. 高频数据仓 s_du 迁入 CCMRAM，非特权任务访问自动通过 SVC #4 陷入内核态原子执行。
 */
#ifndef DATA_UNIT_H
#define DATA_UNIT_H

#include <stdint.h>
#include "touch_gt9xx.h"

/* ==================== 共享枚举与常量 ==================== */
typedef enum {
    LED_MODE_MARQUEE = 0,
    LED_MODE_RAINBOW,
    LED_MODE_MANUAL,
    LED_MODE_SEM_PULSE
} LedMode;

typedef enum {
    BEEP_MODE_OFF = 0,
    BEEP_MODE_ON,
    BEEP_MODE_ALARM
} BeepMode;

typedef enum {
    STEPPER_STOP = 0,
    STEPPER_CW,
    STEPPER_CCW
} StepperDir;

/* 高汉明距离安全状态编码（成对汉明距离 >= 8 bit，防单指令 Glitch 跳过） */
typedef enum {
    SEC_MODE_NORMAL    = 0x5A3CU, /* 正常运行模式 */
    SEC_MODE_DIAG_TEST = 0x3C5AU, /* 自检演示模式 */
    SEC_MODE_EMERGENCY = 0xA5C3U, /* 硬件急停锁止态 */
    SEC_MODE_LOCKED    = 0xC3A5U  /* 安全异常锁死态 */
} SecModeState;

typedef enum {
    RESET_CAUSE_COLD_POR     = 0U, /* 上电/掉电复位（冷启动） */
    RESET_CAUSE_COLD_CORRUPT = 1U, /* .noinit 校验破坏回退冷启动 */
    RESET_CAUSE_WARM_SFT     = 2U, /* 软件复位（热启动） */
    RESET_CAUSE_WARM_PIN     = 3U, /* NRST 外部引脚复位（热启动） */
    RESET_CAUSE_WARM_IWDG    = 4U, /* 独立看门狗超时复位（热启动恢复） */
    RESET_CAUSE_WARM_WWDG    = 5U, /* 窗口看门狗复位（热启动恢复） */
    RESET_CAUSE_WARM_FAULT   = 6U  /* 硬件故障捕获后自动复位恢复 */
} BootResetCause;

typedef enum {
    FAULT_NONE       = 0U,
    FAULT_HARD       = 1U,
    FAULT_MEM_MANAGE = 2U,
    FAULT_BUS        = 3U,
    FAULT_USAGE      = 4U,
    FAULT_STACK      = 5U,
    FAULT_CFI        = 6U,
    FAULT_TASK_HANG  = 7U
} SafetyFaultType;

/* 非特权任务请求特权系统动作的唯一内存信箱指令 */
typedef enum {
    DU_ACT_NONE          = 0U,
    DU_ACT_SOFT_RESET    = 1U,
    DU_ACT_REG_TAMPER    = 2U,
    DU_ACT_WDT_IWDG_TEST = 3U,
    DU_ACT_WDT_WWDG_TEST = 4U,
    DU_ACT_RNG_SAMPLE    = 5U,
    DU_ACT_FLASH_TAMPER  = 6U,
    DU_ACT_CHALLENGE     = 7U
} DuSysAction;

/* 高汉明距离电子密码控制器状态（成对汉明距离 >= 8 bit，防单指令 Glitch 跳锁） */
typedef enum {
    VAULT_LOCKED   = 0x55AAU, /* 已上锁布防（默认上电安全态） */
    VAULT_UNLOCKED = 0xAA55U, /* 已鉴权开锁（限时自动回锁） */
    VAULT_LOCKOUT  = 0x33CCU, /* 连续错密 3 次限速锁定 30 s（跨热复位保锁） */
    VAULT_ALARM    = 0xCC33U  /* 防拆/入侵/超温/急停/篡改告警锁闭 */
} VaultState;

typedef enum {
    VAULT_RES_BAD_PIN    = 0U,
    VAULT_RES_OK         = 1U,
    VAULT_RES_LOCKED     = 2U,
    VAULT_RES_SEC_LOCKED = 3U
} VaultVerifyRes;

typedef enum {
    VAULT_CHG_FAIL   = 0U,
    VAULT_CHG_OK     = 1U,
    VAULT_CHG_WEAK   = 2U,
    VAULT_CHG_DENIED = 3U
} VaultChangeRes;

enum {
    VAULT_TAMP_DOOR  = (1U << 0), /* 门磁/光电撬门 */
    VAULT_TAMP_LIGHT = (1U << 1), /* 开盖见光防拆 */
    VAULT_TAMP_TEMP  = (1U << 2), /* 危险高温热攻击 */
    VAULT_TAMP_ESTOP = (1U << 3), /* 急停锁闭 */
    VAULT_TAMP_SEC   = (1U << 4)  /* 安全异常/Flash 篡改锁死 */
};

enum {
    VAULT_CFG_RAND_PAD   = (1U << 0), /* 随机动态数字键盘布局防肩窥 */
    VAULT_CFG_LIGHT_TAMP = (1U << 1), /* 启用光敏开盖防拆 */
    VAULT_CFG_DOOR_TAMP  = (1U << 2), /* 启用光电门磁防拆 */
    VAULT_CFG_AUTO_FAN   = (1U << 3)  /* 开锁态高温自动启直流散热风机 */
};

#define DU_UART_LOG_LINES  7U
#define DU_UART_LINE_LEN   38U
#define DU_ADC_WAVE_LEN    80U
#define DU_UART_TX_Q_CAP   256U

/* ==================== UI 脏位域掩码与三异构掩码 TMR 索引 ==================== */
typedef enum {
    DU_DOM_LED    = 0U,
    DU_DOM_BEEP   = 1U,
    DU_DOM_MOTOR  = 2U,
    DU_DOM_UART   = 3U,
    DU_DOM_KEY    = 4U,
    DU_DOM_ADC    = 5U,
    DU_DOM_SEC    = 6U,
    DU_DOM_TOPBAR = 7U,
    DU_DOM_VAULT  = 8U,
    DU_DOM_NONE   = 31U
} DuDirtyDomain;

#define DU_DOM_BIT(d) (1UL << (uint32_t)(d))

/* 74 项受保护数据单元索引（与 data_unit.c 中 DU_TMR_DESC[74] 一一对应） */
typedef enum {
    DU_TMR_LED_MODE = 0U,         /* RGB 工作模式 (LedMode) */
    DU_TMR_LED_R,                 /* 手动红灯开关 */
    DU_TMR_LED_G,                 /* 手动绿灯开关 */
    DU_TMR_LED_B,                 /* 手动蓝灯开关 */
    DU_TMR_LED_PERIOD_MS,         /* 跑马/七彩切换周期 (ms) */
    DU_TMR_LED_TOGGLE_CNT,        /* LED 累计翻转次数 */

    DU_TMR_BEEP_MODE,             /* 蜂鸣模式 (关/常鸣/报警) */
    DU_TMR_BEEP_PULSE_MS,         /* 信号量单次短鸣时长 (ms) */
    DU_TMR_BEEP_CNT,              /* 蜂鸣触发累计计数 */

    DU_TMR_DC_RUN,                /* 直流电机启停标志 */
    DU_TMR_DC_DIR,                /* 直流电机方向 (0=正转, 1=反转) */
    DU_TMR_DC_DUTY,               /* 直流电机占空比 (0..100%) */

    DU_TMR_SERVO_ANGLE,           /* 舵机目标角度 (0..180 度) */

    DU_TMR_STEPPER_DIR,           /* 步进电机方向/停止状态 */
    DU_TMR_STEPPER_PHASE,         /* 四相八拍当前相序 (0..7) */
    DU_TMR_STEPPER_DELAY_MS,      /* 步进换拍间隔 (ms) */
    DU_TMR_STEPPER_STEPS,         /* 有符号累计步数 (±1e6) */

    DU_TMR_UART_RX_BYTES,         /* 串口累计接收字节数 */
    DU_TMR_UART_TX_BYTES,         /* 串口累计发送字节数 */
    DU_TMR_UART_DIRTY,            /* 串口日志面板脏标志 */

    DU_TMR_RELAY_ON,              /* 继电器吸合状态 (PA4) */
    DU_TMR_RELAY_CNT,             /* 继电器动作累计次数 */

    DU_TMR_KEY1_DOWN,             /* KEY1 当前消抖电平 */
    DU_TMR_KEY2_DOWN,             /* KEY2 当前消抖电平 */
    DU_TMR_KEY1_CNT,              /* KEY1 累计按下次数 */
    DU_TMR_KEY2_CNT,              /* KEY2 累计按下次数 */

    DU_TMR_ADC_POT_RAW,           /* 电位器原始 ADC 码 (0..4095) */
    DU_TMR_ADC_AUX_RAW,           /* 光敏电阻原始 ADC 码 */
    DU_TMR_ADC_TEMP_RAW,          /* 片内温度传感器原始码 */
    DU_TMR_ADC_VREF_RAW,          /* 片内参考电压 VREFINT 原始码 */
    DU_TMR_VDDA_MV,               /* 实测校准供电电压 VDDA (mV) */
    DU_TMR_POT_MV,                /* 电位器换算电压 (mV) */
    DU_TMR_AUX_MV,                /* 光敏电阻换算电压 (mV) */
    DU_TMR_TEMP_X10_C,            /* 片内温度 (0.1 ℃ 精度，有符号) */
    DU_TMR_ADC_WAVE_HEAD,         /* 波形环形缓冲写指针 */

    DU_TMR_IR_LAST_FRAME,         /* 最近接收的 32 位红外 NEC 帧 */
    DU_TMR_IR_LAST_CMD,           /* 最近解析的 8 位红外键值 */
    DU_TMR_IR_RX_CNT,             /* 红外有效接收累计次数 */

    DU_TMR_PHOTO_STATE,           /* 光电开关消抖状态 (1=遮挡) */
    DU_TMR_PHOTO_CNT,             /* 光电遮挡累计次数 */

    DU_TMR_SEC_MODE,              /* 系统安全模式 (高汉明距离 SecModeState) */
    DU_TMR_IS_WARM_BOOT,          /* 1=热启动恢复，0=冷启动 */
    DU_TMR_RESET_CAUSE,           /* 复位原因 (BootResetCause) */
    DU_TMR_COLD_BOOT_CNT,         /* 累计冷启动次数 */
    DU_TMR_WARM_BOOT_CNT,         /* 累计热启动次数 */
    DU_TMR_FAULT_RECOVER_CNT,     /* 累计故障/看门狗热恢复次数 */

    DU_TMR_TMR_REPAIRS,           /* TMR 单副本自动纠错次数 */
    DU_TMR_TMR_UNRECOV,           /* TMR 三副本全异不可恢复次数 */
    DU_TMR_CRC_REPAIRS,           /* .noinit 单副本损坏自动修复次数 */
    DU_TMR_REG_REFRESHES,         /* 寄存器周期巡检完成轮数 */
    DU_TMR_REG_REPAIRS,           /* 寄存器篡改自动修复项数 */
    DU_TMR_JITTER_OPS,            /* 随机微秒抖动执行次数 */
    DU_TMR_LAST_JITTER_US,        /* 最近一次抖动时长 (us) */
    DU_TMR_CFI_FAILS,             /* CFI / 入口参数校验拒绝次数 */
    DU_TMR_STACK_FAILS,           /* 栈哨兵/护栏违规次数 */
    DU_TMR_CSS_FALLBACKS,         /* HSE 掉振回退 HSI 次数 */

    DU_TMR_RNG_LAST,              /* 最近一次采样的随机数 */
    DU_TMR_RNG_SAMPLES,           /* 随机数累计采样次数 */
    DU_TMR_RNG_FALLBACKS,         /* 硬件 RNG 退回软件 PRNG 次数 */

    DU_TMR_UART_AUTH_OK,          /* 串口特权鉴权通过标志 */
    DU_TMR_UART_AUTH_FAILS,       /* 连续认证失败计数 */
    DU_TMR_UART_LOCKED_UNTIL_MS,  /* 认证锁定到期时间戳 (ms) */

    DU_TMR_LAST_FAULT_TYPE,       /* 最近一次故障类型 (SafetyFaultType) */
    DU_TMR_LAST_FAULT_PC,         /* 最近一次故障发生时 PC */
    DU_TMR_LAST_FAULT_CFSR,       /* 最近一次故障 SCB->CFSR 寄存器值 */
    DU_TMR_LAST_FAULT_ADDR,       /* 最近一次故障目标地址或挂起任务 ID */

    /* 电子密码控制器 (VaultGuard F407) 受保护状态（共 8 项，+96 B .kpriv） */
    DU_TMR_VAULT_STATE,           /* 高汉明距离门锁状态 (VaultState) */
    DU_TMR_VAULT_PIN,             /* 4 字节 ASCII 小端打包 PIN（三掩码异构 TMR 加密） */
    DU_TMR_VAULT_FAILS,           /* 当前连续输错次数 */
    DU_TMR_VAULT_LOCKOUT_END_MS,  /* 错密锁定到期时间戳 (ms) */
    DU_TMR_VAULT_UNLOCK_END_MS,   /* 自动回锁到期时间戳 (ms) */
    DU_TMR_VAULT_TAMPER_FLAGS,    /* 防拆/告警原因位掩码 (VAULT_TAMP_*) */
    DU_TMR_VAULT_TEMP_THR_X10,    /* 高温阈值 (0.1 ℃, 有符号) */
    DU_TMR_VAULT_CFG_FLAGS,       /* 功能配置位掩码 (VAULT_CFG_*) */

    DU_TMR_COUNT                  /* TMR 条目总数 (74) */
} DuTmrId;

/* 三异构掩码紧凑存储单元 (12 B, 限值与默认安全值常量驻留 Flash) */
typedef struct {
    volatile uint32_t c[3]; /* c[1] 存反码 */
} DuTmrCell;

/* ==================== .noinit 双备份硬件 CRC32 + UID 绑定持久块 ==================== */
#define DU_PERSIST_MAGIC   0x46343037UL /* "F407" */

typedef struct {
    uint32_t magic;
    uint32_t seq;
    uint32_t dyn_mask;             /* 冷启动由硬件 RNG 生成的主动态掩码 */

    /* 启动与可靠性诊断计数 */
    uint32_t cold_boot_cnt;
    uint32_t warm_boot_cnt;
    uint32_t fault_recover_cnt;
    uint32_t tmr_repairs_total;
    uint32_t tmr_unrecov_total;
    uint32_t crc_repairs_total;
    uint32_t reg_refresh_total;
    uint32_t reg_repairs_total;
    uint32_t css_fallback_cnt;
    uint32_t cfi_fail_cnt;
    uint32_t stack_fail_cnt;

    /* 复位与故障诊断现场（严格 4 字节对齐） */
    uint8_t  last_reset_cause;
    uint8_t  last_fault_type;
    uint16_t sec_mode;             /* SecModeState 高汉明距离编码 */
    uint32_t last_fault_pc;
    uint32_t last_fault_lr;
    uint32_t last_fault_cfsr;
    uint32_t last_fault_addr;

    /* 跨热启动无损恢复的工作模式与累计计数 */
    uint8_t  led_mode;
    uint8_t  led_r;
    uint8_t  led_g;
    uint8_t  led_b;
    uint16_t led_period_ms;
    uint16_t stepper_delay_ms;
    uint8_t  dc_run;
    uint8_t  dc_dir;
    uint8_t  dc_duty;
    uint8_t  servo_angle;
    uint8_t  stepper_dir;
    uint8_t  relay_on;
    uint8_t  vault_fails;
    uint8_t  vault_cfg_flags;
    uint16_t vault_state;          /* VaultState */
    uint16_t vault_tamper_flags;   /* VAULT_TAMP_* */
    int16_t  vault_temp_thr_x10;
    uint16_t _pad_v;
    uint32_t led_toggle_cnt;
    int32_t  stepper_steps;
    uint32_t relay_cnt;
    uint32_t key1_cnt;
    uint32_t key2_cnt;
    uint32_t ir_rx_cnt;
    uint32_t photo_cnt;
    char     seg_buf[8];           /* 8 位数码管内容（无尾零） */

    /* 电子密码控制器跨热复位持久字段（严格 4 字节对齐，防复位绕过锁止） */
    uint32_t vault_pin_masked;     /* pin_u32 ^ dyn_mask（无明文落盘） */
    uint32_t vault_lockout_rem_ms; /* 剩余锁止毫秒数（跨软/看门狗复位保持） */

    uint32_t crc32;                /* STM32 硬件 CRC32（混入 96-bit UID，覆盖之前全字节） */
} SystemPersistData;

/* ==================== 业务与 UI 只读快照 ==================== */
typedef struct {
    LedMode    led_mode;
    uint8_t    led_r;
    uint8_t    led_g;
    uint8_t    led_b;
    uint16_t   led_period_ms;
    uint32_t   led_toggle_cnt;

    BeepMode   beep_mode;
    uint16_t   beep_pulse_ms;
    uint32_t   beep_cnt;

    uint8_t    dc_run;
    uint8_t    dc_dir;
    uint8_t    dc_duty;

    uint8_t    servo_angle;

    StepperDir stepper_dir;
    uint8_t    stepper_phase;
    uint16_t   stepper_delay_ms;
    int32_t    stepper_steps;

    uint32_t   uart_rx_bytes;
    uint32_t   uart_tx_bytes;
    uint8_t    uart_dirty;

    uint8_t    relay_on;
    uint32_t   relay_cnt;

    uint8_t    key1_down;
    uint8_t    key2_down;
    uint32_t   key1_cnt;
    uint32_t   key2_cnt;
    char       seg_buf[9];

    uint16_t   adc_pot_raw;
    uint16_t   adc_aux_raw;
    uint16_t   adc_temp_raw;
    uint16_t   adc_vref_raw;
    uint16_t   vdda_mv;
    uint16_t   pot_mv;
    uint16_t   aux_mv;
    int16_t    temp_x10_c;
    uint8_t    adc_wave_head;

    uint32_t   ir_last_frame;
    uint8_t    ir_last_cmd;
    uint32_t   ir_rx_cnt;

    uint8_t    photo_state;
    uint32_t   photo_cnt;
} LabSnapshot;

typedef struct {
    uint8_t         is_warm_boot;
    BootResetCause  reset_cause;
    uint32_t        cold_boot_cnt;
    uint32_t        warm_boot_cnt;
    uint32_t        fault_recover_cnt;
    SecModeState    sec_mode;

    uint32_t        dyn_mask;
    uint32_t        rng_last;
    uint32_t        rng_samples;
    uint32_t        rng_fallbacks;

    uint32_t        tmr_repairs;
    uint32_t        tmr_unrecov;
    uint32_t        crc_repairs;
    uint32_t        reg_refreshes;
    uint32_t        reg_repairs;
    uint32_t        jitter_ops;
    uint16_t        last_jitter_us;
    uint32_t        cfi_fails;
    uint32_t        stack_fails;
    uint32_t        css_fallbacks;

    uint8_t         uart_auth_ok;
    uint32_t        uart_auth_fails;
    uint8_t         uart_locked;
    uint8_t         priv_isolation_on;

    SafetyFaultType last_fault_type;
    uint32_t        last_fault_pc;
    uint32_t        last_fault_cfsr;
    uint32_t        last_fault_addr;
} SafetySnapshot;

/* 电子密码控制器只读快照（严禁向 UI 暴露明文 PIN） */
typedef struct {
    VaultState state;
    uint8_t    fails;
    uint16_t   lockout_rem_s;
    uint16_t   unlock_rem_s;
    uint16_t   tamper_flags;
    uint16_t   cfg_flags;
    int16_t    temp_thr_x10;
    uint8_t    door_blocked;
    uint8_t    light_alert;
    uint8_t    temp_alert;
} VaultSnapshot;

/* ==================== 基础校验接口（硬件 CRC32 + 96-bit UID 绑定） ==================== */
uint32_t du_hw_crc32_uid(const void *data, uint32_t byte_len);
uint32_t du_get_dyn_mask(void);
void     du_set_dyn_mask(uint32_t mask);

/* ==================== 系统数据单元初始化与 .noinit 恢复（仅特权启动/任务调用） ==================== */
void    du_system_init_defaults(uint32_t dyn_mask);
uint8_t du_persist_try_restore(SystemPersistData *out_data);
void    du_persist_save_now(void);
void    du_persist_save_if_dirty(uint32_t now_ms);
void    du_persist_record_fault(SafetyFaultType ftype, uint32_t pc, uint32_t lr, uint32_t cfsr, uint32_t addr);
void    du_apply_restored_state(const SystemPersistData *p, uint8_t keep_actuators_safe);
void    du_set_boot_info(uint8_t is_warm, BootResetCause cause, uint32_t cold_cnt, uint32_t warm_cnt, uint32_t fault_rec_cnt);

/* ==================== 受保护的业务读写接口（非特权安全） ==================== */
void du_get_lab_snapshot(LabSnapshot *out);
void du_get_safety_snapshot(SafetySnapshot *out);

/* LED */
LedMode  du_read_led_mode(void);
void     du_write_led_mode(LedMode mode);
void     du_read_led_rgb(uint8_t *r, uint8_t *g, uint8_t *b);
void     du_write_led_rgb(uint8_t r, uint8_t g, uint8_t b);
uint16_t du_read_led_period_ms(void);
void     du_write_led_period_ms(uint16_t ms);
void     du_inc_led_toggle_cnt(void);

/* 蜂鸣器 */
BeepMode du_read_beep_mode(void);
void     du_write_beep_mode(BeepMode mode);
uint16_t du_read_beep_pulse_ms(void);
void     du_write_beep_pulse_ms(uint16_t ms);
void     du_req_beep_sound(uint8_t snd_id);
void     du_req_beep_pulse(uint16_t ms);
void     du_req_beep_stop(void);
uint8_t  du_consume_beep_cmd(uint8_t *out_cmd_type, uint16_t *out_param);

/* 系统特权动作请求信箱（供非特权 UI 请求复位/看门狗/RNG 采样等） */
void        du_req_sys_action(DuSysAction act);
DuSysAction du_consume_sys_action(void);

/* 直流电机 / 舵机 / 步进 / 继电器 */
void       du_read_dc_motor(uint8_t *run, uint8_t *dir, uint8_t *duty);
void       du_write_dc_motor(uint8_t run, uint8_t dir, uint8_t duty);
uint8_t    du_read_servo_angle(void);
void       du_write_servo_angle(uint8_t deg);
StepperDir du_read_stepper_dir(void);
void       du_write_stepper_dir(StepperDir dir);
uint16_t   du_read_stepper_delay_ms(void);
void       du_write_stepper_delay_ms(uint16_t ms);
uint8_t    du_read_stepper_phase(void);
void       du_advance_stepper_step(void);
void       du_reset_stepper_steps(void);
uint8_t    du_read_relay(void);
void       du_write_relay(uint8_t on);

/* 按键 / 数码管 */
void     du_update_keys_hw(uint8_t k1_down, uint8_t k2_down, uint8_t k1_rise, uint8_t k2_rise, uint8_t photo_blk);
void     du_seg_push_char(char ch);
void     du_seg_clear(void);

/* ADC & 波形 */
void     du_write_adc_results(uint16_t pot_raw, uint16_t aux_raw, uint16_t temp_raw, uint16_t vref_raw,
                               uint16_t vdda_mv, uint16_t pot_mv, uint16_t aux_mv, int16_t temp_x10);
void     du_read_adc_waves(uint16_t *pot_wave, uint16_t *light_wave, uint8_t *head);

/* 红外 & 光电 */
void     du_record_ir_frame(uint32_t frame, uint8_t cmd);
void     du_inc_photo_cnt(void);
void     du_reset_photo_cnt(void);

/* 触摸影子区 */
void     du_write_touch_state(const TouchState *ts);
void     du_read_touch_state(TouchState *ts);
void     du_req_touch_reinit(void);
uint8_t  du_consume_touch_reinit(void);

/* 串口队列与日志 */
void     du_uart_enqueue_tx(const char *s);
uint8_t  du_uart_tx_isr_pop(uint8_t *out_ch);
uint8_t  du_uart_tx_has_data(void);
void     du_uart_add_rx_bytes(uint32_t n);
void     du_uart_add_tx_bytes(uint32_t n);
void     du_uart_log(const char *prefix, const char *msg);
void     du_uart_clear_logs(void);
void     du_uart_read_logs(char out_lines[DU_UART_LOG_LINES][DU_UART_LINE_LEN], uint8_t *out_dirty, uint8_t clear_dirty);

/* 安全、抗攻击与容错诊断统计 */
SecModeState du_read_sec_mode(void);
void         du_write_sec_mode(SecModeState mode);
void         du_emergency_stop_all(uint8_t lock_alarm);
void         du_record_rng_sample(uint32_t val, uint8_t used_fallback);
void         du_record_jitter_op(uint16_t us);
void         du_inc_reg_refresh(uint32_t repairs);
void         du_inc_cfi_fail(void);
void         du_inc_stack_fail(void);
void         du_inc_css_fallback(void);
void         du_write_uart_auth(uint8_t ok, uint32_t fail_cnt, uint32_t locked_until_ms);
void         du_read_uart_auth(uint8_t *ok, uint32_t *fail_cnt, uint32_t *locked_until_ms);

/* UI 一键测试注入接口、后台擦洗、脏域掩码、DWT 周期读取与 LCD DMA 分块填充 */
void     du_test_inject_tmr_bitflip(void);
void     du_tmr_scrub_step(uint8_t count);
uint32_t du_consume_ui_dirty(uint32_t mask);
void     du_mark_ui_dirty(uint8_t domain);
uint32_t du_get_cyccnt(void);
void     du_lcd_dma_fill_chunk(uint16_t color, uint32_t chunk_pixels);

/* ==================== 高安全电子密码控制器 (VaultGuard F407) API ==================== */
void           du_get_vault_snapshot(VaultSnapshot *out);
VaultVerifyRes du_vault_verify_pin(const char *pin4, uint32_t now_ms);
VaultChangeRes du_vault_change_pin(const char *old_pin4, const char *new_pin4, uint32_t now_ms);
void           du_vault_lock(uint16_t tamper_reason);
void           du_vault_extend_unlock(uint32_t now_ms);
void           du_vault_set_cfg(uint16_t cfg_flags);
void           du_vault_set_temp_thr(int16_t temp_thr_x10);
void           du_vault_trigger_tamper(uint16_t tamper_reason);
void           du_vault_reset_alarm_demo(void);
void           du_vault_clear_lockout_hil(void);
void           du_seg_set_text_priv(const char *txt8);

#endif /* DATA_UNIT_H */
