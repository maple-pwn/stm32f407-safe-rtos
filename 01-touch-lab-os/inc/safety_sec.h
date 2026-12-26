/**
 * @file    safety_sec.h
 * @brief   冷热启动管理、8 区域 MPU 隔离、IWDG+WWDG 双看门狗、随机化抗攻击与 Class B 自检接口
 */
#ifndef SAFETY_SEC_H
#define SAFETY_SEC_H

#include <stdint.h>
#include "data_unit.h"

/* 控制流签名 (CFI) 上下文：通过旋转异或累乘记录关键阶段执行轨迹 */
typedef struct {
    uint32_t acc; /* 当前累计控制流签名 */
} CfiContext;

/* ==================== 启动与硬件安全初始化 ==================== */
void safety_boot_init(void);   /* 读取 RCC->CSR、判定冷/热启动、恢复 .noinit 并启用 PVD */
void safety_mpu_init(void);    /* 配置 Cortex-M4 8 区域 MPU（含 R5 SRD=0xC0 3KB .kpriv） */
void safety_wdt_init(void);    /* 启动 IWDG (~2.0s) 与 WWDG (1.56~49.9ms 窗口)，调试期冻结 */
void safety_wdt_feed(void);    /* 仅当 CFI、栈哨兵与任务存活均通过时喂双看门狗 */
void safety_wwdg_kick_safe(void); /* 在 WWDG 开窗期内安全喂狗（供长延时分段调用） */

/**
 * @brief  触发看门狗复位测试
 * @param  mode 1=IWDG 停喂超时测试 (~2s), 2=WWDG 下窗口违例早喂测试
 * @return 1=已触发测试，0=当前构建未开启对应看门狗或参数非法
 */
uint8_t safety_wdt_trigger_test(uint8_t mode);

/* ==================== 硬件 RNG、乱序执行与等价实现随机化抗攻击 ==================== */
void     sec_rng_init(void);                                    /* 初始化片上真随机数发生器 RNG 与回退种子 */
uint32_t sec_rng_u32(void);                                     /* 采样 32-bit 随机数（异常自动回退 PRNG） */
uint32_t sec_fast_rand_u32(void);                               /* 非阻塞快速伪随机熵源（混入 DWT/RNG） */
void     sec_shuffle4(uint8_t ord[4]);                          /* 对 0..3 四项执行 Fisher-Yates 随机洗牌 */
void     sec_random_jitter_us(uint8_t max_us);                  /* 注入 1..max_us 随机微秒延时扰乱时序特征 */
void     sec_dummy_ops(void);                                   /* 执行随机轮数哑运算扰乱功耗侧信道 */
uint8_t  sec_mode_is_operational_double_check(void);            /* 安全态双读核验（两种等价实现随机切换） */

/**
 * @brief  恒定时间 PIN 码比对（固定 16 字节扫描 + 随机等价置换下标，防时序侧信道探测）
 * @param  input    用户输入字符串
 * @param  expected 期望密钥字符串
 * @param  exp_len  期望密钥长度 (1..15)
 * @return 1=完全匹配，0=不匹配或参数非法
 */
uint8_t  sec_const_time_pin_eq(const char *input, const char *expected, uint32_t exp_len);

/* ==================== 控制流签名校验 (CFI) ==================== */
void     cfi_begin(CfiContext *ctx, uint32_t seed);             /* 以种子初始化 CFI 上下文 */
void     cfi_step(CfiContext *ctx, uint32_t step_tag);          /* 旋转左移 5 位并异或当前阶段标签 */
uint8_t  cfi_verify(const CfiContext *ctx, uint32_t expected_sig); /* 校验最终签名，失败则计入 cfi_fails */

/* ==================== 分片抗干扰寄存器刷新、Class B 自检与故障切断 ==================== */
uint32_t safety_refresh_registers_slice(void);  /* 8 分片巡检并修复 RCC/FSMC/GPIO/TIM/USART/ADC/MPU/PVD 等 */
void     safety_init_unused_gpios_analog(void); /* 将未用 GPIO 置模拟输入降漏电（避开 PA13/14 与 GPIOH/I） */
uint8_t  safety_check_stacks(void);             /* 运行期检查所有任务栈底 0xA5A55A5A 哨兵 */
void     safety_hardware_failsafe_cutoff(void); /* 紧急切断电机/继电器/步进/蜂鸣并亮红灯 */
void     safety_inject_reg_tamper(void);        /* HIL 注入：故意篡改 TIM3->PSC 与 PF6 OSPEEDR */
void     safety_flash_crc_step(void);           /* Class B：每 5ms 分片扫描 256 words Flash 硬件 CRC32 */
void     safety_flash_crc_inject_tamper(void);  /* HIL 注入：置位单次 Flash CRC 翻转故障 */
void     safety_pvd_init(void);                 /* 配置 2.9V 电源电压监控 PVD 与 EXTI Line 16 中断 */

#endif /* SAFETY_SEC_H */
