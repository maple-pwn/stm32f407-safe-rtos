/**
 * @file    board_batianhu_f407.h
 * @brief   野火霸天虎 (EmbedFire Batianhu) STM32F407ZGT6 板级全外设引脚映射与 RGB 内联操作
 * @details 无冲突规划，覆盖《Cortex-M4 实验指导书》第 3 章全部 3.1 ~ 3.23 实验。
 *
 * [板载实测外设]
 *   RGB LED (共阳低电平亮): PF6(R), PF7(G), PF8(B)
 *   蜂鸣器 BEEP (高电平响): PG7（受 app_conf.h 中 APP_MUTE_BUZZER_HW 控制）
 *   实体按键:               KEY1 = PA0 (按下高电平), KEY2 = PC13 (按下高电平)
 *   串口 USART1 (CH340):    PA9 (TX, AF7), PA10 (RX, AF7), 115200 8N1
 *   板载电位器/光敏 ADC:    PB0 (VR, ADC1_IN8) + PB1 (LS光敏, ADC1_IN9) + 片内温度 CH16 + VREFINT CH17
 *   4.5寸 854x480 LCD:      FSMC Bank1 NORSRAM3 (0x68000000 / 0x68000002)
 *                           CS=PG10(NE3), DC=PF0(A0), WR=PD5, RD=PD4, RST=PF11, BK=PF9(TIM14_CH1 PWM)
 *                           D0..D15 = PD14,PD15,PD0,PD1, PE7..PE15, PD8,PD9,PD10
 *   5点电容触摸屏:           GT5688 Soft-I2C (地址 0xBA, swap_xy=1, inv_x=0, inv_y=0)
 *                           SCL=PD7, SDA=PD3, RST=PD6, INT=PG8
 *
 * [外接实验拓展引脚 (真实输出波形/采集，无外接模块时屏幕同步可视化)]
 *   3.3 直流电机:            PA6 (TIM3_CH1 20kHz PWM), PA7 (DIR)
 *   3.4 舵机 50Hz PWM:       PB6 (TIM4_CH1 50Hz, 0.5~2.5ms)
 *   3.5 四相八拍步进电机:     PC6, PC7, PC8, PC9
 *   3.7 继电器控制:          PA4
 *   3.11 红外 NEC 接收:      PB9 (EXTI9 下降沿)
 *   3.15 光电开关计数:       PB8 (EXTI8 下降沿 + 3 拍消抖)
 */
#ifndef BOARD_BATIANHU_F407_H
#define BOARD_BATIANHU_F407_H

#include "stm32f407xx_min.h"

/* 板载引脚描述结构体 */
typedef struct {
    GPIO_TypeDef *port;           /* GPIO 端口寄存器基址指针 */
    uint8_t       pin;            /* 引脚号 (0..15) */
    uint32_t      rcc_ahb1en_bit; /* 对应 RCC->AHB1ENR 时钟使能位 */
    const char   *name;           /* 调试/日志可读名称 */
} BoardPin;

#define BOARD_LED_COUNT 3U /* 板载 RGB 三色灯通道数 */
#define LED_R_IDX       0U /* 红灯索引 (PF6) */
#define LED_G_IDX       1U /* 绿灯索引 (PF7) */
#define LED_B_IDX       2U /* 蓝灯索引 (PF8) */

/* LCD FSMC 控制引脚 */
#define LCD_CS_PORT     GPIOG
#define LCD_CS_PIN      10U   /* FSMC_NE3 片选 */
#define LCD_DC_PORT     GPIOF
#define LCD_DC_PIN      0U    /* FSMC_A0 命令/数据选择 */
#define LCD_WR_PORT     GPIOD
#define LCD_WR_PIN      5U    /* FSMC_NWE 写使能 */
#define LCD_RD_PORT     GPIOD
#define LCD_RD_PIN      4U    /* FSMC_NOE 读使能 */
#define LCD_RST_PORT    GPIOF
#define LCD_RST_PIN     11U   /* 液晶硬件复位（低有效） */
#define LCD_BK_PORT     GPIOF
#define LCD_BK_PIN      9U    /* 液晶背光 (TIM14_CH1 AF9 1kHz PWM) */

/* 电容触摸屏引脚 (软件模拟 I2C, 约 350 kHz) */
#define GTP_SCL_PORT    GPIOD
#define GTP_SCL_PIN     7U    /* 开漏 SCL */
#define GTP_SDA_PORT    GPIOD
#define GTP_SDA_PIN     3U    /* 开漏 SDA */
#define GTP_RST_PORT    GPIOD
#define GTP_RST_PIN     6U    /* 触摸芯片复位（低有效） */
#define GTP_INT_PORT    GPIOG
#define GTP_INT_PIN     8U    /* 触摸中断/地址选择引脚 (启动拉低选 0xBA) */

/* 板载固有外设引脚 */
#define KEY1_PORT       GPIOA
#define KEY1_PIN        0U    /* K1 用户按键（高有效，与 K2 同按触发硬件急停） */
#define KEY2_PORT       GPIOC
#define KEY2_PIN        13U   /* K2 用户按键（高有效） */
#define BEEP_PORT       GPIOG
#define BEEP_PIN        7U    /* 有源蜂鸣器（高电平响） */
#define USART1_TX_PORT  GPIOA
#define USART1_TX_PIN   9U    /* USART1_TX (AF7) */
#define USART1_RX_PORT  GPIOA
#define USART1_RX_PIN   10U   /* USART1_RX (AF7) */
#define ADC_POT_PORT    GPIOB
#define ADC_POT_PIN     0U    /* VR 板载电位器 (ADC1_IN8) */
#define ADC_AUX_PORT    GPIOB
#define ADC_AUX_PIN     1U    /* LS 板载光敏电阻 (ADC1_IN9) */

/* 外接实验扩展引脚 */
#define DCMOTOR_PWM_PORT GPIOA
#define DCMOTOR_PWM_PIN  6U   /* TIM3_CH1 AF2 20 kHz 调速 PWM */
#define DCMOTOR_DIR_PORT GPIOA
#define DCMOTOR_DIR_PIN  7U   /* 直流电机方向控制 */
#define SERVO_PWM_PORT   GPIOB
#define SERVO_PWM_PIN    6U   /* TIM4_CH1 AF2 50 Hz 舵机控制 */
#define STEPPER_PORT     GPIOC
#define STEPPER_PIN_A    6U   /* 步进电机 A 相 */
#define STEPPER_PIN_B    7U   /* 步进电机 B 相 */
#define STEPPER_PIN_C    8U   /* 步进电机 C 相 */
#define STEPPER_PIN_D    9U   /* 步进电机 D 相 */
#define RELAY_PORT       GPIOA
#define RELAY_PIN        4U   /* 继电器驱动输出 */
#define IR_RECV_PORT     GPIOB
#define IR_RECV_PIN      9U   /* 红外 NEC 解码输入 (EXTI9) */
#define PHOTO_SW_PORT    GPIOB
#define PHOTO_SW_PIN     8U   /* 光电开关输入 (EXTI8) */

/* RGB 三色 LED 引脚配置表 */
static const BoardPin BOARD_LEDS[BOARD_LED_COUNT] = {
    { GPIOF, 6U, RCC_AHB1ENR_GPIOFEN, "LED_R (PF6)" },
    { GPIOF, 7U, RCC_AHB1ENR_GPIOFEN, "LED_G (PF7)" },
    { GPIOF, 8U, RCC_AHB1ENR_GPIOFEN, "LED_B (PF8)" },
};

/* 点亮指定索引 LED（共阳极低电平有效，写 BSRR 高 16 位拉低输出） */
static inline void board_led_on(uint8_t index)
{
    if (index < BOARD_LED_COUNT) {
        BOARD_LEDS[index].port->BSRR = (1UL << (BOARD_LEDS[index].pin + 16U));
    }
}

/* 熄灭指定索引 LED（写 BSRR 低 16 位拉高输出） */
static inline void board_led_off(uint8_t index)
{
    if (index < BOARD_LED_COUNT) {
        BOARD_LEDS[index].port->BSRR = (1UL << BOARD_LEDS[index].pin);
    }
}

/* 熄灭全部 RGB LED */
static inline void board_leds_all_off(void)
{
    for (uint8_t i = 0; i < BOARD_LED_COUNT; ++i) {
        board_led_off(i);
    }
}

/* 一次性设置 R/G/B 三色开关状态（非零为亮，零为灭） */
static inline void board_rgb_set(uint8_t r, uint8_t g, uint8_t b)
{
    if (r) { board_led_on(LED_R_IDX); } else { board_led_off(LED_R_IDX); }
    if (g) { board_led_on(LED_G_IDX); } else { board_led_off(LED_G_IDX); }
    if (b) { board_led_on(LED_B_IDX); } else { board_led_off(LED_B_IDX); }
}

/* 初始化 GPIOF 时钟与 PF6/PF7/PF8 推挽输出（默认先置灭避免上电闪亮） */
static inline void board_leds_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOFEN;
    (void)RCC->AHB1ENR;
    for (uint8_t i = 0; i < BOARD_LED_COUNT; ++i) {
        board_led_off(i);
        gpio_set_output(BOARD_LEDS[i].port, BOARD_LEDS[i].pin, 0U, 0U, 0U);
    }
}

#endif /* BOARD_BATIANHU_F407_H */
