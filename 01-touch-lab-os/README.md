# 野火霸天虎 STM32F407ZGT6 安全隔离多任务触控中台 (Touch Lab OS)

基于 **野火霸天虎（`STM32F407ZGT6`）** + **4.5 寸 854×480 MCU 16-bit 彩屏 (`ILI9806G`) + 5 点电容触摸 (`GT5688`)**，结合 **自研 Cortex-M4F 抢占式轻量安全 RTOS 内核**，整合《Cortex-M4 实验指导书》第 3 章 **全部 23 个实验（3.1 ~ 3.23）** 及课程安全综合实验要求（容错、抗干扰、抗攻击、低功耗、Class B 自检、极限空间压缩），共 **10 个中文/英文触控页面**（UI 严格位于右侧 `640×480` 区域 `UI_X0=214`，左侧 `x=0..213` 恒黑并屏蔽触摸）。

## 核心文档导航

- **真机验收报告**：[SAFETY_OPTIMIZATION_REPORT.md](SAFETY_OPTIMIZATION_REPORT.md)（三期优化与 HIL 实测数据）
- **全策略技术详解**：[OPTIMIZATION_STRATEGIES_GUIDE.md](OPTIMIZATION_STRATEGIES_GUIDE.md)（架构、MPU、TMR、Class B、DMA 与低功耗详述）
- **23 项外设验收基线**：[EXPERIMENT_VERIFICATION_REPORT.md](EXPERIMENT_VERIFICATION_REPORT.md)

## 硬件与引脚映射（无冲突实板验证）

| 模块 | 芯片/协议 | 霸天虎 STM32F407ZGT6 引脚 |
| --- | --- | --- |
| 主控 & 时钟 | `STM32F407ZGT6` | HSE `25 MHz` → PLL `168 MHz`（AHB 168 / APB1 42 / APB2 84 MHz，CSS 掉振回退 HSI） |
| 4.5 寸 854×480 液晶屏 | `ILI9806G` (`0x9806`) FSMC 16-bit | Bank1 NORSRAM3 (`0x68000000`/`0x68000002`), `CS=PG10`, `DC=PF0`, `WR=PD5`, `RD=PD4`, `RST=PF11`, `BK=PF9 (TIM14_CH1 PWM)`, `D0~D15` |
| 5 点电容触摸屏 | `GT5688` (I2C `0xBA`, `swap_xy=1, inv_x=0, inv_y=0`) | Soft-I2C `SCL=PD7`, `SDA=PD3`, `RST=PD6`, `INT=PG8` |
| 3.1 RGB 彩灯 | 共阳极低电平亮 | `PF6`(红)、`PF7`(绿)、`PF8`(蓝) |
| 3.2 蜂鸣器 | 有源高电平响（1 ms 非阻塞 `DRV_Buzzer`，含 `APP_MUTE_BUZZER_HW` 物理静音开关） | `PG7`（当前默认静音，验收改 `0U`） |
| 3.3 直流电机 | `TIM3_CH1` 20 kHz PWM + DIR | `PA6`(PWM)、`PA7`(方向) |
| 3.4 舵机 | `TIM4_CH1` 50 Hz (0.5~2.5 ms) | `PB6` |
| 3.5 四相八拍步进电机 | GPIO 推挽输出 | `PC6`、`PC7`、`PC8`、`PC9` |
| 3.6 串口 1 | `USART1` 115200 8N1 (`RXNEIE`/`TXEIE` 全中断) | `PA9`(TX)、`PA10`(RX)，支持 `CHALLENGE`, `AUTH 4070`, `LED R/G/B/OFF`, `BEEP`, `STATUS` |
| 3.7 继电器 | GPIO 推挽输出 | `PA4` |
| 3.8 SysTick | 1 ms 滴答 + 秒表 | Cortex-M4 SysTick + DWT 微秒计时 |
| 3.9 按键 & 数码管 | 实体按键消抖 + 4×4 触控键盘 + 8 位七段数码管 | `KEY1=PA0`、`KEY2=PC13`（双键同按硬件急停） |
| 3.10 ADC & 3.14 温度 | `TIM2_TRGO` 1 kHz 触发 + `DMA2_Stream0` 循环采集 | `PB0`(电位器 CH8)、`PB1`(光敏电阻 CH9)、片内温度(CH16)、`VREFINT`(CH17) |
| 3.11 红外 & 3.15 光电 | `EXTI9`/`EXTI8` 下降沿解码/计数 + 3 拍消抖滤波 | `PB9`(IR NEC)、`PB8`(光电开关) |
| 3.12 & 3.13 屏显/触控 | 彩条检测 + 5 指画板 + `DMA2_Stream6` 异步填充 | `ILI9806G` + `GT5688` |
| 3.16 ~ 3.22 安全 RTOS | 8 区 MPU + 非特权隔离 + `SVC #0..#4` + FPU 惰性保存 | `Task_HW` (特权) / `Task_Act` / `Task_Beep` / `Task_LED` / `Task_UI` / `Idle` (非特权) |
| 3.23 & 安全监控页 | 全外设综合测试 + 故障注入/容错/安全态总览 | 触摸中台第 9 / 10 页 |

## 工程结构

```text
.
├── CMakeLists.txt
├── cmake/
│   ├── arm-none-eabi-gcc.cmake      # ARM GCC 交叉编译工具链
│   └── STM32F407ZGTx_FLASH.ld       # 1MB Flash / 128KB SRAM / 64KB CCMRAM (.kpriv 3KB + .ccmbss + 1.5KB MSP)
├── inc/
│   ├── app_conf.h                   # 模块编译开关、APP_MUTE_BUZZER_HW 与 Debug/MinSizeRel 自动策略
│   ├── stm32f407xx_min.h            # STM32F407 精简寄存器定义
│   ├── board_batianhu_f407.h        # 野火霸天虎全引脚映射
│   ├── font_data.h                  # 8x16 ASCII + 165 字 2-bit/Top-256 行字典压缩中文字库 (4,626 B)
│   ├── mini_fmt.h                   # 零堆 mini_snprintf 声明
│   ├── drv_buzzer.h                 # 非阻塞节奏表蜂鸣器接口
│   ├── data_unit.h                  # 三异构掩码 TMR 数据仓与 .noinit 持久结构定义
│   ├── safety_sec.h                 # MPU/WDT/RNG/CFI/等价实现/Class B 自检接口
│   ├── rtos.h                       # Cortex-M4F 抢占式非特权 RTOS 内核接口
│   ├── lcd_ili9806g.h               # FSMC 854x480 液晶驱动与背光 PWM 接口
│   ├── touch_gt9xx.h                # GT5688/GT9xx 5 点电容触摸驱动
│   ├── periph_labs.h                # 外设驱动与唯一特权同步入口 hw_io_sync_step()
│   └── ui_app.h                     # 640x480 (右侧3/4视口) 10 页面触控中台 UI
├── src/
│   ├── startup_stm32f407xx.s        # 向量表 + 上电纯寄存器 RAM March C- + 无 crt0 直启 main
│   ├── system_stm32f407.c           # 168MHz PLL / CSS / DWT / DBG_SLEEP / WFI 延时
│   ├── syscalls.c                   # -nostdlib 独立 memcpy/memmove/memset/strlen
│   ├── rtos.c                       # BASEPRI 临界区 + 动态 MPU R7 栈护栏 + SVC + 任务 WDG
│   ├── mini_fmt.c                   # 零堆格式化实现
│   ├── drv_buzzer.c                 # 1 ms SysTick 非阻塞发声驱动
│   ├── data_unit.c                  # 8B DU_TMR_DESC 描述表 + 等价表决 TMR + HW-CRC32/UID 持久区
│   ├── safety_sec.c                 # 8 区 MPU (R5 SRD=0xC0) + 三重 WDT + 8 分片刷新 + Flash CRC + PVD
│   ├── lcd_ili9806g.c               # 读写分离 FSMC + X 窗口缓存 + DMA2 填屏 + 压缩字库解码
│   ├── touch_gt9xx.c                # 350kHz 软 I2C + 自适应 1B/9B 扫描
│   ├── periph_labs.c                # DMA2 ADC1 + TXEIE UART + 乱序随机执行/CFI 同步边界
│   ├── ui_app.c                     # 脏位掩码局部刷新 10 页面触控界面
│   └── main.c                       # 速率单调任务编排与入口
└── tools/
    ├── gen_font.py                  # 自动提取源码字符串实引汉字并生成压缩 font_data.h
    └── patch_flash_crc.py           # 构建期回填硬件同构 CRC32 至 .flash_crc 段
```

## 编译与烧录

```powershell
# 新增或修改中文字符后，编译前必须重新生成压缩字库：
uv run --with pillow python tools/gen_font.py

# Debug 模式（-O0 -g3，自动关闭 IWDG/WWDG，Flash 77,780 B / 主 SRAM 6,812 B）
cmake --build build_debug

# MinSizeRel 模式（-Os -flto -nostdlib，0 警告，Flash 50,480 B / 主 SRAM 596 B / CCMRAM 实际 9,312 B）
cmake --build build

# 烧录并复位运行（需接入 ST-LINK/V2；现场需发声时将 inc/app_conf.h 中 APP_MUTE_BUZZER_HW 改为 0U）
cmake --build build --target flash
```
