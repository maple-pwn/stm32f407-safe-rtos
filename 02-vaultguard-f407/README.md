# VaultGuard F407 — STM32F407ZGT6 高安全电子密码控制器

基于 **野火霸天虎（`STM32F407ZGT6`）** + **4.5 寸 854×480 MCU 16-bit 彩屏 (`ILI9806G`) + 5 点电容触摸 (`GT5688`)** 与 **自研 Cortex-M4F 抢占式非特权安全 RTOS 内核**，在保留全套容错、抗干扰、抗攻击、低功耗与 IEC 60730 Class B 自检底座之上，构建的 **VaultGuard F407 高安全电子密码控制器**（5 页低像素极简触控界面，UI 严格位于右侧 `640×480` 区域 `UI_X0=214`，左侧 `x=0..213` 恒黑并屏蔽触摸）。

## 核心文档导航

- **设计与真机验收报告（含 Bug 排查实录）**：[SAFETY_OPTIMIZATION_REPORT.md](SAFETY_OPTIMIZATION_REPORT.md)
- **全策略与极限压缩技术详解**：[OPTIMIZATION_STRATEGIES_GUIDE.md](OPTIMIZATION_STRATEGIES_GUIDE.md)
- **23 项基础外设验收基线**：[EXPERIMENT_VERIFICATION_REPORT.md](EXPERIMENT_VERIFICATION_REPORT.md)

## 极限压缩与真机核心指标（2026-12-26，`MinSizeRel`）

| 指标 | 实测值 | 说明 |
| --- | --- | --- |
| **Flash 占用** | **`50,028 B` (`4.77%`)** | 较初版 `Debug` (`96,860 B`) **-48.35%**；已签名 `CRC32=0x14D0742C` |
| **主 SRAM 占用** | **`340 B` (`0.26%`)** | **`.data = 0 B`**, **`.bss = 44 B`** (DMA2 硬件物理下限), `.noinit = 296 B` |
| **`.kpriv` 内核保护段** | **`2,368 B / 2,560 B`** | MPU Region 5 **`SRD=0xE0`**（特权 RW / 非特权 RO） |
| **CCMRAM 实际分配** | **`10,024 B` (`15.30%`)** | `.kpriv 2,560 B + .ccmbss 5,928 B + MSP 1,536 B` |
| **统一无损压缩字库** | **`5,087 B`** | 95 ASCII + 194 汉字共享规范 Huffman + 半行差分 + Top-32 整行字典 |
| **静置刷屏闪烁** | **`diff = 0`** | 开机 `frames=1`、`PAGE_VAULT` 2s / `PAGE_PASSWD` 1s 零重复刷屏；5 页全刷 `72.9~76.5 ms` |
| **6 任务栈水位** | **全部 `≤ 70%`** | `Task_HW 70%` / `Task_UI 68%` / `Task_LED 30%` / `Act & Beep 23%` / `Idle 19%` |

## 5 页低像素触控界面与主要安全功能

1. **密码锁控主面板 (`PAGE_VAULT`)**：8 位暗显星号数码管、动态 Fisher-Yates 洗牌防肩窥 4×4 键盘、30 s 自动回锁、15 s 输入超时清空、3 次错密 30 s 锁止（跨软/看门狗复位保持不绕过）、默认 PIN `4070`。
2. **改密与远程鉴权 (`PAGE_PASSWD`)**：仅解锁态允许 3 步改密（禁弱口令 + 15 s 超时擦除中间态）、`CHALLENGE` 硬件 UID 挑战码与 `USART1` 恒定时间鉴权状态监控。
3. **防拆与权限联锁 (`PAGE_ENV_LOCK`)**：光电门磁/光敏开盖/超温预警及双通道 ADC 示波器；锁闭态禁止越权操作执行器（继电器/锁舌舵机/散热风机/步进机械闩）及禁止篡改防拆开关与温度阈值。
4. **审计日志与任务 (`PAGE_AUDIT_LOG`)**：`USART1` 安全审计日志环形窗口（36 字符截断）、6 任务栈水位与信号量实时监控。
5. **安全监控与注入 (`PAGE_SAFETY_SEC`)**：冷热启动原因、TMR/REG/FCRC/CFI/STK/MPU/CSS 遥测，一键注入 TMR 位翻转、寄存器篡改、Flash CRC 篡改、软复位、IWDG 测试及静音蜂鸣音效面板；其中 `TMR翻转`/`篡改REG` 注入带累计自愈计数、~1 s 柔和绿框高亮反馈及 `USART1` 审计日志记录。

## 硬件与引脚映射（实板验证）

| 模块 | 芯片/协议 | 霸天虎 STM32F407ZGT6 引脚 |
| --- | --- | --- |
| 主控 & 时钟 | `STM32F407ZGT6` | HSE `25 MHz` → PLL `168 MHz`（AHB 168 / APB1 42 / APB2 84 MHz，CSS 掉振回退 HSI） |
| 4.5 寸 854×480 彩屏 | `ILI9806G` (`0x9806`) FSMC 16-bit | Bank1 NORSRAM3 (`0x68000000`/`0x68000002`), `CS=PG10`, `DC=PF0`, `WR=PD5`, `RD=PD4`, `RST=PF11`, `BK=PF9 (TIM14_CH1 PWM)`, `D0~D15` |
| 5 点电容触摸 | `GT5688` (I2C `0xBA`, `swap_xy=1, inv_x=0, inv_y=0`) | Soft-I2C `SCL=PD7`, `SDA=PD3`, `RST=PD6`, `INT=PG8` |
| 指示灯 / 蜂鸣器 | 共阳 RGB LED / 有源蜂鸣器（含 `APP_MUTE_BUZZER_HW`） | `PF6`(R), `PF7`(G), `PF8`(B) / `PG7`（开发测试默认静音） |
| 执行器组 | 直流散热风机 / 锁舌舵机 / 步进闩 / 继电器 | `PA6/PA7` (`TIM3` 20 kHz), `PB6` (`TIM4` 50 Hz), `PC6~PC9`, `PA4` |
| 串口 1 | `USART1` 115200 8N1 (`RXNEIE`/`TXEIE`) | `PA9`(TX), `PA10`(RX)，支持 `AUTH`/`LOCK`/`OPEN`/`PASSWD`/`CHALLENGE`/`STATUS`/`UNLOCK` |
| 按键 & 传感器 | 实体键 / ADC1 DMA2 / 红外 & 门磁光电 | `KEY1=PA0`, `KEY2=PC13` (双按急停), `PB0`(VR), `PB1`(LS), 片内温度/VREF, `PB9`(IR), `PB8`(光电) |

## 编译与烧录

```powershell
# 新增或修改中文字符后，编译前必须重新生成统一无损压缩字库：
uv run --with pillow python tools/gen_font.py

# Debug 模式（-O0 -g3，自动关闭 IWDG/WWDG，Flash 78,024 B / 主 SRAM 7,308 B）
cmake --build build_debug

# MinSizeRel 模式（-Oz -flto -nostdlib，0 警告，Flash 50,028 B / 主 SRAM 340 B / CCMRAM 10,024 B）
cmake --build build

# 烧录并复位运行（现场验收需发声时将 inc/app_conf.h 中 APP_MUTE_BUZZER_HW 改为 0U）
cmake --build build --target flash
```
