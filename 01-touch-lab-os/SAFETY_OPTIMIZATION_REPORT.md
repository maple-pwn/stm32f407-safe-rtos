# 嵌入式系统综合实验设计与真机实测验收报告
## （一二三期全量 + 低像素极简 UI：安全隔离 + Class B 自检 + 极限空间压缩 (`596 B` SRAM / `50 KB` Flash) + DMA 刷屏 + 低功耗）

> **实验日期**：2026-12-23  
> **课程依据**：`1\嵌入式系统综合实验要求.pptx`、`1\DRV_Buzzer.c/.h`、`docs/` 验收自查清单及《Cortex-M4 实验指导书（3.1 ~ 3.23）》  
> **硬件平台**：野火霸天虎 `STM32F407ZGT6`（1024 KB Flash / 128 KB SRAM / 64 KB CCMRAM，25 MHz HSE → 168 MHz PLL）+ 4.5 寸 `ILI9806G` 854×480 彩屏（右 3/4 视口 `UI_X0=214, UI_W=640`）+ `GT5688` 五点电容触摸屏（`0xBA`, `swap_xy=1, inv_x=0, inv_y=0`）  
> **工具链**：`arm-none-eabi-gcc 16.1.0` + CMake + Ninja + OpenOCD `0.12.0` + `gdb-multiarch`  
> **验收结论**：**低像素极简 UI 终版（`task-735`，2026-12-23）双配置 0 警告编译通过，真机静音 HIL 100% PASS（主 SRAM `596 B` / Flash `50,480 B` / Home 全刷 `50,782 us`）；`inc/app_conf.h` 中 `APP_MUTE_BUZZER_HW = 1U` 用于测试静音，正式验收需发声请改回 `0U` 后重编烧录**

---

## 一、系统总体架构与三期优化落地对照

| 优化与安全维度 | 核心工程落地方案 | 关键源码位置 |
|---|---|---|
| **无标准库独立运行 (`-nostdlib`, Batch F1)** | `syscalls.c` 自实现独立 `memcpy/memmove/memset/strlen`（`-fno-lto -fno-builtin`），去除 `-specs=nano.specs/-specs=nosys.specs` 与 `__libc_init_array`，彻底消除 `crt0`/`__sf`/`_impure_data` 隐式残留，仅链接 `-lgcc` | [syscalls.c](src/syscalls.c)、[CMakeLists.txt](CMakeLists.txt)、[startup_stm32f407xx.s](src/startup_stm32f407xx.s) |
| **内核特权隔离与动态栈哨兵 (Batch A + F2)** | `.kpriv` 通过 MPU Region 5（`4 KB` 开启 **`SRD=0xC0`** 禁用高 `2×512 B` 子区 → 精确 **`3,072 B`**）隔离核心内核态；`SVC #0..#4` 指针与信号量白名单校验；`PendSV` 动态切换 Region 7（32 B 栈底 `AP=0` 护栏）；`BASEPRI=0x80`；任务存活看门狗 + TMR 擦洗 | [rtos.c](src/rtos.c)、[safety_sec.c](src/safety_sec.c)、[STM32F407ZGTx_FLASH.ld](cmake/STM32F407ZGTx_FLASH.ld) |
| **8 B 紧凑描述表与 CCMRAM 全迁 (Batch B + F3/F4)** | `DU_TMR_DESC[]` 70 项由 20 B/项压缩至 **8 B/项**（flags 编码符号位/32 位全范围/安全默认值）；`g_hil_*_snap`、`g_touch_info`、`s_sec_toast`、`s_paint_px/py` 等非 DMA 态全部迁入 `.ccmbss`，主 SRAM 仅留 `600 B`；0 B 堆 + 1.5 KB CCMRAM MSP | [data_unit.c](src/data_unit.c)、[ui_app.c](src/ui_app.c)、[touch_gt9xx.c](src/touch_gt9xx.c)、[periph_labs.c](src/periph_labs.c) |
| **中文字库裁剪、行字典压缩与低像素 UI (Batch F5 + UI 极简)** | `gen_font.py` 剥离注释后精准保留 `165` 个实引汉字，并采用 **2-bit 行模式 + Top-256 行字典**无损压缩（`11,594 B → 7,569 B → 4,626 B`）；重构 10 页面为直边平铺 UI，移除圆角/圆/斜线/粗线原语与 `SIN_Q14_0_90`，直走 `DMA2_Stream6` 填充 | [gen_font.py](tools/gen_font.py)、[lcd_ili9806g.c](src/lcd_ili9806g.c)、[ui_app.c](src/ui_app.c) |
| **实时调度与 DMA 加速刷屏 (Batch C)** | 速率单调优先级 `Task_HW(1) > Task_Act(2) > Task_Beep/LED(3) > Task_UI(4) > Idle(7)`；FSMC 读写分离 (`BTCR[4/5]/BWTR[4]`)；X 窗口缓存；主 SRAM `DMA2_Stream6` 填屏；350 kHz `GT5688` 自适应 1B/9B 扫描 | [main.c](src/main.c)、[lcd_ili9806g.c](src/lcd_ili9806g.c)、[touch_gt9xx.c](src/touch_gt9xx.c) |
| **低功耗与 Class B 自检 (Batch D + E)** | `Idle WFI` + `DBG_SLEEP`；`TIM14_CH1 (PF9)` PWM 30 s 自动调暗 25%；`RCC LPENR`；`GPIOA..G` 未用脚模拟态（避开 `PA13/14` 与 `GPIOH/I`）；`TIM2_TRGO` ADC1；上电汇编 `March C-` + 运行期分片 `Flash HW-CRC32` + `PVD 2.9 V` | [system_stm32f407.c](src/system_stm32f407.c)、[patch_flash_crc.py](tools/patch_flash_crc.py)、[safety_sec.c](src/safety_sec.c) |

---

## 二、三阶段构建空间与实测性能对比数据

由 `arm-none-eabi-gcc 16.1.0`（`-Wall -Wextra` **0 警告**）、`arm-none-eabi-size -A` 与片上 `DWT_CYCCNT`（168 MHz）实测得到的精确对比如下：

### 1. Flash / 主 SRAM / CCMRAM 三阶段演进

| 对比指标 | 初版基线 `Debug` (`-O0`) | 三期终版 `MinSizeRel` (`task-530`) | 自查补强版 `MinSizeRel` | **低像素 UI 终版 `MinSizeRel` (`task-735` 真机已验)** | 较初版 `Debug` 优化幅度 |
|---|---:|---:|---:|---:|---|
| **Flash 占用** | `96,860 B` (`9.24%`) | `56,016 B` (`5.34%`) | `56,852 B` (`5.42%`) | **`50,480 B` (`4.81%`)** | **减少 `46,380 B` (-47.88%)** |
| **主 SRAM 占用** | `15,728 B` (`12.00%`) | `600 B` (`0.46%`) | `596 B` (`0.45%`) | **`596 B` (`0.45%`)** | **减少 `15,132 B` (-96.21%)** |
| **CCMRAM 实际分配** | `0 B` (`0.00%`) | `9,280 B` (`14.16%`) | `9,312 B` (`14.21%`) | **`9,312 B` (`14.21%`)** | `.kpriv 3,072 + .ccmbss 4,704 + ._msp_stack 1,536` |
| **中文字库占用** | `~22 KB` (645 字) | `7,569 B` (`281` 字压缩) | `7,569 B` (`281` 字压缩) | **`4,626 B` (`165` 字压缩)** | 2-bit 行模式 + Top-256 行字典 |
| **Flash CRC 签名** | 无 | `56,004 B` @ `0x0800DAC4` | `56,840 B` @ `0x0800DE08` | **`50,468 B` (`12,617 words`) @ `0x0800C524`** | `CRC32 = 0xD2CB8133` |

> **说明**：2026-12-23 低像素 UI 终版 `Debug (-O0 -g3)` 编译为 Flash `77,780 B (7.42%)`、主 SRAM `6,812 B (5.20%)`，`[patch_flash_crc]` 签名 `77,768 B (19,442 words) @ 0x08012FC8, CRC32 = 0x5A28C614`（0 警告）。

> **主 SRAM `596 B` 精确构成**（`arm-none-eabi-size -A` 实测）：`.data = 28 B` + `.bss = 288 B`（含 `s_adc_dma_buf 40 B`、`s_dma_fill_color 2 B`、`s_ts 42 B`）+ `.noinit = 280 B`（`s_persist_a/b`）；`__sf`、`_impure_data`、`object.0` 等 `newlib` 残留全部归零。  
> **CCMRAM 说明**：`._msp_stack` (`1,536 B`) 锚定于 `0x1000FA00..0x10010000`，故 `ld --print-memory-usage` 显示地址跨度 `64 KB`，实际分段占用仅 `9,312 B`（`14.21%`；`_ekpriv=0x10000ab4` 实占 `2,740 B`）。

### 2. DWT 实时性与刷屏性能对比（`MinSizeRel`，168 MHz）

| 性能实测项 | Batch B 优化前基线 | 三期终版 (`task-530`) | **低像素 UI 终版 (`task-735`)** | 实测结论 |
|---|---:|---:|---:|---|
| **Home 全屏重绘耗时** | `17,686,318 cy` (`105,275 us`) | `9,716,552 cy` (`57,836 us`) | **`8,531,446 cy` (`50,782 us`)** | 较初态 **-51.76%**（较三期再省 `7.05 ms`） |
| **空闲触摸扫描耗时** | `58,038 cy` (`345 us`) | `28,262 cy` (`168 us`) | **`28,277 cy` (`168 us`)** | **-51.30%（加速 2.05×）** |
| **LCD DMA 异步填充同步** | 无（CPU 轮询） | `post=383, pend=383` | **`post=410, pend=410`** | 10 页遍历零丢失同步完成 |
| **全刷期高优先执行器抖动** | 未分级 | `58 us` | **`15 us`** | Prio 2 `Task_Act` 微秒级低抖动 |

---

## 三、Cortex-M4 8 区域 MPU 与内存隔离架构

```
  [非特权业务任务: Task_Act / Task_Beep / Task_LED / Task_UI / Idle (CONTROL=0x03)]
       │                                      │
       ├─ 越权写内核区 0x10000030 (Region 5: 3 KB AP=2, SRD=0xC0) ─► MemManage (Test H1)
       ├─ 栈溢出触及栈底 32B 护栏 (Region 7: AP=0)                 ─► MemManage (Test H3, FAULT_STACK)
       ├─ 越权写外设 0x40000434 (Region 4: AP=1)                   ─► MemManage (Test F2)
       ├─ 正常访问彩屏 0x60000000 (Region 6: Strongly-Ordered, AP=3) ─► FSMC 流畅刷屏
       └─ 状态读写 / 延时 / 信号量 / DWT 读取                      ─► svc #0..#4 (指针与白名单校验)
                                                      │
  [特权内核 & 唯一 I/O 边界: Task_HW (CONTROL=0x02)] ◄─┘
       ├─ .kpriv (0x10000000..0x10000C00, 实占 2,740 B / 3,072 B) ─► 省 1 KB 给 .ccmbss
       ├─ .ccmbss (0x10000C00..0x10001E40, 4,672 B) + MSP (1,536 B) ─► CPU 零等待高频区
       └─ 主 SRAM (0x20000000..0x20000258, 仅 600 B)               ─► DMA2 缓冲 + .noinit
```

---

## 四、真机在环（HIL）最终验收实测记录（`task-735`, `MinSizeRel`, 蜂鸣器物理静音）

通过 ST-LINK/V2 + OpenOCD `0.12.0` + `gdb-multiarch` 烧录 `build/stm32f407_marquee.elf` 后运行 `hil_final.gdb` 的完整实测输出如下：

### 1. 硬件、MPU、低功耗与 Class B 基线

- **核心时钟与屏参**：`SystemCoreClock = 0x0A037A00`（`168,000,000 Hz`），`g_lcd_id = 0x9806`，`GT5688`（`i2c_addr = 186 / 0xBA`, `product_id = "5688"`, `fw_ver = 256`, `swap_xy = 1, inv_x = 0, inv_y = 0`）。
- **MPU / 低功耗 / PVD / 未使用 GPIO**：`MPU->CTRL = 0x5`、`DBGMCU->CR = 0x7`、`GPIOA->MODER = 0xebeb6dfc`、`PWR->CR = 0xc0f0`（`PVDE=1, PLS=2.9V`）、`EXTI->IMR = 0x10300`。
- **TIM2-ADC1 与背光 PWM 调暗**：`vdda = 3307 mV, pot = 451 mV, aux = 2502 mV, temp_x10 = 298`（`29.8 °C`）；`g_hil_cmd=17` 后 `bl_pct: 100 -> 25`、`TIM14->CCR1: 1000 -> 250`。
- **Option Bytes（BOR / RDP）评估说明**：开发板刻意不烧录 `RDP Level 1` 以保持 SWD 在线调试能力，运行期由 `PVD 2.9 V` 提供掉电早期切断保护；量产时可按需烧写 `OB_BOR_LEVEL3` 与 `RDP Level 1`。

### 2. 全套攻防、容错与 Class B 自检实测汇总

| 测试项 | 注入故障 / 验证场景 | 真机实测输出证据 (`task-735`) | 结论 |
|---|---|---|---|
| **Class B RAM** | 上电 `March C-`（SRAM + CCMRAM） | `g_ram_march_ok = 1` | **PASS** |
| **Class B Flash** | 运行期 HW-CRC32 + 篡改 (`cmd=14`) + 软复位 (`cmd=4`) | `passes=29, fails=0, sec_mode=0x5A3C` → 篡改 `passes=32, fails=1, sec_mode=0xC3A5` → 软复位 `warm=1, cause=2, sec_mode=0xC3A5, ram_march=1, crc_passes=2` | **PASS** |
| **RandExec** | 随机乱序序列与等价实现双路径统计 | `seq_ops = 1978, eq_a = 48534, eq_b = 47237` | **PASS** |
| **Test A** | 三异构掩码 TMR 单副本位翻转 | `tmr_repairs = 1, tmr_unrecov = 0` | **PASS** |
| **Test B** | 8 分片周期寄存器刷新自愈 | `reg_repairs = 2, TIM3_PSC = 3` | **PASS** |
| **Test C** | `TXEIE` 串口中断发送（蜂鸣器静音跳过） | `tx = 56 -> 70`（`PG7` 恒低静音） | **PASS** |
| **Test G** | 恒定时间认证 3 次失败锁定 | `fails = 3, locked = 1` | **PASS** |
| **Test H2** | 非特权 SVC 越权指针/白名单拒绝 | `cfi = 0 -> 1` | **PASS** |
| **Test H1** | 非特权任务越权写 `.kpriv` (`0x10000030`) | `warm = 1, cause = 6, fault = 2, addr = 10000030` | **PASS** |
| **Test H3** | 任务触发 MPU Region 7 栈底 32 B 护栏 | `warm = 1, cause = 6, fault = 5, stack_fails = 1, addr = 100016E0` | **PASS** |
| **Test H4** | `Task_UI` 死循环挂起触发任务看门狗 | `csr = 0x44000000, warm = 1, cause = 6, cold = 1, warm_cnt = 4, fault = 7, hung_id = 4` | **PASS** |
| **Test D** | 软复位 + 硬件 CRC32/UID 参数恢复 | `warm = 1, cause = 2, servo = 135, led_per = 600` | **PASS** |
| **Test F1** | MPU Region 0 空指针写入拦截 | `warm = 1, cause = 6, fault = 2, addr = 00000000` | **PASS** |
| **Test F2** | MPU Region 4 非特权越权写 `TIM3->CCR1` | `warm = 1, cause = 6, fault = 2, addr = 40000434` | **PASS** |
| **Test E1** | `IWDG` 独立看门狗超时热恢复与切断 | `csr = 0x24000000, warm = 1, cause = 4, dc_run = 0` | **PASS** |
| **Test E2** | `WWDG` 窗口看门狗早喂违例热恢复 | `csr = 0x44000000, warm = 1, cause = 5, dc_run = 0` | **PASS** |

---

## 五、核心工程经验与排查总结

1. **`-nostdlib` 下 GCC `-Os` 循环识别的 `strlen` 陷阱**：去掉 `libc_nano` 后，`-Os` 会把 `mini_fmt.c` 的手写 `while (s[len]) len++;` 优化成隐式 `strlen` 调用；在 `syscalls.c` 中补充独立 `strlen` 并以 `-fno-lto -fno-builtin -fno-tree-loop-distribute-patterns` 编译即可避免 LTO 自递归并实现全工程 0 `newlib` 残留。
2. **MPU `SRD`（Sub-Region Disable）无损回收对齐碎片**：`4 KB` MPU 区域天然包含 8 个 `512 B` 子区；对 Region 5 设置 `SRD = 0xC0` 禁用高 `1 KB` 子区后，实际占用 `2,740 B` 的 `.kpriv` 依然获得完整特权写保护，同时为 `.ccmbss` 腾出 `1,024 B` 宝贵连续空间。
3. **LTO 全程序优化下的后链接 `.flash_crc` 常量折叠陷阱**：`-flto -flto-partition=one` 会将初始魔数为 `0x43524330UL` 的 `const g_flash_crc_hdr` 误判折叠；声明为 `const volatile` 并添加 `__asm volatile ("" : "+r"(hdr))` 屏障彻底解决。
4. **持久区节流与硬件 `CRC->DR` 纪元竞争**：修正 `du_persist_save_if_dirty()` 为 `||` 判断保证最小 `1000 ms` 间隔，消除周期 ADC 更新对 ~305 ms Flash CRC 扫描的频繁打断。
5. **非特权线程读取 `DWT_CYCCNT` 与 `SVC #4` 指针权限边界**：`DWT_CYCCNT` 通过 `DU_SVC_GET_CYCCNT` 代理；而用户态输出指针参数（如 `s_ts`）必须严格留在 `rtos_svc_user_write_ok()` 放行的主 SRAM 或当前任务活动栈中。
