# 野火霸天虎 STM32F407ZGT6 综合工程全策略技术详解

> **适用基线**：野火霸天虎 `STM32F407ZGT6`（1024 KB Flash / 128 KB SRAM / 64 KB CCMRAM，25 MHz HSE → 168 MHz PLL）  
> **人机交互硬件**：4.5 寸 `ILI9806G` 854×480 FSMC 彩屏 + `GT5688` 五点电容触摸屏（Soft-I2C `0xBA`）  
> **工具链与验证环境**：`arm-none-eabi-gcc 16.1.0` + CMake + Ninja + OpenOCD `0.12.0` + `gdb-multiarch`  
> **关联验收报告**：参见 [SAFETY_OPTIMIZATION_REPORT.md](SAFETY_OPTIMIZATION_REPORT.md) 与 [EXPERIMENT_VERIFICATION_REPORT.md](EXPERIMENT_VERIFICATION_REPORT.md)

---

## 一、系统总览、构建模式与工程铁律

### 1.1 系统五维策略架构图

```mermaid
flowchart TB
    Root["STM32F407ZGT6 综合安全与优化架构"]
    Root --> S1["1. 硬件特权隔离与抗攻击"]
    Root --> S2["2. 容错自愈与 Class B 自检"]
    Root --> S3["3. 存储与代码极限压缩"]
    Root --> S4["4. 实时调度与 DMA 加速"]
    Root --> S5["5. 低功耗协同与防漏电"]

    S1 --> S1a["Task_HW 唯一特权边界 + 5 业务任务非特权隔离"]
    S1 --> S1b["8 区域 MPU (R5 SRD=0xC0 3KB .kpriv + R7 动态栈护栏)"]
    S1 --> S1c["SVC #0..#4 指针/白名单防混淆代理人"]
    S1 --> S1d["RNG 动态掩码 + 恒定时间 PIN + CFI"]

    S2 --> S2a["三异构掩码 TMR + 后台擦洗"]
    S2 --> S2b[".noinit A/B 乒乓 + HW-CRC32/UID 热恢复"]
    S2 --> S2c["8 分片寄存器自愈 + IWDG/WWDG/TaskWDG + CSS"]
    S2 --> S2d["Class B: 上电 March C- + 运行期 Flash CRC + PVD 2.9V"]

    S3 --> S3a["-nostdlib 去 crt0/newlib, 主 SRAM 降至 596 B (0.45%)"]
    S3 --> S3b["8 B DU_TMR_DESC 表 + 低像素 UI + 165 字库, Flash 降至 50,480 B"]
    S3 --> S3c["CCMRAM 仅占 9,312 B + 0 B 堆 + 1.5 KB MSP"]

    S4 --> S4a["速率单调优先级 + BASEPRI 临界区分级"]
    S4 --> S4b["DMA2_Stream0 ADC + TXEIE UART + 非阻塞蜂鸣"]
    S4 --> S4c["FSMC 读写分离 + DMA2_Stream6 填屏 + 自适应触摸"]

    S5 --> S5a["Idle WFI + DBG_SLEEP 调试保活"]
    S5 --> S5b["TIM14 PWM 背光 30s 调暗 + RCC LPENR 门控"]
    S5 --> S5c["GPIOA..G 未用脚模拟输入 + TIM2 触发 ADC1"]
```

### 1.2 双构建模式与集中编译开关

工程通过 [CMakeLists.txt](CMakeLists.txt#L55-L90) 注入 `APP_BUILD_DEBUG` 并链接 `-nostdlib` + `-lgcc`（`syscalls.c` 单独施加 `-fno-lto -fno-builtin -fno-tree-loop-distribute-patterns`），在 [app_conf.h](inc/app_conf.h#L23-L63) 中统一联动全部策略：

| 配置维度 | `Debug` 配置 | `MinSizeRel` 配置 | 源码位置 |
|---|---|---|---|
| **编译与链接优化** | `-O0 -g3 -nostdlib` | `-Os -g -flto -flto-partition=one -nostdlib` + `--gc-sections` | [CMakeLists.txt](CMakeLists.txt#L56-L79) |
| **独立/窗口看门狗** | `APP_ENABLE_WDT = 0`, `APP_ENABLE_WWDG = 0`（防单步调试复位） | `APP_ENABLE_WDT = 1`, `APP_ENABLE_WWDG = 1`（且调试冻结） | [app_conf.h](inc/app_conf.h#L23-L31) |
| **任务栈与缓冲存放区** | `APP_ENABLE_CCMRAM_STACKS = 0`（普通主 SRAM） | `APP_ENABLE_CCMRAM_STACKS = 1`（迁入 `.ccmbss`） | [app_conf.h](inc/app_conf.h#L76-L82) |
| **全启用核心安全特性** | `TMR_DATA_UNIT`, `REG_REFRESH`, `ANTI_ATTACK`, `MPU`, `CSS`, `STACK_SENTINEL`, `UART_AUTH`, `UNPRIV_TASKS`, `HW_CRC`, `ADC_DMA`, `UART_TX_IRQ`, `TOUCH_INT_OPT`, `UI_DIRTY_OPT`, `TMR_SCRUB`, `TASK_WDG` 均为 `1U` | 同左，全量启用 | [app_conf.h](inc/app_conf.h#L48-L62) |

### 1.3 已验证不可违背的硬件与工程铁律

| 约束类别 | 铁律要求 | 工程原因 |
|---|---|---|
| **时钟与总线** | 25 MHz HSE → 168 MHz PLL（`M=25, N=336, P=2, Q=7`），AHB=168 MHz / APB1=42 MHz / APB2=84 MHz，Flash 5WS + Prefetch + I/D-Cache | 匹配野火霸天虎晶振与 STM32F407 最大稳定主频 [system_stm32f407.c](src/system_stm32f407.c#L61-L99) |
| **彩屏与显区** | `ILI9806G` 严格保留 `#else` GIP 序列与 `scan_mode = 5`；左侧 1/4（`x = 0..213`）保持纯黑并屏蔽触摸；全部 UI 位于右侧 `UI_X0 = 214, UI_W = 640` | 物理模组显区与硬件视角锁定 [lcd_ili9806g.c](src/lcd_ili9806g.c#L176-L200) |
| **电容触摸映射** | `GT5688`（`0xBA`, Soft-I2C `PD7/PD3/PD6/PG8`）锁定 `swap_xy = 1, inv_x = 0, inv_y = 0` | 匹配 `scan_mode = 5` 横屏坐标方向 [touch_gt9xx.c](src/touch_gt9xx.c#L196-L210) |
| **DMA2 与 SVC 指针约束** | `s_adc_dma_buf[5][4]` 与 LCD 填充源字 `s_dma_fill_color` **必须放主 SRAM**；通过 `SVC #4` 写入的用户态出参（如 `s_ts`）必须留主 SRAM 或活动栈区 | STM32F407 的 DMA2 不可访问 CCMRAM；`SVC` 校验拦截越权指针 [periph_labs.c](src/periph_labs.c#L33-L36)、[rtos.c](src/rtos.c#L390-L406) |
| **MPU FSMC 强序** | MPU Region 6（`0x60000000`, 256 MB）必须保持 Strongly-Ordered（`TEX=0, S=0, C=0, B=0`） | 防止 ARMv7-M 写缓存合并/重排 `FSMC_CMD` 与 `FSMC_DATA` 导致花屏 [safety_sec.c](src/safety_sec.c#L300-L302) |
| **调试与外设安全** | 新增/修改中文字符串前编译前必须执行 `uv run --with pillow python tools/gen_font.py`；模拟省电模式严禁覆盖 `PA13/PA14` 与 `GPIOH/I` | 保证压缩字库完整更新且不破坏 SWD 调试接口 [safety_sec.c](src/safety_sec.c#L500-L504) |

---

## 二、冷热启动时序与物理内存分级布局策略

### 2.1 启动到调度全链路时序

```mermaid
flowchart LR
    A["Reset_Handler 汇编入口"] --> B["纯寄存器 RAM March C- (SRAM + CCMRAM)"]
    B --> C["拷贝 .data / .ccmram, 清零 .kpriv / .ccmbss / .bss (保留 .noinit)"]
    C --> D["涂画 0xA5A55A5A MSP 水位, 写入 g_ram_march_ok"]
    D --> E["SystemInit (FPU CP10/11 + VTOR) -> main() (跳过 __libc_init_array)"]
    E --> F["SystemClock_Config (168 MHz PLL + CSS + DWT + DBG_SLEEP)"]
    F --> G["safety_mpu_init (8-Region MPU, R5 SRD=0xC0)"]
    G --> H["safety_boot_init (冷/热启动判定 + .noinit 恢复 + PVD 2.9V)"]
    H --> I["periph_labs_init + lcd_init + touch_init + 未用 GPIO 模拟化"]
    I --> J["safety_wdt_init (IWDG + WWDG) -> rtos_start (PendSV 切入 Idle/Task_HW)"]
```

- **无 `crt0` 极简直启**：移除了 `__libc_init_array` 与 `atexit`/`stdio` 退栈链，汇编完成 RAM 自检、拷贝清零与 MSP 水位染色后直接经 `SystemInit` 进入 `main()`（[startup_stm32f407xx.s](src/startup_stm32f407xx.s#L26-L140)）。

### 2.2 三级物理内存布局（2026-12-23 低像素 UI 终版 `MinSizeRel` 实测）

由 [STM32F407ZGTx_FLASH.ld](cmake/STM32F407ZGTx_FLASH.ld#L11-L185) 定义、`arm-none-eabi-size -A` 与 `arm-none-eabi-nm` 实测的各区域精确边界如下：

| 物理存储区 | 段名 | 起始地址 (`VMA`) | 实测大小 | 装载/属性与存放内容 |
|---|---|---|---|---|
| **FLASH** (`0x08000000`, 1024 KB) | `.isr_vector` | `0x08000000` | `392 B` | `READONLY`，中断向量表 |
| | `.text` | `0x08000188` | `38,260 B` | `READONLY, CODE`，全程序 LTO 代码（含独立 `syscalls.c` 原语） |
| | `.rodata` | `0x0800970C` | `11,788 B` | `READONLY`，165 字压缩字库 (`4,626 B`)、8 B `DU_TMR_DESC[]` (`560 B`) 等 |
| | `.data` (LMA) | `0x0800C518` | `28 B` | 初值镜像（`ARM/.init_array/.fini_array` 全清零归零） |
| | `.flash_crc` | `0x0800C524` | `12 B` | `READONLY`，后置签名 `FlashCrcHeader`（总 Flash `50,480 B`, **`4.81%`**） |
| **主 SRAM** (`0x20000000`, 128 KB) | `.data` | `0x20000000` | `28 B` | 极少量有初值静态量 |
| | `.bss` | `0x2000001C` | `288 B` | **DMA2 专用区**（`s_adc_dma_buf 40 B`、`s_dma_fill_color 2 B`）+ `s_ts (42 B)` 等 |
| | `.noinit` | `0x2000013C` | `280 B` | `NOLOAD`，A/B 乒乓持久双副本 `s_persist_a/b`（主 SRAM 合计 **`596 B`**, **`0.45%`**） |
| **CCMRAM** (`0x10000000`, 64 KB) | `.kpriv` | `0x10000000` | `3,072 B` | `NOLOAD`，实占 `2,740 B`（`0x10000000..0x10000AB4`），受 Region 5 `SRD=0xC0` 保护 |
| | `.ccmbss` | `0x10000C00` | `4,704 B` | `NOLOAD`，紧贴 `.kpriv` 高边界之后，含 6 个任务栈 + HIL 快照 + 随机/诊断计数 + UI 缓冲 |
| | `._msp_stack` | `0x1000FA00` | `1,536 B` | `NOLOAD`，锚定于 `_estack - 0x0600` 作为中断/特权主栈（CCMRAM 实际共 **`9,312 B`**, **`14.21%`**） |

---

## 三、特权隔离、8 区域 MPU 与 SVC 安全边界策略

### 3.1 单特权 I/O 边界与浮点惰性上下文切换

- **任务分级**：[main.c](src/main.c#L160-L165) 仅以特权标志 `1U` 创建 `Task_HW`（`CONTROL = 0x02`）；其余 `Task_Act`、`Task_Beep`、`Task_LED`、`Task_UI` 与 `Idle` 全部运行在非特权线程态（`CONTROL = 0x03`）。
- **FPU 上下文安全**：`PendSV_Handler`（[rtos.c](src/rtos.c#L620-L660)）检测 `EXC_RETURN bit 4` 保存/恢复 `S16..S31`，写入 `CONTROL[1:0]` 时用 `bic r2, #3` 严格保留 `FPCA (bit 2)`。

### 3.2 Cortex-M4 8 区域 MPU 硬件配置全表

初始化入口 `safety_mpu_init()` 位于 [safety_sec.c](src/safety_sec.c#L262-L311)，开启 `MEMFAULTENA | BUSFAULTENA | USGFAULTENA` 并置位 `MPU->CTRL = 0x05`（`PRIVDEFENA | ENABLE`）：

| Region | 基址 | 覆盖大小 (`SRD`) | `XN` | `AP` 权限 | 存储属性 (`TEX,S,C,B`) | 安全隔离意图 |
|---|---|---|---|---|---|---|
| **R0** | `0x00000000` | `64 KB` (`0x00`) | `1` | `0`（全模式禁访） | `0,0,0,0` | 捕获空指针解引用或低地址篡改（Test F1 验证） |
| **R1** | `0x08000000` | `1 MB` (`0x00`) | `0` | `6`（全模式只读） | `0,0,1,0` | Flash 代码只读可执行，拦截异常写 Flash |
| **R2** | `0x20000000` | `128 KB` (`0x00`) | `1` | `3`（全模式 RW） | `0,1,1,0` | 主 SRAM 数据读写且不可执行（W^X） |
| **R3** | `0x10000000` | `64 KB` (`0x00`) | `1` | `3`（全模式 RW） | `0,0,1,0` | CCMRAM 读写且不可执行（W^X） |
| **R4** | `0x40000000` | `512 MB` (`0x00`) | `1` | `1`（仅特权 RW） | `0,1,0,1` | 锁死全部外设非特权写权限（Test F2 验证） |
| **R5** | `0x10000000` | `4 KB` (**`SRD=0xC0`** → 实护 `3 KB`) | `1` | `2`（特权 RW / 非特权 RO） | `0,0,1,0` | 禁用高 2×512 B 子区让位 `.ccmbss`，严格保护 `.kpriv` 内核私有态（Test H1 验证 `0x10000030`） |
| **R6** | `0x60000000` | `256 MB` (`0x00`) | `1` | `3`（全模式 RW） | `0,0,0,0` | FSMC 彩屏总线 **Strongly-Ordered**，允许 `Task_UI` 直接刷屏且严防写乱序 |
| **R7** | 动态 `stack_base` | `32 B` (`0x00`) | `1` | `0`（全模式禁访） | `0,0,1,0` | `PendSV_Handler` 切入任务时动态更新为当前 `stack_base[0..31]`，硬件捕获栈溢触底（Test H3 验证 `0x100016C0`） |

### 3.3 `SVC #0..#4` 代理接口与混淆代理人防护

- `SVC #0` (`rtos_delay_ms`)、`SVC #1` (`rtos_yield`)、`SVC #2` (`rtos_sem_post`)、`SVC #3` (`rtos_sem_pend`)、`SVC #4` (`du_svc_handle`，含 `DU_SVC_LCD_DMA_FILL` 与 `DU_SVC_GET_CYCCNT`)。
- **三重防线**：已注册信号量白名单 `s_reg_sems[8]`；出参指针范围校验 `rtos_svc_user_write_ok()`（只放行活动栈护栏之上或主 SRAM `[0x20000000, _snoinit)`，Test H2 验证）；Guard-Aware `safety_fault_c_handler()` 避免在受保护栈护栏地址上二次解引用引发连环 Fault。

---

## 四、数据容错、三异构掩码 TMR 与 `.noinit` 热恢复策略

### 4.1 三异构掩码 TMR、8 B 描述表与主动擦洗

- **双层动态掩码**：[data_unit.c](src/data_unit.c#L230-L439) 主掩码 `s_mask_tmr[3]` 自身带盐 TMR 保护，并派生旋转异构掩码 `m0 = base`、`m1 = ror32(base, 11) ^ 0x9E3779B9`（`c[1]` 取反）、`m2 = ror32(base, 23) ^ 0x517CC1B7`。
- **8 B 紧凑描述表**：[DuTmrDesc](src/data_unit.c#L60-L80) 每项仅占 `8 B`（`_Static_assert(sizeof(DuTmrDesc) == 8U)`），用 `flags` 位编码有符号 16 位扩展（`TEMP_X10_C`）、±10⁶ 步进步数（`STEPPER_STEPS`）、32 位全量程计数器、`safe_val = 0`（`DC_DUTY`/`UART_DIRTY`）和 `safe_val = SEC_MODE_LOCKED`（`SEC_MODE`），相比原 20 B 表无损节省 `840 B` Flash。
- **后台擦洗**：`Task_HW` 每 `5 ms` 调用 `du_tmr_scrub_step(8U)` 轮询校验并自愈 8 项 TMR。

### 4.2 `.noinit` A/B 乒乓持久区与冷热恢复判定矩阵

- 硬件 `CRC32` 混入 96-bit `CHIP_UID`（`0x1FFF7A10`）签名双副本；`du_persist_save_if_dirty()` 受 `!s_persist_dirty || elapsed < 1000U` 节流控制；故障捕获后置 `s_persist_fault_locked = 1`。

| 复位类型 / `RCC->CSR` 证据 | `ResetCause` 判定 | 动态掩码与参数 | 执行器与安全模式策略 |
|---|---|---|---|
| `POR/BOR` 或 `.noinit` A/B 均损坏 | `COLD_POR (0)` / `COLD_CORRUPT (1)` | 延时 `300 ms` 后由硬件 `RNG` 重生掩码并初始化 | 安全默认值，`SEC_MODE_NORMAL (0x5A3C)` |
| 引脚 (`PIN`) 或普通软复位 (`SFT`) | `WARM_PIN (3)` / `WARM_SFT (2)` | 继承 `dyn_mask` 与参数（Test D） | `keep_actuators_safe = 0`，**保留 `sec_mode`**（篡改锁 `0xC3A5` 无法借普通软重启绕过） |
| `IWDG` / `WWDG` 复位 | `WARM_IWDG (4)` / `WARM_WWDG (5)` | 继承安全参数，`fault_recover_cnt++`（Tests E1/E2） | **`keep_actuators_safe = 1`**：切断电机/继电器/步进/扫摆，复位回 `SEC_MODE_NORMAL` |
| Fault 捕获记录 (`last_fault_type & 0x80`) | `WARM_FAULT (6)` | 继承无害参数，保留 `pc/cfsr/addr/fault_type`（Tests F1/F2/H1/H3/H4） | **`keep_actuators_safe = 1`**：强行切断全部危险执行器并安全恢复 |

---

## 五、抗干扰、寄存器自愈与三重看门狗协同策略

1. **8 分片表驱动寄存器刷新**（[safety_sec.c](src/safety_sec.c#L542-L725)）：每 `5 ms` 巡检 1 个分片（40 ms 全覆盖），依次校验 `RCC` 时钟与 `FSMC BTCR/BWTR` + `PLLCFGR`（Slice 0）、`s_pin_cfg_tbl[]` 表驱动 `GPIOA..G` 与未用模拟输入（Slice 1~4）、`TIM2/3/4/14`（Slice 5）、保留动态 `TXEIE` 的 `USART1` + `ADC1`（Slice 6）及 `EXTI` 中断沿（Slice 7）。
2. **三重看门狗联合门控**：
   - `IWDG`（LSI /64 = 500 Hz, `RLR=1000`, ~2.0 s，调试冻结）；
   - `WWDG`（APB1 /4096/8 = 1281.7 Hz, `W=125`, 禁早喂窗 1.56 ms / 超时 49.9 ms，长延时分段 `<= 10 ms` 安全喂狗）；
   - **RTOS 任务存活看门狗**：内核在阻塞与唤醒路径自动管理 `alive_tick` 与 `alive_sleep_ms`（[rtos.c](src/rtos.c#L528-L553)）；
   - 仅当 `cfi_verify && stack_ok && hung_task < 0` 同时满足才喂狗。
3. **`RCC CSS` 掉振回退**：外部 25 MHz HSE 失效触发 `NMI_Handler` → `SystemClock_FallbackHSI()` 无缝回落 16 MHz HSI 重锁 `168 MHz` PLL。

---

## 六、抗攻击与安全访问控制策略

- **真随机掩码与侧信道防御**：硬件 `RNG` + `xorshift32`/`DWT_CYCCNT` 熵源、周期 `sec_dummy_ops()` 与 `sec_random_jitter_us(7U)` 扰乱功耗和时序特征。
- **恒定时间 PIN 与 UID 挑战**：`sec_const_time_pin_eq()` 固定 16 字节扫描无提前退出，3 次错误锁定 30 s（Test G）；`CHALLENGE` 通过 `du_hw_crc32_uid()` 绑定芯片 96-bit `UID`。
- **四阶段 CFI 与高汉明状态编码**：4 标签旋转校验签名；`SEC_MODE_*` 成对汉明距离 `>= 8 bit`；`K1+K2` 双键硬件急停。
- **Option Bytes 策略**：实验室板保留 `RDP Level 0` 维持 ST-LINK SWD 调试，运行时由 `PVD 2.9 V` 兜底；量产可叠加烧写 `OB_BOR_LEVEL3` + `RDP Level 1`。

---

## 七、IEC 60730 Class B 启动与运行期自检策略

| 自检模块 | 算法与覆盖机制 | 异常处置与实测结果 (`task-530`) |
|---|---|---|
| **上电 RAM `March C-`** | 汇编 `ram_march_c_range` 对 SRAM `[0x20000000, _snoinit)` 与 CCMRAM `[0x10000000, _smsp_bottom)` 执行 M0~M5 六遍读写耦合检测 | `g_ram_march_ok = 1` |
| **运行期 Flash HW-CRC32** | [patch_flash_crc.py](tools/patch_flash_crc.py) 计算硬件同构 CRC32 回填 `.flash_crc` (`const volatile` + 指针屏障)；运行期每 5 ms 扫描 256 words（14,001 words ~275 ms/轮），由 `g_crc_hw_epoch` 仲裁共享 `CRC->DR` | `passes=11, fails=0, sec_mode=0x5A3C`；篡改 `cmd=14` → `fails=1, sec_mode=0xC3A5` |
| **电源电压监控 `PVD`** | `PWR->CR = 0xC0F0`（`2.9 V` 阈值）+ `EXTI Line 16` 最高优先级 `0` | 跌破阈值瞬间切断负载并调用 `du_persist_save_now()` |

---

## 八、存储与代码体积极限压缩策略

1. **彻底移除 `newlib-nano` 与 `crt0`**：`-nostdlib` + 独立 4 函数 `syscalls.c`（`memcpy/memmove/memset/strlen`，以 `-fno-lto -fno-builtin -fno-tree-loop-distribute-patterns` 编译），删除 `__libc_init_array`，清零 `__sf` (`312 B`)、`_impure_data` (`76 B`)、`object.0` (`24 B`) 等隐式残留，并删掉 `stdlib.h` `abs()` 依赖。
2. **MPU `SRD` 紧缩 `.kpriv` 与迁出非 DMA 状态**：Region 5 启用 `SRD=0xC0` 将 `.kpriv` 从 `4,096 B` 压至 `3,072 B` 腾出 `1 KB`；将 `g_hil_*_snap`、`g_touch_info`、`s_sec_toast`、`s_paint_px/py` 等迁入 `.ccmbss`。
3. **8 B `DU_TMR_DESC` 与无堆精简工具库**：70 项描述符由 `1,400 B` 降至 `560 B`；自研 `mini_snprintf` + 91 点 `Q14` 正弦表 + `str_eq*` + `.kpriv` 单环 UART TX + UI 32-bit 脏域掩码 + `-Os -flto -flto-partition=one`。
4. **字库极致瘦身与低像素 UI（`11,594 B → 7,569 B → 4,626 B`）**：[gen_font.py](tools/gen_font.py) 剥离注释及废弃词表并配合低像素 UI 精简文案，精准保留 `165` 个汉字，以 **2-bit 行模式（`00=全0 / 01=复现上行 / 10=256行字典 / 11=原始16位`）** 无损编码；同时移除圆角/圆/斜线/粗线及 `SIN_Q14_0_90` 三角查找表。
5. **总成效（低像素 UI 终版 `MinSizeRel` vs 初版 `Debug`）**：Flash **`96,860 B → 50,480 B` (-47.88%)**；主 SRAM **`15,728 B → 596 B` (-96.21%)**；CCMRAM 实际 **`9,312 B` (`14.21%`)**（Batch B 实测栈水位稳定，MSP 峰值 `472 B / 1,536 B`）。

---

## 九、实时调度、中断分级与彩屏/触摸加速策略

- **NVIC 分级与 `BASEPRI = 0x80`**：`PVD(0)`、`USART1(6)`、`EXTI9_5(7)` 均可穿透 `BASEPRI=0x80` 临界区实现零丢失响应；`DMA2_Stream6(9)`、`SVCall(13)`、`SysTick(14)`、`PendSV(15)` 受 `BASEPRI` 保护，可安全调用 RTOS 同步原语。
- **速率单调任务表**：`Task_HW (Prio 1, 特权 256W)` > `Task_Act (Prio 2, 96W, WDG=1600ms)` > `Task_Beep/LED (Prio 3, 96W, WDG=1200ms)` > `Task_UI (Prio 4, 384W, WDG=1200ms)` > `Idle (Prio 7, 96W)`。
- **显示/触摸加速实测（`task-735`）**：低像素平铺 UI + FSMC 读写分离（读 `BTCR[5]=0x10000F06`、写 `BWTR[4]=0x10000703`）+ X 窗口缓存 + `scale==1` 展开 + `DMA2_Stream6` 异步填充（`post=410, pend=410`）将 Home 全屏重绘从 `105,275 us` 降至 **`50,782 us` (-51.76%)**，执行器最大抖动仅 **`15 us`**；`350 kHz` 软 I2C + `PG8` 闲时 `50 ms` 1 B 状态扫描将空闲触摸耗时从 `345 us` 降至 **`168 us` (-51.30%)**。

---

## 十、低功耗协同、验收自查补强与工程避坑清单

1. **五重低功耗协同**：`Idle WFI` + 启动前延时 `WFI` + `DBGMCU->CR |= 0x01` 调试保活；`TIM14_CH1 (PF9)` PWM 背光 30 s 自动调暗至 25%（`CCR1: 1000 → 250`）；`RCC AHB/APB LPENR` 睡眠门控；`GPIOA..G` 未用引脚模拟化消漏电（严格保护 `PA13/PA14` 与 `GPIOH/I`，`GPIOA->MODER=0xebeb6dfc`）；`TIM2_TRGO` `1 kHz` 定时触发 `ADC1`（取代 `CONT` 连续转换）。
2. **2026-12-23 验收自查补强与低像素极简 UI 终版（`task-735` 真机 100% PASS：`MinSizeRel` Flash `50,480 B` / 主 SRAM `596 B` / CCMRAM 实际 `9,312 B`）**：
   - **随机执行序列与等价实现**：`sec_fast_rand_u32()` + `sec_shuffle4()` 随机乱序 `hw_io_sync_step()` 阶段 3（输出）与阶段 4（维护）并以完成位掩码 `0x0F` 绑定 CFI 签名；`sec_mode_is_operational_double_check()`（枚举直比 vs 反码异或）、`sec_const_time_pin_eq()`（线性 vs 互素置换 `(i*7+3)&15`）及 `du_tmr_read_raw_nolock()`（顺序分支 vs 乱序按位多数）均在两份等价实现间随机切换（实测 `seq_ops=1978, eq_a=48534, eq_b=47237`）。
   - **配置刷新 / 输入滤波 / 输出刷新全覆盖**：Slice 0/7 纳入 `RCC LPENR`、`PVD (PWR->CR)`、`MPU->CTRL`、`SCB->SHCSR` 与 `SysTick`；光电开关 `photo_blk` 补 3 拍移位滤波；Stage 3 周期刷新 `TIM14->CCR1`。
   - **入口参数检查**：`du_tmr_read_priv/write_priv`、`du_svc_handle()`、`du_write_sec_mode()` 与 `safety_wdt_trigger_test()` 均对越界/非法枚举拒止并记入 `cfi_fails`。
   - **静音测试开关**：[app_conf.h](inc/app_conf.h#L38) 中 `APP_MUTE_BUZZER_HW = 1U`（物理拉低 `PG7` 静音，保持驱动状态机完整），正式现场验收需发声时改回 `0U` 重编烧录。
3. **关键避坑速查**：
   - `-nostdlib` 下必须在 `syscalls.c` 提供 `memcpy/memmove/memset/strlen` 且单文件关闭 `-fno-lto -fno-builtin -fno-tree-loop-distribute-patterns`，防 `-Os` 把自写循环替换为自递归 `strlen/memcpy`；
   - `.flash_crc` 头部声明 `const volatile` + `__asm volatile("" : "+r"(hdr))` 防 LTO 常量折叠；
   - `du_persist_save_if_dirty()` 使用 `||` 最小 1 s 节流，防频繁抢占并打断后台 Flash HW-CRC；
   - 非特权读 `DWT_CYCCNT` 经 `DU_SVC_GET_CYCCNT` 代理；用户态出参留主 SRAM；
   - LTO 下移除局部 `optimize("O2")` 防 Thumb-2 跳转越界；非特权禁用 `CPSID i`；`WWDG` 长延时分段 `<= 10 ms` 安全喂狗。
