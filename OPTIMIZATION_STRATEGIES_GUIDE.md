# 野火霸天虎 STM32F407ZGT6 综合工程全策略技术详解

> **适用基线**：野火霸天虎 `STM32F407ZGT6`（1024 KB Flash / 128 KB SRAM / 64 KB CCMRAM，25 MHz HSE → 168 MHz PLL）  
> **人机交互硬件**：4.5 寸 `ILI9806G` 854×480 FSMC 彩屏 + `GT5688` 五点电容触摸屏（Soft-I2C `0xBA`）  
> **上层应用**：**VaultGuard F407** 高安全电子密码控制器（5 页低像素极简 UI）  
> **工具链与验证环境**：`arm-none-eabi-gcc 16.1.0` + CMake + Ninja + OpenOCD `0.12.0` + `gdb-multiarch`  
> **关联验收与排障报告**：参见 [SAFETY_OPTIMIZATION_REPORT.md](SAFETY_OPTIMIZATION_REPORT.md) 与 [EXPERIMENT_VERIFICATION_REPORT.md](EXPERIMENT_VERIFICATION_REPORT.md)

---

## 一、系统总览、构建模式与工程铁律

### 1.1 系统五维策略架构图

```mermaid
flowchart TB
    Root["VaultGuard F407 安全与优化架构"]
    Root --> S1["1. 硬件特权隔离与抗攻击"]
    Root --> S2["2. 容错自愈与 Class B 自检"]
    Root --> S3["3. 存储与代码极限压缩"]
    Root --> S4["4. 实时调度与 DMA 加速"]
    Root --> S5["5. 低功耗协同与防漏电"]

    S1 --> S1a["Task_HW 唯一特权边界 + 5 业务任务非特权隔离"]
    S1 --> S1b["8 区 MPU (R5 SRD=0xE0 2.5KB .kpriv + R7 动态栈护栏)"]
    S1 --> S1c["SVC #0..#4 指针/白名单防混淆代理人"]
    S1 --> S1d["高汉明状态 + 3 掩码 PIN + 防复位绕过 + 恒定时间比对"]

    S2 --> S2a["三异构掩码 TMR (74 项) + 后台擦洗"]
    S2 --> S2b[".noinit A/B 乒乓 (296 B) + HW-CRC32/UID 热恢复"]
    S2 --> S2c["8 分片寄存器自愈 + IWDG/WWDG/TaskWDG + CSS"]
    S2 --> S2d["Class B: 上电 March C- + 运行期 Flash CRC + PVD 2.9V"]

    S3 --> S3a["-nostdlib -Oz, .data=0 B, 主 SRAM 降至 340 B (0.26%)"]
    S3 --> S3b["统一 Huffman 字库 (5,087 B) + 字节码初始化 + Flash 50,028 B"]
    S3 --> S3c["CCMRAM 仅占 10,024 B + 0 B 堆 + 1.5 KB MSP"]

    S4 --> S4a["速率单调优先级 + BASEPRI 临界区分级"]
    S4 --> S4b["DMA2_Stream0 ADC + TXEIE UART + 非阻塞蜂鸣"]
    S4 --> S4c["FSMC 读写分离 + DMA2_Stream6 填屏 + 零闪烁脏缓存 UI"]

    S5 --> S5a["Idle WFI + DBG_SLEEP 调试保活"]
    S5 --> S5b["TIM14 PWM 背光 30s 调暗 + RCC LPENR 门控"]
    S5 --> S5c["GPIOA..G 未用脚模拟输入 + TIM2 触发 ADC1"]
```

### 1.2 双构建模式与集中编译开关

工程通过 [CMakeLists.txt](CMakeLists.txt) 注入 `APP_BUILD_DEBUG` 并链接 `-nostdlib` + `-lgcc`（`syscalls.c` 单独施加 `-fno-lto -fno-builtin -fno-tree-loop-distribute-patterns`），在 [app_conf.h](inc/app_conf.h) 中统一联动全部策略：

| 配置维度 | `Debug` 配置 | `MinSizeRel` 配置 | 源码位置 |
|---|---|---|---|
| **编译与链接优化** | `-O0 -g3 -nostdlib` | `-Oz -g -flto -flto-partition=one -fno-unwind-tables -fno-asynchronous-unwind-tables -fomit-frame-pointer -nostdlib` + `--gc-sections` | [CMakeLists.txt](CMakeLists.txt) |
| **独立/窗口看门狗** | `APP_ENABLE_WDT = 0`, `APP_ENABLE_WWDG = 0`（防单步调试复位） | `APP_ENABLE_WDT = 1`, `APP_ENABLE_WWDG = 1`（且调试冻结） | [app_conf.h](inc/app_conf.h) |
| **任务栈与缓冲存放区** | `APP_ENABLE_CCMRAM_STACKS = 0`（普通主 SRAM） | `APP_ENABLE_CCMRAM_STACKS = 1`（迁入 `.ccmbss`） | [app_conf.h](inc/app_conf.h) |
| **全启用核心安全特性** | 全部安全、容错、DMA、Class B 与静音测试开关均集中管理 | 同左，全量启用 | [app_conf.h](inc/app_conf.h) |

### 1.3 已验证不可违背的硬件与工程铁律

| 约束类别 | 铁律要求 | 工程原因 |
|---|---|---|
| **时钟与总线** | 25 MHz HSE → 168 MHz PLL（`M=25, N=336, P=2, Q=7`），AHB=168 / APB1=42 / APB2=84 MHz，Flash 5WS + Prefetch + I/D-Cache | 匹配霸天虎晶振与稳定主频 [system_stm32f407.c](src/system_stm32f407.c) |
| **彩屏与显区** | `ILI9806G` 官方 `#else` GIP 字节序列（已扁平化为字节码表，内容逐字节一致）与 `scan_mode = 5`；左侧 `x=0..213` 恒黑且屏蔽触摸；UI 位于 `UI_X0=214, UI_W=640` | 物理模组显区锁定 [lcd_ili9806g.c](src/lcd_ili9806g.c) |
| **电容触摸映射** | `GT5688`（`0xBA`, Soft-I2C `PD7/PD3/PD6/PG8`）锁定 `swap_xy=1, inv_x=0, inv_y=0` | 匹配 `scan_mode=5` 横屏方向 [touch_gt9xx.c](src/touch_gt9xx.c) |
| **DMA2 与 SVC 指针约束** | `s_adc_dma_buf[5][4]` 与 LCD 填充源字 `s_dma_fill_color` **必须留主 SRAM `.bss`**；传给 `SVC #4` 的用户态指针（如 `ts`、`pin_stk`、`lines`）**必须放主 SRAM 或活动栈，严禁放 `.ccmbss`** | DMA2 不可访问 CCMRAM；`SVC` 校验拦截非授权地址 [periph_labs.c](src/periph_labs.c)、[ui_app.c](src/ui_app.c) |
| **MPU FSMC 强序** | Region 6（`0x60000000`, 256 MB）保持 Strongly-Ordered（`TEX=0, S=0, C=0, B=0`） | 防止写缓存合并/重排 `FSMC_CMD/DATA` 导致花屏 [safety_sec.c](src/safety_sec.c) |
| **字库与 SWD 保护** | 新增/修改中文字符串前必须执行 `uv run --with pillow python tools/gen_font.py`；模拟省电避开 `PA13/PA14` 与 `GPIOH/I` | 保证字库无损同步与调试接口不断链 [gen_font.py](tools/gen_font.py) |

---

## 二、三级物理内存分级布局（2026-12-26 极限压缩终版 `MinSizeRel`）

由 [STM32F407ZGTx_FLASH.ld](cmake/STM32F407ZGTx_FLASH.ld)、`arm-none-eabi-size -A` 与 `.map` 实测得到的精确边界：

| 物理存储区 | 段名 | 起始地址 (`VMA`) | 实测大小 | 装载/属性与存放内容 |
|---|---|---|---|---|
| **FLASH** (`0x08000000`, 1 MB) | `.isr_vector` | `0x08000000` | `392 B` | `READONLY`，中断向量表 |
| | `.text` | `0x08000188` | `38,252 B` | `READONLY, CODE`，`-Oz -flto` 单分区全程序代码 |
| | `.rodata` | `0x080096F4` | `11,372 B` | `READONLY`，统一压缩字库 (`5,087 B`)、`DU_TMR_DESC[74]` (`592 B`)、字节码初始化表与 UI 字符串 |
| | `.data` (LMA) | — | **`0 B`** | 全系统零有初值主 SRAM 变量（`ARM/.init_array/.fini_array` 均为 `0 B`） |
| | `.flash_crc` | `0x0800C360` | `12 B` | `READONLY`，后置签名 `FlashCrcHeader`（总 Flash **`50,028 B`**, **`4.77%`**） |
| **主 SRAM** (`0x20000000`, 128 KB) | `.data` | `0x20000000` | **`0 B`** | 完全归零 |
| | `.bss` | `0x20000000` | **`44 B`** | **DMA2 硬件物理下限区**（`s_adc_dma_buf 40 B` + `s_dma_fill_color 2 B` + 对齐） |
| | `.noinit` | `0x2000002C` | **`296 B`** | `NOLOAD`，A/B 乒乓持久双副本 `s_persist_a/b`（主 SRAM 合计 **`340 B`**, **`0.26%`**） |
| **CCMRAM** (`0x10000000`, 64 KB) | `.kpriv` | `0x10000000` | **`2,560 B`** | `NOLOAD`，实占 `2,368 B`（`_ekpriv=0x10000940`），受 Region 5 **`SRD=0xE0`** 保护 |
| | `.ccmbss` | `0x10000A00` | **`5,928 B`** | `NOLOAD`，6 个任务栈、HIL 快照、UI 缓冲与缓存、蜂鸣/触摸状态 |
| | `._msp_stack` | `0x1000FA00` | `1,536 B` | `NOLOAD`，特权/中断主栈（CCMRAM 实际共 **`10,024 B`**, **`15.30%`**） |

---

## 三、特权隔离、8 区域 MPU 与 SVC 安全边界策略

- **单特权 I/O 边界**：仅 `Task_HW` 运行在特权线程态（`CONTROL=0x02`）；其余 5 个任务全部以非特权态运行（`CONTROL=0x03`）。
- **`.kpriv` 加固扩大防护面**：在 `SRD=0xE0` 将 `.kpriv` 紧缩为 `2.5 KB` 的同时，把 `SystemCoreClock`、`g_sys_ticks`、`g_clock_source_hse`、`g_crc_hw_epoch`、`g_ram_march_ok`、`g_flash_crc_passes/fails`、`g_pvd_events`、`s_prng_fallback`、`s_dummy_sink` 全部移入 `.kpriv`，使时钟、滴答与 Class B 安全状态天然免疫非特权越权篡改。
- **8 区域 MPU**：R0 空指针禁访、R1 Flash 只读可执行、R2 SRAM W^X、R3 CCMRAM W^X、R4 外设仅特权 RW、**R5 `0x10000000` `4 KB` `SRD=0xE0` → `2.5 KB` 特权 RW / 非特权 RO**、R6 FSMC Strongly-Ordered、R7 动态 `32 B` 任务栈底护栏。
- **`SVC #0..#4` 三重防线**：信号量白名单、出参/入参指针边界校验（仅放行主 SRAM 或当前活动栈）、Guard-Aware Fault 现场记录。

---

## 四、极限空间压缩核心策略（2026-12-26 新突破）

1. **编译与链接层（`-Oz` + 全段瘦身）**：`MinSizeRel` 编译与链接均启用 `-Oz -flto -flto-partition=one` 并附加 `-fno-unwind-tables -fno-asynchronous-unwind-tables -fomit-frame-pointer`；保持 `syscalls.c` 独立 `-fno-lto -fno-builtin -fno-tree-loop-distribute-patterns`。
2. **主 SRAM 归零迁出（`680 B → 340 B`）**：
   - 将所有非 DMA 静态变量与有初值变量（如 `s_pad_digits`、`s_last_*`、`g_lcd_*`、`g_hil_*`、`s_track_head` 等）迁入 `.ccmbss` 或 `.kpriv`，运行期初始化函数清零初值依赖，达成 **`.data = 0 B`**；
   - 将 `ui_app.c` 中 `42 B` 的 `s_ts` 改为 `Task_UI` 活动栈局部变量；
   - 最终主 SRAM `.bss` 仅剩 **`44 B`**（`s_adc_dma_buf[5][4]` + `s_dma_fill_color`），触及 DMA2 硬件物理下限。
3. **`.kpriv` 与死代码裁剪（`3,072 B → 2,560 B`）**：
   - 移除 VaultGuard 不再使用的遗留秒表（`DU_TMR_SW_*`、`DU_SVC_SW_*`）、舵机扫摆（`DU_TMR_SERVO_SWEEP`）、`lcd_draw_color_bars()` 与 `g_lcd_id_raw_*`；
   - 按实际显示需求精简 `.kpriv` 环形队列：`DU_ADC_WAVE_LEN (120→80)`、`DU_UART_TX_Q_CAP (512→256)`、`DU_UART_LINE_LEN (44→38)`，`.noinit` 同步压至 `296 B`（`seg_buf[12]→[8]`）；
   - 将 MPU Region 5 收缩为 **`SRD=0xE0`（2.5 KB）**。
4. **统一无损规范 Huffman 字库压缩（`6,862 B → 5,087 B`, `-25.87%`）**：
   - **半行差分 + Top-32 整行字典 + 共享规范 Huffman**：95 个 ASCII 8×16 与 194 个汉字 16×16 共享同一套长度 `≤ 16 bit` 的规范 Huffman 码表（`FONT_HUFF_COUNTS[16]` + `FONT_HUFF_SYMS[]`）与 MSB-first 位流 `FONT_BITSTREAM[]`，每 8 字在 `FONT_*_BLK_BITS[]` 记录一次 `uint16_t` bit 偏移；
   - **解码性能与代码优化**：生成期逐字逐位往返校验；C 端用 `__attribute__((always_inline))` 局部寄存器位流读取消除 `-Oz` 每 bit 函数调用开销，5 页全屏重绘耗时从 `83.5~89.8 ms` 压回 **`72.9~76.5 ms`**。
5. **表驱动重构（`.text` 降至 `38,252 B`）**：
   - `ILI9806G` 初始化改为单数组扁平字节码表 `ILI9806G_INIT_SEQ[]`（保留逐字节完全一致的官方序列）；
   - `lcd_draw_7seg_char()` 扩展字母改为查表 `SEG_EXTRA[]`；移除未使用的 `opaque` 参数；
   - `ui_app.c` 引入 `UiBtnSpec` + `draw_btn_list()`，抽取共享 `draw_banner()`、`draw_toast()`、`handle_keypad_common()`，并向 `draw_*_dyn()` 透传快照指针降低栈占用。

---

## 五、零闪烁 UI、容错自检与排查避坑速查

1. **零闪烁脏缓存架构**：`PAGE_VAULT` / `PAGE_PASSWD` 不再订阅高频置脏的 `DU_DOM_SEC`；静态按钮与提示文案仅在 `draw_*_full()` 绘制一次；横幅/数码管/切换按钮通过状态缓存避免无效重刷；`PAGE_SAFETY_SEC` 的故障注入高亮提示同样采用 `s_sec_hl_drawn` / `s_sec_toast_dirty` 脏缓存控制，杜绝 4.5 Hz 清屏闪烁；实测静置 `diff = 0`。
2. **IEC 60730 Class B 与三重看门狗**：上电纯寄存器 `March C-`（`g_ram_march_ok=1`）、运行期分片 `Flash HW-CRC32`（`const volatile` 防 LTO 折叠）、`PVD 2.9 V`、以及 `IWDG + WWDG + Task WDG` 与四阶段 CFI 联合门控喂狗。
3. **关键开发与排障经验（详见 [SAFETY_OPTIMIZATION_REPORT.md](SAFETY_OPTIMIZATION_REPORT.md) 第五节）**：
   - **`SVC #4` 指针隔离铁律**：任何传给内核的数据缓冲严禁标记 `APP_CCM_BSS`，统一走任务栈局部副本或主 SRAM；
   - **`DESC_U32` 16 位初值限制**：32 位打包初值（如默认 PIN `"4070"` = `0x30373034UL`）必须在初始化函数中显式 `tmr_encode_cell()`；
   - **规范 Huffman 解码边界**：无符号判断必须写 `code < (first + c)`，严禁用 `code - c < first` 防 `0 - c` 下溢；
   - **`-Oz` 与 `-nostdlib` 陷阱**：`syscalls.c` 单独保持 `-fno-lto -fno-builtin -fno-tree-loop-distribute-patterns`；链接阶段透传 `-Oz` 保持 LTO 策略一致；
   - **LTO 下 `.noinit` 地址变动**：每次压缩或增删主 SRAM 变量后，先查 `build/stm32f407_marquee.map` 获取最新 `_snoinit` 地址与字数（当前为 `0x2000002c`, `74 words`）。
