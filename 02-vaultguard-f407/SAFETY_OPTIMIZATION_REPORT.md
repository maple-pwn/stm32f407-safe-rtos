# VaultGuard F407 高安全电子密码控制器设计与真机验收报告
## （极限空间压缩 `340 B` 主 SRAM / `50,028 B` Flash + 统一无损 Huffman 字库 + 零闪烁 UI + Bug 排查实录）

> **更新日期**：2026-12-26  
> **硬件平台**：野火霸天虎 `STM32F407ZGT6`（1024 KB Flash / 128 KB SRAM / 64 KB CCMRAM，25 MHz HSE → 168 MHz PLL）+ 4.5 寸 `ILI9806G` 854×480 彩屏（右 3/4 视口 `UI_X0=214, UI_W=640`）+ `GT5688` 五点电容触摸屏（`0xBA`, `swap_xy=1, inv_x=0, inv_y=0`）  
> **工具链**：`arm-none-eabi-gcc 16.1.0` + CMake + Ninja + OpenOCD `0.12.0` + `gdb-multiarch`  
> **验收结论**：**VaultGuard F407 极限压缩终版（2026-12-26）双配置 0 警告编译通过，真机静音 HIL 100% PASS（主 SRAM `340 B` / `.data=0 B` / Flash `50,028 B` / `.kpriv 2,368 B / 2,560 B` / 开机 `frames=1`、静置零闪烁 `diff=0` / 6 任务栈水位全部 `≤ 70%`）；`inc/app_conf.h` 中 `APP_MUTE_BUZZER_HW = 1U` 用于开发测试物理静音，现场演示需发声请改回 `0U` 后重编烧录**

---

## 一、系统总体架构与安全特性对照

VaultGuard F407 构建于 100% 保留的安全微内核之上，提供 **5 页低像素极简触控界面**（`PAGE_VAULT`、`PAGE_PASSWD`、`PAGE_ENV_LOCK`、`PAGE_AUDIT_LOG`、`PAGE_SAFETY_SEC`），并完整覆盖权限隔离、防暴力破解、防复位绕过、防拆监测、审计日志与 IEC 60730 Class B 自检：

| 模块与安全维度 | 核心工程落地方案 | 关键源码位置 |
|---|---|---|
| **无标准库独立运行 (`-nostdlib -Oz`)** | `syscalls.c` 自实现独立 `memcpy/memmove/memset/strlen`（`-fno-lto -fno-builtin -fno-tree-loop-distribute-patterns`）；`MinSizeRel` 启用 `-Oz -flto -flto-partition=one -fno-unwind-tables -fno-asynchronous-unwind-tables -fomit-frame-pointer` | [syscalls.c](src/syscalls.c)、[CMakeLists.txt](CMakeLists.txt)、[startup_stm32f407xx.s](src/startup_stm32f407xx.s) |
| **8 区 MPU 特权隔离与 `2.5 KB .kpriv`** | Region 5 启用 **`SRD=0xE0`** 禁用高 `3×512 B` 子区 → 精确 **`2,560 B`**（特权 RW / 非特权 RO），并将 `SystemCoreClock`/`g_sys_ticks`/`g_clock_source_hse`/`g_crc_hw_epoch`/`g_ram_march_ok`/`g_flash_crc_*`/`g_pvd_events` 全部加固迁入 `.kpriv`；Region 7 动态 32 B 栈底护栏 | [rtos.c](src/rtos.c)、[safety_sec.c](src/safety_sec.c)、[STM32F407ZGTx_FLASH.ld](cmake/STM32F407ZGTx_FLASH.ld) |
| **VaultGuard F407 密码控制内核** | 高汉明距离状态（`LOCKED=0x55AA`, `UNLOCKED=0xAA55`, `LOCKOUT=0x33CC`, `ALARM=0xCC33`）；PIN `"4070"` 经 3 掩码异构 TMR 保护且不向 UI 暴露明文；30 s 自动回锁、15 s 输密/改密超时擦除、3 次错密 30 s 锁止且跨软/看门狗复位保持 | [data_unit.h](inc/data_unit.h)、[data_unit.c](src/data_unit.c)、[periph_labs.c](src/periph_labs.c) |
| **主 SRAM 归零与 `.noinit` 乒乓区** | `.data` 彻底清零为 **`0 B`**；主 SRAM `.bss` 仅保留 DMA2 必需硬件缓冲 **`44 B`**（`s_adc_dma_buf[5][4]` `40 B` + `s_dma_fill_color` `2 B`）；`.noinit` 紧缩为 `296 B`（`s_persist_a/b` 各 `148 B`，硬件 CRC32 + 96-bit UID 签名） | [data_unit.c](src/data_unit.c)、[periph_labs.c](src/periph_labs.c)、[lcd_ili9806g.c](src/lcd_ili9806g.c) |
| **统一无损 Huffman 字库与表驱动精简** | `gen_font.py` 将 95 ASCII + 194 汉字统一编入 MSB-first 位流（半行差分 + Top-32 整行字典 + 共享规范 Huffman，**`5,087 B`**）；C 端内联位流读取加速解码；`ILI9806G` 初始化改为单数组字节码表驱动；`ui_app.c` 采用 `UiBtnSpec` 按钮表与共享键盘/横幅/提示函数 | [gen_font.py](tools/gen_font.py)、[lcd_ili9806g.c](src/lcd_ili9806g.c)、[ui_app.c](src/ui_app.c) |
| **零闪烁局部脏缓存 UI & 权限联锁** | `PAGE_VAULT`/`PAGE_PASSWD` 剥离周期刷新的 `DU_DOM_SEC` 脏位，静态元素移入 `*_full()` 并为横幅/数码管/开关增加绘图缓存；`PAGE_ENV_LOCK` 全部防拆开关与温度阈值均受 `VAULT_UNLOCKED` 鉴权拦截 | [ui_app.c](src/ui_app.c) |
| **低功耗与 Class B 自检** | `Idle WFI` + `DBG_SLEEP`；`TIM14_CH1` 背光 30 s 调暗至 25%；`RCC LPENR` + 未用 GPIO 模拟态；`TIM2_TRGO` 触发 ADC1；上电汇编 `March C-` + 运行期分片 `Flash HW-CRC32` + `PVD 2.9 V` | [system_stm32f407.c](src/system_stm32f407.c)、[patch_flash_crc.py](tools/patch_flash_crc.py)、[safety_sec.c](src/safety_sec.c) |

---

## 二、四阶段空间演进与真机性能实测数据

由 `arm-none-eabi-gcc 16.1.0`（`-Wall -Wextra` **0 警告**）、`arm-none-eabi-size -A` 与片上 `DWT_CYCCNT`（168 MHz）实测对比：

### 1. Flash / 主 SRAM / CCMRAM 四阶段演进

| 对比指标 | 初版基线 `Debug` (`-O0`) | 原 Touch Lab 终版 `MinSizeRel` | VaultGuard 压前 `MinSizeRel` | **VaultGuard 极限压缩终版（终版实测）** | 较初版 `Debug` 优化幅度 |
|---|---:|---:|---:|---:|---|
| **Flash 占用** | `96,860 B` (`9.24%`) | `50,480 B` (`4.81%`) | `51,660 B` (`4.93%`) | **`50,028 B` (`4.77%`)** | **减少 `46,832 B` (-48.35%)** |
| **主 SRAM 占用** | `15,728 B` (`12.00%`) | `596 B` (`0.45%`) | `680 B` (`0.52%`) | **`340 B` (`0.26%`)** | **减少 `15,388 B` (-97.84%)** |
| **`.data` 有初值段** | — | `28 B` | `60 B` | **`0 B`** | 完全清零 |
| **`.bss` 主 SRAM 清零段** | — | `288 B` | `308 B` | **`44 B`** | 逼近 DMA2 硬件物理下限 (`42 B`) |
| **`.noinit` 双备份持久区** | — | `280 B` | `312 B` | **`296 B`** (`74 words`) | `0x2000002C..0x20000154` |
| **`.kpriv` 内核隔离段** | `0 B` | `3,072 B` (实占 `2,740 B`) | `3,072 B` (实占 `2,836 B`) | **`2,560 B`** (实占 **`2,368 B`**) | MPU R5 `SRD=0xE0` |
| **CCMRAM 实际总分配** | `0 B` (`0.00%`) | `9,312 B` (`14.21%`) | `10,944 B` (`16.70%`) | **`10,024 B` (`15.30%`)** | `.kpriv 2,560 + .ccmbss 5,928 + MSP 1,536` |
| **字库只读占用** | `~22 KB` (645 字) | `4,626 B` (仅 165 汉字) | `6,862 B` (ASCII+193 汉字) | **`5,087 B`** (统一 95 ASCII+194 汉字) | 较压前 **-1,775 B (-25.87%)** |
| **Flash CRC 签名** | 无 | `50,468 B` @ `0x0800C524` | `51,648 B` @ `0x0800C9C0` | **`50,016 B` (`12,504 words`) @ `0x0800C360`** | `CRC32 = 0x14D0742C` |

> **双配置最新构建数据（2026-12-26）**：`Debug (-O0 -g3)` Flash **`78,024 B (7.44%)`**、`.data = 0 B`、主 SRAM **`7,308 B (5.58%)`**、`[patch_flash_crc]` `78,012 B (19,503 words) @ 0x080130BC, CRC32 = 0x29E6543A`（0 警告）。  
> **CCMRAM 跨度说明**：`._msp_stack`（`1,536 B`）锚定于 `0x1000FA00..0x10010000`，故链接器地址跨度显示 `64 KB`，实际分段占用仅 `10,024 B`（`15.30%`）。

### 2. DWT 刷屏耗时、零闪烁与 6 任务栈高水位实测（`MinSizeRel` 实机测试）

- **静置零闪烁验证（终版实测）**：
  - `PAGE_VAULT` 开机直接 **`frames = 1`**（消除冗余补刷），静置 `2000 ms` 保持 **`frames = 1 → 1`（`diff = 0`**，优化前约 `4.5 Hz` 高频整页闪烁）；
  - `PAGE_PASSWD` 切页 **`frames = 2`**，静置 `1000 ms` 保持 **`frames = 2 → 2`（`diff = 0`）**。
- **5 页全屏重绘耗时（内联位流读取后较外联调用提速 `10.6~14.7 ms`）**：
  - `PAGE_VAULT`：`83.5 ms →` **`72.9 ms`**（`12,244,555 cy`）
  - `PAGE_PASSWD`：`84.8 ms →` **`73.0 ms`**
  - `PAGE_ENV_LOCK`：`89.8 ms →` **`76.5 ms`**
  - `PAGE_AUDIT_LOG`：`87.6 ms →` **`73.3 ms`**
  - `PAGE_SAFETY_SEC`：`88.9 ms →` **`74.2 ms`**
- **6 任务 `0xA5A55A5A` 栈高水位扫描（全量 HIL 测试后采样，`stack_fails = 0`）**：

| 任务名 | 优先级 / 特权 | 分配栈（字） | 可用栈（除 32 B 护栏） | 实测峰值（字） | 水位占比 |
|---|---:|---:|---:|---:|---:|
| `Task_HW` | Prio 1 / 特权 | `368` | `360` | `252` | **`70%`** |
| `Task_Act` | Prio 2 / 非特权 | `96` | `88` | `21` | **`23%`** |
| `Task_Beep` | Prio 3 / 非特权 | `96` | `88` | `21` | **`23%`** |
| `Task_LED` | Prio 3 / 非特权 | `96` | `88` | `27` | **`30%`** |
| `Task_UI` | Prio 4 / 非特权 | `496` | `488` | `333` | **`68%`** |
| `Idle` | Prio 7 / 非特权 | `96` | `88` | `17` | **`19%`** |

---

## 三、Cortex-M4 8 区域 MPU 与内存隔离架构

```text
  [非特权业务任务: Task_Act / Task_Beep / Task_LED / Task_UI / Idle (CONTROL=0x03)]
       │
       ├─ 越权写内核区 0x10000034 (Region 5: 2.5 KB AP=2, SRD=0xE0) ─► MemManage (Test H1)
       ├─ 栈溢出触及栈底 32B 护栏 (Region 7: AP=0)                  ─► MemManage (Test H3, FAULT_STACK)
       ├─ 越权写外设 0x40000434 (Region 4: AP=1)                    ─► MemManage (Test F2)
       ├─ 正常访问彩屏 0x60000000 (Region 6: Strongly-Ordered, AP=3) ─► FSMC 流畅刷屏
       └─ 状态读写 / 延时 / 信号量 / 密码核验 / DWT 读取            ─► svc #0..#4 (指针与白名单校验)
                                                      │
  [特权内核 & 唯一 I/O 边界: Task_HW (CONTROL=0x02)] ◄─┘
       ├─ .kpriv (0x10000000..0x10000A00, 实占 2,368 B / 2,560 B)   ─► 含 s_du/TCB/SystemCoreClock/g_sys_ticks/Class B 计数
       ├─ .ccmbss (0x10000A00..0x10002128, 5,928 B) + MSP (1,536 B) ─► 零等待任务栈、HIL 快照、UI 缓冲
       └─ 主 SRAM (0x20000000..0x20000154, 仅 340 B)                ─► .data=0 + DMA2 专用 .bss(44 B) + .noinit(296 B)
```

---

## 四、真机在环（HIL）最终验收实测记录（`MinSizeRel`, 静音模式）

通过 ST-LINK/V2 + OpenOCD `0.12.0` + `gdb-multiarch` 烧录 `build/stm32f407_marquee.elf` 后运行 `verify_compressed_hil.py` 的实测输出证据：

| 测试项 | 验证场景 / 故障注入 | 真机实测输出证据（终版实测） | 结论 |
|---|---|---|---|
| **冷启动与 MPU** | 上电 `March C-`、时钟、LCD、MPU R5/R6 | `clk=168000000, march=1, lcd=0x9806, mpu=0x5, r5_bar=0x10000005, r5_asr=0x1202e017 (SRD=0xE0), r6_asr=0x13000037` | **PASS** |
| **静置零闪烁** | `PAGE_VAULT` 2s & `PAGE_PASSWD` 1s | `VAULT_T1: diff=0, fcrc=13/0, cfi=0, stk=0, fault=0`；`PASSWD_T1: diff=0, cfi=0, fault=0` | **PASS** |
| **Vault HIL 6 (`cmd=23`)** | 非特权 `Task_UI` 输入 `"4070"` 开锁 + 读审计日志 + 挑战码 | `state=0xaa55, fails=0, rem_s=30, servo=90, relay=1, seg=OPEN-30S, cfi=0, stk=0, fault=0` | **PASS** |
| **红队防绕过 (`cmd=24`)** | 3 次错密锁定 → 调 `LOCK` 企图绕过 → 输 `"4070"` | `state=0x33cc, fails=3, lock_rem=30, servo=0, relay=0, seg=ERR--30S, cfi=0, stk=0, fault=0` | **PASS** |
| **改密闭环 (`cmd=21`)** | `4070 → 2580` → 核验旧密失败/新密成功 → 改回 `4070` | `HIL21:PASS, state=0xaa55, fails=0, cfi=0, stk=0, fault=0` | **PASS** |
| **Test A (`cmd=1`)** | 三异构掩码 TMR 单副本位翻转 | `repairs=1, unrecov=0` | **PASS** |
| **Test B (`cmd=2`)** | 8 分片周期寄存器刷新自愈 | `repairs=2, refreshes=293` | **PASS** |
| **Test G (`cmd=7`)** | 串口 `CHALLENGE` + 3 次错密 `AUTH` + `RESET` + `AUTH 4070` | `fails=3, locked=1, auth_ok=0, stk=0, fault=0` | **PASS** |
| **Test H2 (`cmd=11`)** | 非特权 `SVC #4` 混淆代理人越权指针拒绝 | `cfi_before=0 → cfi_after=1` | **PASS** |
| **Class B Flash (`cmd=14`)** | 运行期 HW-CRC32 篡改注入与告警锁死 | `passes=53, fails=1, sec_mode=0xc3a5, vault_state=0xcc33` | **PASS** |
| **Test H1 (`cmd=10`)** | 非特权任务越权写 `.kpriv` (`0x10000034`) | `warm=1, cause=6, fault=2, addr=0x10000034` | **PASS** |
| **干净复位终态** | 清零 `.noinit` (`0x2000002c`, 74 words) 后冷启动 | `page=0, state=0x55aa, frames=1, seg=LOCK----, fcrc=1/0` | **PASS** |

---

## 五、真机开发、红队攻防与故障排查实录

本轮将工程升级为 **VaultGuard F407** 并执行极限空间压缩的过程中，共在真机与红队审计中定位并根治了 8 大类典型嵌入式安全与底层工程 Bug：

### 1. 非特权 `Task_UI` 输入正确密码 `"4070"` 却提示“密码错误”，以及挑战码触发 MPU 异常
- **现象**：串口 `AUTH 4070` 正常开锁，但屏幕触控键盘输入 `"4070"` 后一直提示“密码错误”；点击“生成挑战码”直接异常复位。
- **根因**：`s_pin_buf`、`s_chg_old` 与审计日志接收缓冲 `lines[][]` 均标记了 `APP_CCM_BSS`（落在 `.ccmbss`）；`Task_UI` 调用 `SVC #4` 时，内核防混淆代理人检查 `rtos_svc_user_read_ok()` / `rtos_svc_user_write_ok()` 仅放行主 SRAM `[0x20000000, _snoinit)` 和当前任务活动栈，直接拒止了 `.ccmbss` 指针；此外非特权 `Task_UI` 直接调用 `du_hw_crc32_uid()` 访问外设 `CRC->DR` 触发 MPU Region 4 违例。
- **修复**：在 `submit_vault_pin()`、`submit_passwd_step()` 与 `draw_audit_dyn()` 中将传入 `SVC #4` 的缓冲区改为 `Task_UI` 局部栈副本并在用后调用 `pin_wipe()` 擦零；`ui_app_step()` 里的触摸出参 `s_ts` 也改为栈局部 `TouchState ts;`；挑战码改为 `du_req_sys_action(DU_ACT_CHALLENGE)` 投递给特权 `Task_HW` 执行。
- **验证**：`cmd=23`（真实非特权 `Task_UI` 路径）实测 `state=0xaa55, servo=90, relay=1, seg=OPEN-30S, cfi=0, fault=0`。

### 2. 默认密码 `DU_TMR_VAULT_PIN` 在描述表中被截断为 16 位
- **现象**：重构初期 `VAULT3` 核验 `"4070"` 恒失败（`fails=1`）。
- **根因**：紧凑描述表 `DuTmrDesc` 的 `init_val` 字段是 `uint16_t`，无法直接表达 `"4070"` 的 32 位 ASCII 小端打包值 `0x30373034UL`。
- **修复**：在 `du_system_init_defaults()` 中显式调用 `tmr_encode_cell(&s_du.tmr[DU_TMR_VAULT_PIN], 0x30373034UL, m0, m1, m2)` 写入完整 32 位受保护口令。
- **验证**：冷启动后 `AUTH 4070` 与 `cmd=23` 均一次开锁成功。

### 3. `Task_HW` 栈底护栏溢出 (`fault=5`) 与 `Task_UI` 高水位风险及 `-Oz` 调优
- **现象**：最初 `Task_HW` 分配 `256` 字在执行 `AUTH → du_vault_verify_pin → du_persist_save_now` 时触碰 MPU Region 7 栈底护栏触发 `fault=5 (addr=0x10001000)`；`Task_UI` 一度高达 `94% (355/376)`；压缩阶段试缩到 `320/448` 字后虽无溢出，但水位达 `80% / 77%`。
- **修复**：通过精简 `DU_ADC_WAVE_LEN (120→80)`、`DU_UART_LINE_LEN (44→38)` 并在 `ui_app_step()` 透传 `LabSnapshot`/`VaultSnapshot` 指针消除栈上重复快照；同时将 `MinSizeRel` 栈合理定标为 `s_stk_hw[368]` 与 `s_stk_ui[496]`。
- **验证**：全量 HIL 压力后 `Task_HW` 降至 **`70% (252/360)`**、`Task_UI` 降至 **`68% (333/488)`**，`stack_fails = 0`。

### 4. 红队审计发现的 5 项密码锁状态机与权限漏洞
- **漏洞清单与修复**：
  1. **活跃锁止期可被 `LOCK` 绕过**：在 `vault_lock_priv()` 中增加判断，若处于 `VAULT_LOCKOUT` 且剩余时间 `> 0`，禁止切回 `VAULT_LOCKED`；
  2. **告警态可免密 `LOCK` 清除**：`VAULT_ALARM` 下 `vault_lock_priv()` 保持告警态，必须验密或授权解除；
  3. **开锁态软复位保留危险执行器输出**：在 `du_apply_restored_state()` 中，若复位前处于 `VAULT_UNLOCKED`，热重启后强制归位 `servo=0, relay=0, dc_run=0, stepper=STOP, seg="LOCK----"`；
  4. **故障落盘覆盖 `SEC_MODE_LOCKED` 与 `cfg_flags == 0` 复位重置**：`du_persist_record_fault()` 保留既有 `SEC_MODE_LOCKED`；`du_apply_restored_state()` 原样恢复 `vault_cfg_flags`（允许全 `0` 配置）；`ui_app_init()` 同步键盘乱序开关状态；
  5. **`PAGE_ENV_LOCK` 锁闭态可越权开关防拆与改阈值**：在 `touch_env_lock()` 中将 `门磁`、`光敏`、`阈-5C`、`阈+5C`、`温控` 全部纳入 `vs.state == VAULT_UNLOCKED` 鉴权拦截（锁闭态拒止提示 `"拒绝:请先解锁!"`，仅保留 `模拟撬门` 与 `模拟红外锁` 供演示）。
- **验证**：`cmd=24` 与热复位红队用例全部通过（`RT1~RT4 PASS`）。

### 5. `PAGE_VAULT` 静置 `4.5 Hz` 高频闪屏 (`frames=402`)
- **现象**：用户肉眼发现屏幕在无操作状态下持续闪烁，真机非侵入探针显示静置 `PAGE_VAULT` 的 `g_ui_frames` 已飙升至 `402`。
- **根因**：`page_dirty_mask()` 中 `PAGE_VAULT` 和 `PAGE_PASSWD` 错误订阅了 `DU_DOM_BIT(DU_DOM_SEC)`；而 `safety_refresh_registers_slice()` 每 `40 ms` 刷完 8 分片就会调用 `du_inc_reg_refresh()` 置脏 `DU_DOM_SEC`，导致每 `220 ms` 整页重画横幅、8 位数码管和所有按钮；此外点击后 `ui_app_step()` 冗余置位 `s_force_page_dyn = 1U`。
- **修复**：移除 `DU_DOM_SEC` 订阅；新增 `reset_ui_draw_cache()` 与状态缓存（横幅、数码管、按钮状态）；全部静态按钮与文案迁入 `draw_*_full()`；删去冗余 `s_force_page_dyn = 1U`。
- **验证**：`PAGE_VAULT` 2000 ms 与 `PAGE_PASSWD` 1000 ms 静置均实现 **`diff = 0`** 零闪烁。

### 6. `-nostdlib`、UI 细节与压缩算法排查陷阱
- **`memcmp`/`strcmp` 未定义引用**：`-nostdlib` 下不链接标准库，在 `du_seg_set_text_priv()` 与 `submit_passwd_step()` 中改为内联字节循环比较；
- **七段数码管缺字母与自动温控抢占手动风机**：扩展 `lcd_draw_7seg_char()` 查表支持 `O/S/N/R/T/K/U`；手动开关风机时自动清除 `VAULT_CFG_AUTO_FAN` 防止 5 ms 后被覆盖；去除 `KEY1/KEY2` 往数码管塞 `'1'/'2'` 的遗留代码；
- **改密 15 s 超时未清中间态**：在超时逻辑中同步擦除 `s_chg_old`/`s_chg_new1` 并归零 `s_chg_step`，在步骤 1→2/2→3 切换和退格时刷新 `s_pin_last_key_ms`；
- **规范 Huffman 解码边界与 `-Oz` 性能**：排查修正无符号下溢写法 `if ((code - c) < first)` 为 `if (code < (first + c))`；将 `-Oz` 下未内联的 `fbr_bits()` 改为局部寄存器内联宏/函数 `fbr_read1()`/`fbr_read_bits()`，全刷耗时从 `83.5~89.8 ms` 降回 **`72.9~76.5 ms`**；
- **LTO 下 GDB 调试清 `.noinit`**：`-flto` 下无法直接 `set s_persist_a.magic = 0`，改为每次从 `.map` 提取精确 `_snoinit.._enoinit` 地址（终版为 `0x2000002c`, `74 words`）执行 `monitor mww` 清零。

### 7. 压缩后逐行审计揪出的隐患（`s_pad_digits` 全零 Bug + 冗余帧 + 文案）
- **现象与根因**：
  1. `s_pad_digits[10]` 从 `.data` 迁入 `.ccmbss` 后开机被清零为全 `0`；若开启“随机键盘”后发生热复位，`ui_app_init()` 会跳过 `pad_reset_order()` 直接洗牌，导致 10 个数字键全部变成 `0`；
  2. `redraw_current_full()` 未清除 `s_force_page_dyn` 与同步 `s_last_v_state`/`s_last_v_sec`，导致开机和切页后多补刷 2 帧；
  3. `PAGE_SAFETY_SEC` 底部文案仍为 `"Min-Os 全保护"`（应为 `"Min-Oz 全保护"`）。
- **修复与验证**：`ui_app_init()` 无条件先调用 `pad_reset_order()` 再按 `VAULT_CFG_RAND_PAD` 洗牌；`redraw_current_full()` 结尾清除脏位与同步状态；更新显示文案为 `"Min-Oz 全保护"`。真机终版实测：`VAULT_T0: frames=1, pad={1,2,3,4,5,6,7,8,9,0}`、`diff=0`，`PASSWD_T0/T1: frames=2/2`，`CMD23/24/21/10` 全通过。

### 8. `PAGE_SAFETY_SEC` 故障注入视觉反馈、数码管 `'K'` 补全与高对比配色优化
- **现象与根因**：
  1. 在 `PAGE_SAFETY_SEC` 点击 `TMR翻转` 或 `篡改REG` 时，底层 `< 10 ms` 内即完成自愈（`tmr=4/0`, `reg_rep=22`），但界面提示保持静态且无高亮变化，肉眼容易误判为按钮无响应；
  2. `LOCK----` 第 4 位 `'K'` 在七段数码管扩展表缺失字形；
  3. 实机照片观察到高亮色块在面板横向上视觉对比过强。
- **修复与验证**：为 `TMR翻转`/`篡改REG` 增加累计自愈次数动态提示（`TMR自愈! 共N次`、`REG篡改注入中...` → `REG已自愈! 共N项`）、`TMR:`/`REG:` 遥测行与对应按钮边框 ~1 s 柔和高亮（通过 `s_sec_hl_drawn` 与 `s_sec_toast_dirty` 控制刷新，杜绝 `4.5 Hz` 清底闪烁）及 `USART1` 审计日志记录（`SEC: TMR FLIP->FIXED` / `REG TAMPER->FIX`）；在 `SEG_EXTRA[]` 中补全 `{'K', 0x76U}`；将大色块按钮底色收敛为高对比深饱和 `UI_FILL_*` 调色板，同时保持 `ILI9806G` 官方 `#else` 寄存器序列（`0xB4=0x00,0x00,0x00`）逐字节锁定。
