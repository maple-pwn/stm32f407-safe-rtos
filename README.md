# stm32f407-safe-rtos

基于 **野火霸天虎（`STM32F407ZGT6`）** + **4.5 寸 854×480 MCU 16-bit 彩屏 (`ILI9806G`) + 5 点电容触摸 (`GT5688`)** 与 **自研 Cortex-M4F 8 区 MPU 非特权安全 RTOS** 的双子工程合集，同一仓库首页并行保留**基础 23 项实验**与**综合安全密码控制器实验**，两套工程均可独立配置、编译与烧录。

> **硬件视口与触摸约定**：`ILI9806G` 锁定官方 GIP 序列与 `scan_mode=5`；屏幕左侧 1/4（`x=0..213`）恒黑并屏蔽触摸，全部 UI 位于右侧 `640×480` 区域（`UI_X0=214, UI_W=640`）；`GT5688`（`0xBA`, Soft-I2C `PD7/PD3/PD6/PG8`）映射锁定 `swap_xy=1, inv_x=0, inv_y=0`。

## 双工程核心对比

| 目录 | 定位与内容 | UI 页面 | `MinSizeRel` Flash / 主 SRAM / 字库 | 核心文档入口 |
| --- | --- | --- | --- | --- |
| [`01-touch-lab-os/`](01-touch-lab-os/README.md) | **基础实验 · 10 页触控中台 (Touch Lab OS)**：整合《Cortex-M4 实验指导书》第 3 章 Lab 3.1 ~ 3.23 全部 23 项外设/RTOS 实验与安全监控页 | 10 页（含彩条、五指画板、秒表、综合联动、安全监控） | Flash `50,480 B` (`4.81%`) / 主 SRAM `596 B` (`0.45%`) / `.kpriv 3 KB` / 165 汉字 `4,626 B` | [README](01-touch-lab-os/README.md) · [23 项验收](01-touch-lab-os/EXPERIMENT_VERIFICATION_REPORT.md) · [优化验收](01-touch-lab-os/SAFETY_OPTIMIZATION_REPORT.md) · [策略详解](01-touch-lab-os/OPTIMIZATION_STRATEGIES_GUIDE.md) |
| [`02-vaultguard-f407/`](02-vaultguard-f407/README.md) | **综合实验 · VaultGuard F407 高安全电子密码控制器**：防肩窥随机键盘、30 s 自动回锁、错密跨复位防绕过、防拆权限联锁、审计日志与 TMR/REG 故障注入反馈 | 5 页低像素极简安全密码锁控 UI（静置零闪烁 `diff=0`） | Flash `50,028 B` (`4.77%`) / 主 SRAM `340 B` (`0.26%`, `.data=0 B`, `.bss=44 B`) / `.kpriv 2.5 KB (SRD=0xE0)` / 统一 Huffman 字库 `5,087 B` (95 ASCII + 194 汉字) | [README](02-vaultguard-f407/README.md) · [设计与验收（含 8 类 Bug 实录）](02-vaultguard-f407/SAFETY_OPTIMIZATION_REPORT.md) · [极限压缩详解](02-vaultguard-f407/OPTIMIZATION_STRATEGIES_GUIDE.md) |

## 仓库目录结构

```text
stm32f407-safe-rtos/
├── .gitignore                          # 根目录统一忽略构建产物与本地文件
├── README.md                           # 本页：双工程总览与编译导览
├── 01-touch-lab-os/                    # 基础实验：10 页触控中台（Lab 3.1 ~ 3.23）
│   ├── CMakeLists.txt
│   ├── README.md
│   ├── EXPERIMENT_VERIFICATION_REPORT.md
│   ├── SAFETY_OPTIMIZATION_REPORT.md
│   ├── OPTIMIZATION_STRATEGIES_GUIDE.md
│   ├── cmake/  inc/  src/  tools/
└── 02-vaultguard-f407/                 # 综合实验：VaultGuard F407 高安全电子密码控制器
    ├── CMakeLists.txt
    ├── README.md
    ├── EXPERIMENT_VERIFICATION_REPORT.md
    ├── SAFETY_OPTIMIZATION_REPORT.md
    ├── OPTIMIZATION_STRATEGIES_GUIDE.md
    ├── cmake/  inc/  src/  tools/
```

## 独立编译与烧录（Windows PowerShell）

两个子工程均支持 `MinSizeRel`（全安全机制 + LTO 极限压缩）与 `Debug`（`-O0 -g3`，自动关闭 IWDG/WWDG）独立构建。

### 1. 基础实验：`01-touch-lab-os`

```powershell
cmake -S 01-touch-lab-os -B 01-touch-lab-os/build -G Ninja -DCMAKE_BUILD_TYPE=MinSizeRel
cmake --build 01-touch-lab-os/build
cmake --build 01-touch-lab-os/build --target flash
```

### 2. 综合实验：`02-vaultguard-f407`

```powershell
cmake -S 02-vaultguard-f407 -B 02-vaultguard-f407/build -G Ninja -DCMAKE_BUILD_TYPE=MinSizeRel
cmake --build 02-vaultguard-f407/build
cmake --build 02-vaultguard-f407/build --target flash
```

### 常用注意事项

- **字库生成**：修改任意子工程中的中文字符串后，编译前须先运行对应子工程的字库生成脚本：
  ```powershell
  uv run --with pillow python <子工程目录>/tools/gen_font.py
  ```
- **蜂鸣器静音开关**：两套工程的 `inc/app_conf.h` 中 `APP_MUTE_BUZZER_HW = 1U` 默认用于开发测试物理静音；现场演示需发声请改回 `0U` 后重新编译烧录。
- **调试构建**：如需 `Debug` 模式，将上述命令中的 `-B .../build -DCMAKE_BUILD_TYPE=MinSizeRel` 替换为 `-B .../build_debug -DCMAKE_BUILD_TYPE=Debug` 即可。
