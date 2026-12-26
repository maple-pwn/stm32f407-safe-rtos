/* ============================================================================
 * @file    STM32F407ZGTx_FLASH.ld
 * @brief   STM32F407ZGT6 三级物理内存分区链接脚本 (1024KB Flash / 128KB SRAM / 64KB CCMRAM)
 * @details 核心布局设计：
 *   1. FLASH (0x08000000): .isr_vector -> .text -> .rodata -> .data/.ccmram LMA -> .flash_crc
 *   2. CCMRAM (0x10000000): .kpriv (精确2.5KB, 对应MPU Region 5 SRD=0xE0) -> .ccmbss -> ._msp_stack (1.5KB 栈顶)
 *   3. 主 SRAM (0x20000000): .data -> .bss (DMA2专用缓冲与SVC用户出参) -> .noinit (热复位保留A/B持久区)
 * ============================================================================ */

/* 指定芯片复位入口符号（由 startup_stm32f407xx.s 提供） */
ENTRY(Reset_Handler)

/* 特权主栈顶指针 MSP：锚定在 64 KB CCMRAM 最高地址（零等待高速访问，与主 SRAM 物理隔离） */
_estack = ORIGIN(CCMRAM) + LENGTH(CCMRAM);

_Min_Heap_Size  = 0x0000; /* 堆大小 0 B：已完全移除 newlib malloc/printf 堆依赖 */
_Min_Stack_Size = 0x0600; /* 中断与特权启动主栈 MSP 预留 1.5 KB (实测峰值约 472 B) */

/* STM32F407ZGT6 物理存储区域定义 */
MEMORY
{
  CCMRAM (xrw) : ORIGIN = 0x10000000, LENGTH = 64K   /* 内核紧耦合 RAM（DMA2 不可访问） */
  RAM    (xrw) : ORIGIN = 0x20000000, LENGTH = 128K  /* 主 SRAM1+SRAM2（支持 DMA2 访问） */
  FLASH  (rx)  : ORIGIN = 0x08000000, LENGTH = 1024K /* 片内主 Flash（1 MB） */
}

SECTIONS
{
  /* 1. 中断向量表：必须位于 Flash 起始地址 0x08000000 */
  .isr_vector :
  {
    . = ALIGN(4);
    KEEP(*(.isr_vector))
    . = ALIGN(4);
  } >FLASH

  /* 2. 可执行代码段 */
  .text :
  {
    . = ALIGN(4);
    *(.text)
    *(.text*)
    *(.glue_7)      /* ARM/Thumb 互通胶水代码 */
    *(.glue_7t)
    *(.eh_frame)

    KEEP(*(.init))
    KEEP(*(.fini))

    . = ALIGN(4);
    _etext = .;     /* 代码段结束边界符号 */
  } >FLASH

  /* 3. 只读常量段（含压缩字库、8B DU_TMR_DESC 表、菜单字符串等） */
  .rodata :
  {
    . = ALIGN(4);
    *(.rodata)
    *(.rodata*)
    . = ALIGN(4);
  } >FLASH

  /* 4. ARM 异常展开表与构造/析构数组（-nostdlib 下均保持为 0 B） */
  .ARM.extab (READONLY) :
  {
    . = ALIGN(4);
    *(.ARM.extab* .gnu.linkonce.armextab.*)
    . = ALIGN(4);
  } >FLASH

  .ARM (READONLY) :
  {
    . = ALIGN(4);
    __exidx_start = .;
    *(.ARM.exidx*)
    __exidx_end = .;
    . = ALIGN(4);
  } >FLASH

  .preinit_array (READONLY) :
  {
    . = ALIGN(4);
    PROVIDE_HIDDEN(__preinit_array_start = .);
    KEEP(*(.preinit_array*))
    PROVIDE_HIDDEN(__preinit_array_end = .);
    . = ALIGN(4);
  } >FLASH

  .init_array (READONLY) :
  {
    . = ALIGN(4);
    PROVIDE_HIDDEN(__init_array_start = .);
    KEEP(*(SORT(.init_array.*)))
    KEEP(*(.init_array*))
    PROVIDE_HIDDEN(__init_array_end = .);
    . = ALIGN(4);
  } >FLASH

  .fini_array (READONLY) :
  {
    . = ALIGN(4);
    PROVIDE_HIDDEN(__fini_array_start = .);
    KEEP(*(SORT(.fini_array.*)))
    KEEP(*(.fini_array*))
    PROVIDE_HIDDEN(__fini_array_end = .);
    . = ALIGN(4);
  } >FLASH

  /* 记录 .data 初值镜像在 Flash 中的装载地址 (LMA) */
  _sidata = LOADADDR(.data);

  /* 5. 有初值静态变量段：运行期位于主 SRAM，初值保存在 Flash */
  .data :
  {
    . = ALIGN(4);
    _sdata = .;
    *(.data)
    *(.data*)
    *(.RamFunc)
    *(.RamFunc*)
    . = ALIGN(4);
    _edata = .;
  } >RAM AT> FLASH

  /* 6. 内核私有段 .kpriv：置于 CCMRAM 起始 2.5 KB，匹配 MPU Region 5 (4 KB, SRD=0xE0 禁用高 3x512B 子区)
   *    实现特权态 RW、非特权态 RO（越权写入直接触发 MemManage 异常，见 Test H1）。 */
  .kpriv (NOLOAD) :
  {
    . = ALIGN(4);
    _skpriv = .;
    *(.kpriv)
    *(.kpriv*)
    . = ALIGN(4);
    _ekpriv = .;
    /* 编译期强校验：严禁 .kpriv 越过 MPU Region 5 生效的 2560 B 保护边界 */
    ASSERT(_ekpriv <= ORIGIN(CCMRAM) + 2560, ".kpriv exceeds 2.5KB MPU Region 5 active subregions");
    . = ORIGIN(CCMRAM) + 2560;
  } >CCMRAM

  /* 记录 .ccmram 初值镜像在 Flash 中的装载地址 (LMA) */
  _siccmram = LOADADDR(.ccmram);

  /* 7. 可选的有初值 CCMRAM 代码/数据段（当前未占用为 0 B） */
  .ccmram :
  {
    . = ALIGN(4);
    _sccmram = .;
    *(.ccmram)
    *(.ccmram*)
    . = ALIGN(4);
    _eccmram = .;
  } >CCMRAM AT> FLASH

  /* 8. Flash 完整性校验头 .flash_crc：必须紧跟在所有 Flash 驻留代码/常量/LMA 初值镜像之后，
   *    由 tools/patch_flash_crc.py 在链接后回填 0x08000000.._flash_crc_header 的硬件同构 CRC32。 */
  .flash_crc :
  {
    . = ALIGN(4);
    _flash_crc_header = .;
    KEEP(*(.flash_crc))
    . = ALIGN(4);
  } >FLASH

  /* 9. CCMRAM 清零静态区 .ccmbss：存放 MinSizeRel 任务栈、HIL 快照、UI 缓冲与随机执行计数 */
  .ccmbss (NOLOAD) :
  {
    . = ALIGN(8);
    _sccmbss = .;
    *(.ccmbss)
    *(.ccmbss*)
    . = ALIGN(8);
    _eccmbss = .;
  } >CCMRAM

  /* 10. 特权主栈 MSP 底部地址（位于 CCMRAM 最顶端 1.5 KB 处） */
  _smsp_bottom = _estack - _Min_Stack_Size;

  ._msp_stack _smsp_bottom (NOLOAD) :
  {
    /* 编译期强校验：防止 .ccmbss 溢出侵占 MSP 栈空间 */
    ASSERT(_eccmbss <= _smsp_bottom, "CCMRAM overflow into MSP stack");
    . = ALIGN(8);
    . = . + _Min_Stack_Size;
    . = ALIGN(8);
  } >CCMRAM

  /* 11. 主 SRAM 清零区 .bss：仅放置 DMA2 必需缓冲 (ADC/LCD 填充) 与 SVC 用户出参 (s_ts) */
  .bss :
  {
    . = ALIGN(4);
    _sbss = .;
    __bss_start__ = _sbss;
    *(.bss)
    *(.bss*)
    *(COMMON)
    . = ALIGN(4);
    _ebss = .;
    __bss_end__ = _ebss;
  } >RAM

  /* 12. 热复位保持区 .noinit：Reset_Handler 启动清零与上电 March C- 均刻意跳过本区域，
   *     用于跨软复位/看门狗/故障复位保存 A/B 乒乓持久数据与故障现场。 */
  .noinit (NOLOAD) :
  {
    . = ALIGN(4);
    _snoinit = .;
    *(.noinit)
    *(.noinit*)
    . = ALIGN(4);
    _enoinit = .;
    PROVIDE(end = .);
    PROVIDE(_end = .);
  } >RAM

  /* ARM 构建属性元数据段（不占运行时 Flash/RAM） */
  .ARM.attributes 0 : { *(.ARM.attributes) }
}
