#!/usr/bin/env python3
"""构建期 Flash 完整性签名工具：向 STM32F407 ELF 的 .flash_crc 段回填硬件同构 CRC-32。

配合 safety_sec.c 中的 safety_flash_crc_step() 实现 IEC 60730 Class B 运行期 Flash 巡检：
  1. 读取链接后生成的纯二进制镜像（覆盖 0x08000000 .. _flash_crc_header）；
  2. 按 STM32F407 片上硬件 CRC 外设完全一致的算法计算 CRC-32；
  3. 将魔数 "CRC1" (0x43524331)、字长度与 CRC-32 写回 ELF 的 .flash_crc 段文件偏移处。
"""

import struct
import sys
from pathlib import Path

FLASH_BASE = 0x08000000        # STM32F407 主 Flash 物理起始地址
HDR_MAGIC_SIGNED = 0x43524331  # 已签名魔数 "CRC1"（源码占位初值为 0x43524330 "CRC0"）


def stm32_hw_crc32(data: bytes) -> int:
    """复刻 STM32F407 硬件 CRC-32 计算规则（非反转 MPEG-2 多项式 0x04C11DB7）。

    初始值 0xFFFFFFFF，按小端 32-bit 字逐字喂入，无输入/输出位反转，无最终异或。
    """
    crc = 0xFFFFFFFF
    for off in range(0, len(data), 4):
        word = int.from_bytes(data[off : off + 4], "little")
        crc ^= word
        for _ in range(32):
            if crc & 0x80000000:
                crc = ((crc << 1) ^ 0x04C11DB7) & 0xFFFFFFFF
            else:
                crc = (crc << 1) & 0xFFFFFFFF
    return crc


def find_section(elf: bytearray, target_name: bytes) -> tuple[int, int, int]:
    """解析 32 位小端 ELF 节头表，返回目标段的 (虚拟地址 sh_addr, 文件偏移 sh_offset, 大小 sh_size)。"""
    if elf[:4] != b"\x7fELF" or elf[4] != 1 or elf[5] != 1:
        raise RuntimeError("Unsupported ELF format (expected 32-bit little-endian ELF)")
    # ELF32 文件头：偏移 32 为节头表位置 e_shoff，偏移 46 为 (项大小, 项数, 节名字符串表索引)
    e_shoff = struct.unpack_from("<I", elf, 32)[0]
    e_shentsize, e_shnum, e_shstrndx = struct.unpack_from("<HHH", elf, 46)
    shstr_off, shstr_size = struct.unpack_from("<II", elf, e_shoff + e_shstrndx * e_shentsize + 16)
    shstr = bytes(elf[shstr_off : shstr_off + shstr_size])

    for i in range(e_shnum):
        ent_off = e_shoff + i * e_shentsize
        sh_name, sh_type, _flags, sh_addr, sh_offset, sh_size = struct.unpack_from("<IIIIII", elf, ent_off)
        end = shstr.find(b"\x00", sh_name)
        name = shstr[sh_name:end] if end >= 0 else shstr[sh_name:]
        if name == target_name:
            return sh_addr, sh_offset, sh_size
    raise RuntimeError(f"Section {target_name.decode()} not found in ELF")


def main() -> int:
    """CLI 入口：patch_flash_crc.py <elf_path> <bin_path>。"""
    if len(sys.argv) != 3:
        print(f"Usage: {sys.argv[0]} <elf_path> <bin_path>", file=sys.stderr)
        return 2

    elf_path = Path(sys.argv[1])
    bin_path = Path(sys.argv[2])

    elf = bytearray(elf_path.read_bytes())
    bin_data = bin_path.read_bytes()

    # 定位 .flash_crc 段（链接脚本确保其紧跟所有代码/常量/LMA 数据之后）
    sh_addr, sh_offset, sh_size = find_section(elf, b".flash_crc")
    if sh_size < 12 or sh_addr < FLASH_BASE:
        raise RuntimeError(f"Invalid .flash_crc section: addr=0x{sh_addr:08X} size={sh_size}")

    # 计算签名覆盖字节数（4 字节对齐），不包含签名头自身
    payload_bytes = sh_addr - FLASH_BASE
    if (payload_bytes % 4) != 0 or len(bin_data) < payload_bytes:
        raise RuntimeError(f"Invalid payload size {payload_bytes} vs bin size {len(bin_data)}")

    crc = stm32_hw_crc32(bin_data[:payload_bytes])
    words = payload_bytes // 4
    # 按 FlashCrcHeader { magic, length_words, crc32 } 小端布局原位回填 ELF
    struct.pack_into("<III", elf, sh_offset, HDR_MAGIC_SIGNED, words, crc)
    elf_path.write_bytes(elf)
    print(f"[patch_flash_crc] Signed {payload_bytes} B ({words} words) @ 0x{sh_addr:08X}: CRC32=0x{crc:08X}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
