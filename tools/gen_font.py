#!/usr/bin/env python3
"""自动提取源码字符串字面量中实际引用的汉字，生成 8x16 ASCII 与压缩 16x16 中文字库头文件 (inc/font_data.h)。

压缩编码格式：每字 16 行，前置 4 字节小端 32-bit 模式字（每行占 2 bit）+ Top-256 高频非零行字典
  - 00 -> 全零空白行 (0x0000)
  - 01 -> 重复上一行像素
  - 10 -> 查表 FONT_ZH_ROW_DICT[idx]（后续载荷 1 字节索引）
  - 11 -> 原始大端 16-bit 行像素（后续载荷 2 字节）
"""

import re
import struct
from collections import Counter
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont


def unique_zh_chars(text: str) -> list[str]:
    """去重并按 Unicode 码点升序排列所有非空白非 ASCII 字符（便于嵌入式端二分查找）。"""
    seen = set()
    chars = []
    for ch in text:
        if ord(ch) > 0x7F and not ch.isspace() and ch not in seen:
            seen.add(ch)
            chars.append(ch)
    chars.sort(key=ord)
    return chars


def render_ascii_8x16(font_path: str) -> list[list[int]]:
    """使用指定等宽字体光栅化 ASCII 0x20..0x7E 共 95 个 8x16 单色点阵字符。"""
    font = ImageFont.truetype(font_path, 15)
    glyphs = []
    for code in range(0x20, 0x7F):
        ch = chr(code)
        img = Image.new("1", (8, 16), 0)
        draw = ImageDraw.Draw(img)
        bbox = draw.textbbox((0, 0), ch, font=font)
        w = bbox[2] - bbox[0]
        # 水平居中对齐到 8 px 宽度内，避免符号偏左或裁边
        x = max(0, (8 - w) // 2 - bbox[0])
        draw.text((x, 1), ch, fill=1, font=font)
        rows = []
        for y in range(16):
            byte = 0
            for x in range(8):
                if img.getpixel((x, y)):
                    byte |= (0x80 >> x)  # 高位对应左侧像素
            rows.append(byte)
        glyphs.append(rows)
    return glyphs


def render_zh_16x16(font_path: str, chars: list[str]) -> list[tuple[int, list[int]]]:
    """使用宋体光栅化汉字列表为 (Unicode码点, 16行uint16像素数组)。"""
    font = ImageFont.truetype(font_path, 16)
    out = []
    for ch in chars:
        img = Image.new("1", (16, 16), 0)
        draw = ImageDraw.Draw(img)
        draw.text((0, 0), ch, fill=1, font=font)
        # 若 1-bit 直绘为空白（某些特殊符号），退回灰度渲染并按阈值 96 二值化
        if img.getbbox() is None:
            gimg = Image.new("L", (16, 16), 0)
            gdraw = ImageDraw.Draw(gimg)
            gdraw.text((0, 0), ch, fill=255, font=font)
            img = gimg.point(lambda p: 1 if p > 96 else 0, mode="1")
        rows = []
        for y in range(16):
            w16 = 0
            for x in range(16):
                if img.getpixel((x, y)):
                    w16 |= (0x8000 >> x)  # bit15 对应最左列像素
            rows.append(w16)
        out.append((ord(ch), rows))
    return out


def compress_zh_glyphs(
    zh_glyphs: list[tuple[int, list[int]]]
) -> tuple[list[int], list[int], list[int], bytes]:
    """对 16x16 中文字模执行无损行字典压缩，并在返回前做逐字往返解码校验。"""
    # 第 1 遍：统计非零且不同于上一行的行像素频次
    row_freq: Counter[int] = Counter()
    for _, rows in zh_glyphs:
        prev = 0x10000
        for w in rows:
            if w != 0 and w != prev:
                row_freq[w] += 1
            prev = w

    # 选取出现 >= 3 次的前 256 个高频行模式构建字典（每项省 1 字节）
    row_dict = [w for w, cnt in row_freq.most_common(256) if cnt >= 3]
    dict_map = {w: idx for idx, w in enumerate(row_dict)}

    codes: list[int] = []
    offs: list[int] = []
    stream = bytearray()

    # 第 2 遍：按 2-bit 模式编码每字 16 行并拼接字节流
    for cp, rows in zh_glyphs:
        codes.append(cp)
        offs.append(len(stream))
        modes = 0
        payload = bytearray()
        prev = 0x10000
        for r, w in enumerate(rows):
            if w == 0:
                m = 0  # 全零行
            elif w == prev:
                m = 1  # 与上一行相同
            elif w in dict_map:
                m = 2  # 字典索引（1 B）
                payload.append(dict_map[w])
            else:
                m = 3  # 原始 16-bit 大端像素（2 B）
                payload.append((w >> 8) & 0xFF)
                payload.append(w & 0xFF)
            modes |= (m << (r * 2))
            prev = w
        stream.extend(struct.pack("<I", modes))
        stream.extend(payload)

    assert len(stream) <= 0xFFFF, f"Compressed stream too large: {len(stream)}"

    # 第 3 遍：严格往返解码断言，确保生成字库 100% 无损
    for idx, (cp, expected_rows) in enumerate(zh_glyphs):
        pos = offs[idx]
        modes = struct.unpack_from("<I", stream, pos)[0]
        pos += 4
        decoded = []
        prev = 0
        for _ in range(16):
            m = modes & 3
            modes >>= 2
            if m == 0:
                w = 0
            elif m == 1:
                w = prev
            elif m == 2:
                w = row_dict[stream[pos]]
                pos += 1
            else:
                w = (stream[pos] << 8) | stream[pos + 1]
                pos += 2
            decoded.append(w)
            prev = w
        assert decoded == expected_rows, f"Font round-trip mismatch at U+{cp:04X}"

    return row_dict, codes, offs, bytes(stream)


def main() -> None:
    """扫描 src/ 与 inc/ 全部 C/H 源文件字符串字面量，输出 inc/font_data.h。"""
    root = Path(__file__).resolve().parent.parent
    out_path = root / "inc" / "font_data.h"
    ascii_font = r"C:\Windows\Fonts\consola.ttf"
    zh_font = r"C:\Windows\Fonts\simsun.ttc"

    # 关键：正则同步匹配双引号字符串、/* ... */ 块注释与 // 行注释，
    # 仅采集以 '"' 开头的字面量，彻底避免中文注释混入字库膨胀 Flash。
    lit_pattern = re.compile(r'"(?:\\.|[^"\\])*"|/\*[\s\S]*?\*/|//[^\n]*')
    extra = []
    for folder in ("src", "inc"):
        for p in (root / folder).glob("*.[ch]"):
            if p.name == "font_data.h":
                continue
            src = p.read_text(encoding="utf-8", errors="ignore")
            for m in lit_pattern.finditer(src):
                tok = m.group(0)
                if tok.startswith('"'):
                    extra.append(tok)

    ascii_glyphs = render_ascii_8x16(ascii_font)
    zh_chars = unique_zh_chars("\n".join(extra))
    zh_glyphs = render_zh_16x16(zh_font, zh_chars)
    row_dict, codes, offs, stream = compress_zh_glyphs(zh_glyphs)

    lines = [
        "/**",
        " * @file    font_data.h",
        " * @brief   自动生成的 8x16 ASCII 与压缩 16x16 中文字库（请勿手工编辑）",
        " * @details 由 tools/gen_font.py 扫描 src/ 与 inc/ 字符串字面量生成，",
        " *          修改或新增中文 UI 字符串后编译前须重新运行脚本。",
        " *          汉字采用 2-bit 行模式 (00=全0 / 01=重复上行 / 10=字典 / 11=原始16位) 无损压缩。",
        " */",
        "#ifndef FONT_DATA_H",
        "#define FONT_DATA_H",
        "",
        "#include <stdint.h>",
        "",
        "/* 8x16 ASCII 等宽点阵字模 (0x20..0x7E 共 95 字，源于 Consola) */",
        "static const uint8_t FONT_ASCII_8X16[95][16] = {",
    ]
    for idx, rows in enumerate(ascii_glyphs):
        ch = chr(idx + 0x20)
        safe = ch if ch not in ("\\", "'") else ("\\" + ch)
        vals = ",".join(f"0x{b:02X}" for b in rows)
        lines.append(f"    {{{vals}}}, /* '{safe}' */")
    lines.append("};")
    lines.append("")
    lines.append(f"#define FONT_ZH16_COUNT    {len(codes)}U /* 收录汉字总数 */")
    lines.append(f"#define FONT_ZH_DICT_COUNT {len(row_dict)}U /* 高频非零行字典项数 */")
    lines.append("")
    lines.append("/* Top-256 高频非零 16-bit 行像素字典（模式 10 通过 1B 索引查表） */")
    lines.append("static const uint16_t FONT_ZH_ROW_DICT[FONT_ZH_DICT_COUNT] = {")
    for i in range(0, len(row_dict), 12):
        lines.append("    " + ", ".join(f"0x{v:04X}U" for v in row_dict[i : i + 12]) + ",")
    lines.append("};")
    lines.append("")
    lines.append("/* 按 Unicode 码点升序排列，供 lcd_ili9806g.c 的 decode_zh16() 做 O(log N) 二分查找 */")
    lines.append("static const uint16_t FONT_ZH_CODES[FONT_ZH16_COUNT] = {")
    for i in range(0, len(codes), 12):
        lines.append("    " + ", ".join(f"0x{v:04X}U" for v in codes[i : i + 12]) + ",")
    lines.append("};")
    lines.append("")
    lines.append("/* 每个汉字压缩记录在 FONT_ZH_STREAM 中的字节起始偏移 */")
    lines.append("static const uint16_t FONT_ZH_OFFS[FONT_ZH16_COUNT] = {")
    for i in range(0, len(offs), 12):
        lines.append("    " + ", ".join(f"{v}U" for v in offs[i : i + 12]) + ",")
    lines.append("};")
    lines.append("")
    lines.append("/* 压缩位流：每字前置 4B 小端 32-bit 行模式字，后接可变长载荷 */")
    lines.append(f"static const uint8_t FONT_ZH_STREAM[{len(stream)}] = {{")
    for i in range(0, len(stream), 16):
        lines.append("    " + ", ".join(f"0x{b:02X}U" for b in stream[i : i + 16]) + ",")
    lines.append("};")
    lines.append("")
    lines.append("#endif /* FONT_DATA_H */")
    lines.append("")

    out_path.write_text("\n".join(lines), encoding="utf-8")
    total_ro = len(row_dict) * 2 + len(codes) * 4 + len(stream)
    print(
        f"Generated {out_path}: {len(ascii_glyphs)} ASCII, {len(codes)} ZH chars, "
        f"dict={len(row_dict)} ({len(row_dict)*2} B), idx={len(codes)*4} B, "
        f"stream={len(stream)} B, total ZH rodata={total_ro} B (round-trip verified)"
    )


if __name__ == "__main__":
    main()
